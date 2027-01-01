// a_setup — board A's triangle setup, record and binning stage (model tools/a_setup_ref.py).
//   Takes the vertex stream of a_vertex (3 vertices per triangle: gl_Position + 8 varyings), near-clips (clip_near, w >=
//   2^-7, 0 / 1 / 2 triangles out), runs vtx_setup2 on the 3 vertices (1/w, window x / y in 1/16 pixel, window z),
//   computes the signed area (1/256 pixel^2, 34 bits), facing (area > 0, flipped by front_cw) and the cull, drops
//   degenerate / culled triangles and those entirely outside the render target, then builds the TRIANGLE RECORD:
//     burst 0 (raster header): {0xA, prim, front, s[17:16], fsmask} | tri id | draw id | area >> s | {y0, x0} | {y1, x1} |
//               {y2, x2} | {band hi, lo}
//     words 8..: the TRI item as B consumes it: {2, prim, front, varmask} | id | draw id | R |
//               z0 | dz1 | dz2 | q0 | q1 | q2 | dz/dx | dz/dy | A0 B0 A1 B1 A2 B2 | the depth-bound words w18..w21
//               (zq_tri: the conservative depth of a quad) | per read varying (fsmask,
//               ascending) f0, D1, D2 (320 bits)
//   INTEGER EDGES: the rasterizer sends B integer edge values; s = max(0, bits(|area|) - 30) keeps them in 32 bits
//   (the raster header carries it), R = rcp(i2f(area >>> s)), the per-pixel edge steps A1 = 16 dy2, B1 = -16 dx2,
//   A2 = -16 dy1, B2 = 16 dx1, A0 = -A1 - A2, B0 = -B1 - B2, all >>> s (tools/b_ref.py tri_edges).
//   dz1 = z1 - z0, dz2 = z2 - z0 (FP24, rounded once); dz/dx = (dz1 * fdy2 - dz2 * fdy1) * rcp(area / 16), dz/dy =
//   (dz2 * fdx1 - dz1 * fdx2) * rcp(area / 16) with the 1/16-pixel deltas converted to FP24 (exact) and the area's
//   exponent lowered by 4; D1 = f1 - f0, D2 = f2 - f0 per component. One float_addsub (the differences stream at II = 1),
//   one float_mul, one reciprocal, one integer -> float converter. The record is written to A's DDR at REC_BASE + id *
//   128 words (512 B per id, as B's record store) through a mem_arb write port, and {id, draw id, band range} is pushed
//   to tri_binner; bands are 8 rows for targets up to BAND8_MAXW wide, else 4.
//
//   This module is the frame: the parts and the wires between them, nothing else.
//     asu_front   the primitive assembly, the clip, the window positions of the primitive in hand, the verdict and the
//                 hand-off; it owns the vertex registers and the draw state
//     asu_vset    the per-vertex setup unit, its two sources (the front's vertices, the positions sent ahead) and
//                 the queue of the results of the positions ahead
//     asu_chk     the window-space checks: area, facing, cull, the tests against the draw's rectangle, the pixel rows
//     asu_diff    the shared adder and the difference stream (the varyings' D1 / D2, dz1 / dz2)
//     asu_recip   the integer -> float converter and the reciprocal: the four deltas and the chain R, rcp(area / 16)
//     asu_back    the snapshot of the accepted primitive: the depth planes, the depth bound, the header words, the
//                 binner push, the record counter
//     asu_rec     the record store (block RAM) and the record writer
//   The front works on the next primitive while the back finishes the one before: the difference stream lands in a
//   record buffer of its own (two buffers, the stream's and the back's).
`default_nettype none
module a_setup #(
    parameter int EXP_W = 7, MAN_W = 16,
    parameter int NVEC = 8,
    parameter int NL = 4,                       // rows per band
    parameter int BAND8_MAXW = 1024,            // targets up to this wide: 8-row bands (board B's b_render BAND8_MAXW)
    parameter int BANDW = 10,
    parameter int IDX_W = 20, DID_W = 13,
    parameter [28:0] REC_BASE = 29'h1000000,    // word address of bank 0's record 0 (64 MB)
    parameter [28:0] REC_BANK_W = 29'h2000000,  // words per record bank (128 MB: 2^18 records of 512 B); bank 1 follows bank 0
    parameter int REC_ENTRIES = 262144,         // records a bank holds (512 B each)
    parameter bit ADD3 = 1'b1                   // the shared adder and the per-vertex setup's three multiply-adds in 3 stages
                                                // instead of 5 (float_addsub TWO_PATH, a DSP48 each); every user waits for
                                                // the units' out_valid, so the stage count is free
)(
    input  wire        clk, rst,
    input  wire        frame_start,             // tri id counter -> 0
    input  wire        bank,                    // the record bank of the frame being built (two banks, so the
                                                // next frame's geometry runs while the render side streams the previous one)
    // the vertex stream (a_vertex vo_*)
    input  wire        vo_valid,
    output wire        vo_ready,
    input  wire [4*(EXP_W+MAN_W+1)-1:0] vo_pos,
    input  wire [NVEC*4*(EXP_W+MAN_W+1)-1:0] vo_var,
    input  wire [EXP_W+MAN_W:0] vo_psize,       // gl_PointSize (points)
    input  wire [1:0]  vo_prim,                 // 0 triangle (3 vertices), 1 line (2), 2 point (1)
    // window positions ahead (vtx_asm): the three gl_Position rows of the triangle
    // AFTER the one being presented arrive while the setup still works on the one before, and go straight into
    // vtx_setup2 — its 24 cycles (26 without ADD3) pass before the triangle is in hand. pa_req (pa_req_first: a draw's first triangle) is
    // answered by pa_grant when their results have room (and, for a draw's first, the front is idle and nothing of the
    // draw before is in the unit: the viewport registers change then); the three pa_valid beats that follow are taken
    // unconditionally (a direct issue waits a cycle). vo_la with a triangle's vertices: its positions went ahead.
    input  wire        vo_la = 1'b0,
    input  wire        pa_req = 1'b0, pa_req_first = 1'b0,
    output wire        pa_grant,
    input  wire        pa_valid = 1'b0,
    input  wire [4*(EXP_W+MAN_W+1)-1:0] pa_pos = '0,
    input  wire        pa_first = 1'b0,
    // draw state (of the draw whose primitive is presented; latched per primitive at its first vertex —
    // draws overlap, the caller's state FIFO advances when the assembler's draw_done says a draw's vertices are all taken)
    input  wire [EXP_W+MAN_W:0] sxs_i, sxo_i, sys_i, syo_i,   // viewport in 1/16 pixel
    input  wire [EXP_W+MAN_W:0] zs_i, zo_i,     // depth range: window z = ndc_z * zs + zo
    input  wire [1:0]  cull_mode_i,             // 0 none, 1 cull back, 2 cull front, 3 both
    input  wire        front_cw_i,
    input  wire        zclip0_i = 1'b0,         // the clip volume is 0 <= z <= w, not -w <= z <= w (VS_STATE word 4 bit 24:
                                                // a library that keeps depth reversed sends z' = w - z, far at 0; plane 1 = z >= 0)
    input  wire [6:0]  line_width_i,            // pixels (0 = 1; clamped to MAXLW)
    input  wire [3:0]  zc_i = 4'd0,             // the draw's coarse-depth flags {INV, STRICT, CULL, OCC} (VS_STATE word 4 [28:25]):
                                                // raster header word 2 [15:13] (zc_enc), for a_render's coarse depth
    input  wire [7:0]  fsmask_i,                // the fragment shader's read varyings (the record's varying mask)
    input  wire [DID_W-1:0] draw_id_i,
    input  wire [11:0] scr_w_i, scr_h_i,        // render target in pixels
    input  wire [4*(EXP_W+MAN_W+1)-1:0] gb_i,   // {gyhi, gylo, gxhi, gxlo}: the guard band's NDC bounds (VS_STATE words 9..12)
    // the draw's rectangle [x0, x1) x [y0, y1) in pixels, {y1, x1, y0, x0} (its scissor box cut to the target,
    // the whole target without one — VS_STATE words 13, 14). Nothing outside it can be written (board B's scissor test
    // masks it), so a primitive that has no pixel in it is dropped here and one that crosses it is binned only into the
    // bands the rectangle covers; the rectangle goes into the raster header for a_render's walk.
    input  wire [47:0] sc_i,
    output wire        busy,
    output wire [IDX_W-1:0] tri_count,          // records emitted since frame_start
    output wire        rec_ovf,                 // sticky until the next frame_start: a record beyond REC_ENTRIES was dropped
    // record write master (mem_arb write port): the bursts of a record pipelined, the command never ahead of its data
    output wire        w_req,                   // (only while a burst can go or a command is owed: the binner writes in between)
    output wire        w_en,
    output wire [28:0] w_addr,                  // (per burst: the record's base + the burst's offset, registered)
    output wire [255:0] w_data,
    output wire [31:0] w_mask,
    output wire        w_wren, w_wend,
    input  wire        w_rdy, w_wdf_rdy,
    // tri_binner push
    output wire        push_valid,
    input  wire        push_ready,
    output wire [IDX_W-1:0] push_tri_idx,
    output wire [DID_W-1:0] push_draw_id,
    output wire [BANDW-1:0] push_band_lo, push_band_hi,
    output wire [3:0]  push_tri_nb,             // the record's TRI bursts after its header burst (the binner's entry flags)
    // profile taps, registered (a cycle late; a_geom counts the cycles each holds, STATUS layout 14). The front:
    //   0 it waits for a vertex between primitives (none offered)        1 the same within a primitive
    //   2 a vertex offered and not taken (the previous stream has not landed)
    //   3 the window positions ahead are not there yet                   4 the clipper works (beyond the trivial accept)
    //   5 the per-vertex setup path (clipped pieces, lines, points)      6 an accepted primitive waits for the back
    // The back:
    //   7 busy                              8 it waits for the stream's depth differences and the converted deltas
    //   9 it waits for the reciprocal chain                             10 it waits for the record's bursts or the push
    //  11 of 10: the record is written, the binner has not taken the push
    //  12 the record writer refused by the arbiter
    // Events: 13 a primitive entered the clipper's full path            14 a primitive rejected by the verdict
    output wire [14:0] prof_t
);
    localparam int W = 1 + EXP_W + MAN_W, TW = 4*W;
    // ---- front <-> per-vertex setup
    wire        rst_ok, st_ld, front_idle, ps_conv, sv_req, sv_dir_out, s_rej, la_giveup, law_req, la_take, la_out_nz;
    wire [W-1:0] sv_x, sv_y, sv_z, sv_w, s_zw, s_iw;
    wire signed [15:0] s_sx, s_sy;
    wire signed [17:0] s_sx18, s_sy18;
    wire [80:0] la_head;
    // ---- front <-> difference stream / shared adder
    wire        pt_req, pt_op, s_start, sx_last, s_kill, s_done, drop_idle, as_v;
    wire [W-1:0] pt_a, pt_b, as_r, vd0, vd1, vd2;
    wire [1:0]  ak_head;
    wire [4:0]  vsel;
    wire [2:0]  c_i;
    wire [TW-1:0] f0v;
    // ---- front <-> checks, converter / chain, back
    wire        chk0, chk1, chk2, geo_rej, acc3, hand, bk_busy, rec_full, fc4, ch_st, ch_run;
    // ---- the primitive in hand (the front's levels) and what the checks derive from it
    wire [47:0] sx_f, sy_f, sc;
    wire [3*W-1:0] zw_f, iw_f;
    wire signed [17:0] SX18, SY18;
    wire [10:0] ps_u;
    wire [1:0]  prim, cull_mode, band_sh;
    wire        front_cw;
    wire [6:0]  line_width;
    wire [7:0]  fsmask;
    wire [DID_W-1:0] draw_id;
    wire [2:0]  zc;
    wire signed [16:0] dx1, dy1, dx2, dy2;
    wire signed [33:0] a2, f_a2s;
    wire        front;
    wire [6:0]  lw_c;
    wire [1:0]  f_esh;
    wire [11:0] row_lo, row_hi;
    // ---- difference stream <-> back, record
    wire        b_sub2_iss, s_buf, blk_we;
    wire [W-1:0] b_as_a, b_as_b;
    wire [1:0]  dz_we, dz_ok, strm_ok;
    wire [3:0]  blk_k, nv;
    wire [319:0] blk_d;
    // ---- converter / chain <-> back
    wire        fd_free, rr_free, fd_ok, ch_R, ch_done;
    wire [4*W-1:0] fd_f;
    wire [W-1:0] r_R, r_a2;
    // ---- back <-> record
    wire        bbuf, hw_pend1, w_run;
    wire [3:0]  hw_ok;
    wire [1:0]  hr;
    wire [255:0] hdr_row;
    wire [4:0]  nb;

    asu_front #(.EXP_W(EXP_W), .MAN_W(MAN_W), .NVEC(NVEC), .BAND8_MAXW(BAND8_MAXW), .DID_W(DID_W)) u_front (
        .clk, .rst, .frame_start,
        .vo_valid, .vo_ready, .vo_pos, .vo_var, .vo_psize, .vo_prim, .vo_la,
        .pa_valid, .pa_first,
        .cull_mode_i, .front_cw_i, .zclip0_i, .line_width_i, .zc_i, .fsmask_i, .draw_id_i, .scr_w_i, .scr_h_i, .gb_i, .sc_i,
        .busy, .rec_ovf, .rst_ok,
        .st_ld, .front_idle, .ps_conv, .sv_req, .sv_x, .sv_y, .sv_z, .sv_w,
        .sv_dir_out, .s_sx, .s_sy, .s_sx18, .s_sy18, .s_zw, .s_iw, .s_rej,
        .la_giveup, .law_req, .la_take, .la_head, .la_out_nz,
        .pt_req, .pt_op, .pt_a, .pt_b, .as_v, .as_neg(as_r[W-1]),
        .s_start, .sx_last, .s_kill, .s_done, .drop_idle,
        .vsel, .vd0, .vd1, .vd2, .c_i, .f0v,
        .chk0, .chk1, .chk2, .geo_rej,
        .bk_busy, .rec_full, .fc4, .ch_st, .ch_run, .acc3, .hand,
        .sx_f, .sy_f, .zw_f, .iw_f, .SX18, .SY18, .ps_u, .prim, .cull_mode, .front_cw, .line_width, .fsmask, .draw_id, .zc,
        .sc, .band_sh,
        .prof_f(prof_t[6:0]), .prof_e(prof_t[14:13]));

    asu_vset #(.EXP_W(EXP_W), .MAN_W(MAN_W), .ADD3(ADD3)) u_vset (
        .clk, .rst, .rst_ok,
        .sxs_i, .sxo_i, .sys_i, .syo_i, .zs_i, .zo_i,
        .pa_req_first, .pa_grant, .pa_valid, .pa_pos, .pa_first,
        .st_ld, .front_idle, .ps_conv, .sv_req, .sv_x, .sv_y, .sv_z, .sv_w,
        .sv_dir_out, .s_sx, .s_sy, .s_sx18, .s_sy18, .s_zw, .s_iw, .s_rej,
        .la_giveup, .law_req, .la_take, .la_head, .la_out_nz);

    asu_chk u_chk (
        .clk,
        .sx_f, .sy_f, .SX18, .SY18, .ps_u, .prim, .cull_mode, .front_cw, .line_width, .sc, .chk0, .chk1,
        .dx1, .dy1, .dx2, .dy2, .a2, .front, .lw_c, .f_esh, .f_a2s, .geo_rej, .row_lo, .row_hi);

    asu_diff #(.EXP_W(EXP_W), .MAN_W(MAN_W), .ADD3(ADD3)) u_diff (
        .clk, .rst,
        .pt_req, .pt_op, .pt_a, .pt_b,
        .s_start, .fsmask, .sx_last, .s_kill, .hand,
        .vsel, .vd0, .vd1, .vd2, .c_i, .f0v, .zw_f,
        .s_done, .drop_idle,
        .b_sub2_iss, .b_as_a, .b_as_b, .as_v, .as_r, .ak_head, .dz_we, .dz_ok,
        .s_buf, .blk_we, .blk_k, .blk_d, .strm_ok, .nv);

    asu_recip #(.EXP_W(EXP_W), .MAN_W(MAN_W)) u_recip (
        .clk, .rst, .rst_ok,
        .sx_last, .chk2, .acc3, .hand,
        .dx1, .dy1, .dx2, .dy2, .a2, .f_a2s,
        .fc4, .ch_st, .ch_run,
        .fd_free, .rr_free, .fd_ok, .fd_f, .ch_R, .ch_done, .r_R, .r_a2);

    asu_back #(.EXP_W(EXP_W), .MAN_W(MAN_W), .BANDW(BANDW), .IDX_W(IDX_W), .DID_W(DID_W), .REC_ENTRIES(REC_ENTRIES)) u_back (
        .clk, .rst, .frame_start,
        .hand, .sx_f, .sy_f, .zw_f, .iw_f, .SX18, .SY18, .dx1, .dy1, .dx2, .dy2, .front, .lw_c, .f_esh, .f_a2s, .prim, .fsmask, .draw_id, .zc,
        .row_lo, .row_hi, .sc, .band_sh,
        .bk_busy, .rec_full, .tid(tri_count),
        .s_buf, .dz_we, .dz_ok, .as_v, .as_r, .ak_head, .b_sub2_iss, .b_as_a, .b_as_b,
        .fd_ok, .fd_f, .ch_R, .ch_done, .r_R, .r_a2, .fd_free, .rr_free,
        .bbuf, .hw_ok, .hr, .hdr_row, .hw_pend1, .w_run, .nb,
        .push_valid, .push_ready, .push_tri_idx, .push_draw_id, .push_band_lo, .push_band_hi, .push_tri_nb,
        .prof_b(prof_t[11:7]));

    asu_rec #(.IDX_W(IDX_W), .REC_BASE(REC_BASE), .REC_BANK_W(REC_BANK_W)) u_rec (
        .clk, .rst, .bank,
        .hand, .tid(tri_count), .nv,
        .blk_we, .blk_buf(s_buf), .blk_k, .blk_d, .strm_ok,
        .bbuf, .hw_ok, .hr, .hdr_row, .hw_pend1, .w_run, .nb,
        .w_req, .w_en, .w_addr, .w_data, .w_mask, .w_wren, .w_wend, .w_rdy, .w_wdf_rdy,
        .prof_w(prof_t[12]));
endmodule
`default_nettype wire
