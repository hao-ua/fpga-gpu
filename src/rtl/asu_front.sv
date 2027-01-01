// asu_front — the front of a_setup (board A's triangle setup): it assembles a primitive from the vertex stream (3, 2
// or 1 vertices) with the draw state of its first vertex, clips it (clip_near for triangles and lines; a point against
// the w, near and far planes on the shared adder), collects its three window positions (from the per-vertex setup, or
// from the positions sent ahead), takes the verdict of the checks and hands an accepted primitive to the back.
// It owns the vertex registers, the window positions and the draw state of the primitive in hand; the other parts
// read them as levels.
//   vertex stream     valid / ready (vo_*)
//   asu_vset          st_ld (strobe: the draw's viewport is loaded), sv_req + sv_x..sv_w (strobe + data: one vertex
//                     into the setup unit; never in a cycle of pa_valid), its results sv_dir_out + s_* (strobe + data,
//                     in issue order); the positions ahead: law_req (the front can take one) / la_take (it takes the
//                     queue's head la_head in this cycle), la_giveup (strobe: the three of the triangle in hand are
//                     to be discarded)
//   asu_diff          pt_req + pt_op / pt_a / pt_b (strobe + data: a point's plane compare on the adder; its result
//                     is the next as_v), s_start (strobe: a new difference stream, with fsmask), sx_last (strobe: the
//                     third window position lands), s_kill (strobe: the primitive is rejected, the stream stops);
//                     register-bank read ports: vsel -> vd0 / vd1 / vd2 (component vsel of the three vertices'
//                     varyings) and c_i -> f0v (varying c_i of vertex 0), address in, data out in the same cycle
//   asu_chk           chk0 / chk1 (levels: the first / second check state), geo_rej (level, read in the third)
//   asu_recip         sx_last, chk2 (level: the third check state), acc3 (level: an accepted primitive waits for
//                     the back), fc4 / ch_st / ch_run (levels)
//   asu_back, asu_rec hand (strobe: the hand-off; the levels below are the snapshot's sources)
`default_nettype none
module asu_front #(
    parameter int EXP_W = 7, MAN_W = 16,
    parameter int NVEC = 8,
    parameter int BAND8_MAXW = 1024,            // targets up to this wide: 8-row bands
    parameter int DID_W = 13
)(
    input  wire        clk, rst,
    input  wire        frame_start,             // the sticky overflow flag -> 0
    // the vertex stream (a_vertex vo_*)
    input  wire        vo_valid,
    output wire        vo_ready,
    input  wire [4*(EXP_W+MAN_W+1)-1:0] vo_pos,
    input  wire [NVEC*4*(EXP_W+MAN_W+1)-1:0] vo_var,
    input  wire [EXP_W+MAN_W:0] vo_psize,
    input  wire [1:0]  vo_prim,                 // 0 triangle (3 vertices), 1 line (2), 2 point (1)
    input  wire        vo_la,                   // the triangle's window positions went ahead
    input  wire        pa_valid, pa_first,      // a position ahead in this cycle (the front's own issue waits); pa_first: checked only
    // draw state, latched with a primitive's first vertex
    input  wire [1:0]  cull_mode_i,
    input  wire        front_cw_i, zclip0_i,
    input  wire [6:0]  line_width_i,
    input  wire [3:0]  zc_i,
    input  wire [7:0]  fsmask_i,
    input  wire [DID_W-1:0] draw_id_i,
    input  wire [11:0] scr_w_i, scr_h_i,
    input  wire [4*(EXP_W+MAN_W+1)-1:0] gb_i,
    input  wire [47:0] sc_i,
    output wire        busy,
    output reg         rec_ovf,                 // sticky until the next frame_start: a record beyond the bank's entries was dropped
    output wire        rst_ok,                  // 63 cycles after the reset: the stage takes input
    // asu_vset
    output wire        st_ld, front_idle,
    output reg         ps_conv,                 // the setup unit converts the point size (x = size, scale 16)
    output wire        sv_req,
    output wire [EXP_W+MAN_W:0] sv_x, sv_y, sv_z, sv_w,
    input  wire        sv_dir_out,
    input  wire signed [15:0] s_sx, s_sy,
    input  wire signed [17:0] s_sx18, s_sy18,
    input  wire [EXP_W+MAN_W:0] s_zw, s_iw,
    input  wire        s_rej,
    output wire        la_giveup, law_req,
    input  wire        la_take,
    input  wire [80:0] la_head,                 // {reject, 1/w, window z, y, x}
    input  wire        la_out_nz,               // positions ahead are outstanding
    // asu_diff
    output wire        pt_req, pt_op,
    output wire [EXP_W+MAN_W:0] pt_a, pt_b,
    input  wire        as_v, as_neg,            // the adder's result and its sign (a point's plane distance)
    output wire        s_start, sx_last, s_kill,
    input  wire        s_done, drop_idle,
    input  wire [4:0]  vsel,
    output wire [EXP_W+MAN_W:0] vd0, vd1, vd2,
    input  wire [2:0]  c_i,
    output wire [4*(EXP_W+MAN_W+1)-1:0] f0v,
    // asu_chk
    output wire        chk0, chk1, chk2,
    input  wire        geo_rej,
    // asu_back / asu_recip / asu_rec
    input  wire        bk_busy, rec_full,       // the back works; the record bank is full
    input  wire        fc4, ch_st, ch_run,      // the four deltas are issued; the primitive's chain has started; a chain runs
    output wire        acc3, hand,
    // the primitive in hand (levels): window positions of vertices 0..2 (vertex k at [k*16 +: 16] / [k*W +: W]),
    // vertex 0's 18-bit position, the point size, the kind and the draw's state
    output wire [47:0] sx_f, sy_f,
    output wire [3*(EXP_W+MAN_W+1)-1:0] zw_f, iw_f,
    output reg  signed [17:0] SX18, SY18,
    output reg  [10:0] ps_u,                    // the point size in 1/16 pixel, 16 .. 16 MAXPT
    output reg  [1:0]  prim,
    output reg  [1:0]  cull_mode,
    output reg         front_cw,
    output reg  [6:0]  line_width,
    output reg  [7:0]  fsmask,
    output reg  [DID_W-1:0] draw_id,
    output reg  [2:0]  zc,
    output wire [47:0] sc,                      // the draw's rectangle {y1, x1, y0, x0}
    output wire [1:0]  band_sh,                 // rows per band as a shift (3: 8 rows, 2: 4 rows)
    // profile taps, registered: prof_f 0 waits for a vertex between primitives, 1 the same within a primitive, 2 a
    // vertex offered and not taken, 3 the window positions ahead are not there yet, 4 the clipper works, 5 the
    // per-vertex setup path, 6 an accepted primitive waits for the back; prof_e 0 a primitive entered the clipper's
    // full path, 1 a primitive rejected by the verdict
    output reg  [6:0]  prof_f,
    output reg  [1:0]  prof_e
);
    localparam int W = 1 + EXP_W + MAN_W, TW = 4*W, NVAR = NVEC*4, VWB = NVAR*W, VB = (4 + NVAR)*W;
    localparam [W-1:0] ONE  = ((((1 << (EXP_W-1)) - 1)) << MAN_W);
    localparam [W-1:0] WEPS = ((((1 << (EXP_W-1)) - 1) - 7) << MAN_W);       // 2^-7, the near clip plane (clip_near)
    // the part's own reset register: one cycle behind the input
    reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;
    // nothing enters the stage for 63 cycles after a reset (rst_ok gates vo_ready and pa_grant): the float units' valid
    // pipelines are not all reset, and a valid of theirs from before the reset must not be counted as the result of an
    // operation issued after it (the result-kind queues pair issues and results by count). The count starts at 1
    // under the local reset: rst_ok rises 63 cycles after the reset input falls.
    reg  [5:0] rfl; assign rst_ok = &rfl;
    always @(posedge clk) if (rst_q) rfl <= 6'd1; else if (!rst_ok) rfl <= rfl + 6'd1;
    // the draw state of the primitive in hand (latched with its first vertex)
    reg zclip0; reg [11:0] scr_w, scr_h;
    reg [4*W-1:0] gb;
    // the coarse-depth flags in three header bits: bit 0 = the draw's failing quads may be culled (CULL or OCC),
    // bit 1 = OCC with bit 0, INV without it, bit 2 = STRICT with bit 0; INV wins (a draw that may raise the depth is never culled)
    function automatic [2:0] zc_enc(input [3:0] z);   // z = {INV, STRICT, CULL, OCC}
        reg c; c = z[1] | z[0];
        zc_enc = z[3] ? 3'b010 : {z[2] & c, z[0], c};
    endfunction
    reg [11:0] sc_x0, sc_y0, sc_x1, sc_y1; reg sc_emp;      // the draw's rectangle; empty (no pixel: every primitive of the draw is dropped)
    assign sc = {sc_y1, sc_x1, sc_y0, sc_x0};
    // bands of 8 rows for targets up to BAND8_MAXW wide, else 4 (board B's band buffer holds 8 lines of such a
    // target; a_render walks with the same rule)
    assign band_sh = (scr_w <= 12'(BAND8_MAXW)) ? 2'd3 : 2'd2;
    // ---- the assembled primitive (clip space) and the clipped ones. A point is vertex 0 copied into 1 and 2, a
    //      line a -> b is vertices 0, 1 with 0 copied into 2, so the difference stream makes dz2 = D2 = 0 (and dz1 =
    //      D1 = 0 for a point) with no extra data path; the kind steers the clip, the checks and the record's words.
    reg [W-1:0] vX [0:2], vY [0:2], vZ [0:2], vW [0:2]; reg [VWB-1:0] vVar [0:2];
    reg [1:0] vcnt; reg [W-1:0] psz;
    // a point's vertices 1 / 2 and a line's vertex 2 ARE vertex 0: they are written WITH vertex 0 (at assembly; the
    // clipper returns a line as vertices 0, 1, 0) instead of copied afterwards — a copy would be a write source of its
    // own on 2 400 flops; a dynamic vertex select on the readers costs more
    reg [2:0] lc_p;                                                        // a point's clip plane being tested (0..2)
    // the clipper: triangles and lines (prim 1: the ends in vertices 0, 1)
    reg clip_start, clip_ack; wire clip_busy, clip_tv, clip_done, clip_pass, clip_work, clip_full, clip_in; wire [3*VB-1:0] clip_to;
    reg direct;                                                            // the triangle in hand is certainly inside every plane: the clipper is left out
    wire [VB-1:0] cv0 = {vVar[0], vW[0], vZ[0], vY[0], vX[0]}, cv1 = {vVar[1], vW[1], vZ[1], vY[1], vX[1]}, cv2 = {vVar[2], vW[2], vZ[2], vY[2], vX[2]};
    clip_near #(.EXP_W(EXP_W), .MAN_W(MAN_W), .NVAR(NVAR)) u_clip (.clk, .rst(rst_q), .start(clip_start), .line(prim == 2'd1), .verts_in({cv2, cv1, cv0}), .vmask(fsmask), .gb(gb), .z0(zclip0),
        .busy(clip_busy), .tri_valid(clip_tv), .tri_ack(clip_ack), .tri_out(clip_to), .pass(clip_pass), .done(clip_done), .look_in(clip_in),
        .prof_work(clip_work), .prof_full(clip_full));
    // ---- the window positions of the primitive in hand
    reg signed [15:0] SX [0:2], SY [0:2]; reg [W-1:0] ZW [0:2], IW [0:2]; reg rej_any; reg [1:0] vert, svcol;
    assign sx_f = {SX[2], SX[1], SX[0]}; assign sy_f = {SY[2], SY[1], SY[0]};
    assign zw_f = {ZW[2], ZW[1], ZW[0]}; assign iw_f = {IW[2], IW[1], IW[0]};
    reg rej_r, ovf_r;                                          // the verdict on the primitive in hand (S_CHK2 -> S_CHK3)
    reg la_pend;                                               // the triangle in hand still has its three positions ahead
    typedef enum logic [5:0] {S_ASM, S_CLIPF, S_CLIPW, S_SETF, S_SETW, S_CHK, S_CHK1, S_CHK2, S_CHK3, S_NEXT,
                              S_PT0, S_PTCW, S_PTS1, S_PTS2, S_LC0, S_LCW,
                              S_LAW} st_t;
    st_t st;
    // ---- what the other parts do for the state machine
    // the draw's viewport is loaded with a primitive's first vertex
    assign st_ld      = (st == S_ASM) && vo_valid && vo_ready && (vcnt == 2'd0);
    assign front_idle = (st == S_ASM) && (vcnt == 2'd0);
    // a point against the w, near and far planes (a_setup_ref point_in): the signed distance of vertex 0, inside when
    // its sign is clear — plane 0: w - eps, 1: z + w (zclip0: z + 0), 2: w - z. A rejected triangle's results are
    // drained first and the back is idle: the adder is shared
    assign pt_req = (st == S_PT0) && drop_idle && !bk_busy;
    assign pt_op  = (lc_p != 3'd1);
    assign pt_a   = (lc_p == 3'd1) ? vZ[0] : vW[0];
    assign pt_b   = (lc_p == 3'd0) ? WEPS : (lc_p == 3'd1) ? (zclip0 ? '0 : vW[0]) : vZ[0];
    // a vertex into the setup unit: the point size as a pseudo vertex (x = size, w = 1), or vertex vert of a clipped
    // triangle, a line or a point (a new stream only once the previous one has landed); a position ahead goes first
    wire   setf_go = (st == S_SETF) && !pa_valid && (vert != 2'd0 || s_done);
    assign sv_req  = ((st == S_PTS1) && !pa_valid) || setf_go;
    assign sv_x    = (st == S_PTS1) ? psz : vX[vert];
    assign sv_y    = (st == S_PTS1) ? '0  : vY[vert];
    assign sv_z    = (st == S_PTS1) ? '0  : vZ[vert];
    assign sv_w    = (st == S_PTS1) ? ONE : vW[vert];
    // the positions ahead: the front can take one; the triangle in hand gives its three up (it needs the clipper —
    // its pieces are set up directly — or was clipped away)
    assign law_req   = (st == S_LAW) && (vert != 2'd0 || s_done);
    assign la_giveup = (st == S_CLIPW) && la_pend && ((clip_tv && !clip_pass) || (!clip_tv && clip_done));
    // the difference stream starts with the primitive's first window position (issued, or taken from the queue)
    assign s_start = ((st == S_LAW) && la_take && (vert == 2'd0)) || (setf_go && (vert == 2'd0));
    // the primitive's third window position lands (SX[0], SX[1] are in; ZW[0..2] valid next cycle)
    assign sx_last = ((st == S_SETW) && sv_dir_out && (svcol == 2'd2)) || (la_take && (vert == 2'd2));
    assign chk0 = (st == S_CHK); assign chk1 = (st == S_CHK1); assign chk2 = (st == S_CHK2);
    assign acc3   = (st == S_CHK3) && !(rej_r | ovf_r);
    assign s_kill = (st == S_CHK3) && (rej_r | ovf_r);
    // the front hands its primitive to the back at this clock edge: its deltas are issued, its chain is started or starts
    // now (with the back idle that is ch_st || !ch_run: registers only, the term drives the snapshot's clock enables)
    assign hand = (st == S_CHK3) && !(rej_r | ovf_r) && !bk_busy && fc4 && (ch_st || !ch_run);
    // the register-bank read ports of the difference stream
    assign vd0 = vVar[0][vsel*W +: W]; assign vd1 = vVar[1][vsel*W +: W]; assign vd2 = vVar[2][vsel*W +: W];
    assign f0v = vVar[0][c_i*TW +: TW];
    // a new vertex overwrites vVar: only once the previous primitive's stream has collected everything (its last block reads vVar[0])
    assign vo_ready = (st == S_ASM) && s_done && rst_ok;
    assign busy = (st != S_ASM) | (vcnt != 2'd0) | bk_busy | !s_done | !drop_idle | la_out_nz | pa_valid | la_pend;
    always @(posedge clk) begin                                  // the profile taps (the port's comment lists them)
        prof_f[0] <= (st == S_ASM) && (vcnt == 2'd0) && !vo_valid;
        prof_f[1] <= (st == S_ASM) && (vcnt != 2'd0) && !vo_valid;
        prof_f[2] <= (st == S_ASM) && vo_valid && !vo_ready;
        prof_f[3] <= (st == S_LAW) && !la_take;
        prof_f[4] <= clip_work;
        prof_f[5] <= (st == S_SETF) || (st == S_SETW) || ((st >= S_PT0) && (st <= S_LCW));
        prof_f[6] <= (st == S_CHK3) && !(rej_r | ovf_r) && !hand;
        prof_e[0] <= clip_full;
        prof_e[1] <= (st == S_CHK3) && rej_r;
    end
    always @(posedge clk) begin
        if (rst_q) begin
            st <= S_ASM; vcnt <= 2'd0; clip_start <= 1'b0;
            ps_conv <= 1'b0; prim <= 2'd0; rec_ovf <= 1'b0; clip_ack <= 1'b0; la_pend <= 1'b0;
        end else begin
            clip_start <= 1'b0; clip_ack <= 1'b0;
            if (frame_start) rec_ovf <= 1'b0;
            case (st)
                S_ASM: if (vo_valid && vo_ready) begin               // the primitive's vertices in (3, 2 or 1); vo_ready: the previous stream has landed
                    for (int i = 0; i < 3; i++)                      // a point's vertex into all three, a line's first into 0 and 2
                        if (2'(i) == vcnt || vo_prim == 2'd2 || (vo_prim == 2'd1 && vcnt == 2'd0 && i == 2)) begin
                            vX[i] <= vo_pos[0 +: W]; vY[i] <= vo_pos[W +: W]; vZ[i] <= vo_pos[2*W +: W]; vW[i] <= vo_pos[3*W +: W];
                            vVar[i] <= vo_var;
                        end
                    if (vcnt == 2'd0) begin                          // the first vertex: the kind, the size, the draw's state
                        prim <= vo_prim; psz <= vo_psize;
                        cull_mode <= cull_mode_i; front_cw <= front_cw_i; zclip0 <= zclip0_i;
                        line_width <= line_width_i; fsmask <= fsmask_i; draw_id <= draw_id_i; scr_w <= scr_w_i; scr_h <= scr_h_i; gb <= gb_i;
                        zc <= zc_enc(zc_i);
                        {sc_y1, sc_x1, sc_y0, sc_x0} <= sc_i; sc_emp <= (sc_i[11:0] >= sc_i[35:24]) | (sc_i[23:12] >= sc_i[47:36]);
                    end
                    lc_p <= 3'd0;
                    if (vo_prim == 2'd2) begin vcnt <= 2'd0; st <= S_PT0; end
                    else if (vo_prim == 2'd1) begin if (vcnt == 2'd1) begin vcnt <= 2'd0; st <= S_LC0; end else vcnt <= vcnt + 1'b1; end
                    else if (vcnt == 2'd2) begin vcnt <= 2'd0; la_pend <= vo_la; st <= S_CLIPF; end else vcnt <= vcnt + 1'b1;   // (la_pend: its window positions are on their way)
                end
                // ---------------- a point: discarded outside the w, near or far plane (ES 2.0 §2.13), else vertex 0 copied
                //                  into 1 / 2 and the size converted
                S_PT0: if (pt_req) st <= S_PTCW;                         // (entered with lc_p = 0 from S_ASM; the next plane after a pass)
                S_PTCW: if (as_v) begin
                    if (as_neg) st <= S_NEXT;                            // outside: dropped
                    else if (lc_p != 3'd2) begin lc_p <= lc_p + 3'd1; st <= S_PT0; end   // points: the w, near and far planes only (§2.13)
                    else begin ps_conv <= 1'b1; st <= S_PTS1; end        // (vertices 1 / 2 hold vertex 0 since the assembly)
                end
                S_PTS1: if (!pa_valid) st <= S_PTS2;
                S_PTS2: if (sv_dir_out) begin                            // size = 2 RNE(8 gl_PointSize) — even, so the square is centred exactly (§3.3) —
                    ps_u <= (s_sx < 16'sd8) ? 11'd16 : (s_sx > 16'sd512) ? 11'd1024 : {s_sx[9:0], 1'b0};   // clamped to 16 .. 16 MAXPT (<= 0, NaN, Inf -> the minimum)
                    ps_conv <= 1'b0; vert <= 2'd0; rej_any <= 1'b0; st <= S_SETF;
                end
                // ---------------- a line: the clipper, in its line mode — outside a plane with both ends -> dropped; an end
                //                  outside -> moved onto the plane (a_setup_ref clip_line). It hands back vertices 0, 1, 0
                //                  (vertex 2 = vertex 0: dz2 = D2 = 0), or nothing; taken and acknowledged in one step
                S_LC0: if (!clip_busy) begin clip_start <= 1'b1; st <= S_LCW; end
                S_LCW: begin
                    if (clip_tv) begin
                        if (!clip_pass) for (int i = 0; i < 3; i++) begin   // (an untouched line is still in vX .. vVar)
                            vX[i] <= clip_to[i*VB + 0*W +: W]; vY[i] <= clip_to[i*VB + 1*W +: W];
                            vZ[i] <= clip_to[i*VB + 2*W +: W]; vW[i] <= clip_to[i*VB + 3*W +: W];
                            vVar[i] <= clip_to[i*VB + 4*W +: VWB];
                        end
                        clip_ack <= 1'b1; vert <= 2'd0; rej_any <= 1'b0; st <= S_SETF;
                    end else if (clip_done) st <= S_NEXT;                 // dropped
                end
                // ---------------- a triangle certainly inside every plane (the clipper's cheap look at the vertex registers)
                //                  goes on as it is, exactly as the clipper's pass would have it; any other one goes to
                //                  clip_near, which emits its 0 .. 4 triangles one at a time (tri_valid / tri_ack)
                S_CLIPF: begin
                    direct <= clip_in;
                    if (clip_in) begin vert <= 2'd0; rej_any <= 1'b0; st <= la_pend ? S_LAW : S_SETF; end
                    else begin clip_start <= 1'b1; st <= S_CLIPW; end
                end
                S_CLIPW: begin
                    if (clip_tv) begin                                   // the next clipped triangle: set it up (an untouched one is
                        if (!clip_pass) for (int i = 0; i < 3; i++) begin   // still in vX .. vVar: the clipper copies nothing then)
                            vX[i] <= clip_to[i*VB + 0*W +: W]; vY[i] <= clip_to[i*VB + 1*W +: W];
                            vZ[i] <= clip_to[i*VB + 2*W +: W]; vW[i] <= clip_to[i*VB + 3*W +: W];
                            vVar[i] <= clip_to[i*VB + 4*W +: VWB];
                        end
                        vert <= 2'd0; rej_any <= 1'b0;
                        // an untouched triangle whose window positions went ahead takes them from the queue (S_LAW); a
                        // clipped one's pieces are set up here (S_SETF), and the original's three results are discarded
                        st <= (clip_pass && la_pend) ? S_LAW : S_SETF;
                        if (!clip_pass && la_pend) la_pend <= 1'b0;
                    end else if (clip_done) begin                        // none (left)
                        st <= S_ASM;
                        if (la_pend) la_pend <= 1'b0;                    // clipped away: its three too
                    end
                end
                // the triangle's three window positions from the queue, one a cycle as they are there (they were issued
                // when the triangle was formed: usually all three wait); the difference stream starts with the first,
                // exactly as in S_SETF
                S_LAW: if (la_take) begin
                    SX[vert] <= la_head[15:0]; SY[vert] <= la_head[31:16]; ZW[vert] <= la_head[32 +: W]; IW[vert] <= la_head[32 + W +: W];
                    rej_any <= rej_any | la_head[80];
                    if (vert == 2'd2) begin vert <= 2'd0; la_pend <= 1'b0; st <= S_CHK; end else vert <= vert + 1'b1;
                end
                S_SETF: if (setf_go) begin                               // (clipped triangles, points, lines; a clipper fan's next triangle comes straight here)
                    if (vert == 2'd2) begin vert <= 2'd0; svcol <= 2'd0; st <= S_SETW; end else vert <= vert + 1'b1;
                end
                S_SETW: if (sv_dir_out) begin
                    SX[svcol] <= s_sx; SY[svcol] <= s_sy; ZW[svcol] <= s_zw; IW[svcol] <= s_iw; rej_any <= rej_any | s_rej;
                    if (svcol == 2'd0) begin SX18 <= s_sx18; SY18 <= s_sy18; end
                    if (svcol == 2'd2) st <= S_CHK; else svcol <= svcol + 1'b1;
                end
                S_CHK: st <= S_CHK1;                                   // the area: products, then the difference (2 registers)
                S_CHK1: st <= S_CHK2;
                S_CHK2: begin                                           // the verdict, registered (else the line / point / cull terms
                    rej_r <= rej_any | sc_emp | geo_rej;                //   drive the clock enables of the whole snapshot)
                    ovf_r <= rec_full;                                  // the record region full: drop the primitive, flag it
                    st <= S_CHK3;
                end
                S_CHK3: begin
                    if (rej_r | ovf_r) begin
                        st <= S_NEXT;                                   // the stream stops; its results in flight are dropped
                        if (ovf_r & ~rej_r) rec_ovf <= 1'b1;
                    end else if (hand) st <= S_NEXT;                    // the hand-off to the back (the front waits while the back works)
                end
                S_NEXT: if (prim == 2'd0 && !direct) begin clip_ack <= 1'b1; st <= S_CLIPW; end else st <= S_ASM;   // a clipper's triangle: ask it for the next
                default: st <= S_ASM;
            endcase
        end
    end
    // synthesis translate_off
    always @(posedge clk) if (!rst && !rst_q && rst_ok) begin
        if (pa_valid && pa_first && !(st == S_ASM && vcnt == 2'd0)) $fatal(1, "a_setup: a draw's first position ahead with the front busy (state %0d)", st);
        if (pa_valid && (st == S_SETW || st == S_PTS2) && ps_conv) $fatal(1, "a_setup: a position ahead during a point-size conversion");
        if (la_take && !la_pend) $fatal(1, "a_setup: S_LAW takes a position the triangle in hand does not own");
        // the clipper's copy of a piece takes longer than the difference stream of the piece before, which reads vVar
        if ((st == S_CLIPW || st == S_LCW) && clip_tv && !clip_pass && !s_done) $fatal(1, "a_setup: a clipped piece overwrites vertices the difference stream still reads");
    end
`ifdef A_SETUP_DBG
    int dbg_c = 0;
    always @(posedge clk) begin
        dbg_c <= dbg_c + 1;
        if (!rst && (dbg_c % 20000 == 19999)) $display("a_setup dbg front: st %0d vcnt %0d vert %0d la_pend %b", st, vcnt, vert, la_pend);
    end
`endif
    // synthesis translate_on
    wire _unused = &{1'b0, scr_h};
endmodule
`default_nettype wire
