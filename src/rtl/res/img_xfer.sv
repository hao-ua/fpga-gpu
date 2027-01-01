// img_xfer — board B transfer engine for READ_IMAGE, FILL_IMAGE and COPY_IMAGE,
// clk_sys, on mem_arb read port R1 and write port W2 (img_write keeps W0 for WRITE_IMAGE).
// The caller (fb_cmd_b) validates the command and computes the geometry; this engine walks rows:
//   sequencer  one row job after the other: COPY destination rows top-down (bottom-up for a 1:1 copy with dy > sy,
//              which makes overlapping copies exact), the source row from the vertical DDA and mirror; FILL rows;
//              READ rows from the first pixel's row. Each row gives a read job (memory row segment -> row buffer
//              half) and a write job (half -> destination row / READ output); a row whose source row equals the
//              previous one reuses its half (vertical upscale), a plain FILL has no read job.
//   reader     R1 bursts of the segment -> pixel unpacker (1 / 2 / 4 bytes) -> source colour key flag -> row buffer
//              (two halves of 2**RB_LOG2 pixels x {key, raw}); it runs one row ahead of the writer.
//   writer     per destination pixel: buffer index (COPY: horizontal DDA, mirror; a wrapped tile: the column
//              modulo the tile), buffer read, storage -> RGBA8 (RGB565 exact: round(c * 255 / 31), round(c * 255 / 63),
//              alpha 255), COPY's channel swizzle and alpha = 255, -> destination storage format (8 -> 5 / 6 bits
//              rounded to nearest) with byte masks (transparent pixels, FILL channel masks), FILL read-modify-write of
//              RGB565 channels, or -> READ transfer format; then 32-byte bursts -> W2, or the transfer bytes packed
//              little-endian into words -> o_*.
//   bursts     a COPY of one format to the same (RGBA8 or the 16-bit formats), 1:1, without a key, a horizontal mirror,
//              a swizzle or a tile moves whole bursts: the reader stores the source row's bursts as they are (8 lanes
//              of 32 bits a cycle), the writer reads two consecutive bursts, shifts them by the source / destination
//              alignment (in 2-byte steps) and writes a destination burst a cycle, the row's first and last masked.
//              The row is in the buffer before any of it is written, as in the pixel path, so overlapping copies stay
//              exact. RGBA8's alpha = 255 applies to every 4th byte of the destination burst.
// The row buffer is 8 lanes of 32-bit words (+ the key flag): pixel k of a half in lane k mod 8; in burst mode a
// burst's 8 words in one lane row. W2 takes a burst's data beat up to one ahead of its command (one burst a cycle).
// Geometry inputs: *_row0 = byte address of row 0 of the level (base + level / layer offset), pitches, rectangles.
// COPY DDA (u(i) = floor((2i + 1) * sw / (2 * dw))): hq = sw / dw, hr2 = 2 * (sw % dw), hu0 = sw / (2 * dw),
// ha0 = sw % (2 * dw); likewise v. Storage format codes: 0 RGBA8 (word 0xRRGGBBAA), 1 RGB565 ({R5, G6, B5}), 2 P8
// (palette index; copied / filled / read as raw values only). `busy` falls after every write was accepted by the
// arbiter and every READ word was taken.
// Structure: nine parts, each with its own reset register (the row buffer has none: memory only), joined by the
// running command's fields (levels from ix_cmd), the two job FIFOs' read sides and the stage strobes: ix_cmd (the
// command's fields, run, its start and end), ix_seq (the rows: read and write jobs), ix_reader (memory bursts -> the
// row buffer), ix_rbuf (the row buffer), ix_wjob (a write job's pixels / lane-row reads), ix_pix (the pixel path's
// conversions), ix_bshift (the burst path's shifter), ix_asm (bursts / READ words from both paths), ix_wport (the
// burst FIFO and the memory write port). This module only wires the parts.
`default_nettype none
module img_xfer #(
    parameter int RB_LOG2 = 11                    // row buffer half: 2**RB_LOG2 pixels (2048 = the widest image)
)(
    input  wire         clk, rst,
    input  wire         cmd_valid,
    output wire         cmd_ready,
    input  wire [1:0]   cmd_op,                   // 0 COPY, 1 FILL, 2 READ
    input  wire [29:0]  cmd_s_row0,               // COPY source, READ rectangle
    input  wire [15:0]  cmd_s_pitch,
    input  wire [1:0]   cmd_s_fmt,
    input  wire [12:0]  cmd_s_x, cmd_s_y, cmd_s_w, cmd_s_h,
    input  wire [29:0]  cmd_d_row0,               // COPY / FILL destination
    input  wire [15:0]  cmd_d_pitch,
    input  wire [1:0]   cmd_d_fmt,
    input  wire [12:0]  cmd_d_x, cmd_d_y, cmd_d_w, cmd_d_h,
    input  wire [12:0]  cmd_hq, cmd_hu0, cmd_vq, cmd_vu0,
    input  wire [13:0]  cmd_hr2, cmd_ha0, cmd_vr2, cmd_va0,
    input  wire         cmd_mir_x, cmd_mir_y, cmd_bottom_up, cmd_key,
    input  wire [31:0]  cmd_key_lo, cmd_key_hi,
    input  wire         cmd_alpha1,               // COPY: an RGBA8 destination's alpha = 255
    input  wire         cmd_swz,                  // COPY: destination channel c (0 R, 1 G, 2 B, 3 A) <- source channel
    input  wire [7:0]   cmd_swz_sel,              //   cmd_swz_sel[2c +: 2], on the RGBA8 values
    input  wire         cmd_wrap,                 // COPY: the source rectangle is a tile repeated over the destination;
    input  wire [12:0]  cmd_px, cmd_py,           //   destination (i, j) <- tile ((px + i) mod sw, (py + j) mod sh), px < sw, py < sh
    input  wire [31:0]  cmd_value,                // FILL: one pixel in transfer format cmd_tfmt (RAW: storage value)
    input  wire [3:0]   cmd_mask,                 // FILL: b0 R, b1 G, b2 B, b3 A
    input  wire         cmd_rmw,                  // FILL: RGB565 with a partial R/G/B mask
    input  wire [7:0]   cmd_tfmt,                 // FILL value / READ output transfer format
    input  wire [12:0]  cmd_j0, cmd_i0,           // READ: first pixel = row j0, column i0 of the rectangle
    input  wire [23:0]  cmd_npix,                 // READ: pixels to send (>= 1)
    output wire         busy,
    output wire         o_valid,
    output wire [31:0]  o_data,
    input  wire         o_ready,
    output wire [31:0]  c_ops, c_pixels,
    // mem_arb read port (R1)
    output wire         r_en,
    output wire [28:0]  r_addr,
    input  wire         r_rdy, r_valid,
    input  wire [255:0] rd_data,
    // mem_arb write port (W2)
    output wire         w_req, w_en,
    output wire [28:0]  w_addr,
    output wire [255:0] w_data,
    output wire [31:0]  w_mask,
    output wire         w_wren, w_wend,
    input  wire         w_rdy, w_wdf_rdy
);
    // ================================================================ the parts
    // the running command (ix_cmd -> every part)
    wire        run, start, fin;
    wire [1:0]  op, sf, df, sbl, dbl, rbl, rf;
    wire [29:0] s_row0, d_row0;
    wire [15:0] s_pitch, d_pitch;
    wire [12:0] sx, sy, sw, sh, dx, dy, dw, dh;
    wire [12:0] hq, hu0, vq;
    wire [13:0] hr2, ha0, vr2;
    wire        mx, my, bup, key_en, rmw, alpha1, swz, wrap, bm;
    wire [7:0]  swz_sel, tfmt;
    wire [12:0] px, j0, i0;
    wire [31:0] klo, khi, fill_raw;
    wire [3:0]  fill_be;
    wire [15:0] m565;
    wire [2:0]  tbpp;
    // the parts' idle levels (-> ix_cmd)
    wire        sq_idle, rd_act, wj_idle, px_idle, asm_idle, wp_idle;
    // the job FIFOs' read sides (ix_seq -> ix_reader, ix_wjob)
    wire        rj_v, rj_pop, wj_v, wj_pop;
    wire [43:0] rj_d;
    wire [59:0] wj_d;
    // the row buffer's ports (ix_reader writes, ix_wjob reads; the data to ix_pix and ix_bshift)
    wire        rb_we, bb_we, rb_re, bb_re;
    wire [RB_LOG2:0]   rb_wa, rb_ra;
    wire [RB_LOG2-3:0] bb_wa, bb_ra;
    wire [32:0]  rb_wd, rb_q;
    wire [255:0] bb_wd, ln_w;
    // the halves (ix_reader <-> ix_wjob)
    wire [1:0]  half_full;
    wire [4:0]  so0, so1;
    wire        rel_v, rel_half;
    // the pixel path: stage B (ix_wjob -> ix_pix), stage E (ix_pix -> ix_asm)
    wire        go;
    wire        b_v, b_last, e_v, e_last;
    wire [29:0] b_addr, e_addr;
    wire [31:0] e_val;
    wire [3:0]  e_be;
    // the burst path: stage P1 (ix_wjob -> ix_bshift), stage P2 (ix_bshift -> ix_asm), a row's pixels (ix_wjob -> ix_asm)
    wire        p1_v, p1_null, p1_out, p1_lrow, p2_v, p2_lrow;
    wire [4:0]  p1_sh;
    wire [31:0] p1_be, p2_be;
    wire [24:0] p1_bi, p2_bi;
    wire [255:0] bw_out;
    wire        bw_rend;
    wire [12:0] bw_npix;
    // the burst FIFO (ix_asm -> ix_wport)
    wire        bf_wen;
    wire [312:0] bf_wd;
    wire [5:0]  bf_cnt;

    ix_cmd #(.RB_LOG2(RB_LOG2)) u_cmd (
        .clk, .rst, .cmd_valid, .cmd_ready, .cmd_op, .cmd_s_row0, .cmd_s_pitch, .cmd_s_fmt,
        .cmd_s_x, .cmd_s_y, .cmd_s_w, .cmd_s_h, .cmd_d_row0, .cmd_d_pitch, .cmd_d_fmt, .cmd_d_x, .cmd_d_y, .cmd_d_w, .cmd_d_h,
        .cmd_hq, .cmd_hu0, .cmd_vq, .cmd_hr2, .cmd_ha0, .cmd_vr2, .cmd_mir_x, .cmd_mir_y, .cmd_bottom_up, .cmd_key,
        .cmd_key_lo, .cmd_key_hi, .cmd_alpha1, .cmd_swz, .cmd_swz_sel, .cmd_wrap, .cmd_px, .cmd_value, .cmd_mask, .cmd_rmw,
        .cmd_tfmt, .cmd_j0, .cmd_i0, .busy, .c_ops,
        .run, .start, .fin, .op, .sf, .df, .s_row0, .d_row0, .s_pitch, .d_pitch, .sx, .sy, .sw, .sh, .dx, .dy, .dw, .dh,
        .hq, .hu0, .vq, .hr2, .ha0, .vr2, .mx, .my, .bup, .key_en, .rmw, .alpha1, .swz, .wrap, .swz_sel, .px, .bm,
        .klo, .khi, .fill_raw, .fill_be, .m565, .tfmt, .tbpp, .j0, .i0, .sbl, .dbl, .rbl, .rf,
        .sq_idle, .rd_act, .wj_idle, .px_idle, .asm_idle, .wp_idle, .go, .e_v, .e_last, .p2_v, .p2_lrow);
    ix_seq u_seq (
        .clk, .rst, .start, .fin, .cmd_op, .cmd_s_h, .cmd_d_h, .cmd_vq, .cmd_vu0, .cmd_vr2, .cmd_va0, .cmd_wrap, .cmd_py,
        .cmd_npix, .op, .sbl, .dbl, .s_row0, .d_row0, .s_pitch, .d_pitch, .sx, .sy, .sw, .sh, .dx, .dy, .dw, .dh,
        .vq, .vr2, .my, .bup, .rmw, .wrap, .j0, .i0,
        .rj_v, .rj_d, .rj_pop, .wj_v, .wj_d, .wj_pop, .sq_idle);
    ix_reader #(.RB_LOG2(RB_LOG2)) u_rd (
        .clk, .rst, .run, .bm, .rbl, .rf, .key_en, .klo, .khi, .rj_v, .rj_d, .rj_pop,
        .r_en, .r_addr, .r_rdy, .r_valid, .rd_data,
        .rb_we, .rb_wa, .rb_wd, .bb_we, .bb_wa, .bb_wd, .half_full, .so0, .so1, .rel_v, .rel_half, .rd_act);
    ix_rbuf #(.RB_LOG2(RB_LOG2)) u_rb (
        .clk, .rb_we, .rb_wa, .rb_wd, .bb_we, .bb_wa, .bb_wd, .rb_re, .rb_ra, .rb_q, .bb_re, .bb_ra, .ln_w);
    ix_wjob #(.RB_LOG2(RB_LOG2)) u_wj (
        .clk, .rst, .run, .bm, .op, .dbl, .wrap, .mx, .px, .hu0, .hq, .dw, .sw, .ha0, .hr2,
        .wj_v, .wj_d, .wj_pop, .half_full, .so0, .so1, .go, .rb_re, .rb_ra, .bb_re, .bb_ra, .rel_v, .rel_half,
        .b_v, .b_last, .b_addr, .p1_v, .p1_null, .p1_out, .p1_lrow, .p1_sh, .p1_be, .p1_bi, .bw_rend, .bw_npix, .wj_idle);
    ix_pix u_px (
        .clk, .rst, .run, .op, .sf, .df, .swz, .alpha1, .rmw, .swz_sel, .m565, .fill_raw, .fill_be, .tfmt, .go,
        .b_v, .b_last, .b_addr, .rb_q, .e_v, .e_last, .e_addr, .e_val, .e_be, .px_idle);
    ix_bshift u_bs (
        .clk, .rst, .run, .alpha1, .df, .p1_v, .p1_null, .p1_out, .p1_lrow, .p1_sh, .p1_be, .p1_bi, .ln_w,
        .p2_v, .p2_lrow, .p2_be, .p2_bi, .bw_out);
    ix_asm u_asm (
        .clk, .rst, .run, .op, .tbpp, .e_v, .e_last, .e_addr, .e_val, .e_be, .p2_v, .p2_bi, .p2_be, .bw_out,
        .bw_rend, .bw_npix, .bf_wen, .bf_wd, .bf_cnt, .go, .c_pixels, .o_valid, .o_data, .o_ready, .asm_idle);
    ix_wport u_wp (
        .clk, .rst, .run, .bf_wen, .bf_wd, .bf_cnt,
        .w_req, .w_en, .w_addr, .w_data, .w_mask, .w_wren, .w_wend, .w_rdy, .w_wdf_rdy, .wp_idle);
endmodule
`default_nettype wire
