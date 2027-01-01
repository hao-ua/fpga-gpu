// cb_xjob — board B command processor: the image engines' jobs. Builds WRITE_IMAGE's command for img_write and the
// READ / FILL / COPY jobs for img_xfer (one job waits in the xf_* registers until the engine takes it), with the
// rectangle checks, the pixel counts and the walk's steps; it is the divider's user.
// Ports:
//   from the sequencer, strobes (each in the cycle the sequencer decides the step):
//     wi3 wi4 wi5 wi6 wi7   WRITE_IMAGE: the transfer's pixel size and the payload's division; the pixel count and the
//                           start pixel's division; the start row / column; the first row's address; the command
//     ri3 ri4 ri5           READ_IMAGE: the start pixel's division; the start and the count; the job
//     fi4                   FILL_IMAGE: the job
//     cp2                   COPY_IMAGE: the source level kept (the descriptor subroutine goes on to the destination)
//     cp3_fast / cp3_div    the walk's steps without dividing (1:1, tile) / the first of the four divisions
//     cp4                   a division is done: keep it, start the next
//     cp5                   the job; cp6 / cp7: a list pair's two words (c_data); cp9: the pair's job
//   rc_ld_ri (level in the sequencer's ri5 cycle): the READ_DATA chunker's load is a READ_IMAGE's
//   levels in: the body length and fields (intake), the checked image's descriptor d_v (cb_img), the level's geometry
//     (img_geom), the divider's results, the engines' ready / busy
//   out: the divider's request (dv_start pulse + operands), img_write's command (iw_cmd_valid pulse + data), img_xfer's
//     job (xf_cmd_valid until xf_cmd_ready), the chunker's load data (rc_len, rc_tag, rc_base), and levels for the
//     sequencer: the verdicts (t_bad, wi4_*, ri4_rng, cp_*, cl_bad, dvi_last), pbytes, cl_xy, xq_busy
`default_nettype none
module cb_xjob
    import img_pkg::*;
    import cb_pkg::*;
(
    input  wire         clk, rst,
    input  wire         wi3, wi4, wi5, wi6, wi7, ri3, ri4, ri5, fi4,
    input  wire         cp2, cp3_fast, cp3_div, cp4, cp5, cp6, cp7, cp9,
    input  wire         rc_ld_ri,
    input  wire [15:0]  blen,
    input  wire [287:0] f_v,
    input  wire [31:0]  c_data,
    input  wire [127:0] d_v,
    input  wire [12:0]  g_wl, g_hl,
    input  wire [15:0]  g_pitchl,
    input  wire [31:0]  g_off,
    // the divider
    output reg          dv_start,
    output reg  [31:0]  dv_a,
    output reg  [15:0]  dv_b,
    input  wire [31:0]  dv_q,
    input  wire [15:0]  dv_r,
    // image write engine (img_write)
    output reg          iw_cmd_valid,
    output reg  [29:0]  iw_row,
    output reg  [15:0]  iw_pitch,
    output reg  [12:0]  iw_x, iw_w, iw_i0,
    output reg  [23:0]  iw_npix,
    output reg  [7:0]   iw_tfmt,
    output reg  [1:0]   iw_sf,
    // READ / FILL / COPY engine (img_xfer)
    output reg          xf_cmd_valid,
    input  wire         xf_cmd_ready,
    output reg  [1:0]   xf_op, xf_s_fmt, xf_d_fmt,
    output reg  [29:0]  xf_s_row0, xf_d_row0,
    output reg  [15:0]  xf_s_pitch, xf_d_pitch,
    output reg  [12:0]  xf_s_x, xf_s_y, xf_s_w, xf_s_h, xf_d_x, xf_d_y, xf_d_w, xf_d_h,
    output reg  [12:0]  xf_hq, xf_hu0, xf_vq, xf_vu0,
    output reg  [13:0]  xf_hr2, xf_ha0, xf_vr2, xf_va0,
    output reg          xf_mir_x, xf_mir_y, xf_bottom_up, xf_key, xf_rmw,
    output reg  [31:0]  xf_key_lo, xf_key_hi, xf_value,
    output reg  [3:0]   xf_mask,
    output reg  [7:0]   xf_tfmt,
    output reg  [12:0]  xf_j0, xf_i0,
    output reg  [23:0]  xf_npix,
    output reg          xf_alpha1, xf_swz, xf_wrap,
    output reg  [7:0]   xf_swz_sel,
    output reg  [12:0]  xf_px, xf_py,
    input  wire         xf_busy,
    // the READ_DATA chunker's load
    output wire [29:0]  rc_len,
    output wire [31:0]  rc_tag, rc_base,
    // to the sequencer
    output reg          t_bad,
    output wire         wi4_rem, wi4_none, wi4_rng,
    output reg          ri4_rng,
    output wire         cp_fmt_bad,
    output reg          cp_bad_f, cp_bad_len, cp_bad_s, cp_bad_d, cp_fast,
    output wire         dvi_last,
    output reg          cl_bad,
    output reg  [31:0]  cl_xy,                      // a list pair's {dy, dx}
    output reg  [15:0]  pbytes,                     // payload bytes
    output reg          xq_busy                     // the copy engine has a job (registered)
);
    reg rst_q = 1'b1;                               // the part's own reset register
    always @(posedge clk) rst_q <= rst;

    wire [31:0] f [0:8];
    genvar gi;
    generate for (gi = 0; gi < 9; gi = gi + 1) begin : FV
        assign f[gi] = f_v[32*gi +: 32];
    end endgenerate
    img_desc_t  d;                                  // descriptor of the (last checked) target
    assign d = img_desc_t'(d_v);
    wire [5:0]  dfmt = d.format;

    always @(posedge clk) xq_busy <= xf_cmd_valid || xf_busy;

    // ---------------- field views ----------------
    // WRITE / READ / FILL_IMAGE (same layout of words 0..3)
    wire [7:0]  t_tf    = f[1][7:0];
    wire [15:0] t_x     = f[2][15:0], t_y = f[2][31:16];
    wire [15:0] t_w     = f[3][15:0], t_h = f[3][31:16];
    // the rectangle check REGISTERED (timing at 120 MHz: the fields -> two 17-bit adds and compares -> the error event's
    // registers is 12 levels in one cycle); valid in the sequencer's S_WI3 / S_RI3 / S_FI3: the fields stand since the
    // intake, the level's size since the geometry's multiply, two cycles at least before its done
    always @(posedge clk)
        t_bad <= (t_w == 0) || (t_h == 0) || ({1'b0, t_x} + {1'b0, t_w} > {4'h0, g_wl}) || ({1'b0, t_y} + {1'b0, t_h} > {4'h0, g_hl});
    // COPY_IMAGE
    wire [15:0] cp_sx = f[2][15:0], cp_sy = f[2][31:16], cp_sw = f[3][15:0], cp_sh = f[3][31:16];
    wire [15:0] cp_dx = f[4][15:0], cp_dy = f[4][31:16], cp_dw = f[5][15:0], cp_dh = f[5][31:16];
    img_desc_t  sd;                                 // COPY: the source's descriptor
    reg  [29:0] s_row0; reg [15:0] s_pitchl; reg [12:0] s_wl, s_hl;   // COPY: the source level
    // COPY_IMAGE's source / destination rectangle checks REGISTERED (timing: the fields -> four 17-bit adds and compares
    // against the levels' sizes -> the error event's registers does not fit one cycle); valid in S_CP3: the fields stand
    // since the intake, s_wl / s_hl since cp2 (the descriptor subroutine takes at least three cycles after it), the
    // destination's g_wl / g_hl since its geometry's multiply, two cycles before its done
    always @(posedge clk) begin
        cp_bad_s <= cp_sw == 0 || cp_sh == 0 || cp_dw == 0 || cp_dh == 0 ||
                    {1'b0, cp_sx} + {1'b0, cp_sw} > {4'h0, s_wl} || {1'b0, cp_sy} + {1'b0, cp_sh} > {4'h0, s_hl};
        cp_bad_d <= {1'b0, cp_dx} + {1'b0, cp_dw} > {4'h0, g_wl} || {1'b0, cp_dy} + {1'b0, cp_dh} > {4'h0, g_hl};
    end
    // COPY's flags (f[6]): b0 mirror x, b1 mirror y, b2 key, b3 alpha = 255, b4 swizzle (selects b15:8), b5 tile (phase in
    // f[7]), b6 list; checked like the rectangles, registered (valid in S_CP3: the source descriptor since cp2, the
    // destination's d since the subroutine kept it)
    wire        cp_mx = f[6][0], cp_my = f[6][1], cp_key = f[6][2], cp_a1 = f[6][3], cp_swz = f[6][4], cp_wrap = f[6][5], cp_list = f[6][6];
    wire        cp_11 = (cp_sw == cp_dw) && (cp_sh == cp_dh);
    always @(posedge clk) begin
        cp_bad_f <= f[6][31:16] != 16'h0 || f[6][7] || (!cp_swz && f[6][15:8] != 8'h0) ||
                    (cp_wrap && (cp_mx || cp_my || cp_key || cp_list || f[7][31:29] != 3'h0 || f[7][15:13] != 3'h0 ||
                                 {3'h0, f[7][12:0]} >= cp_sw || {3'h0, f[7][28:16]} >= cp_sh)) ||
                    (cp_list && (cp_mx || cp_my || !cp_11)) ||
                    ((cp_a1 || cp_swz) && (raw_only(sd.format) || raw_only(d.format)));
        cp_bad_len <= cp_list ? (blen[2:0] != 3'd4) : 1'b0;      // 36 bytes + 8 per pair
        cp_fast <= cp_11 || cp_wrap;                             // no division: hq = 1, hu0 = 0, ha0 = sw (likewise v)
    end
    assign cp_fmt_bad = ((raw_only(sd.format) || raw_only(dfmt)) && sd.format != dfmt);
    // the list's pairs: the source offset of the first rectangle, the pair in hand, its checks (registered)
    reg  [31:0] cl_wh;                              // {dh, dw}
    // the source offset REGISTERED (timing: the fields -> this subtract -> the pair's two adds and compares -> cl_bad is
    // three carry chains in one cycle); the fields stand since the intake, the first pair arrives cycles later
    reg  signed [17:0] cl_ox, cl_oy;
    always @(posedge clk) begin
        cl_ox <= $signed({2'b00, cp_sx}) - $signed({2'b00, cp_dx});
        cl_oy <= $signed({2'b00, cp_sy}) - $signed({2'b00, cp_dy});
    end
    wire signed [17:0] cl_sx = $signed({2'b00, cl_xy[15:0]}) + cl_ox, cl_sy = $signed({2'b00, cl_xy[31:16]}) + cl_oy;
    always @(posedge clk)
        cl_bad <= cl_wh[15:0] == 16'h0 || cl_wh[31:16] == 16'h0 || cl_wh[15:13] != 3'h0 || cl_wh[31:29] != 3'h0 ||
                  {1'b0, cl_xy[15:0]} + {1'b0, cl_wh[15:0]} > {4'h0, g_wl} || {1'b0, cl_xy[31:16]} + {1'b0, cl_wh[31:16]} > {4'h0, g_hl} ||
                  cl_sx < 0 || cl_sy < 0 || cl_sx + $signed({2'b00, cl_wh[15:0]}) > $signed({5'h0, s_wl}) ||
                  cl_sy + $signed({2'b00, cl_wh[31:16]}) > $signed({5'h0, s_hl});
    reg  [2:0]  tbpp;
    reg  [23:0] npix;
    reg  [25:0] wh;
    reg  [12:0] j0, i0;
    reg  [12:0] iw_y; reg [29:0] iw_yp;             // WRITE_IMAGE: the first pixel's row in the level, times the pitch
    reg  [3:0]  dvi;                                // COPY: which DDA division
    reg  [12:0] c_hq, c_hu0, c_vq, c_vu0;           // COPY: the walk's steps, kept here until the job goes into xf_*
    reg  [13:0] c_hr2, c_ha0, c_vr2, c_va0;
    wire        cl_same = (s_row0 == d.base + g_off[29:0]) && (s_pitchl == g_pitchl);   // COPY: one surface

    // the sequencer's verdicts on the divisions
    assign wi4_rem  = dv_r != 0;
    assign wi4_none = dv_q == 0;                                 // no pixels: nothing to do
    // WRITE_IMAGE's range check, start pixel + pixel count > the rectangle, as one compare in the divider's done cycle:
    // the start pixel is beyond the rectangle (rm_over), or the count exceeds the pixels left from it (rm_room). Both
    // are REGISTERED (timing: the count -> a 33-bit add -> a 33-bit compare -> the error event's registers does not fit
    // one cycle); f[4] stands since the intake and wh since wi3 / ri3, the division takes 32 cycles after that.
    reg  [25:0] rm_room;
    reg         rm_over;
    always @(posedge clk) begin
        rm_room <= wh - f[4][25:0];
        rm_over <= {1'b0, f[4]} > {7'h0, wh};
    end
    assign wi4_rng  = rm_over || dv_q > {6'h0, rm_room};
    // READ_IMAGE's range check REGISTERED (the same terms, the count a field: valid from the second cycle after ri3);
    // count 0 = to the end of the rectangle
    always @(posedge clk)
        ri4_rng <= {1'b0, f[4]} >= {7'h0, wh} || (f[5] != 0 && {1'b0, f[4]} + {1'b0, f[5]} > {7'h0, wh});
    assign dvi_last = dvi == 4'd3;
    // the READ_DATA chunker's read: a READ_IMAGE's bytes and base offset, else the command's length and tag fields
    assign rc_len  = rc_ld_ri ? 30'(mul_bpp({8'h0, npix}, tbpp)) : f[2][29:0];
    assign rc_tag  = rc_ld_ri ? f[6] : f[3];
    assign rc_base = rc_ld_ri ? mul_bpp(f[4], tbpp) : 32'h0;

    always @(posedge clk) begin
        iw_cmd_valid <= 1'b0;
        if (xf_cmd_valid && xf_cmd_ready) xf_cmd_valid <= 1'b0;        // the engine took the job (it waits there until then)
        dv_start <= 1'b0;
        if (rst_q) begin
            xf_cmd_valid <= 1'b0;
        end else begin
            // ---------------- WRITE_IMAGE ----------------
            if (wi3) begin
                tbpp <= tbpp_of(t_tf, dfmt); pbytes <= blen - 16'd24;
                wh <= t_w[12:0] * t_h[12:0];
                dv_a <= {16'h0, blen - 16'd24}; dv_b <= {13'h0, tbpp_of(t_tf, dfmt)}; dv_start <= 1'b1;
            end
            if (wi4) begin
                npix <= dv_q[23:0];
                dv_a <= f[4]; dv_b <= {3'h0, t_w[12:0]}; dv_start <= 1'b1;
            end
            if (wi5) begin iw_y <= t_y[12:0] + dv_q[12:0]; i0 <= dv_r[12:0]; end
            if (wi6) begin
                iw_yp <= {17'h0, iw_y} * {14'h0, g_pitchl};
            end
            if (wi7) begin
                // byte address of the start of the first pixel's row in the level
                iw_row <= d.base + g_off[29:0] + iw_yp;
                iw_cmd_valid <= 1'b1; iw_pitch <= g_pitchl; iw_x <= t_x[12:0]; iw_w <= t_w[12:0]; iw_i0 <= i0;
                iw_npix <= npix; iw_tfmt <= t_tf; iw_sf <= sf_of(dfmt);
            end
            // ---------------- READ_IMAGE ----------------
            if (ri3) begin
                tbpp <= tbpp_of(t_tf, dfmt); wh <= t_w[12:0] * t_h[12:0];
                dv_a <= f[4]; dv_b <= {3'h0, t_w[12:0]}; dv_start <= 1'b1;
            end
            if (ri4) begin
                j0 <= dv_q[12:0]; i0 <= dv_r[12:0];
                npix <= (f[5] == 0) ? 24'(wh - f[4][25:0]) : f[5][23:0];
            end
            if (ri5) begin
                xf_cmd_valid <= 1'b1; xf_op <= XF_READ; xf_s_fmt <= sf_of(dfmt); xf_d_fmt <= sf_of(dfmt);
                xf_alpha1 <= 1'b0; xf_swz <= 1'b0; xf_wrap <= 1'b0;
                xf_s_row0 <= d.base + g_off[29:0]; xf_s_pitch <= g_pitchl;
                xf_s_x <= t_x[12:0]; xf_s_y <= t_y[12:0]; xf_s_w <= t_w[12:0]; xf_s_h <= t_h[12:0];
                xf_tfmt <= t_tf; xf_j0 <= j0; xf_i0 <= i0; xf_npix <= npix;
                xf_key <= 1'b0; xf_rmw <= 1'b0; xf_mir_x <= 1'b0; xf_mir_y <= 1'b0; xf_bottom_up <= 1'b0;
            end
            // ---------------- FILL_IMAGE ----------------
            if (fi4) begin                             // the job waits in the xf_* registers until the engine takes it
                xf_cmd_valid <= 1'b1; xf_op <= XF_FILL; xf_s_fmt <= sf_of(dfmt); xf_d_fmt <= sf_of(dfmt);
                xf_d_row0 <= d.base + g_off[29:0]; xf_d_pitch <= g_pitchl;
                xf_d_x <= t_x[12:0]; xf_d_y <= t_y[12:0]; xf_d_w <= t_w[12:0]; xf_d_h <= t_h[12:0];
                xf_tfmt <= t_tf; xf_value <= f[4]; xf_mask <= f[1][11:8];
                xf_rmw <= (dfmt == FMT_RGB565) && f[1][10:8] != 3'b000 && f[1][10:8] != 3'b111;
                xf_key <= 1'b0; xf_mir_x <= 1'b0; xf_mir_y <= 1'b0; xf_bottom_up <= 1'b0;
                xf_alpha1 <= 1'b0; xf_swz <= 1'b0; xf_wrap <= 1'b0;
            end
            // ---------------- COPY_IMAGE ----------------
            if (cp2) begin                             // source checked: keep its level
                sd <= d; s_row0 <= d.base + g_off[29:0]; s_pitchl <= g_pitchl; s_wl <= g_wl; s_hl <= g_hl;
            end
            if (cp3_fast) begin                        // 1:1 or a tile: the walk's steps without dividing
                c_hq <= 13'd1; c_hr2 <= 14'd0; c_hu0 <= 13'd0; c_ha0 <= {1'b0, cp_sw[12:0]};
                c_vq <= 13'd1; c_vr2 <= 14'd0; c_vu0 <= 13'd0; c_va0 <= {1'b0, cp_sh[12:0]};
            end
            if (cp3_div) begin
                // DDA divisions: sw / dw, sw / (2 dw), sh / dh, sh / (2 dh)
                dvi <= 4'd0; dv_a <= {16'h0, cp_sw}; dv_b <= cp_dw; dv_start <= 1'b1;
            end
            if (cp4) begin
                case (dvi)
                    4'd0: begin c_hq <= dv_q[12:0]; c_hr2 <= {dv_r[12:0], 1'b0};
                                dv_a <= {16'h0, cp_sw}; dv_b <= {cp_dw[14:0], 1'b0}; end
                    4'd1: begin c_hu0 <= dv_q[12:0]; c_ha0 <= dv_r[13:0];
                                dv_a <= {16'h0, cp_sh}; dv_b <= cp_dh; end
                    4'd2: begin c_vq <= dv_q[12:0]; c_vr2 <= {dv_r[12:0], 1'b0};
                                dv_a <= {16'h0, cp_sh}; dv_b <= {cp_dh[14:0], 1'b0}; end
                    default: begin c_vu0 <= dv_q[12:0]; c_va0 <= dv_r[13:0]; end
                endcase
                dvi <= dvi + 4'd1;
                if (dvi == 4'd3) begin end else dv_start <= 1'b1;
            end
            // the job into the xf_* registers once they are free (the engine took the one before)
            if (cp5) begin
                xf_cmd_valid <= 1'b1; xf_op <= XF_COPY; xf_s_fmt <= sf_of(sd.format); xf_d_fmt <= sf_of(dfmt);
                xf_s_row0 <= s_row0; xf_s_pitch <= s_pitchl;
                xf_s_x <= cp_sx[12:0]; xf_s_y <= cp_sy[12:0]; xf_s_w <= cp_sw[12:0]; xf_s_h <= cp_sh[12:0];
                xf_d_row0 <= d.base + g_off[29:0]; xf_d_pitch <= g_pitchl;
                xf_d_x <= cp_dx[12:0]; xf_d_y <= cp_dy[12:0]; xf_d_w <= cp_dw[12:0]; xf_d_h <= cp_dh[12:0];
                xf_hq <= c_hq; xf_hr2 <= c_hr2; xf_hu0 <= c_hu0; xf_ha0 <= c_ha0;
                xf_vq <= c_vq; xf_vr2 <= c_vr2; xf_vu0 <= c_vu0; xf_va0 <= c_va0;
                xf_mir_x <= cp_mx; xf_mir_y <= cp_my; xf_key <= cp_key; xf_key_lo <= f[7]; xf_key_hi <= f[8];
                xf_alpha1 <= cp_a1; xf_swz <= cp_swz; xf_swz_sel <= f[6][15:8];
                xf_wrap <= cp_wrap; xf_px <= f[7][12:0]; xf_py <= f[7][28:16];
                // an overlapping 1:1 copy inside one surface is exact when rows go bottom-up for dy > sy (a list's
                // pairs share the offset, so the same rule holds for each of them)
                xf_bottom_up <= cl_same && cp_11 && !cp_my && !cp_wrap && cp_dy > cp_sy;
                xf_rmw <= 1'b0;
            end
            // ---------------- COPY_IMAGE's list: a pair, its job ----------------
            if (cp6) cl_xy <= c_data;
            if (cp7) cl_wh <= c_data;
            if (cp9) begin
                xf_cmd_valid <= 1'b1;
                xf_s_x <= cl_sx[12:0]; xf_s_y <= cl_sy[12:0]; xf_s_w <= cl_wh[12:0]; xf_s_h <= cl_wh[28:16];
                xf_d_x <= cl_xy[12:0]; xf_d_y <= cl_xy[28:16]; xf_d_w <= cl_wh[12:0]; xf_d_h <= cl_wh[28:16];
                xf_ha0 <= {1'b0, cl_wh[12:0]}; xf_va0 <= {1'b0, cl_wh[28:16]};
            end
        end
    end
    wire _unused = &{1'b0, d.rsvd, sd.rsvd, f[0], g_off[31:30]};
endmodule
`default_nettype wire
