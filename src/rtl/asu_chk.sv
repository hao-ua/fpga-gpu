// asu_chk — the window-space checks of the primitive in the front (a part of a_setup): from the three window positions
// it forms the deltas, the signed area (1/256 pixel^2, 34 bits) and a line's squared length, the facing and the cull,
// the tests against the draw's rectangle (a triangle's bounding box and pixel centres, a point's square, a line's box
// with its width's margin), the pixel rows the primitive can touch, and the key >>> s that the reciprocal chain
// converts. No state machine and nothing to reset: every register is a pipeline stage of the values.
//   in   the front's window positions and draw state (levels); chk0 / chk1: the front is in its first / second check
//        state (the two register stages of the band rows)
//   out  dx1 dy1 dx2 dy2 (levels, for the converter and the back's snapshot), a2 (two registers behind the positions),
//        from it and the squared length the facing, f_esh and f_a2s (levels, for the chain and the snapshot), lw_c (level),
//        the verdict geo_rej (level, valid in the front's third check state), row_lo / row_hi (registered in chk1)
//   A line's vertex 2 is its vertex 0, a point's 1 and 2 are: the extremes of the three positions are theirs too.
`default_nettype none
module asu_chk (
    input  wire        clk,
    // the front: the window positions of vertices 0..2 (x / y in 1/16 pixel, vertex k at [k*16 +: 16]), vertex 0's
    // 18-bit position (a point's centre), the point size in 1/16 pixel, the primitive's kind and the draw's state
    input  wire [47:0] sx_f, sy_f,
    input  wire signed [17:0] SX18, SY18,
    input  wire [10:0] ps_u,
    input  wire [1:0]  prim,
    input  wire [1:0]  cull_mode,
    input  wire        front_cw,
    input  wire [6:0]  line_width,
    input  wire [47:0] sc,                      // the draw's rectangle {y1, x1, y0, x0}
    input  wire        chk0, chk1,
    // the deltas (the converter's inputs), the area, the facing, the line width clamped to 1 .. MAXLW, the shift s of the
    // key and the key >>> s
    output wire signed [16:0] dx1, dy1, dx2, dy2,
    output reg  signed [33:0] a2,
    output wire        front,
    output wire [6:0]  lw_c,
    output wire [1:0]  f_esh,
    output wire signed [33:0] f_a2s,
    // the verdict of the primitive's kind: culled / off the rectangle / no pixel centre (triangles), the square off the
    // rectangle (points), the box off the rectangle or no length (lines)
    output wire        geo_rej,
    output reg  [11:0] row_lo, row_hi
);
    import asu_pkg::*;
    wire signed [15:0] SX [0:2], SY [0:2];
    genvar gk;
    generate for (gk = 0; gk < 3; gk++) begin : PV
        assign SX[gk] = sx_f[gk*16 +: 16]; assign SY[gk] = sy_f[gk*16 +: 16];
    end endgenerate
    wire [11:0] sc_x0 = sc[11:0], sc_y0 = sc[23:12], sc_x1 = sc[35:24], sc_y1 = sc[47:36];
    assign lw_c = (line_width == 7'd0) ? 7'd1 : (line_width > 7'(MAXLW)) ? 7'(MAXLW) : line_width;
    // ---- triangle quantities
    assign dx1 = SX[1] - SX[0]; assign dy1 = SY[1] - SY[0]; assign dx2 = SX[2] - SX[0]; assign dy2 = SY[2] - SY[0];
    reg signed [33:0] m_a, m_b, l_a, l_b, len2;                 // (len2: a line's squared length)
    always @(posedge clk) begin m_a <= dx1 * dy2; m_b <= dx2 * dy1; a2 <= m_a - m_b; l_a <= dx1 * dx1; l_b <= dy1 * dy1; len2 <= l_a + l_b; end
    assign front = (~a2[33] & (a2 != 0)) ^ front_cw;
    wire culled = (a2 == 0) | (cull_mode == 2'd1 & ~front) | (cull_mode == 2'd2 & front) | (cull_mode == 2'd3);   // 3 = FRONT_AND_BACK (ES 2.0 §3.5.1)
    // checks: a point's square [xl, xl + ps) x [yb, yb + ps) outside the target; a line's bounding box with a margin
    wire signed [18:0] xl = 19'(SX18) - 19'(ps_u >> 1), yb = 19'(SY18) - 19'(ps_u >> 1);   // the square's left / bottom edge (the 18-bit centre)
    // (every bound is the draw's rectangle, sc_*: the target itself when the draw has no scissor box)
    wire pt_off = ($signed(xl + 19'(ps_u)) <= $signed({3'b000, sc_x0, 4'd0})) | (xl >= $signed({3'b000, sc_x1, 4'd0})) |
                  ($signed(yb + 19'(ps_u)) <= $signed({3'b000, sc_y0, 4'd0})) | (yb >= $signed({3'b000, sc_y1, 4'd0}));
    function automatic signed [15:0] min3(input signed [15:0] a, b, c); min3 = (a < b) ? ((a < c) ? a : c) : ((b < c) ? b : c); endfunction
    function automatic signed [15:0] max3(input signed [15:0] a, b, c); max3 = (a > b) ? ((a > c) ? a : c) : ((b > c) ? b : c); endfunction
    wire signed [15:0] xmin = min3(SX[0], SX[1], SX[2]), xmax = max3(SX[0], SX[1], SX[2]);
    wire signed [15:0] ymin = min3(SY[0], SY[1], SY[2]), ymax = max3(SY[0], SY[1], SY[2]);
    function automatic [11:0] clampy(input signed [17:0] yq, input [11:0] lo, input [11:0] hi);   // pixel row of a 1/16 coordinate, clamped to lo .. hi - 1 (the rectangle's rows)
        reg signed [17:0] r; r = yq >>> 4;
        clampy = (r < $signed({6'd0, lo})) ? lo : (r >= $signed({6'd0, hi})) ? hi - 1'b1 : r[11:0];
    endfunction
    // the rows a primitive can touch: a triangle's y range; a point's square; a line's y range widened by the width.
    // Two register stages after the window positions settle (chk0: the extremes; chk1: the clamped rows) — the
    // one-cycle chain into the record words misses timing; the values are read from the hand-off on.
    reg signed [15:0] ymin_r, ymax_r, xmin_r, xmax_r; reg signed [18:0] yb_r;
    wire [11:0] lrow_hi0 = clampy(18'(ymax_r), sc_y0, sc_y1);
    wire [12:0] lrow_hi1 = 13'(lrow_hi0) + 13'(lw_c) - 13'd1;
    // a line's bounding box (the registered extremes) with its margin off the rectangle
    wire signed [17:0] lmar18 = 18'({lw_c, 4'd0});
    wire ln_off = (18'(xmax_r) < $signed({2'b00, sc_x0, 4'd0}) - lmar18) | (18'(xmin_r) >= $signed({2'b00, sc_x1, 4'd0}) + lmar18) |
                  (18'(ymax_r) < $signed({2'b00, sc_y0, 4'd0}) - lmar18) | (18'(ymin_r) >= $signed({2'b00, sc_y1, 4'd0}) + lmar18);
    // A triangle: the pixel rows / columns whose CENTRE (16 c + 8) lies in its
    // bounding box — c_lo = (min + 7) >> 4, c_hi = (max - 8) >> 4. Only those can hold a covered pixel, so the bands are
    // those of the centre rows (the rows containing ymin / ymax would give visits without a quad), and a
    // triangle with no centre row or column, or none inside the target, is dropped (nocen, registered in chk1; a box
    // entirely off the rectangle has no centre in it either). a_setup_ref tri_setup has the same rule.
    wire signed [12:0] cx_lo = 13'((17'(xmin_r) + 17'sd7) >>> 4), cx_hi = 13'((17'(xmax_r) - 17'sd8) >>> 4);
    wire signed [12:0] cy_lo = 13'((17'(ymin_r) + 17'sd7) >>> 4), cy_hi = 13'((17'(ymax_r) - 17'sd8) >>> 4);
    wire nocen_c = (cx_lo > cx_hi) | (cy_lo > cy_hi) | (cx_hi < $signed({1'b0, sc_x0})) | (cy_hi < $signed({1'b0, sc_y0})) |
                   (cx_lo >= $signed({1'b0, sc_x1})) | (cy_lo >= $signed({1'b0, sc_y1}));
    reg  nocen;
    wire [11:0] row_lo_c = (prim == 2'd2) ? clampy(18'(yb_r), sc_y0, sc_y1) : (prim == 2'd1) ? clampy(18'(ymin_r) - 18'({lw_c, 3'd0}) + 18'd8, sc_y0, sc_y1) :
                           clampy(18'(ymin_r) + 18'sd7, sc_y0, sc_y1);
    wire [11:0] row_hi_c = (prim == 2'd2) ? clampy(18'(yb_r) + 18'(ps_u) - 18'd1, sc_y0, sc_y1) :
                           (prim == 2'd1) ? ((lrow_hi1 >= 13'(sc_y1)) ? sc_y1 - 1'b1 : lrow_hi1[11:0]) : clampy(18'(ymax_r) - 18'sd8, sc_y0, sc_y1);
    // the band range's two register stages
    always @(posedge clk) begin
        if (chk0) begin ymin_r <= ymin; ymax_r <= ymax; xmin_r <= xmin; xmax_r <= xmax; yb_r <= yb; end
        if (chk1) begin row_lo <= row_lo_c; row_hi <= row_hi_c; nocen <= nocen_c; end
    end
    assign geo_rej = (prim == 2'd0) ? (culled | nocen) : (prim == 2'd2) ? pt_off : (ln_off | (len2 == 34'd0));
    // the front's key >>> s: the shift that keeps |key >> s| < 2^30 (|key| < 2^33 here). The key is the area
    // (triangles) or the squared length (lines); a point's is its size (no shift). Both arms of f_a2s must be signed:
    // an unsigned point arm makes the whole ?: unsigned and the >>> a logical shift
    wire signed [33:0] f_keyv = (prim == 2'd1) ? len2 : a2;
    wire signed [33:0] f_a2m  = f_keyv[33] ? -f_keyv : f_keyv;
    assign f_esh = (prim == 2'd2) ? 2'd0 : f_a2m[32] ? 2'd3 : f_a2m[31] ? 2'd2 : f_a2m[30] ? 2'd1 : 2'd0;
    assign f_a2s = (prim == 2'd2) ? $signed(34'(ps_u)) : f_keyv >>> f_esh;
endmodule
`default_nettype wire
