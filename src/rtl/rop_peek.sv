// rop_peek — the early-depth peek's result (a part of b_rop): the depths (sample 0) of the pixel pair whose cell
// rop_banks read on port B, pk_z = {depth of x + 1, depth of x} TWO cycles after pk_en. The peek of the band being
// rendered takes the render bank's cell — the clear depth when the cell is not of the bank's epoch; a peek of the
// NEXT band (pk_next) takes the preload bank's cell, or the clear depth under the lazy fast clear (nothing read).
// The depths are registered here (the block-RAM output -> epoch compare -> bank select -> the consumer's depth
// compare does not fit one cycle). No control state: the part's reset register only gates the simulation checks.
`default_nettype none
module rop_peek #(
    parameter int CW      = 13,
    parameter int SAMPLES = 1
)(
    input  wire        clk, rst,
    // the peek as b_render issues it (strobe; pk_x / pk_y only name the pair for the simulation checks: the cell
    // address goes to rop_banks)
    input  wire        pk_en, pk_next,
    input  wire [CW-1:0] pk_x, pk_y,
    output wire [47:0] pk_z,
    // rop_banks: the cell read on port B of the render bank / the preload bank (one cycle after pk_en)
    input  wire [2*SAMPLES*rop_pkg::CELLW+rop_pkg::EPOCHW-1:0] rd_b, rd_bn,
    // rop_band (levels): the lazy fast clear is in use; the render / the preload bank's epoch; the preload bank holds
    // band pl_rdy_y0 complete
    input  wire        fast,
    input  wire [rop_pkg::EPOCHW-1:0] ep_r, ep_p,
    input  wire        pl_rdy,
    input  wire [10:0] pl_rdy_y0,
    input  wire [23:0] clear_depth,
    input  wire [10:0] band_y0,
    input  wire [3:0]  nl
);
    import rop_pkg::*;
    localparam int NS  = SAMPLES;
    localparam int PW  = NS*CELLW;                  // one pixel
    localparam int P2W = 2*PW;                      // one cell = the pair {pixel 1, pixel 0}
    // the part's own reset register: one cycle behind the input
    (* max_fanout = 64 *) reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;

    reg  pk_next_q;                                                          // aligned with the read
    always @(posedge clk) if (pk_en) pk_next_q <= pk_next;
    reg [47:0] pk_z_q;
    always @(posedge clk)
        pk_z_q <= pk_next_q ? ((fast || rd_bn[P2W +: EPOCHW] != ep_p) ? {2{clear_depth}} : {rd_bn[PW+32 +: DW], rd_bn[32 +: DW]})
                            : ((rd_b[P2W +: EPOCHW] == ep_r) ? {rd_b[PW+32 +: DW], rd_b[32 +: DW]} : {2{clear_depth}});
    assign pk_z = pk_z_q;
    // synthesis translate_off
    always @(posedge clk) if (!rst_q) begin
        if (pk_en && pk_x[0]) $fatal(1, "b_rop: a peek with an odd x (%0d)", pk_x);
        if (pk_en && !pk_next && ({1'b0,pk_y} < {3'b0,band_y0} || {1'b0,pk_y} >= {3'b0,band_y0} + {10'd0, nl}))
            $fatal(1, "b_rop: early-depth peek y=%0d outside band [%0d,%0d)", pk_y, band_y0, band_y0+nl);
        if (pk_en && pk_next && !fast && !(pl_rdy && {1'b0,pk_y} >= {3'b0,pl_rdy_y0} && {1'b0,pk_y} < {3'b0,pl_rdy_y0} + {10'd0, nl}))
            $fatal(1, "b_rop: next-band peek y=%0d without its preload (pf_ok %b y0 %0d)", pk_y, pl_rdy, pl_rdy_y0);
    end
    // synthesis translate_on
endmodule
`default_nettype wire
