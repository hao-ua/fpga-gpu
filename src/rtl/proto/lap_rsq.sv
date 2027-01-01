// lap_rsq — link_a_port's render stream queue: a_render's beats enter the run-ahead FIFO, which hands them one a
// cycle to the packet FIFO; that one is popped combinationally as a beat goes out (one beat per cycle). B's render
// buffer and the packet FIFO hold little of a band: the run-ahead FIFO lets a_render get ahead while B works on what
// it has, so B still finds beats while a_render walks quads that send nothing. An abort or the start of a SYNC resets
// both FIFOs (the packer pads the packet in flight with zero beats so B's parser keeps its framing).
// Ports:
//   rs_valid / rs_data / rs_ready   the beats in (valid / ready)
//   rs_abort, sync_start            one cycle each: empty both FIFOs
//   rsf_v / rsf_d                   the packet FIFO's head, first word falls through; rs_take pops it when rsf_v
//   rsf_cnt                         beats in the packet FIFO (a pop is seen the next cycle)
//   ra_take                         strobe: a beat enters the packet FIFO in this cycle
//   rs_held                         level: the run-ahead FIFO holds beats
`default_nettype none
module lap_rsq #(
    parameter int RS_AHEAD_AW = 12              // the run-ahead FIFO holds 2**RS_AHEAD_AW + 2 beats (block RAM); 0: no such FIFO
)(
    input  wire         clk, rst,
    input  wire         rs_valid,
    input  wire [63:0]  rs_data,
    output wire         rs_ready,
    input  wire         rs_abort,
    input  wire         sync_start,
    input  wire         rs_take,
    output wire         rsf_v,
    output wire [63:0]  rsf_d,
    output wire [8:0]   rsf_cnt,
    output wire         ra_take,
    output wire         rs_held
);
    wire        rsf_full;
    wire        rs_clr = rs_abort | sync_start;
    wire        ra_v; wire [63:0] ra_d;         // the beat offered to the packet FIFO
    assign      ra_take = ra_v && !rsf_full;
    generate if (RS_AHEAD_AW != 0) begin : g_ra
        wire ra_full; wire [RS_AHEAD_AW+1:0] ra_cnt;
        // wen is not gated with rs_clr: the FIFO's reset wins over a write of the same cycle, and its write and read enables
        // (one per block RAM) then depend on registers only
        sfifo #(.W(64), .AW(RS_AHEAD_AW), .RAM_STYLE("block"), .OREG(1'b1)) u_ra (.clk(clk), .rst(rst | rs_clr),
            .wen(rs_valid), .wdata(rs_data), .full(ra_full), .count(ra_cnt), .ren(ra_take), .rdata(ra_d), .rvalid(ra_v));
        assign rs_ready = !ra_full;
        assign rs_held  = (ra_cnt != 0);
    end else begin : g_nra
        assign ra_v = rs_valid; assign ra_d = rs_data; assign rs_ready = !rsf_full; assign rs_held = 1'b0;
    end endgenerate
    sfifo #(.W(64), .AW(7), .RAM_STYLE("block")) u_rsf (.clk(clk), .rst(rst | rs_clr),
        .wen(ra_take && !rs_clr), .wdata(ra_d),
        .full(rsf_full), .count(rsf_cnt), .ren(rs_take && rsf_v), .rdata(rsf_d), .rvalid(rsf_v));
endmodule
`default_nettype wire
