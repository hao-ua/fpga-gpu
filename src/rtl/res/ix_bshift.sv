// ix_bshift — img_xfer's burst shifter (burst path): a destination burst from two consecutive lane-row reads of the
// source row, shifted by the difference of the source's and destination's alignment in 2-byte steps.
//   P1  the read is in the lanes (ln_w, zeros for a read that was not made); it becomes `prev` for the next one;
//   P2  {this read, prev} shifted by 64-bit steps (304 bits kept); the last step (16-bit steps) and RGBA8's alpha = 255
//       on every 4th byte are combinational on P2's register: bw_out.
//   run, alpha1, df   the running command (levels from ix_cmd)
//   p1_v ..      the read in flight (from ix_wjob): no read, an output burst follows, the command's last, the shift,
//                the output burst's byte enables and burst address
//   p2_v / p2_lrow / p2_bi / p2_be / bw_out   the destination burst for stage F (strobe + data)
`default_nettype none
module ix_bshift (
    input  wire         clk, rst,
    input  wire         run, alpha1,
    input  wire [1:0]   df,
    input  wire         p1_v, p1_null, p1_out, p1_lrow,
    input  wire [4:0]   p1_sh,
    input  wire [31:0]  p1_be,
    input  wire [24:0]  p1_bi,
    input  wire [255:0] ln_w,
    output reg          p2_v, p2_lrow,
    output reg  [31:0]  p2_be,
    output reg  [24:0]  p2_bi,
    output wire [255:0] bw_out
);
    reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;

    // P1: the read in the lanes; P2: shifted by 64-bit steps (304 bits kept); the last step (16-bit steps) and the push: stage F
    reg  [4:0]   p2_sh; reg [303:0] p2_s;
    reg  [255:0] bw_prev;                         // the row's previous read
    wire [255:0] bw_cur;
    genvar gl;
    generate for (gl = 0; gl < 8; gl = gl + 1) begin : g_cur
        assign bw_cur[gl*32 +: 32] = p1_null ? 32'h0 : ln_w[gl*32 +: 32];
    end endgenerate
    wire [511:0] bw_cat = {bw_cur, bw_prev};
    always @(posedge clk) begin
        if (rst_q || !run) begin
            p2_v <= 1'b0;
        end else begin
            if (p1_v) bw_prev <= bw_cur;
            p2_v <= p1_v && p1_out; p2_lrow <= p1_lrow; p2_sh <= p1_sh; p2_be <= p1_be; p2_bi <= p1_bi;
            p2_s <= 304'(bw_cat >> {p1_sh[4:3], 6'd0});
        end
    end
    // burst path: the last shift step (16-bit steps) of P2, RGBA8's alpha = 255 on every 4th byte
    assign bw_out = 256'(p2_s >> {p2_sh[2:1], 4'd0}) | ((alpha1 && df == 2'd0) ? {8{32'h0000_00FF}} : 256'h0);
endmodule
`default_nettype wire
