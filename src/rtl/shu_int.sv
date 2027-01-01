// shu_int — one integer unit of a shader core's quarter-rate path (an attachable part): IMUL (one DSP, latency 3, one
// lane per cycle in feed order) and the divider (IDIV / IMOD / UDIV / UMOD; DIV 0: none). A division job is DSEQ lanes
// given as DSEQ consecutive div_valid cycles (div_mode with the first); the unit runs DSEQ rounds of the restoring
// division and returns the results as DSEQ consecutive v_div cycles in the same order; div_ready is low meanwhile.
// Units fed together run in step: a core reads div_ready / v_div / v_mul of any one of them.
`default_nettype none
module shu_int #(
    parameter int W = 24,
    parameter [W-1:0] ONE = '0,                 // the lane format's 1.0
    parameter int DSEQ = 4,                     // lanes per division job
    parameter bit DIV = 1'b1                    // the divider
)(
    input  wire         clk, rst,
    input  wire [W-1:0] a, b,
    input  wire         mul_valid,
    output wire         v_mul,
    output wire [W-1:0] y_mul,
    input  wire         div_valid,
    input  wire [1:0]   div_mode,               // 0 IDIV 1 IMOD 2 UDIV 3 UMOD
    output wire         div_ready,
    output wire         v_div,
    output wire [W-1:0] y_div
);
    reg rst_q = 1'b1;                           // the unit's own reset register (rst = the core's reset input)
    always @(posedge clk) rst_q <= rst;
    int_unit #(.NL(1), .W(W), .ONE(ONE), .DSEQ(DSEQ), .HAS_DIV(DIV)) u_int (.clk, .rst(rst_q), .a(a), .b(b),
        .mul_valid(mul_valid), .v_mul(v_mul), .y_mul(y_mul),
        .div_valid(div_valid), .div_mode(div_mode), .div_ready(div_ready), .v_div(v_div), .y_div(y_div),
        .iop_valid(1'b0), .iop_fn(4'd0), .v_iop(), .y_iop());
endmodule
`default_nettype wire
