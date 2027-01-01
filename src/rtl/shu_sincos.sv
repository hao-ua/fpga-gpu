// shu_sincos — one SIN / COS unit of a shader core's quarter-rate path (an attachable part). One lane per cycle, in
// feed order (sincos_sfu; FAST: its 10-stage form, for a core's early feed).
`default_nettype none
module shu_sincos #(
    parameter int EXP_W = 7,
    parameter int MAN_W = 16,
    parameter bit FAST = 1'b0,
    parameter     SIN_MEM = "tools/gen/fp24_sin_lut.mem"
)(
    input  wire                 clk, rst,
    input  wire                 in_valid,
    input  wire                 cos,            // 0 SIN 1 COS
    input  wire [EXP_W+MAN_W:0] x,
    output wire                 out_valid,
    output wire [EXP_W+MAN_W:0] y
);
    reg rst_q = 1'b1;                           // the unit's own reset register (rst = the core's reset input)
    always @(posedge clk) rst_q <= rst;
    sincos_sfu #(.EXP_W(EXP_W), .MAN_W(MAN_W), .KSIN(10), .FAST(FAST), .SIN_MEM(SIN_MEM)) u_sc (
        .clk, .rst(rst_q), .in_valid(in_valid), .op(cos), .x(x), .out_valid(out_valid), .result(y));
endmodule
`default_nettype wire
