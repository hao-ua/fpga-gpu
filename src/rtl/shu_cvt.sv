// shu_cvt — one convert unit of a shader core's quarter-rate path (an attachable part). One lane per cycle, latency 2,
// in feed order: FTOI / FTOU through one signed W+1-bit converter clamped after, ITOF / UTOF sign- / zero-extended,
// TRUNC FLR CEIL RNDE through float_round. The operation travels with its result.
`default_nettype none
module shu_cvt #(
    parameter int EXP_W = 7,
    parameter int MAN_W = 16
)(
    input  wire                 clk, rst,
    input  wire                 in_valid,
    input  wire [2:0]           op,             // 0 FTOI 1 ITOF 2 FTOU 3 UTOF 4..7 TRUNC FLR CEIL RNDE
    input  wire [EXP_W+MAN_W:0] x,
    output wire                 out_valid,
    output wire [EXP_W+MAN_W:0] y
);
    localparam int W = 1 + EXP_W + MAN_W;
    reg [2:0] d1, d2;
    always @(posedge clk) begin d1 <= op; d2 <= d1; end
    wire [W:0] fr; wire [W-1:0] i2f_o, rnd_o;
    reg rst_q = 1'b1;                           // the unit's own reset register (rst = the core's reset input)
    always @(posedge clk) rst_q <= rst;
    float_cvt_f2i #(.EXP_W(EXP_W), .MAN_W(MAN_W), .OW(W+1)) u_f2i (.clk, .rst(rst_q), .in_valid(in_valid),
        .fval(x), .out_valid(out_valid), .ival(fr));
    float_cvt_i2f #(.IW(W+1), .EXP_W(EXP_W), .MAN_W(MAN_W)) u_i2f (.clk, .rst(rst_q), .in_valid(in_valid),
        .ival({(op != 3'd3) & x[W-1], x}), .out_valid(), .result(i2f_o));
    float_round #(.EXP_W(EXP_W), .MAN_W(MAN_W)) u_rnd (.clk, .rst(rst_q), .in_valid(in_valid),
        .mode(op[1:0]), .x(x), .out_valid(), .result(rnd_o));
    wire [W-1:0] fti = (~fr[W] & fr[W-1]) ? {1'b0, {(W-1){1'b1}}} : (fr[W] & ~fr[W-1]) ? {1'b1, {(W-1){1'b0}}} : fr[W-1:0];
    wire [W-1:0] ftu = fr[W] ? {W{1'b0}} : fr[W-1:0];
    assign y = d2[2] ? rnd_o : d2[0] ? i2f_o : d2[1] ? ftu : fti;
endmodule
`default_nettype wire
