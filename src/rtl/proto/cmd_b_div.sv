// cmd_b_div — the command processor's divider part: the sequential unsigned divider (udiv, 32 / 16 bits, one quotient
// bit per cycle) with its own reset register. `start` loads the operands; `done` pulses with q = a / b, r = a % b.
`default_nettype none
module cmd_b_div (
    input  wire         clk, rst,
    input  wire         start,
    input  wire [31:0]  a,
    input  wire [15:0]  b,
    output wire         done,
    output wire [31:0]  q,
    output wire [15:0]  r
);
    reg rst_q = 1'b1;                                // the part's own reset register (rst = the processor's reset input)
    always @(posedge clk) rst_q <= rst;
    udiv #(.N(32), .D(16)) u_div (.clk(clk), .rst(rst_q), .start(start), .a(a), .b(b), .done(done), .q(q), .r(r));
endmodule
`default_nettype wire
