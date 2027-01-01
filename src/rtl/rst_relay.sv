// rst_relay — one register stage of a reset on its way to blocks that each register it again for themselves.
`default_nettype none
module rst_relay (
    input  wire clk, rst,
    output wire rst_q
);
    (* max_fanout = 12 *) reg q = 1'b1;                        // (the blocks lie all over the chip: a copy for every few)
    always @(posedge clk) q <= rst;
    assign rst_q = q;
endmodule
`default_nettype wire
