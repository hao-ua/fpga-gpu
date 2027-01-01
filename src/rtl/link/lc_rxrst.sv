// lc_rxrst — reset of the recovered-clock domain: asserted asynchronously by the user reset or while the receive
// clock is not locked, released synchronously to the recovered clock.
`default_nettype none
module lc_rxrst (
    input  wire lclk_rx,
    input  wire rst,            // clk
    input  wire rx_locked,
    output wire rst_rx
);
    wire rst_rx_a = rst | ~rx_locked;
    (* ASYNC_REG = "TRUE" *) reg [1:0] rst_rx_s = 2'b11;
    always @(posedge lclk_rx or posedge rst_rx_a)
        if (rst_rx_a) rst_rx_s <= 2'b11; else rst_rx_s <= {rst_rx_s[0], 1'b0};
    assign rst_rx = rst_rx_s[1];
endmodule
`default_nettype wire
