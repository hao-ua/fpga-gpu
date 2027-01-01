// lc_status — link status in the user clock: the receive clock's lock, the far end's UP wire and our framer's
// training state through 2-FF synchronisers, and a count of the times our RX FIFO raised XOFF.
`default_nettype none
module lc_status (
    input  wire        clk, rst,
    input  wire        rx_locked,           // asynchronous
    input  wire        rx_up_raw,           // lclk_rx
    input  wire        xoff_r,              // lclk_rx
    input  wire        tx_training_l,       // lclk
    output wire        rx_clk_ok, far_up, training,
    output reg  [31:0] xoff_events
);
    (* ASYNC_REG = "TRUE" *) reg [1:0] rxl_s = 0, up_s = 0, xo_s = 0, trg_s = 0;
    reg xo_d = 0;
    always @(posedge clk) begin
        rxl_s <= {rxl_s[0], rx_locked};
        up_s  <= {up_s[0], rx_up_raw};
        xo_s  <= {xo_s[0], xoff_r};
        trg_s <= {trg_s[0], tx_training_l};
        xo_d  <= xo_s[1];
        if (rst) xoff_events <= 0; else if (xo_s[1] & ~xo_d) xoff_events <= xoff_events + 1;
    end
    assign rx_clk_ok = rxl_s[1];
    assign far_up    = up_s[1];
    assign training  = trg_s[1];
endmodule
`default_nettype wire
