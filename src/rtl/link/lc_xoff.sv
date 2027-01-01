// lc_xoff — XOFF to the far end from our RX FIFO's fill level, with hysteresis, in the FIFO's write domain.
`default_nettype none
module lc_xoff #(
    parameter int XOFF_ON  = 384,
    parameter int XOFF_OFF = 256
)(
    input  wire       lclk_rx, rst_rx,
    input  wire [9:0] rxf_count,
    output wire       xoff
);
    reg xoff_r = 0;
    always @(posedge lclk_rx) begin
        if (rst_rx) xoff_r <= 0;
        else if (rxf_count >= XOFF_ON) xoff_r <= 1;
        else if (rxf_count <= XOFF_OFF) xoff_r <= 0;
    end
    assign xoff = xoff_r;
endmodule
`default_nettype wire
