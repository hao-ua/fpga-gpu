// es_svcs — the wire side's flags for the DHCP client, brought into clk_sys: a message is in the receive buffer,
// the message to send has gone out, an address conflict was seen (a toggle, turned into a one-cycle pulse).
`default_nettype none
module es_svcs (
    input  wire clk,
    input  wire dh_full,                // rxc: level
    input  wire dt_done,                // rxc: level
    input  wire acd_t,                  // rxc: toggles on each conflict
    output wire rx_full,
    output wire tx_done,
    output wire acd_hit
);
    (* ASYNC_REG = "TRUE" *) reg [2:0] dh_full_s = 0, dt_done_s = 0, acd_s = 0;
    reg         acd_q = 1'b0;
    always @(posedge clk) begin
        dh_full_s <= {dh_full_s[1:0], dh_full};
        dt_done_s <= {dt_done_s[1:0], dt_done};
        acd_s <= {acd_s[1:0], acd_t}; acd_q <= acd_s[2];
    end
    assign rx_full = dh_full_s[2];
    assign tx_done = dt_done_s[2];
    assign acd_hit = acd_s[2] ^ acd_q;
endmodule
`default_nettype wire
