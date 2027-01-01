// lc_named — the crossings whose registers the timing exceptions address by name, as cells directly below an
// instance called u_link. The frame instantiates this part under that name, so the cells keep that address:
//   oe_s           TX lane output enable (user clock -> lane clock): a one-time static enable, set once after the
//                  guard window;
//   txp_s, retx_s  our transmitter's packet count and {timeouts, rewinds} (lane clock -> user clock): plain register
//                  snapshots of monotonically increasing debug counters read once a second; a transient mis-read
//                  is acceptable.
`default_nettype none
module lc_named (
    input  wire        clk, lclk,
    input  wire        tx_enabled,              // clk
    output wire        oe,                      // lclk
    input  wire [31:0] tx_pkts_l,               // lclk
    input  wire [15:0] timeouts_l, rewinds_l,   // lclk
    output wire [31:0] tx_pkts, retx            // clk
);
    (* ASYNC_REG = "TRUE" *) reg [1:0] oe_s = 0;
    always @(posedge lclk) oe_s  <= {oe_s[0], tx_enabled};
    assign oe = oe_s[1];
    (* ASYNC_REG = "TRUE" *) reg [31:0] txp_s = 0, retx_s = 0;
    always @(posedge clk) begin txp_s <= tx_pkts_l; retx_s <= {timeouts_l, rewinds_l}; end
    assign tx_pkts = txp_s;
    assign retx    = retx_s;
endmodule
`default_nettype wire
