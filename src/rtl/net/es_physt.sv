// es_physt — the PHY's status applied to the wire side: the datapath's reset request (system reset, or the link
// is down), the gigabit flag in the receive clock's domain and the speed code of the transmit pins.
`default_nettype none
module es_physt (
    input  wire       rxc,
    input  wire       rst_sys,
    input  wire       link_up,          // clk_sys
    input  wire [1:0] speed,            // clk_sys
    output wire       arst_dp,          // asynchronous: feeds the datapath's reset synchroniser
    output wire       giga,             // rxc
    output wire [1:0] tx_speed          // rxc
);
    assign arst_dp = rst_sys | ~link_up;

    (* ASYNC_REG = "TRUE" *) reg [1:0] giga_s = 0;
    always @(posedge rxc) giga_s <= {giga_s[0], speed == 2'b10};
    assign giga = giga_s[1];
    assign tx_speed = giga ? 2'b10 : 2'b01;
endmodule
`default_nettype wire
