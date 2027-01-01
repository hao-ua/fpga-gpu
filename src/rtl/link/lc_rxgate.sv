// lc_rxgate — which received words enter the RX FIFO (recovered-clock domain): none before the receiver is
// trained (TRAIN words would otherwise fill the FIFO and raise XOFF), and no fill words. A fill word stands at a
// header position, carries LAST and has the fill type byte.
`default_nettype none
module lc_rxgate (
    input  wire       lclk_rx, rst_rx,
    input  wire       trained_i,        // clk
    input  wire       rv, rl,           // a word is valid; it is the last of its packet
    input  wire [7:0] rtype,            // the word's type byte
    input  wire       rxf_full,
    output wire       en,               // trained, in this domain
    output wire       is_fill,
    output wire       rxf_wen
);
    `include "link_funcs.svh"
    (* ASYNC_REG = "TRUE" *) reg [1:0] trn_rx_s = 0;
    always @(posedge lclk_rx) trn_rx_s <= rst_rx ? 2'b00 : {trn_rx_s[0], trained_i};
    reg         hdr_pos;                                    // the next valid word stands at a header position
    assign is_fill = rv && rl && hdr_pos && rtype == LINK_T_FILL;
    always @(posedge lclk_rx) hdr_pos <= rst_rx ? 1'b1 : (rv ? rl : hdr_pos);
    assign en      = trn_rx_s[1];
    assign rxf_wen = rv & ~rxf_full & trn_rx_s[1] & ~is_fill;
endmodule
`default_nettype wire
