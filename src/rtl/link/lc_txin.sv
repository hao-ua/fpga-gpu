// lc_txin — user side of the transmit FIFO: the link takes a beat whenever the FIFO has room.
`default_nettype none
module lc_txin (
    input  wire tx_valid,
    input  wire txf_full,
    output wire tx_ready,
    output wire txf_wen
);
    assign tx_ready = ~txf_full;
    assign txf_wen  = tx_valid & ~txf_full;
endmodule
`default_nettype wire
