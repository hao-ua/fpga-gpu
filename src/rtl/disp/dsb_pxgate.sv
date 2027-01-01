// dsb_pxgate — board B display: the gates of the pixel-domain reset (combinational). The request to the reset
// synchroniser is high while the mode controller holds the video off or the video MMCM is not locked (the raw,
// asynchronous LOCKED); px_rst_n is the synchroniser's output in the active-low form the display output takes.
`default_nettype none
module dsb_pxgate (
    input  wire run,
    input  wire vm_locked_raw,
    output wire px_arst,
    input  wire px_rst,
    output wire px_rst_n
);
    assign px_arst  = ~run | ~vm_locked_raw;
    assign px_rst_n = ~px_rst;
endmodule
`default_nettype wire
