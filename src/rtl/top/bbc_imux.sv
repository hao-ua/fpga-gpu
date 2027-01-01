// bbc_imux — the image descriptor table's write port on board B: the command processor's write (c_*), else the
// bring-up harness's (h_*, always a valid entry). Combinational. A descriptor is DW bits (img_pkg img_desc_t).
`default_nettype none
module bbc_imux #(
    parameter int DW = 64
) (
    input  wire          h_it_we, c_it_we, c_it_wvalid,
    input  wire [9:0]    h_it_widx, c_it_widx,
    input  wire [DW-1:0] h_it_wdesc, c_it_wdesc,
    output wire          it_we, it_wvalid,
    output wire [9:0]    it_widx,
    output wire [DW-1:0] it_wdesc
);
    assign it_we     = h_it_we | c_it_we;
    assign it_widx   = c_it_we ? c_it_widx : h_it_widx;
    assign it_wvalid = c_it_we ? c_it_wvalid : 1'b1;
    assign it_wdesc  = c_it_we ? c_it_wdesc : h_it_wdesc;
endmodule
`default_nettype wire
