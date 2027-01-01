// bbc_xmux — the owner of board B's memory test / debug engine (xfer_lin): the command processor while it holds
// x_own (c_*), else the bring-up harness (h_*; it reads nothing back, so the read data is always taken).
// Combinational.
`default_nettype none
module bbc_xmux (
    input  wire        c_x_own, c_x_cv, c_x_wdv, c_x_rdr,
    input  wire [1:0]  c_x_op, c_x_flags,
    input  wire [29:0] c_x_addr, c_x_len,
    input  wire [31:0] c_x_seed, c_x_wdd,
    input  wire        h_x_cv, h_x_wdv,
    input  wire [1:0]  h_x_op, h_x_flags,
    input  wire [29:0] h_x_addr, h_x_len,
    input  wire [31:0] h_x_seed, h_x_wdd,
    output wire        x_cv, x_wdv, x_rdr,
    output wire [1:0]  x_op, x_flags,
    output wire [29:0] x_addr, x_len,
    output wire [31:0] x_seed, x_wdd
);
    assign x_cv    = c_x_own ? c_x_cv    : h_x_cv;
    assign x_op    = c_x_own ? c_x_op    : h_x_op;
    assign x_addr  = c_x_own ? c_x_addr  : h_x_addr;
    assign x_len   = c_x_own ? c_x_len   : h_x_len;
    assign x_seed  = c_x_own ? c_x_seed  : h_x_seed;
    assign x_flags = c_x_own ? c_x_flags : h_x_flags;
    assign x_wdv   = c_x_own ? c_x_wdv   : h_x_wdv;
    assign x_wdd   = c_x_own ? c_x_wdd   : h_x_wdd;
    assign x_rdr   = c_x_own ? c_x_rdr   : 1'b1;
endmodule
`default_nettype wire
