// lc_dgsnap — the receive diagnostics (eight 32-bit words counted in the recovered-clock domain) as plain register
// snapshots in the user clock.
`default_nettype none
module lc_dgsnap (
    input  wire            clk,
    input  wire [8*32-1:0] dg,          // lclk_rx
    output wire [8*32-1:0] diag
);
    (* ASYNC_REG = "TRUE" *) reg [31:0] dg_s [0:7];
    genvar di;
    generate for (di = 0; di < 8; di = di + 1) begin : g_dg
        always @(posedge clk) dg_s[di] <= dg[di*32 +: 32];
        assign diag[di*32 +: 32] = dg_s[di];
    end endgenerate
endmodule
`default_nettype wire
