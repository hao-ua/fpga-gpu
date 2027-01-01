// dsb_pcnt — board B display: the pixel clock's free-running counter, in Gray code for the crossing into clk (the
// pixel-clock measurement samples it there). No reset: it runs whenever the pixel clock does.
`default_nettype none
module dsb_pcnt (
    input  wire        pix_clk,
    output reg  [19:0] pc_gray = 20'h0
);
    reg  [19:0] pc_bin = 20'h0;
    always @(posedge pix_clk) begin pc_bin <= pc_bin + 20'd1; pc_gray <= (pc_bin + 20'd1) ^ ((pc_bin + 20'd1) >> 1); end
endmodule
`default_nettype wire
