// es_cfgs — the address configuration {valid, address, probing, probed address} on its way to the wire side,
// clk_sys end: cfg_q changes together with the toggle cfg_t and then holds for 1024 cycles, so the wire side,
// which copies it on a toggle change, sees it settled.
`default_nettype none
module es_cfgs (
    input  wire        clk,
    input  wire        rst,
    input  wire        ip_valid,
    input  wire [31:0] ip_addr,
    input  wire        acd_on,
    input  wire [31:0] acd_ip,
    output reg  [65:0] cfg_q = 0,
    output reg         cfg_t = 1'b0
);
    reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;

    reg [9:0] cfg_hold = 0;
    wire [65:0] cfg_n = {ip_valid, ip_addr, acd_on, acd_ip};
    always @(posedge clk)
        if (rst_q) begin cfg_q <= 0; cfg_t <= 1'b0; cfg_hold <= 0; end
        else if (cfg_hold != 0) cfg_hold <= cfg_hold - 1'b1;
        else if (cfg_n != cfg_q) begin cfg_q <= cfg_n; cfg_t <= ~cfg_t; cfg_hold <= 10'd1023; end
endmodule
`default_nettype wire
