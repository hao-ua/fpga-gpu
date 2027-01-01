// es_cfge — the address configuration on the wire side (receive clock): a copy of cfg_q taken on each change of
// the synchronised toggle, split into its fields.
`default_nettype none
module es_cfge (
    input  wire        rxc,
    input  wire        rst,             // the wire side's hardware reset
    input  wire [65:0] cfg_q,           // clk_sys: holds while its toggle crosses
    input  wire        cfg_t,           // clk_sys
    output wire        e_have,
    output wire [31:0] e_ip,
    output wire        e_acd_on,
    output wire [31:0] e_acd_ip
);
    reg rst_q = 1'b1;
    always @(posedge rxc) rst_q <= rst;

    (* ASYNC_REG = "TRUE" *) reg [2:0] cfg_s = 0;
    reg cfg_seen = 1'b0; reg [65:0] e_cfg = 0;
    always @(posedge rxc) begin
        cfg_s <= {cfg_s[1:0], cfg_t};
        if (rst_q) begin cfg_seen <= 1'b0; e_cfg <= 0; end
        else if (cfg_s[2] != cfg_seen) begin cfg_seen <= cfg_s[2]; e_cfg <= cfg_q; end
    end
    assign e_have   = e_cfg[65];
    assign e_acd_on = e_cfg[32];
    assign e_ip     = e_cfg[64:33];
    assign e_acd_ip = e_cfg[31:0];
endmodule
`default_nettype wire
