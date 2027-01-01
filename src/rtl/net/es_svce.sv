// es_svce — the wire-side ends of the DHCP client's handshakes (receive clock):
//   received message: dh_full is set when eth_net_rx has stored one (with its length and source MAC) and cleared
//     when the client's release arrives; dh_busy keeps the buffer closed until the release has gone
//   message to send: the client's request, synchronised
//   address conflict: a toggle per conflict seen on the wire
`default_nettype none
module es_svce (
    input  wire        rxc,
    input  wire        rst,             // the wire side's hardware reset
    // received message
    input  wire        dh_rel,          // clk_sys: level, the client has read the message
    input  wire        dh_done,
    input  wire [15:0] dh_len_w,
    input  wire [47:0] dh_smac_w,
    output reg         dh_full = 1'b0,
    output reg  [15:0] dh_len,
    output reg  [47:0] dh_smac,
    output wire        dh_busy,
    // message to send
    input  wire        dt_req,          // clk_sys: level
    output wire        svc_req,
    // address conflict
    input  wire        acd_hit,
    output reg         acd_t = 1'b0
);
    reg rst_q = 1'b1;
    always @(posedge rxc) rst_q <= rst;

    (* ASYNC_REG = "TRUE" *) reg [2:0] dh_rel_e = 0;
    always @(posedge rxc) begin
        dh_rel_e <= {dh_rel_e[1:0], dh_rel};
        if (rst_q) dh_full <= 1'b0;
        else if (dh_done) begin dh_full <= 1'b1; dh_len <= dh_len_w; dh_smac <= dh_smac_w; end
        else if (dh_rel_e[2]) dh_full <= 1'b0;
    end
    assign dh_busy = dh_full | dh_rel_e[2];

    (* ASYNC_REG = "TRUE" *) reg [2:0] dt_req_e = 0;
    always @(posedge rxc) dt_req_e <= {dt_req_e[1:0], dt_req};
    assign svc_req = dt_req_e[2];

    always @(posedge rxc) if (rst_q) acd_t <= 1'b0; else if (acd_hit) acd_t <= ~acd_t;
endmodule
`default_nettype wire
