// es_snape — counter snapshot, wire side (receive clock): on each change of the synchronised request toggle the
// fourteen counters are copied into shadow and the acknowledge toggles.
`default_nettype none
module es_snape (
    input  wire        rxc,
    input  wire [31:0] c_resync, c_tx, c_icmpdrop, c_pfdrop, c_other, c_ipcsum, c_udp, c_icmp,
    input  wire [31:0] c_arp, c_er, c_ovf, c_len, c_fcs, c_ok,
    input  wire        snap_req,        // clk_sys: toggle
    output reg  [32*14-1:0] shadow,     // holds from one acknowledge to the next request
    output reg         snap_ack = 0
);
    wire [32*14-1:0] cnt_now = {c_resync, c_tx, c_icmpdrop, c_pfdrop, c_other, c_ipcsum, c_udp, c_icmp,
                                c_arp, c_er, c_ovf, c_len, c_fcs, c_ok};
    (* ASYNC_REG = "TRUE" *) reg [2:0] req_e = 0;
    always @(posedge rxc) begin
        req_e <= {req_e[1:0], snap_req};
        if (req_e[2] != req_e[1]) begin shadow <= cnt_now; snap_ack <= ~snap_ack; end
    end
endmodule
`default_nettype wire
