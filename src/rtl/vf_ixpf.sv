// vf_ixpf — the vertex feed's index prefetcher: two burst buffers of 32 bytes.
//   ip is the byte position of the next index (a level from the issue sequencer, stepped with the index count). The
//   burst holding it is fetched, then the one after it; iraw is the 16 bits at ip out of the two-buffer window and
//   idx_ready says they are there (always for a draw without indices).
//   The read request is registered: ix_req / ix_tag are the decision of the previous cycle; ix_go (the arbiter took
//   it: ix_req & r_rdy) marks the buffer pending at the next edge, and the decision made in the go's cycle is masked
//   for that buffer. A returned burst whose return-order entry names an index buffer (r_valid with rq_head[4]) lands in
//   buffer rq_head[0]. dr_go (one cycle: a draw starts) drops both buffers' data.
//   Ports: indexed, u8, ip, ix_act levels; ix_req / ix_tag a request held until ix_go; r_valid + rq_head + rd_data the
//   routed return; dr_go a one-cycle strobe.
`default_nettype none
module vf_ixpf (
    input  wire        clk, rst,
    input  wire        dr_go,
    input  wire        indexed, u8,
    input  wire [29:0] ip,
    input  wire        ix_act,                   // an indexed draw runs and has indices left
    output wire [15:0] iraw,
    output wire        idx_ready,
    // the read request and its grant
    output reg         ix_req,
    output reg  [24:0] ix_tag,
    input  wire        r_rdy,
    output wire        ix_go,
    // the returned burst and the head of the return order
    input  wire        r_valid,
    input  wire [4:0]  rq_head,
    input  wire [255:0] rd_data
);
    reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;
    wire [24:0] ibu = ip[29:5], ibu1 = ip[29:5] + 25'd1;
    wire        straddle = ~u8 & (ip[4:0] == 5'd31);           // a u16 across the burst boundary
    reg  [1:0]  bs_v, bs_p; reg [24:0] bs_tag [0:1]; reg [255:0] bs_d [0:1];
    wire have0 = bs_v[ibu[0]] & (bs_tag[ibu[0]] == ibu);
    wire have1 = bs_v[ibu1[0]] & (bs_tag[ibu1[0]] == ibu1);
    wire [511:0] iwin = {bs_d[~ibu[0]], bs_d[ibu[0]]};
    assign iraw = iwin[ip[4:0]*8 +: 16];
    assign idx_ready = !indexed | (have0 & (~straddle | have1));
    wire ix_want0 = ix_act & ~have0 & ~bs_p[ibu[0]];
    wire ix_want1 = ix_act & ~have1 & ~bs_p[ibu1[0]] & (have0 | bs_p[ibu[0]]);
    wire ix_req_c = ix_want0 | ix_want1;
    wire [24:0] ix_tag_c = ix_want0 ? ibu : ibu1;
    assign ix_go = ix_req & r_rdy;
    always @(posedge clk) begin
        if (rst_q) begin
            bs_v <= 2'b00; bs_p <= 2'b00;
            ix_req <= 1'b0;
        end else begin
            ix_req <= ix_req_c & ~(ix_go & (ix_tag_c[0] == ix_tag[0])); ix_tag <= ix_tag_c;
            if (ix_go) begin bs_p[ix_tag[0]] <= 1'b1; bs_v[ix_tag[0]] <= 1'b0; bs_tag[ix_tag[0]] <= ix_tag; end
            if (r_valid) begin
                if (rq_head[4]) begin bs_d[rq_head[0]] <= rd_data; bs_v[rq_head[0]] <= 1'b1; bs_p[rq_head[0]] <= 1'b0; end
            end
            if (dr_go) begin
                bs_v <= 2'b00;                                           // nothing fetched before this draw is served again
            end
        end
    end
    wire _unused = &{1'b0, rq_head[3:1]};
endmodule
`default_nettype wire
