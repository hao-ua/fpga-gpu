// vf_ddr — the vertex feed's DDR read port and the order of its returns.
//   One read master for two requesters: the index prefetcher first (ix_req / ix_tag), then the burst cache's lookup
//   (lk_req_r / lk_tag); the address is the burst's first word (the tag with three zero bits).
//   Reads return in issue order: every read taken (ix_go or lk_go) pushes its destination — {1, buffer} for an index
//   buffer, {0, entry} for a cache entry — and every returned burst (r_valid) pops one; rq_head is the destination of
//   the burst returning now (read without a register).
//   A simulation check stops the run on a read the arbiter takes that neither requester counts.
//   Ports: the requests as levels with their one-cycle grants; r_en / r_addr / r_rdy the arbiter's port; rq_head valid
//   with r_valid.
`default_nettype none
module vf_ddr #(
    parameter int NCE = 16,
    parameter int JQ = 64
)(
    input  wire        clk, rst,
    input  wire        ix_req,
    input  wire [24:0] ix_tag,
    input  wire        ix_go,
    input  wire        lk_req_r,
    input  wire [24:0] lk_tag,
    input  wire        lk_go,
    input  wire [$clog2(NCE)-1:0] lk_e,
    // DDR read master (mem_arb port)
    output wire        r_en,
    output wire [28:0] r_addr,
    input  wire        r_rdy, r_valid,
    output wire [4:0]  rq_head,
    // simulation check
    input  wire        chk_lk_act,
    input  wire [$clog2(JQ):0] chk_jq_cnt
);
    (* keep = "true" *) reg rst_q = 1'b1;                      // the part's own copy
    always @(posedge clk) rst_q <= rst;
    // DDR read port: the index prefetcher first, then the lookup
    assign r_en   = ix_req | lk_req_r;
    assign r_addr = {1'b0, ix_req ? ix_tag : lk_tag, 3'b000};
    // the return-order FIFO: {index buffer (1) / cache entry (0), id}
    reg  [4:0] rq [0:31]; reg [4:0] rq_wp, rq_rp;
    assign rq_head = rq[rq_rp];
    always @(posedge clk) begin
        if (rst_q) begin
            rq_wp <= 5'd0; rq_rp <= 5'd0;
        end else begin
            if (ix_go | lk_go) begin rq[rq_wp] <= ix_go ? {1'b1, 3'd0, ix_tag[0]} : {1'b0, 4'(lk_e)}; rq_wp <= rq_wp + 5'd1; end
            if (r_valid) begin
                rq_rp <= rq_rp + 5'd1;
            end
        end
    end
    // synthesis translate_off
    // a read the arbiter takes that the feed does not count (no return-order entry: every later return lands one place off)
    always @(posedge clk) if (!rst_q && r_en && r_rdy && !(ix_go || lk_go))
        $fatal(1, "vtx_feed: phantom read - the arbiter took a read the feed did not count (lk_req_r %b lk_act %b jq %0d)", lk_req_r, chk_lk_act, chk_jq_cnt);
    // synthesis translate_on
    wire _unused = &{1'b0, r_rdy, chk_lk_act, chk_jq_cnt};
endmodule
`default_nettype wire
