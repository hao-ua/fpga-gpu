// vf_bcache — the vertex feed's burst cache: NCE fully associative entries of 32 bytes (tags, state and locks here;
//   the data sits with its reader), with the lookup of the address pipe's stage 1, the allocation and the reference
//   locks.
//   Lookup: stage 1's attribute (s1_v & s1_en, with job space) is looked up burst by burst — the first, then the
//   second when s1_cross (l_ph; l_e0 keeps the first's entry). A burst present or pending (tag match among the entries
//   allocated during the current draw) completes at once; a missing one raises a read request (lk_req_r, registered:
//   last cycle's request, with the entry to allocate cf_id_r registered beside it — any unlocked entry that is not
//   pending, round robin) and completes when the arbiter takes it (lk_go). lk_done with lk_e: the lookup of this
//   cycle's burst is complete and its entry is lk_e; take_en: with it the attribute's job goes out.
//   A request stands only while job space holds next cycle (jq_space_nx), so every read the arbiter takes is counted.
//   Locks: the lookup's entry is counted one cycle after lk_done (li_*; not allocatable meanwhile); the build side's
//   pop of an ATTR job (p0_attr with its entries j_e0, and j_e1 when j_two) unlocks; both in one cycle are a net count.
//   A returned burst whose return-order entry names a cache entry (r_valid without rq_head[4]) makes it present.
//   dr_go (one cycle: a draw starts): no entry allocated before it can be hit again.
//   Ports: stage 1 and the space flags as levels; lk_req_r / lk_tag a request held until lk_go; lk_done / lk_e /
//   take_en valid in the same cycle; c_v levels; p0_attr a one-cycle strobe with its fields.
`default_nettype none
module vf_bcache #(
    parameter int NCE = 16                       // burst cache entries (<= 16: 4-bit ids in the job)
)(
    input  wire        clk, rst,
    input  wire        dr_go,
    // the address pipe's stage 1
    input  wire        s1_v, s1_en,
    input  wire        s1_cross,
    input  wire [29:0] s1_addr, s1_addr1,
    input  wire        jq_space, jq_space_nx,
    // the read request and its grant
    input  wire        ix_req,                   // the index prefetcher's request (it goes first)
    input  wire        r_rdy,
    output reg         lk_req_r,
    output wire [24:0] lk_tag,
    output wire        lk_go,
    // the lookup's result
    output wire        lk_done,
    output wire [$clog2(NCE)-1:0] lk_e,
    output reg         l_ph,                     // lookup phase (0: the first burst, 1: the second)
    output reg  [$clog2(NCE)-1:0] l_e0,          // the first burst's entry
    output wire        take_en,
    // the returned burst's routing, the build side's unlock
    input  wire        r_valid,
    input  wire [4:0]  rq_head,
    input  wire        p0_attr,
    input  wire [3:0]  j_e0, j_e1,
    input  wire        j_two,
    output reg  [NCE-1:0] c_v,                   // data present
    // simulation check
    output wire        chk_lk_act
);
    localparam int CW = $clog2(NCE);
    reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;
    reg  [NCE-1:0] c_p;                          // read pending
    reg  [NCE-1:0] c_cur;                        // allocated during the current draw: only these can be hit. A draw's start
                                                 // clears it: the host may have rewritten the buffers since the
                                                 // previous draw, so nothing cached before it may be served again. A
                                                 // stale entry a queued job still holds (lock) keeps its data until
                                                 // that job is built, then is reallocated like any other.
    reg  [24:0] c_tag [0:NCE-1];
    reg  [7:0]  c_lock [0:NCE-1];                // jobs referencing the entry, not built yet
    reg  [CW-1:0] rr;                            // round-robin allocation pointer
    // both bursts' tags come registered from the pipe; the phase only selects
    assign lk_tag = l_ph ? s1_addr1[29:5] : s1_addr[29:5];
    reg         li_v; reg [CW-1:0] li_e;         // the lookup's lock, counted the cycle after
    reg  [NCE-1:0] cm; reg cm_any; reg [CW-1:0] cm_id;           // tag match (present or pending)
    reg  [NCE-1:0] cf; reg cf_any; reg [CW-1:0] cf_id;           // allocatable: unlocked and not pending, from rr on
    always @* begin
        cm_any = 1'b0; cm_id = '0; cf_any = 1'b0; cf_id = '0;
        for (int k = 0; k < NCE; k++) begin
            cm[k] = c_cur[k] & (c_v[k] | c_p[k]) & (l_ph ? (c_tag[k] == s1_addr1[29:5]) : (c_tag[k] == s1_addr[29:5]));
            cf[k] = ~c_p[k] & (c_lock[k] == 8'd0) & ~(li_v & (li_e == CW'(k)));
            if (cm[k]) begin cm_any = 1'b1; cm_id = CW'(k); end
        end
        for (int k = NCE-1; k >= 0; k--) begin : RR            // the first allocatable entry at or after rr
            reg [CW-1:0] e; e = CW'(rr + CW'(k));
            if (cf[e]) begin cf_any = 1'b1; cf_id = e; end
        end
    end
    // the lookup: a hit (present or pending) or an allocation + read issue; it needs job space (the push may follow at once)
    wire lk_act  = s1_v & s1_en & jq_space;
    wire lk_req  = lk_act & ~cm_any & cf_any;                   // a read to issue
    assign lk_go   = lk_req_r & lk_act & ~ix_req & r_rdy;
    assign lk_done = lk_act & (cm_any | lk_go);
    // the entry a miss allocates is last cycle's cf_id, registered with the request; valid whenever lk_req_r is
    reg  [CW-1:0] cf_id_r;
    assign lk_e = cm_any ? cm_id : cf_id_r;
    assign take_en = lk_done & (l_ph | ~s1_cross);              // the attribute's job goes out this cycle
    assign chk_lk_act = lk_act;
    always @(posedge clk) begin
        if (rst_q) begin
            c_v <= '0; c_p <= '0; c_cur <= '0; rr <= '0; for (int k = 0; k < NCE; k++) c_lock[k] <= 8'd0;
            l_ph <= 1'b0; li_v <= 1'b0; lk_req_r <= 1'b0;
        end else begin
            lk_req_r <= lk_req & ~lk_go & jq_space_nx; cf_id_r <= cf_id;   // (jq_space_nx: a standing request can always complete)
            if (r_valid) begin
                if (rq_head[4]) begin end
                else begin c_v[rq_head[CW-1:0]] <= 1'b1; c_p[rq_head[CW-1:0]] <= 1'b0; end
            end
            // ---------------- the lookup's allocation and locks (the build side's unlock may hit the same entry: net count);
            // the lock is counted the cycle after the lookup (li_*; cf excludes that entry meanwhile) and lands before the
            // job can be popped (the push is registered too, so the job is in the FIFO a cycle later still)
            li_v <= lk_done; li_e <= lk_e;
            for (int k = 0; k < NCE; k++) begin : LK
                reg [1:0] inc, dec;
                inc = 2'(li_v && li_e == CW'(k));
                dec = 2'(p0_attr && j_e0[CW-1:0] == CW'(k)) + 2'(p0_attr && j_two && j_e1[CW-1:0] == CW'(k));
                c_lock[k] <= c_lock[k] + 8'(inc) - 8'(dec);
            end
            // a go is always a miss (a hit stops the request), so the allocated entry is cf_id_r itself: the tag compares stay
            // off the tags' write enables
            if (lk_go) begin c_p[cf_id_r] <= 1'b1; c_v[cf_id_r] <= 1'b0; c_cur[cf_id_r] <= 1'b1; c_tag[cf_id_r] <= lk_tag; rr <= cf_id_r + CW'(1); end
            if (lk_done) begin
                if (!l_ph && s1_cross) begin l_e0 <= lk_e; l_ph <= 1'b1; end
                else begin
                    l_ph <= 1'b0;
                end
            end
            if (dr_go) begin
                c_cur <= '0;                                             // nothing fetched before this draw is served again
            end
        end
    end
    wire _unused = &{1'b0, s1_addr[4:0], s1_addr1[4:0], rq_head[3:0], j_e0, j_e1};
endmodule
`default_nettype wire
