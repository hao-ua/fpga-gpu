// ar_fetch — the fetcher of board A's render side (a part of a_render): the bin lists, the record headers and the TRI
// bursts, read from A's DDR ahead of the walk. It never waits for a read it has issued: a band's list lines (four
// entries per 32-byte burst, chunked by the binner) are read one ahead — the next line's pointer is in the last entry of
// the line before; per entry the primitive's header read is issued at once (the entry's flags say whether this is the
// primitive's first band and how many TRI bursts its record has, so nothing waits for the header), and its TRI bursts
// follow BACK TO BACK (the arbiter returns a port's reads in order). Up to 30 reads are in flight.
// Ports, by neighbour:
//   the frame   go / go_bank and the values taken with go, abort (a level: everything is dropped);
//   tri_binner  the query q_bank / q_band, answered on q_head / q_count;
//   mem_arb     the request r_en / r_addr (held until r_rdy), the returns r_valid + rd_data in issue order;
//   ar_walk     go_pend (a level: a go waits for the render side) and f_stop (a strobe: the walk ended the frame early) in,
//               f_idle / f_start_ok (levels) out; the visit queue: its pointers (v_w allocates here, v_r is the walk's), a
//               ready level per slot (v_rdy), a memory write port for a slot's fields (vq_we, the slot vq_wa, the fields
//               vq_w*: the fields live with the walk) and the returns into a slot (the strobes rt_hdr / rt_z, the slot
//               rt_slot; the data is rd_data);
//   ar_out      the burst FIFO's write port (the strobe bq_we, the address bq_w; the data is rd_data, the memory is the
//               output's) and its read pointer bq_r back (a level).
`default_nettype none
module ar_fetch import ar_pkg::*; #(
    parameter int NL = 4, BANDW = 10, IDX_W = 20, PTR_W = 23, COUNT_W = 16,
    parameter int BAND8_MAXW = 1024,             // targets up to this wide: 8-line bands (board B's b_render BAND8_MAXW)
    parameter [28:0] REC_BASE = 29'h1000000, BINLIST_BASE = 29'h1800000,
    parameter [28:0] REC_BANK_W = 29'h2000000, POOL_W = 29'h800000   // bank 1's records / bin lists follow bank 0's
)(
    input  wire        clk, rst,
    input  wire        go,                       // start a frame (the bins are complete)
    input  wire        go_bank,                  // the record / bin-list bank of that frame
    input  wire        abort,                    // give the frame up for good: idle, the reads in flight dropped as they return
    input  wire [11:0] scr_w, scr_h,             // with go: the render target (pixels)
    // with go: bands with an empty bin list that the frame's clear does not reach are not walked (skip); the clear reaches a
    // band when it writes something B keeps in its DDR (cl_any: colour with a non-zero mask, or depth / stencil into a
    // depth-stencil image) in one of its rows — every row, or with cl_sc the rows cl_y0 <= y < cl_y1 of its scissor box
    input  wire        skip,
    input  wire        cl_any, cl_sc,
    input  wire signed [12:0] cl_y0, cl_y1,
    output reg  [31:0] c_bskip,                  // bands not walked, cumulative
    // bin heads (tri_binner's query port: q_* valid the cycle after q_band)
    output reg         q_bank,
    output reg  [BANDW-1:0] q_band,
    input  wire [PTR_W-1:0] q_head,
    input  wire [COUNT_W-1:0] q_count,
    // DDR read port (mem_arb)
    output reg         r_en,
    output reg  [28:0] r_addr,
    input  wire        r_rdy, r_valid,
    input  wire [255:0] rd_data,
    // the walk: a go that waits, the frame ended early; the fetcher is idle, a frame may start (idle and no read in flight)
    input  wire        go_pend,
    input  wire        f_stop,
    output wire        f_idle, f_start_ok,
    // the visit queue: the pointers, a slot's ready level, the write port of a slot's fields, the returns into a slot
    output reg  [4:0]  v_w,
    input  wire [4:0]  v_r,
    output reg  [VQ-1:0] v_rdy,
    output reg         vq_we,
    output wire [3:0]  vq_wa,
    output reg  [1:0]  vq_wkind,                 // V_BAND: band, next band; V_PRIM: first, tid; V_END: nothing else
    output wire [BANDW-1:0] vq_wband, vq_wnb,
    output wire        vq_wnv, vq_wfirst,
    output wire [IDX_W-1:0] vq_wtid,
    output wire        rt_hdr, rt_z,
    output wire [3:0]  rt_slot,
    // the burst FIFO: its write port, the output's read pointer
    output wire        bq_we,
    output reg  [5:0]  bq_w,
    input  wire [5:0]  bq_r
);
    // the part's own reset register: one cycle behind the input
    reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;

    // F_SCAN asks the bin heads band by band (one query a cycle, the answer two cycles later) for the next band to walk:
    // first the frame's first, then, before a band's marker goes into the visit queue, the one after it (the marker
    // carries it, and its head and count are kept for when its turn comes)
    typedef enum logic [2:0] {F_IDLE, F_SCAN, F_MARK, F_ENT, F_TRI, F_END} fs_t;
    fs_t fs;
    wire [28:0] rec_base = REC_BASE + (q_bank ? REC_BANK_W : 29'd0), pool_base = BINLIST_BASE + (q_bank ? POOL_W : 29'd0);
    // the band height: 8 rows up to BAND8_MAXW = 1024 wide — board
    // B's rule (b_render BAND8_MAXW: its band buffer's 4 096 cells), a_setup bins with it
    // The frame's target is latched with `go`. VS_STATE waits for nothing (the DRAW snapshots it), so the next pass's
    // state can arrive while this frame is still being walked: read live, scr_w / scr_h would change the band height,
    // the band count and the clamps under the walk whenever the two passes' targets differ in size
    // (a render-to-texture pass followed by the screen's). `go` is the FLUSH's own pulse, so the registers then hold the
    // size of the frame being flushed; the part uses them from the next cycle on (every part of a_render keeps its own
    // copy of what it needs of the frame).
    reg  [11:0] f_w, f_h;
    reg         f_skip, f_clany, f_clsc; reg signed [12:0] f_cly0, f_cly1;
    always @(posedge clk) if (go) begin
        f_w <= scr_w; f_h <= scr_h;
        f_skip <= skip; f_clany <= cl_any; f_clsc <= cl_sc; f_cly0 <= cl_y0; f_cly1 <= cl_y1;
    end
    wire        nl8  = (f_w <= 12'(BAND8_MAXW));
    wire [3:0]  nl   = nl8 ? 4'd8 : 4'(NL);
    wire [1:0]  nlsh = nl8 ? 2'd3 : 2'd2;        // log2 nl
    wire [BANDW-1:0] nbands = BANDW'((f_h + 12'(nl) - 12'd1) >> nlsh);
    reg  [BANDW-1:0] fband;                        // the band the fetcher walks
    reg  [PTR_W-1:0] f_head; reg [COUNT_W-1:0] f_count;   // its bin list (head, entries)
    reg              nx_v; reg [BANDW-1:0] nx_band; reg [PTR_W-1:0] nx_head; reg [COUNT_W-1:0] nx_count;   // the band after it
    // the scan: sq = the next band to ask about, s1 / s2 = the queries in flight (s2 meets the binner's answer), whether the
    // clear reaches the band (s1_t / s2_t, formed a stage early); sc_first: the scan looks for the frame's first band
    reg  [BANDW-1:0] sq, s1_b, s2_b; reg s1_v, s2_v, s1_t, s2_t, sc_first;
    reg  sk_q;                                     // the band in s2 was left out the cycle before (counted now)
    wire signed [13:0] s_y0 = $signed({2'b00, 12'(sq) << nlsh});
    wire signed [13:0] s_y1 = s_y0 + $signed({10'd0, nl});
    wire signed [13:0] c_y0 = $signed({f_cly0[12], f_cly0}), c_y1 = $signed({f_cly1[12], f_cly1});
    wire        s_t  = f_clany && (!f_clsc || (s_y0 < c_y1 && s_y1 > c_y0));
    wire        s2_walk = !f_skip || (q_count != '0) || s2_t;   // the band in s2 is walked
    wire        s_more  = (sq != nbands);                      // a band left to ask about
    reg  [COUNT_W-1:0] n_left;                     // the band's entries not yet issued
    reg  [COUNT_W-1:0] l_left;                     // the band's list lines not yet requested
    reg  [IDX_W-1:0] ftid;
    reg  [3:0]  fbi, fnb;                          // TRI bursts: the next to issue, the count (every visit)
    reg  [3:0]  fslot;                             // the visit slot of the entry whose bursts are issued
    // the band's list lines: a FIFO of two (the line being issued from + the next); one line request pending at a time
    (* ram_style = "distributed" *) reg [255:0] ln [0:1];
    reg  [1:0]  ln_w, ln_r; reg [1:0] lane;        // lines landed, consumed; the next entry's lane in the head line
    reg         lq_v; reg [PTR_W-1:0] lq_ptr;      // a line to request (its first entry), known
    reg         lq_fly;                            // a requested line not landed yet
    wire [1:0]  ln_cnt = ln_w - ln_r;
    wire [63:0] ent_cur = ln[ln_r[0]][lane*64 +: 64];   // {flags {first, 0, TRI bursts}, next, {draw id, tri id}}
    // reads in flight: their kinds (and a header's / the depth-bound burst's visit slot) in issue order (the arbiter returns
    // them in order), the count. K_TRIZ = the TRI burst that holds the depth-bound words (the record's burst 3: words 24..31)
    localparam [1:0] K_ENT = 2'd0, K_HDR = 2'd1, K_TRI = 2'd2, K_TRIZ = 2'd3;
    reg  [5:0]  kq [0:31]; reg [5:0] kq_w, kq_r;  // {slot[3:0], kind[1:0]}
    wire [5:0]  outstanding = kq_w - kq_r;
    reg  [5:0]  r_kind;                            // of the request on r_en / r_addr
    wire        r_acc = r_en && r_rdy;
    wire        can_issue = (!r_en || r_rdy) && (outstanding < 6'd30);   // a new request may be presented next cycle
    reg         fetch_on;                          // returns are taken (cleared by an abort: stale returns are dropped)
    wire [5:0]  kq_h = kq[kq_r[4:0]];
    assign      rt_hdr = r_valid && fetch_on && (kq_h[1:0] == K_HDR);    // a header return: into its visit slot
    wire        rt_ent = r_valid && fetch_on && (kq_h[1:0] == K_ENT);    // a list line return
    assign      rt_z   = r_valid && fetch_on && (kq_h[1:0] == K_TRIZ);   // the depth-bound burst: its words into the slot, the visit ready
    assign      rt_slot = kq_h[5:2];
    wire        line_go = lq_v && !lq_fly && (ln_cnt != 2'd2) && can_issue;   // the line request goes before any other
    // the burst FIFO (TRI bursts, in visit order): 32 lines (every visit carries its bursts: 4 to 6 a visit, so 32
    // keeps about 6 visits of look-ahead); `bres` = slots reserved for bursts issued, not landed. The output owns the
    // memory and the read side: it streams a visit's bursts as the TRI item or drops them.
    reg  [5:0]  bres;
    wire [5:0]  bq_cnt = bq_w - bq_r;
    wire [6:0]  bq_free = 7'd32 - 7'(bq_cnt) - 7'(bres);
    // the reservation changes in ONE assignment: a burst landing (- 1) and a new item's bursts reserved (+ nb) can meet in a
    // cycle, reads overlap (two assignments would lose the decrement: bres would grow, bq_free wrap, bursts be overwritten)
    wire        tri_rt  = r_valid && fetch_on && kq_h[1];                                                // a TRI burst lands
    // F_TRI's first issue (= ... && can_issue && !line_go): every term but the arbiter's r_rdy is a register, and
    // r_rdy only selects between the two finished sums of the reservation
    wire        rsv_p   = (fs == F_TRI) && (fbi == 4'd1) && !(bq_free < 7'(fnb)) && (outstanding < 6'd30) &&
                          !(lq_v && !lq_fly && (ln_cnt != 2'd2));
    wire        tri_rsv = rsv_p && (!r_en || r_rdy);
    wire [5:0]  bres_n0 = bres - 6'(tri_rt), bres_n1 = bres - 6'(tri_rt) + 6'(fnb);
    assign      bq_we = !rst_q && tri_rt;
    // the visit FIFO (16 deep): {kind, band, first, tid}, the header and the depth-bound words (written when their reads
    // return; the visit is ready, v_rdy, when the depth-bound burst has landed — after its header: in order)
    wire        v_full = (v_w - v_r) == 5'(VQ);
    // the write port of a slot's fields: the branches of the fetcher below that allocate the slot v_w — a band's marker,
    // an entry's primitive, the frame's end
    always @* begin
        vq_we = 1'b0; vq_wkind = V_BAND;
        if (!rst_q && !(abort || f_stop)) case (fs)
            F_MARK: if (!v_full) begin vq_we = 1'b1; vq_wkind = V_BAND; end
            F_END:  if (!v_full) begin vq_we = 1'b1; vq_wkind = V_END; end
            F_ENT:  if (n_left != '0 && ln_cnt != 2'd0 && !v_full && can_issue && !line_go) begin vq_we = 1'b1; vq_wkind = V_PRIM; end
            default: ;
        endcase
    end
    assign vq_wa = v_w[3:0];
    assign vq_wband = fband; assign vq_wnb = nx_band; assign vq_wnv = nx_v;
    assign vq_wfirst = ent_cur[63]; assign vq_wtid = ent_cur[IDX_W-1:0];
    always @(posedge clk) begin
        if (rt_ent) ln[ln_w[0]] <= rd_data;
    end
    assign f_idle = (fs == F_IDLE);
    assign f_start_ok = (fs == F_IDLE) && outstanding == 6'd0 && !r_en;

    // ================================================================ the fetcher and the read returns
    always @(posedge clk) begin
        if (r_acc) begin r_en <= 1'b0; kq[kq_w[4:0]] <= r_kind; kq_w <= kq_w + 6'd1; end
        if (rst_q) begin
            fs <= F_IDLE; r_en <= 1'b0; kq_w <= 6'd0; kq_r <= 6'd0; fetch_on <= 1'b0; lq_v <= 1'b0; lq_fly <= 1'b0;
            ln_w <= 2'd0; ln_r <= 2'd0; bq_w <= 6'd0; bres <= 6'd0; v_w <= 5'd0; v_rdy <= '0; q_band <= '0; q_bank <= 1'b0;
            s1_v <= 1'b0; s2_v <= 1'b0; c_bskip <= 0; sk_q <= 1'b0;
        end else begin
            sk_q <= 1'b0;
            if (sk_q) c_bskip <= c_bskip + 1;
            // the returns, in issue order (dropped after an abort: stale). A header lands in its visit slot (rt_hdr: the
            // walk's write), the depth-bound burst too and makes the visit ready, a line in the line FIFO; a line's last
            // entry points at the band's next line
            if (r_valid) begin
                kq_r <= kq_r + 6'd1;
                if (rt_z) v_rdy[kq_h[5:2]] <= 1'b1;
                if (rt_ent) begin
                    ln_w <= ln_w + 2'd1; lq_fly <= 1'b0;
                    if (l_left != '0) begin lq_v <= 1'b1; lq_ptr <= rd_data[224 +: PTR_W]; l_left <= l_left - 1'b1; end
                end
                if (tri_rt) bq_w <= bq_w + 6'd1;                // (the burst's write: bq_we)
            end
            bres <= tri_rsv ? bres_n1 : bres_n0;               // (the resets below win)
            if (abort || f_stop) begin                         // stale returns drain into nothing; no new reads until they have
                fs <= F_IDLE; fetch_on <= 1'b0; r_en <= 1'b0; bq_w <= 6'd0; bres <= 6'd0; v_w <= 5'd0; v_rdy <= '0;
                lq_v <= 1'b0; lq_fly <= 1'b0; ln_w <= 2'd0; ln_r <= 2'd0; s1_v <= 1'b0; s2_v <= 1'b0;
            end else begin
              // a band's next list line: requested as soon as its pointer is known and the FIFO has a place for it
              if (line_go) begin
                  r_en <= 1'b1; r_addr <= pool_base + {lq_ptr[PTR_W-1:2], 3'b000}; r_kind <= {4'd0, K_ENT}; lq_v <= 1'b0; lq_fly <= 1'b1;
              end
              case (fs)
                F_IDLE: if ((go || go_pend) && outstanding == 6'd0 && !r_en) begin
                            fetch_on <= 1'b1; q_bank <= go_bank; ln_w <= 2'd0; ln_r <= 2'd0; lq_v <= 1'b0; lq_fly <= 1'b0;
                            bq_w <= 6'd0; bres <= 6'd0; v_w <= 5'd0; v_rdy <= '0;
                            sq <= '0; s1_v <= 1'b0; s2_v <= 1'b0; sc_first <= 1'b1; fs <= F_SCAN;
                        end
                // the next band to walk: a query a cycle (the binner registers heads[q_band] at the next edge, s2 meets it);
                // the first band in s2 that is walked ends the scan (the query behind it is dropped), so does the last answer
                // with none. The first band found starts the scan for the one after it
                F_SCAN: begin
                            s1_v <= s_more; s1_b <= sq; s1_t <= s_t;
                            if (s_more) begin q_band <= sq; sq <= sq + 1'b1; end
                            s2_v <= s1_v; s2_b <= s1_b; s2_t <= s1_t;
                            sk_q <= s2_v && !s2_walk;
                            if ((s2_v && s2_walk) || (!s_more && !s1_v && !s2_v)) begin
                                s1_v <= 1'b0; s2_v <= 1'b0;
                                if (sc_first) begin
                                    if (s2_v) begin fband <= s2_b; f_head <= q_head; f_count <= q_count; sq <= s2_b + 1'b1; sc_first <= 1'b0; end
                                    else fs <= F_END;                        // no band to walk
                                end else begin
                                    nx_v <= s2_v; nx_band <= s2_b; nx_head <= q_head; nx_count <= q_count; fs <= F_MARK;
                                end
                            end
                        end
                // a band: its marker (ready at once, with the next band), then its list (a band's lines hold 4 entries each)
                F_MARK: if (!v_full) begin                      // (the marker's fields: the write port above)
                            v_rdy[v_w[3:0]] <= 1'b1; v_w <= v_w + 5'd1;
                            n_left <= f_count; lane <= 2'd0;
                            if (f_count != '0) begin lq_v <= 1'b1; lq_ptr <= f_head; l_left <= COUNT_W'((f_count - 1'b1) >> 2); end
                            fs <= F_ENT;
                        end
                F_END:  if (!v_full) begin v_rdy[v_w[3:0]] <= 1'b1; v_w <= v_w + 5'd1; fs <= F_IDLE; end
                // an entry: its header read, its visit queued (not ready: the header and the depth-bound words land later),
                // its TRI bursts next — in every band (B does not re-read a revisited triangle's record from its DDR: A sends
                // the TRI item again). The line goes when its last entry has been taken. After the band's last entry, the next
                // band (its head and count found by the scan) and the scan for the one after it
                F_ENT:  if (n_left == '0) begin
                            if (nx_v) begin fband <= nx_band; f_head <= nx_head; f_count <= nx_count; sq <= nx_band + 1'b1; fs <= F_SCAN; end
                            else fs <= F_END;
                        end
                        else if (ln_cnt != 2'd0 && !v_full && can_issue && !line_go) begin
                            r_en <= 1'b1; r_addr <= rec_base + {ent_cur[IDX_W-1:0], 7'd0}; r_kind <= {v_w[3:0], K_HDR};
                            v_rdy[v_w[3:0]] <= 1'b0; v_w <= v_w + 5'd1; fslot <= v_w[3:0];   // (the visit's fields: the write port above)
                            ftid <= ent_cur[IDX_W-1:0]; fnb <= ent_cur[59:56]; fbi <= 4'd1;
                            n_left <= n_left - 1'b1;
                            if (lane == 2'd3 || n_left == COUNT_W'(1)) begin ln_r <= ln_r + 2'd1; lane <= 2'd0; end
                            else lane <= lane + 2'd1;
                            fs <= F_TRI;
                        end
                // the record's TRI bursts back to back, once the burst FIFO has room for all of them; burst 3 also carries
                // the depth-bound words into the visit's slot
                F_TRI:  if (fbi == 4'd1 && bq_free < 7'(fnb)) ;             // wait for room
                        else if (can_issue && !line_go) begin
                            r_en <= 1'b1; r_addr <= rec_base + {ftid, 7'd0} + {fbi, 3'd0};
                            r_kind <= (fbi == 4'd3) ? {fslot, K_TRIZ} : {4'd0, K_TRI};
                            fbi <= fbi + 4'd1;              // (the reservation at fbi == 1: tri_rsv above)
                            if (fbi == fnb) fs <= F_ENT;
                        end
                default: fs <= F_IDLE;
              endcase
            end
        end
    end
    // synthesis translate_off
    always @(posedge clk) if (!rst_q && rt_hdr && v_rdy[kq_h[5:2]]) $fatal(1, "ar_fetch: a header returned into a ready visit slot");
    always @(posedge clk) if (!rst_q && rt_z && v_rdy[kq_h[5:2]]) $fatal(1, "ar_fetch: depth-bound words returned into a ready visit slot");
    always @(posedge clk) if (!rst_q && rt_ent && ln_cnt == 2'd2) $fatal(1, "ar_fetch: a list line returned into a full line FIFO");
    // (while the fetcher runs: a soft abort stops it and resets the write side at once, the output resets its read side with
    // the next frame's start, and the count means nothing in between)
    always @(posedge clk) if (!rst_q && fetch_on && 7'(bq_cnt) + 7'(bres) > 7'd32) $fatal(1, "ar_fetch: TRI bursts landed and reserved beyond the burst FIFO");
    always @(posedge clk) if (!rst_q && fs == F_ENT && n_left != '0 && ln_cnt != 2'd0 && !v_full && can_issue && !line_go && ent_cur[59:56] < 4'd3)
        $fatal(1, "ar_fetch: an entry with %0d TRI bursts (the depth-bound words are in burst 3)", ent_cur[59:56]);
    // the write port restates the branches that allocate a visit: its strobe fires exactly when v_w advances
    reg [4:0] vw_q; reg vq_q, vq_live;
    always @(posedge clk) begin
        vw_q <= v_w; vq_q <= vq_we; vq_live <= !rst_q && !(abort || f_stop) && fs != F_IDLE;
        if (!rst_q && vq_q != (vq_live && v_w == vw_q + 5'd1)) $fatal(1, "ar_fetch: the visit queue's write strobe and v_w disagree");
    end
    // synthesis translate_on
    wire _unused = &{1'b0, ent_cur[55:32], ent_cur[62:60]};
endmodule
`default_nettype wire
