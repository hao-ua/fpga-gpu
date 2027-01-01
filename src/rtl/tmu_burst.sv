// tmu_burst — the texture unit's burst buffer (a part of a back half, tmu_back): the T4 -> A FIFO behind the tap
// part, the A stage (BE burst entries, their tags and reference counts, one allocation and one cache lookup per
// cycle), the job FIFO, the burst buffer's memory and the first two filter stages: FL0 takes a job whose bursts have
// landed and reads its four entries, FL1 picks the taps' words, decodes them into 8-bit channels and forms the taps'
// weights. The filter part (tmu_filter) takes FL1's result. The bursts come from the cache part (tmu_cache): one
// lookup per allocated entry, the data back in lookup order.
`default_nettype none
module tmu_burst #(
    parameter bit BM_LUT = 1'b0,              // the burst buffer in LUT RAM (≈ 0.7 k LUT) instead of 16 RAMB36
    parameter int BE     = 16                 // burst entries: 16, or 8 (a job names up to 4; the A stage's tag
                                              // compares, reference counts and free search are per entry)
)(
    input  wire        clk, rst,
    input  wire        cache_inval,
    // the tap part: T4's job (taken into the T4 -> A FIFO when t_en); t_en = the FIFO has room
    output wire        t_en,
    input  wire        t4_v,
    input  wire [4*29-1:0] t4_words,
    input  wire [3:0]  t4_half,
    input  wire [41:0] t4_fr,                // {a b, level weight, LINEAR, b, a}
    input  wire [1:0]  t4_p, t4_fmt,
    input  wire        t4_first, t4_last, t4_lastpix, t4_inc, t4_cl,
    // the cache part: a lookup per missing burst (valid / ready, the burst = word address >> 3); the results come
    // back in lookup order, lu_done a strobe with the burst's data
    output wire        lu_valid,
    output wire [25:0] lu_burst,
    output wire [17:0] lu_next,              // the DDR bank and row (burst[24:7]) of the lookup queued behind that one,
    output wire        lu_more,              // and whether there is one (the cache part's turn between back halves)
    input  wire        lu_ready, lu_done,
    input  wire [255:0] lu_data,
    // results in request order across back halves: res_go (a level) = this back half's next result is the next one
    // in request order; res_pop (a strobe) = the job that completes it leaves the job FIFO
    input  wire        res_go,
    output wire        res_pop,
    // FL1: the job's four texels (tap k's channels {A, B, G, R}, 8 bits each, at [k*32 +: 32]) and weights (25 bits
    // each), its pixel, format and flags
    output reg         fl1_v,
    output wire [4*32-1:0] fl1_cs,
    output wire [4*25-1:0] fl1_ws,
    output reg  [1:0]  fl1_p, fl1_fmt,
    output reg         fl1_first, fl1_last, fl1_lastpix, fl1_inc,
    // the A stage's head job cannot go on this cycle (profile count); the filter's head job waits for its data
    output wire        a_stall, fl_wait,
    output wire        busy                              // a job is in the A stage, the job FIFO or FL0-FL1
);
    // the part's own reset register: one cycle behind the input (kept: not merged with the other parts')
    (* keep = "true", max_fanout = 64 *) reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;
    genvar gp;
    wire [28:0] t4_word [0:3];
    generate for (gp = 0; gp < 4; gp++) begin : TW assign t4_word[gp] = t4_words[gp*29 +: 29]; end endgenerate
    localparam int EW = $clog2(BE);                           // an entry's index

    // ================================================================ A: burst buffer (BE entries)
    // A job's 4 taps must each name an entry holding (or about to hold) its burst. Missing bursts are allocated one
    // per cycle (round robin, only an entry no pending job references) and looked up in the cache, whose results
    // arrive in lookup order and fill the entries in allocation order. Jobs come from a 4-deep FIFO behind T4 (with
    // the pairwise "same burst" bits of their taps); the reference count of a pushed job lands one cycle later
    // (pend: those entries cannot be reallocated meanwhile).
    // T4 -> A: the tap pipeline advances on the FIFO's registered count (no combinational stall path)
    reg [2:0] ta_n;
    assign t_en = (ta_n < 3'd4);
    reg [28:0] ta_word [0:3][0:3]; reg [3:0] ta_half [0:3]; reg [41:0] ta_fr [0:3]; reg [5:0] ta_eq [0:3];
    reg [1:0] ta_p [0:3], ta_fmt [0:3]; reg ta_first [0:3], ta_last [0:3], ta_lastpix [0:3], ta_inc [0:3], ta_cl [0:3];
    reg [1:0] ta_h, ta_t;
    wire ta_push = t_en & t4_v;
    wire hv = (ta_n != 3'd0);                                 // a job at the head
    wire [1:0] hh = ta_h;
    reg [25:0] bt_tag [0:BE-1]; reg [BE-1:0] bt_v, bd_v; reg [5:0] bt_ref [0:BE-1]; reg [EW-1:0] bt_ap;   // bt_ref <= JF + 1
    // the head job's burst addresses, same-burst bits and increment flag, REGISTERED (it cuts the loop ta_h -> the head
    // mux -> 16 tag compares -> the fast-path check -> a_push -> ta_h): with a push the next head is entry ta_h + 1, or
    // the job entering this cycle when the FIFO holds no other behind the head; without one the head stays, and an
    // empty FIFO takes the job entering
    wire [5:0] t4_eq ={t4_word[2][28:3] == t4_word[3][28:3], t4_word[1][28:3] == t4_word[3][28:3],
                        t4_word[1][28:3] == t4_word[2][28:3], t4_word[0][28:3] == t4_word[3][28:3],
                        t4_word[0][28:3] == t4_word[2][28:3], t4_word[0][28:3] == t4_word[1][28:3]};
    wire a_push;
    // one candidate for the next head (cw, cw_eq, cw_inc), formed from registers: T4's job while the FIFO holds fewer than
    // two jobs (cw_t4, a register of ta_n's next value), entry ta_h + 1 otherwise. (With one job a push empties the FIFO
    // unless T4's enters, and entry ta_h + 1 holds none then; with two or more T4's is never next.) The head registers
    // load it with a push or while the FIFO is empty and hold otherwise: a_push — the end of the 16-tag compare /
    // fast-path chain — is their enable. What they load when no job is left is not used (hv = 0).
    wire [1:0] hn1 = ta_h + 2'd1;
    reg  cw_t4;
    wire hd_ld = a_push | ~hv;
    wire [25:0] cw [0:3];
    generate for (gp = 0; gp < 4; gp++) begin : HMCW
        assign cw[gp] = cw_t4 ? t4_word[gp][28:3] : ta_word[hn1][gp][28:3];
    end endgenerate
    wire [5:0] cw_eq  = cw_t4 ? t4_eq  : ta_eq[hn1];
    wire       cw_inc = cw_t4 ? t4_inc : ta_inc[hn1];
    reg [25:0] hb_q [0:3]; reg [5:0] heq_q; reg hinc_q;
    always @(posedge clk) if (hd_ld) begin
        for (int k = 0; k < 4; k++) hb_q[k] <= cw[k];
        heq_q <= cw_eq; hinc_q <= cw_inc;
    end
    wire [25:0] a_b [0:3];
    generate for (gp = 0; gp < 4; gp++) begin : AB assign a_b[gp] = hb_q[gp]; end endgenerate
    // the tag write buffered one cycle (the head's bursts -> the compares -> the first missing tap -> the tag mux ->
    // the 16 x 26 tag flops' data and enables is too long for one cycle at 120 MHz): the
    // allocation registers {entry, tag} (bwt_*), the tag array takes them next cycle; meanwhile the compares see the new
    // entry through the bypass and ignore its stale stored tag
    reg bwt_v; reg [EW-1:0] bwt_e; reg [25:0] bwt_tag;
    // ---- the head's match matrix, a REGISTER ----
    // hm[k][e]: the head's tap k names the burst entry e holds — its stored tag, or for the entry whose tag write is
    // buffered (bwt_*) the buffered tag (one-hot: the tags are unique). As 64 tag compares on hb_q it would sit
    // INSIDE the A stage's one-cycle decision loop (hb_q -> the compares -> a_one / a_fast -> a_push -> the next-head mux:
    // 12 levels). Instead the next head's matrix
    // is formed a cycle ahead from registers, and a_push / a_alloc only pick and mask at the end (the update below a_push):
    //   the head staying (no push): its own matrix with the entries' valid bits applied;
    //   a new job (the candidate cw, after a push or into an empty FIFO): its bursts against the entries' tags as they
    //   stand (bt_tag, or bwt_tag for the buffered entry) and valid bits (pm);
    //   either way entry al_e's column, when it is allocated this cycle, from the allocated burst hb_q[a_mk] — staying: the
    //   head's same-burst bits; a new job: its taps against all four head bursts, compared ahead (xm) — which is
    //   next cycle's buffered write; a reset / invalidate leaves only that column (as bwt_v <= a_alloc & ~rst_q does).
    // Exact: the same matches as the compares on hb_q (simulation check below). There is one candidate a cycle (cw),
    // so one bank of 64 tag compares.
    reg [BE-1:0] hm [0:3];
    reg [3:0] a_hit; reg [EW-1:0] a_e [0:3];
    always @* begin
        for (int k = 0; k < 4; k++) begin
            a_hit[k] = |hm[k]; a_e[k] = '0;
            for (int e = 0; e < BE; e++) if (hm[k][e]) a_e[k] = a_e[k] | EW'(e);   // one-hot -> its index
        end
    end
    reg [BE-1:0] pm [0:3];                                    // the candidate's matches against the entries as they stand
    reg [3:0]  xm [0:3];                                      // xm[k][j]: its tap k's burst = the head's tap j's
    always @* begin
        for (int k = 0; k < 4; k++) begin
            for (int e = 0; e < BE; e++)
                pm[k][e] = bt_v[e] && ((bwt_v && bwt_e == EW'(e)) ? (bwt_tag == cw[k]) : (bt_tag[e] == cw[k]));
            for (int j = 0; j < 4; j++) xm[k][j] = (hb_q[j] == cw[k]);
        end
    end
    wire h_inc = hinc_q;
    wire a_need = hv & ~h_inc & ~&a_hit;                      // a burst still missing
    wire [1:0] a_mk = ~a_hit[0] ? 2'd0 : ~a_hit[1] ? 2'd1 : ~a_hit[2] ? 2'd2 : 2'd3;   // first missing tap
    function automatic same(input [5:0] eq, input [1:0] a, input [1:0] b);   // taps a, b hit the same burst
        case ({a, b})
            4'b0000, 4'b0101, 4'b1010, 4'b1111: same = 1'b1;
            4'b0001, 4'b0100: same = eq[0];  4'b0010, 4'b1000: same = eq[1];  4'b0011, 4'b1100: same = eq[2];
            4'b0110, 4'b1001: same = eq[3];  4'b0111, 4'b1101: same = eq[4];  default: same = eq[5];
        endcase
    endfunction
    reg [EW:0] lq_n;                                          // lookups queued, not yet accepted by the cache
    reg       lq_room;                                        // lq_n < BE, a register of its next value (keeps the
                                                              // compare's carry chain out of the A stage's decision loop)
    reg [25:0] lq_b [0:BE-1]; reg [EW-1:0] lq_h, lq_t;
    // last cycle's pushed job's entries, one bit per entry, REGISTERED: the free-entry search starts from flops, not
    // from a push flag and four compares of the pushed job's entries
    reg [BE-1:0] pend;
    // an entry may be reused when no queued job references it and its last fill has landed (a pending fill would
    // otherwise arrive under the new tag). The victim is the first such entry at or after bt_ap (ring order, so the
    // oldest free one), not entry bt_ap itself: waiting on bt_ap would block a miss-heavy frame's allocation with
    // free entries elsewhere — an entry stays referenced as long as later jobs keep hitting it
    // (bz[e]: entry e's reference count is zero — a REGISTER written with the count, so the search starts behind
    // flops and not behind 16 six-bit compares)
    reg  [BE-1:0] bz;
    wire [BE-1:0] bt_free = bz & ~pend & (bd_v | ~bt_v);
    // The first and the second free entry in ring order from bt_ap, as ENTRY NUMBERS (a rotate by bt_ap in front of
    // a first-one search and an add of bt_ap behind it would be five more logic levels): the free entries at or after
    // bt_ap come first (fr_h; ap_m[e] = "e >= bt_ap", a register written with bt_ap), then those before it (fr_l),
    // each group lowest number first. Each group's first and second set bit are found over nibbles: a nibble's own
    // first / second bit and "one set" / "two set" in one LUT level, the nibble that holds the group's first / second
    // in the next. No free entry (or no second one): the number is bt_ap.
    reg  [BE-1:0] ap_m;
    wire [BE-1:0] fr_h = bt_free & ap_m, fr_l = bt_free & ~ap_m;
    localparam int NQ = BE / 4;                               // nibbles
    // {two set, one set, the second set bit's number, the first set bit's number} of a nibble
    function automatic [5:0] nib(input [3:0] q);
        reg [1:0] f1, f2; reg a1, a2;
        f1 = q[0] ? 2'd0 : q[1] ? 2'd1 : q[2] ? 2'd2 : 2'd3;
        a1 = |q;
        case (q)
            4'b0011, 4'b0111, 4'b1011, 4'b1111: f2 = 2'd1;
            4'b0101, 4'b0110, 4'b1101, 4'b1110: f2 = 2'd2;
            default:                            f2 = 2'd3;
        endcase
        a2 = (q != 4'b0000) && (q != 4'b0001) && (q != 4'b0010) && (q != 4'b0100) && (q != 4'b1000);
        nib = {a2, a1, f2, f1};
    endfunction
    // {two set, one set, the second set bit's number, the first set bit's number} of a BE-bit group
    function automatic [2*EW+1:0] grp(input [BE-1:0] x);
        reg [5:0] n [0:NQ-1];
        reg [EW-1:0] i1, i2; reg v1, v2;
        reg none, one;                                        // among the nibbles below: none set; one bit set in all
        for (int j = 0; j < NQ; j++) n[j] = nib(x[4*j +: 4]);
        i1 = '0; i2 = '0; v1 = 1'b0; v2 = 1'b0; none = 1'b1; one = 1'b0;
        for (int j = 0; j < NQ; j++) begin
            // the group's first is in nibble j: none set below it; its second: none below and two here, or exactly
            // one bit below and one here (then this nibble's first)
            if (none & n[j][4]) i1 = i1 | EW'(4*j + n[j][1:0]);
            if (none & n[j][5]) i2 = i2 | EW'(4*j + n[j][3:2]);
            if (one  & n[j][4]) i2 = i2 | EW'(4*j + n[j][1:0]);
            v1 = v1 | n[j][4];
            v2 = v2 | (none & n[j][5]) | (one & n[j][4]);
            one  = (none & n[j][4] & ~n[j][5]) | (one & ~n[j][4]);
            none = none & ~n[j][4];
        end
        grp = {v2, v1, i2, i1};
    endfunction
    wire [2*EW+1:0] g_h = grp(fr_h), g_l = grp(fr_l);
    wire          h_v1 = g_h[2*EW], h_v2 = g_h[2*EW+1], l_v1 = g_l[2*EW], l_v2 = g_l[2*EW+1];
    wire [EW-1:0] h_i1 = g_h[EW-1:0], h_i2 = g_h[2*EW-1:EW], l_i1 = g_l[EW-1:0], l_i2 = g_l[2*EW-1:EW];
    // the first free entry: the first group's first, else the second group's; the one after it: the first group's
    // second, else (one in the first group) the second group's first, else (none there) the second group's second
    wire          ff_v  = h_v1 | l_v1;
    wire [EW-1:0] ff_e  = h_v1 ? h_i1 : l_v1 ? l_i1 : bt_ap;
    wire          ff2_v = h_v2 | (h_v1 ? l_v1 : l_v2);
    wire [EW-1:0] ff2_e = h_v2 ? h_i2 : h_v1 ? (l_v1 ? l_i1 : bt_ap) : (l_v2 ? l_i2 : bt_ap);
    // the victim is chosen a cycle AHEAD (bt_v / pend -> bt_free -> the first-one search -> al_e -> the
    // fast-path check -> a_push -> the head registers is too long for one cycle at 120 MHz):
    // the first and the second free entry from bt_ap are found this cycle and registered; next cycle's
    // candidate is the first (no allocation now) or the second (one now), and it is used if it is still free — an entry
    // can only have stopped being free through pend (a hit of the job pushed now), then the allocation waits a cycle
    reg  [EW-1:0] al_e; reg alc_v;                            // the entry allocated this cycle (if a_alloc)
    wire a_alloc = a_need & alc_v & bt_free[al_e] & lq_room;
    always @(posedge clk) begin
        if (rst_q) begin alc_v <= 1'b0; al_e <= '0; end
        else begin alc_v <= a_alloc ? ff2_v : ff_v; al_e <= a_alloc ? ff2_e : ff_e; end
    end
    // synthesis translate_off
    // the search equals a rotate of the free bits by bt_ap, a first-one / second-one search and an add of bt_ap; the
    // registers bz and ap_m equal what they stand for
    always @(posedge clk) if (!rst_q) begin : FFCHK
        reg [2*BE-1:0] rot; reg [EW-1:0] r1, r2; reg rv1, rv2;
        rot = {bt_free, bt_free} >> bt_ap;                    // bit 0 = entry bt_ap
        rv1 = 1'b0; r1 = '0;
        for (int e = BE - 1; e >= 0; e--) if (rot[e]) begin rv1 = 1'b1; r1 = EW'(e); end
        rv2 = 1'b0; r2 = '0;
        for (int e = BE - 1; e >= 0; e--) if (rot[e] && EW'(e) != r1) begin rv2 = 1'b1; r2 = EW'(e); end
        if (ff_v !== rv1 || ff_e !== EW'(bt_ap + r1))
            $fatal(1, "tmu_burst: the first free entry is %b %0d, the rotate search gives %b %0d", ff_v, ff_e, rv1, EW'(bt_ap + r1));
        if (ff2_v !== rv2 || ff2_e !== EW'(bt_ap + r2))
            $fatal(1, "tmu_burst: the second free entry is %b %0d, the rotate search gives %b %0d", ff2_v, ff2_e, rv2, EW'(bt_ap + r2));
        for (int e = 0; e < BE; e++) begin
            if (bz[e] !== (bt_ref[e] == 0)) $fatal(1, "tmu_burst: bz[%0d] is %b, the count is %0d", e, bz[e], bt_ref[e]);
            if (ap_m[e] !== (EW'(e) >= bt_ap)) $fatal(1, "tmu_burst: ap_m[%0d] is %b, bt_ap is %0d", e, ap_m[e], bt_ap);
        end
    end
    // synthesis translate_on
    // job FIFO to the filter (32: 16 fill up behind jobs waiting for DDR data)
    localparam int JF = 32, JFW = $clog2(JF);
    reg [JFW:0] jf_h, jf_t, jf_r;                             // jf_r: tail including the job being written (jw_v)
    wire [JFW-1:0] jt = jf_t[JFW-1:0];
    reg  jf_full;                                             // (jf_r - jf_h) >= JF, a register of its next value (keeps the
                                                              // 6-bit subtract and compare out of the A stage's decision loop)
    // fast path: the job lacks one burst only (every missing tap wants a_b[a_mk]) and no hit is on the entry being
    // reallocated -> allocate and push in the same cycle, the missing taps naming the new entry
    reg a_one;
    always @* begin                                           // a hit on the entry being reallocated: the raw match vector indexed
        a_one = 1'b1;                                         // by the registered al_e (no 16 : 1 encode then a 4-bit
        for (int k = 0; k < 4; k++)                           // compare, and no one-hot register: its decode is a long path)
            if (a_hit[k] ? hm[k][al_e] : ~same(heq_q, 2'(k), a_mk)) a_one = 1'b0;
    end
    wire a_fast = a_need & a_one & a_alloc & ~jf_full;
    reg [EW-1:0] a_ej [0:3];                                  // the pushed job's entries
    always @* for (int k = 0; k < 4; k++) a_ej[k] = a_hit[k] ? a_e[k] : al_e;
    assign a_push = hv & (~a_need | a_fast) & ~jf_full;
    assign a_stall = hv & ~a_push;
    // the next head's match matrix (see hm): the candidate's when the head registers load, else the staying head's;
    // entry al_e's column from this cycle's allocation
    wire hm_keep = ~(rst_q | cache_inval);
    always @(posedge clk) begin
        for (int k = 0; k < 4; k++) for (int e = 0; e < BE; e++) begin : HMU
            reg ac, n_st, n_new;
            ac    = a_alloc & ~rst_q & (al_e == EW'(e));          // entry e takes the burst hb_q[a_mk] now
            n_st  = ac ? same(heq_q, 2'(k), a_mk) : (hm_keep & bt_v[e] & hm[k][e]);
            n_new = ac ? xm[k][a_mk] : (hm_keep & pm[k][e]);
            hm[k][e] <= hd_ld ? n_new : n_st;
        end
    end
    // synthesis translate_off
    // the matrix equals the direct compares (the head's bursts against the tags, the buffered write bypassed)
    always @(posedge clk) if (!rst_q && hv) for (int k = 0; k < 4; k++) begin : HMCHK
        reg [BE-1:0] r;
        for (int e = 0; e < BE; e++)
            r[e] = (bwt_v && bwt_e == EW'(e)) ? (bwt_tag == hb_q[k]) : (bt_v[e] && bt_tag[e] == hb_q[k]);
        if (hm[k] !== r) $fatal(1, "tmu24: the head's match row %0d is %h, the compares give %h", k, hm[k], r);
        if (!$onehot0(hm[k])) $fatal(1, "tmu24: two entries hold tap %0d's burst (%h)", k, hm[k]);
    end
    // the head registers hold the FIFO's head entry
    always @(posedge clk) if (!rst_q && hv) begin
        for (int k = 0; k < 4; k++) if (hb_q[k] !== ta_word[ta_h][k][28:3])
            $fatal(1, "tmu_burst: the head register of tap %0d is %h, the FIFO's head %h", k, hb_q[k], ta_word[ta_h][k][28:3]);
        if (heq_q !== ta_eq[ta_h] || hinc_q !== ta_inc[ta_h]) $fatal(1, "tmu_burst: the head's flags differ from the FIFO's");
        if (cw_t4 !== (ta_n < 3'd2)) $fatal(1, "tmu_burst: cw_t4 is %b with %0d jobs", cw_t4, ta_n);
    end
    // synthesis translate_on
    // one packed LUTRAM word per job (one write at jt, one read at the head jh): {a b [15:0], cl, inc, lastpix, last,
    // first, fmt[1:0], p[1:0], fr[25:0], hf[3:0], l[3]..l[0] (3 bits each), e[3]..e[0] (4-bit fields)} = 83 bits. As
    // separate flop arrays the FIFO would be flops and read muxes: ≈ 1 k LUT more at 32 entries.
    (* ram_style = "distributed" *) reg [82:0] jf_q [0:JF-1];
    // the lookups queued for the cache part
    assign lu_valid = (lq_n != 0);
    assign lu_burst = lq_b[lq_h];
    // for the cache part's turn between back halves: the DDR bank and row of every queued lookup in a memory of
    // their own, read at the entry behind the head — the lookup that is the head once this one is taken (lq_h1 =
    // lq_h + 1, a pointer register of its own: the read is one level from a register, as the head's is)
    (* ram_style = "distributed" *) reg [17:0] lq_r [0:BE-1];
    initial for (int e = 0; e < BE; e++) lq_r[e] = '0;
    reg [EW-1:0] lq_h1;
    assign lu_next = lq_r[lq_h1];
    // synthesis translate_off
    always @(posedge clk) if (!rst_q && !cache_inval && lq_h1 !== EW'(lq_h + 1'b1)) $fatal(1, "tmu_burst: lq_h1 %0d is not lq_h %0d + 1", lq_h1, lq_h);
    // synthesis translate_on
    assign lu_more = (lq_n > (EW+1)'(1));
    reg [EW-1:0] fo_e [0:BE-1]; reg [EW-1:0] fo_h, fo_t;      // entries awaiting data, in lookup order
    reg fl_rel; reg [EW-1:0] fl_rel_e [0:3]; reg [3:0] fl_rel_m;   // filter releases its job's entries
    // the tag write in a block of its own, without the reset / invalidate term (~(rst_q | cache_inval) in the
    // 16 x 26 tag flops' clock enables comes 8.5 ns from the reset replica;
    // a tag written during an invalidate is dead — bt_v is cleared)
    always @(posedge clk) begin bwt_v <= a_alloc & ~rst_q; bwt_e <= al_e; bwt_tag <= a_b[a_mk]; end
    always @(posedge clk) if (bwt_v) bt_tag[bwt_e] <= bwt_tag;
    // the queues' data, likewise without the reset term: what is written during a reset or an invalidate lies outside the
    // pointers' range
    always @(posedge clk) if (a_alloc) begin
        lq_r[lq_t] <= a_b[a_mk][24:7]; lq_b[lq_t] <= a_b[a_mk]; fo_e[fo_t] <= al_e;
    end
    always @(posedge clk) if (ta_push) begin
        for (int k = 0; k < 4; k++) ta_word[ta_t][k] <= t4_word[k];
        ta_fr[ta_t] <= t4_fr; ta_eq[ta_t] <= t4_eq;
        ta_half[ta_t] <= t4_half; ta_p[ta_t] <= t4_p; ta_fmt[ta_t] <= t4_fmt; ta_first[ta_t] <= t4_first;
        ta_last[ta_t] <= t4_last; ta_lastpix[ta_t] <= t4_lastpix; ta_inc[ta_t] <= t4_inc; ta_cl[ta_t] <= t4_cl;
    end
    wire [2:0] ta_nn = ta_n + 3'(ta_push) - 3'(a_push);       // the jobs in the T4 -> A FIFO next cycle
    always @(posedge clk) begin
        // T4 -> A FIFO
        if (rst_q) begin ta_h <= 0; ta_t <= 0; ta_n <= 0; cw_t4 <= 1'b1; end
        else begin
            if (ta_push) ta_t <= ta_t + 2'd1;
            if (a_push) ta_h <= ta_h + 2'd1;
            ta_n <= ta_nn; cw_t4 <= (ta_nn < 3'd2);
        end
        if (rst_q | cache_inval) begin bt_v <= 0; bd_v <= 0; bt_ap <= 0; lq_n <= 0; lq_room <= 1'b1; lq_h <= 0; lq_h1 <= EW'(1); lq_t <= 0; fo_h <= 0; fo_t <= 0;
                                     pend <= '0; for (int e = 0; e < BE; e++) bt_ref[e] <= 0; bz <= '1; ap_m <= '1; end
        else begin
            lq_room <= (lq_n + (EW+1)'(a_alloc) - (EW+1)'(lu_valid & lu_ready)) < (EW+1)'(BE);
            // allocate one missing burst
            if (a_alloc) begin                                    // (the tag, the queues' data: the blocks above, without the reset term)
                bt_v[al_e] <= 1'b1; bd_v[al_e] <= 1'b0; bt_ap <= al_e + 1'b1;
                for (int e = 0; e < BE; e++) ap_m[e] <= (&al_e) | (EW'(e) > al_e);   // e >= al_e + 1, which wraps to 0
                lq_t <= lq_t + 1'b1; fo_t <= fo_t + 1'b1;
            end
            if (lu_valid & lu_ready) begin lq_h <= lq_h + 1'b1; lq_h1 <= lq_h1 + 1'b1; end
            lq_n <= lq_n + (EW+1)'(a_alloc) - (EW+1)'(lu_valid & lu_ready);
            if (lu_done) begin bd_v[fo_e[fo_h]] <= 1'b1; fo_h <= fo_h + 1'b1; end
            // reference counts: +1 per distinct entry of last cycle's pushed job, -1 per entry the filter released
            for (int e = 0; e < BE; e++)
                pend[e] <= a_push & ~h_inc & ((a_ej[0] == e) | (a_ej[1] == e) | (a_ej[2] == e) | (a_ej[3] == e));
            for (int e = 0; e < BE; e++) begin : rc
                reg dec; reg [5:0] nref;
                dec = fl_rel & (((fl_rel_e[0] == e) & fl_rel_m[0]) | ((fl_rel_e[1] == e) & fl_rel_m[1]) |
                                ((fl_rel_e[2] == e) & fl_rel_m[2]) | ((fl_rel_e[3] == e) & fl_rel_m[3]));
                nref = bt_ref[e] + 6'(pend[e]) - 6'(dec);
                bt_ref[e] <= nref; bz[e] <= (nref == 6'd0);
            end
        end
    end
    // entry -> burst buffer: BE x 256-bit entries, written on lu_done for the entry
    // fo_e[fo_h], 4 read copies (one per tap), in block RAM (16 RAMB36) or LUT RAM (BM_LUT). The head job's entries are
    // read every cycle; the read counts in the cycle the job leaves the job FIFO (fl_rdy: the
    // entry's data has landed), and the 32-bit word is selected and decoded one cycle later (FL0 -> FL1). An entry is
    // refilled only after the filter released it (bt_ref), so a read that counts never meets a write to the same entry
    // (one that waits for the entry's data may: its value is not used).
    genvar gc;
    wire jf_ne = (jf_t != jf_h);
    wire [JFW-1:0] jh = jf_h[JFW-1:0];
    wire [82:0] jq = jf_q[jh];                                // the head job
    wire [EW-1:0] jq_e [0:3]; wire [2:0] jq_l [0:3];
    generate for (gp = 0; gp < 4; gp++) begin : JQ
        assign jq_e[gp] = jq[gp*4 +: EW]; assign jq_l[gp] = jq[16 + gp*3 +: 3];
    end endgenerate
    wire [3:0] jq_hf = jq[31:28]; wire [25:0] jq_fr = jq[57:32]; wire [1:0] jq_p = jq[59:58], jq_fmt = jq[61:60];
    wire jq_first = jq[62], jq_last = jq[63], jq_lastpix = jq[64], jq_inc = jq[65], jq_cl = jq[66];
    wire [15:0] jq_ab = jq[82:67];
    // a quad's last job (the one that completes its result) leaves at least 4 cycles after the previous quad's of the
    // same writer class: the consumer writes a result over 4 cycles of that writer (shader_core_fs2's staging), and
    // everything behind this pop has a fixed latency. With every pixel sampled a quad has >= 4 jobs and this never
    // waits; with a sample mask it paces quads of fewer than 4 jobs.
    // With several back halves that job also waits for its turn (res_go): results then leave the job FIFOs in request
    // order, one per cycle at most, and reach the consumer in that order through the same fixed latency.
    reg [1:0] lp_c [0:1]; reg [1:0] lp_n;                     // per class: cycles to go; lp_n = "not zero" (a flop each)
    wire jq_res = jq_last & jq_lastpix;
    wire fl_rdy = jf_ne & (jq_inc | (bd_v[jq_e[0]] & bd_v[jq_e[1]] & bd_v[jq_e[2]] & bd_v[jq_e[3]])) & ~(jq_res & (lp_n[jq_cl] | ~res_go));
    assign fl_wait = jf_ne & ~fl_rdy;
    assign res_pop = fl_rdy & jq_res;
    reg [255:0] bq [0:3];
    generate for (gc = 0; gc < 4; gc++) begin : RFC
        if (BM_LUT) begin : L
            (* ram_style="distributed" *) reg [255:0] bm [0:BE-1];
            always @(posedge clk) begin
                if (lu_done) bm[fo_e[fo_h]] <= lu_data;
                bq[gc] <= bm[jq_e[gc]];
            end
        end else begin : B
            (* ram_style="block" *) reg [255:0] bm [0:BE-1];
            always @(posedge clk) begin
                if (lu_done) bm[fo_e[fo_h]] <= lu_data;
                bq[gc] <= bm[jq_e[gc]];
            end
        end
    end endgenerate
    // push the job (entries per tap: a distinct entry is referenced once in the counts). The job is written into the
    // FIFO one cycle after the push from a registered copy (jw_*), so the push decision (head mux, 16 tag compares,
    // the fast-path check) does not drive the FIFO's write enables (13 logic levels into ~300 LUTRAM
    // write enables); jf_r counts it at once for jf_full.
    reg jw_v; reg [EW-1:0] jw_e [0:3]; reg [2:0] jw_l [0:3]; reg [41:0] jw_fr; reg [3:0] jw_hf; reg [1:0] jw_p, jw_fmt;
    reg jw_first, jw_last, jw_lastpix, jw_inc, jw_cl;
    always @(posedge clk) begin
        if (rst_q) begin jf_t <= 0; jf_r <= 0; jw_v <= 1'b0; jf_full <= 1'b0; end
        else begin
            jw_v <= a_push;
            if (a_push) jf_r <= jf_r + 1'b1;
            jf_full <= ((jf_r + (JFW+1)'(a_push)) - (jf_h + (JFW+1)'(fl_rdy))) >= (JFW+1)'(JF);   // next cycle's fill
            if (jw_v) jf_t <= jf_t + 1'b1;
        end
        if (jw_v) jf_q[jt] <= {jw_fr[41:26], jw_cl, jw_inc, jw_lastpix, jw_last, jw_first, jw_fmt, jw_p, jw_fr[25:0], jw_hf,
                               jw_l[3], jw_l[2], jw_l[1], jw_l[0], 4'(jw_e[3]), 4'(jw_e[2]), 4'(jw_e[1]), 4'(jw_e[0])};
        for (int k = 0; k < 4; k++) begin jw_e[k] <= a_ej[k]; jw_l[k] <= ta_word[hh][k][2:0]; end
        jw_fr <= ta_fr[hh];
        jw_hf <= ta_half[hh]; jw_p <= ta_p[hh]; jw_fmt <= ta_fmt[hh]; jw_first <= ta_first[hh];
        jw_last <= ta_last[hh]; jw_lastpix <= ta_lastpix[hh]; jw_inc <= h_inc; jw_cl <= ta_cl[hh];
    end
    // ================================================================ FL0 - FL1: the job's texels and weights
    // the distinct entries of the head job (each released once)
    wire [3:0] fl_dist = {(jq_e[3] != jq_e[0]) & (jq_e[3] != jq_e[1]) & (jq_e[3] != jq_e[2]),
                          (jq_e[2] != jq_e[0]) & (jq_e[2] != jq_e[1]),
                          (jq_e[1] != jq_e[0]), 1'b1};
    // decode the 4 texels -> channels {R, G, B, A}, 8-bit fields
    function automatic [31:0] dec(input [31:0] wd, input hf, input [1:0] fmt);
        reg [15:0] h; h = hf ? wd[31:16] : wd[15:0];
        case (fmt)
            2'd0:    dec = {wd[7:0], wd[15:8], wd[23:16], wd[31:24]};                       // A B G R
            2'd1:    dec = {4'd0, h[3:0], 4'd0, h[7:4], 4'd0, h[11:8], 4'd0, h[15:12]};
            2'd2:    dec = {7'd0, h[0], 3'd0, h[5:1], 3'd0, h[10:6], 3'd0, h[15:11]};
            default: dec = {8'd0, 3'd0, h[4:0], 2'd0, h[10:5], 3'd0, h[15:11]};
        endcase
    endfunction
    reg fl0_v; reg [2:0] fl0_l [0:3]; reg [16:0] fl0_bw [0:3]; reg [8:0] fl0_lw; reg [3:0] fl0_hf; reg [1:0] fl0_p, fl0_fmt; reg fl0_first, fl0_last, fl0_lastpix, fl0_inc;
    reg [31:0] fl1_c [0:3]; reg [24:0] fl1_w [0:3];
    generate for (gp = 0; gp < 4; gp++) begin : FO
        assign fl1_cs[gp*32 +: 32] = fl1_c[gp]; assign fl1_ws[gp*25 +: 25] = fl1_w[gp];
    end endgenerate
    always @(posedge clk) begin
        if (rst_q) begin jf_h <= 0; fl0_v <= 0; fl1_v <= 0; fl_rel <= 0; lp_c[0] <= 2'd0; lp_c[1] <= 2'd0; lp_n <= 2'b00; end
        else begin
            for (int k = 0; k < 2; k++) begin
                if (fl_rdy & jq_res & (jq_cl == 1'(k))) begin lp_c[k] <= 2'd3; lp_n[k] <= 1'b1; end
                else if (lp_n[k]) begin lp_c[k] <= lp_c[k] - 2'd1; lp_n[k] <= (lp_c[k] != 2'd1); end
            end
            if (fl_rdy) jf_h <= jf_h + 1'b1;
            fl0_v <= fl_rdy; fl_rel <= fl_rdy & ~jq_inc; fl1_v <= fl0_v;
        end
    end
    // the stages' data advances every cycle, without enable or reset: a stage's data is read in the one cycle its valid
    // bit (fl0_v, fl_rel, fl1_v) is set
    always @(posedge clk) begin
        // FL0: the job leaves the FIFO (the burst buffer reads its 4 entries), release the entries; the bilinear
        // weights (256 - a)(256 - b), a (256 - b), (256 - a) b, a b from the job's fractions and their product a b
        // (the job carries it): 2^16 - 256 (a + b) + a b, 256 a - a b, 256 b - a b, a b
        begin : f0
            reg [25:0] fr; reg [7:0] a, b; reg [16:0] ab; reg [8:0] apb;
            fr = jq_fr; a = fr[7:0]; b = fr[15:8]; ab = {1'b0, jq_ab}; apb = {1'b0, a} + {1'b0, b};
            for (int k = 0; k < 4; k++) begin fl0_l[k] <= jq_l[k]; fl_rel_e[k] <= jq_e[k]; end
            if (fr[16]) begin
                fl0_bw[0] <= 17'd65536 - {apb, 8'd0} + ab; fl0_bw[1] <= {1'b0, a, 8'd0} - ab;
                fl0_bw[2] <= {1'b0, b, 8'd0} - ab;         fl0_bw[3] <= ab;
            end else begin fl0_bw[0] <= 17'd65536; fl0_bw[1] <= 0; fl0_bw[2] <= 0; fl0_bw[3] <= 0; end
            fl0_lw <= fr[25:17];
            fl_rel_m <= fl_dist;
            fl0_hf <= jq_hf; fl0_p <= jq_p; fl0_fmt <= jq_fmt; fl0_first <= jq_first; fl0_last <= jq_last;
            fl0_lastpix <= jq_lastpix; fl0_inc <= jq_inc;
        end
        // FL1: the taps' words out of the read entries, decoded; the weights x the level weight
        for (int k = 0; k < 4; k++) begin fl1_c[k] <= dec(bq[k][fl0_l[k]*32 +: 32], fl0_hf[k], fl0_fmt); fl1_w[k] <= fl0_bw[k] * fl0_lw; end
        fl1_p <= fl0_p; fl1_fmt <= fl0_fmt; fl1_first <= fl0_first; fl1_last <= fl0_last;
        fl1_lastpix <= fl0_lastpix; fl1_inc <= fl0_inc;
    end
    assign busy = hv | jw_v | jf_ne | fl0_v | fl1_v;
    // synthesis translate_off
    initial if (BE != 16 && BE != 8) $fatal(1, "tmu_burst: 16 or 8 burst entries");
    // synthesis translate_on
endmodule
`default_nettype wire
