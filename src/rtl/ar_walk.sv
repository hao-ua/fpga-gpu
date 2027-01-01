// ar_walk — the walk of board A's render side (a part of a_render): the rasterizer. It takes the visits the fetcher
// queued — band markers, primitives with their header and depth-bound words, the frame's end — in order and pushes the
// frame's items into the output queue: a BAND beat per band, per primitive visit an entry (the two reference beats and
// the TRI item's facts) and a ONE-beat QUAD {cov, qy, qx} for every 2 x 2 quad with a covered pixel, FRAME_END.
// Triangles / points: one quad position per cycle — the coverage decision of a position is registered (EVAL) while the
// position before it is pushed; a row ends as soon as both its pixel rows are past the triangle (an edge outside that
// does not grow with x). Lines: the major / minor walk, one division per line and band. A visit's setup, its reference
// edge values and the band's first quad row come from the setup sequencer (five cycles, beside the walk's states).
// Ports, by neighbour:
//   the frame   go and the target's width taken with it, abort (a level: everything is dropped), abort_soft (a level: the
//               frame ends in-band at the next visit), busy (the render side as a whole);
//   ar_fetch    f_idle / f_start_ok (levels) in, go_pend (a level) and f_stop (a strobe) out; the visit queue: the
//               pointers (v_w is the fetcher's, v_r advances here), a ready level per slot (v_rdy), the
//               memory write port of a slot's fields (vq_we, vq_wa, vq_w*: the fields live here) and the returns into a
//               slot (the strobes rt_hdr / rt_z, the slot rt_slot, the data rd_data: the headers and the depth-bound
//               words live here);
//   ar_cz, ar_out   fr_start (a strobe: the frame starts in every part at once); the output queue: the pointers (oq_wp
//               here, oq_rp the output's), the entry write port in the push's own cycle (oq_we, the entry oq_wa, its type
//               and its visit's flags: the entries live with their readers) and the push record one cycle later (the
//               strobe oq_pv, the entry oq_pa, the beats oq_pb0 / oq_pb1, the visit's depth-bound words oq_pzq);
//   ar_out      o_idle (a level: no TRI item on its way, no burst to drop);
//   ar_cz       scrub (a level: the frame's scrub of the coarse depth runs, no visit is taken).
`default_nettype none
module ar_walk import ar_pkg::*; #(
    parameter int NL = 4, BANDW = 10, IDX_W = 20,
    parameter int BAND8_MAXW = 1024              // targets up to this wide: 8-line bands (board B's b_render BAND8_MAXW)
)(
    input  wire        clk, rst,
    input  wire        go,                       // start a frame (the bins are complete)
    input  wire        abort,                    // give the frame up for good (a credit re-sync): idle, the queue dropped
    input  wire        abort_soft,               // end the frame IN-BAND at the next primitive visit: FRAME_END with its abort bit,
                                                 // nothing dropped (B's parser stays in step and pairs it with its FLUSH); done follows
    output wire        busy,
    input  wire [11:0] scr_w,                    // with go: the render target's width (pixels)
    output reg  [31:0] c_vis,                    // primitive-band visits, cumulative (STATUS word 100: the walk's per-visit cost)
    output reg  [31:0] c_quads, c_tris,          // quads walked (before culling), primitive-band visits
    // the fetcher: idle, a frame may start; a go that waits, the frame ended early
    input  wire        f_idle, f_start_ok,
    output reg         go_pend,
    output reg         f_stop,                   // the rasterizer ended the frame early (a soft abort): the fetcher stops
    output wire        fr_start,
    // the visit queue: the pointers, a slot's ready level, the write port of a slot's fields, the returns into a slot
    input  wire [4:0]  v_w,
    output reg  [4:0]  v_r,
    input  wire [VQ-1:0] v_rdy,
    input  wire        vq_we,
    input  wire [3:0]  vq_wa,
    input  wire [1:0]  vq_wkind,
    input  wire [BANDW-1:0] vq_wband, vq_wnb,
    input  wire        vq_wnv, vq_wfirst,
    input  wire [IDX_W-1:0] vq_wtid,
    input  wire        rt_hdr, rt_z,
    input  wire [3:0]  rt_slot,
    input  wire [255:0] rd_data,
    // the output queue: the pointers, the entry write port (in the push's cycle), the push record (one cycle later)
    output reg  [4:0]  oq_wp,
    input  wire [4:0]  oq_rp,
    output wire        oq_we,
    output wire [3:0]  oq_wa,
    output wire [1:0]  oq_wt,
    output wire [2:0]  oq_wzc,
    output wire        oq_wvis,
    output reg         oq_pv,
    output reg  [3:0]  oq_pa,
    output reg  [63:0] oq_pb0, oq_pb1,
    output reg  [127:0] oq_pzq,
    // the output's state the walk waits for at a soft abort, and the coarse depth's per-frame scrub
    input  wire        o_idle,
    input  wire        scrub
);
    // the part's own reset register: one cycle behind the input
    reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;

    localparam int EW = 36;                       // edge values: 17 x 17 products summed (1/256 pixel^2)
    typedef enum logic [5:0] {W_IDLE, W_VISIT, W_BANDB, W_SWAIT, W_ABWAIT,
                              W_ROW, W_EVAL, W_NEXT, W_FEND,
                              W_LS1, W_LS2, W_LS2B, W_LS2C, W_LS3, W_LDIV0, W_LDIV, W_LDIV1, W_LCOL, W_LPAIR, W_LPAIRB, W_LPAIR2,
                              W_LQ0, W_LQ, W_LQA, W_LPEND} st_t;
    // the setup sequencer: a visit's setup, the reference edge values and the band's first quad row (rs, the start
    // values the walk then steps by two pixel rows per row; rb, the same for B's form of the edge values)
    typedef enum logic [2:0] {SP_IDLE, SP_S1, SP_S2, SP_S3, SP_W2, SP_W3} sp_t;
    st_t st;
    sp_t sp;
    wire sp_busy = (sp != SP_IDLE);

    // the part's own copy of the frame's width (taken with go): the band height, 8 rows up to BAND8_MAXW wide
    reg  [11:0] f_w;
    always @(posedge clk) if (go) begin
        f_w <= scr_w;
    end
    wire        nl8  = (f_w <= 12'(BAND8_MAXW));
    wire [3:0]  nl   = nl8 ? 4'd8 : 4'(NL);
    wire [1:0]  nlsh = nl8 ? 2'd3 : 2'd2;        // log2 nl
    // the visit FIFO (16 deep): {kind, band, first, tid}, the header and the depth-bound words (written when their reads
    // return; the visit is ready, v_rdy, when the depth-bound burst has landed — after its header: in order)
    reg  [1:0]  v_kind [0:VQ-1]; reg [BANDW-1:0] v_band [0:VQ-1]; reg v_first [0:VQ-1];
    reg  [BANDW-1:0] v_nb [0:VQ-1]; reg v_nv [0:VQ-1];   // a band marker's next band (v_nv: there is one)
    reg  [IDX_W-1:0] v_tid [0:VQ-1];
    // v_hdr is block RAM (not 4 096 bits of LUTRAM feeding the popcount of beats_left in the same
    // cycle): hdr_q = the header at the head visit, read every cycle with the address it was read at (hdr_q_a). The walk
    // takes a primitive only when hdr_q is its own (hdr_q_a == vr: one cycle after a band marker moved v_r) and its v_rdy
    // has been set for a full cycle (v_rdy_q), so hdr_q never comes from the edge the header landed on (a block RAM's
    // read of the address being written is undefined, UG473). Costs one cycle after a band marker and one when a header
    // lands while the walk waits for it; the slot's stale v_rdy_q bit cannot pass a fresh primitive: v_rdy itself is 0
    // from its allocation until its depth-bound burst lands. Band markers and the end need no header and take v_rdy alone.
    // NOTE: Vivado 2026.1 calls ram_style = "block" "infeasible" for this array and keeps it in 43 RAM32M (≈ 170 LUT);
    // a 32-deep declaration and an enabled read (bq's pattern) change nothing — it stays LUTRAM, the attribute documents
    // the intent. bq and vtx_feed.d_const do convert.
    (* ram_style = "block" *) reg [255:0] v_hdr [0:VQ-1];
    (* ram_style = "distributed" *) reg [127:0] v_zq [0:VQ-1];   // the record's words 26..29 (zq_tri: w18..w21 of the TRI item)
    reg  [255:0] hdr_q; reg [127:0] zq_q; reg [3:0] hdr_q_a; reg [VQ-1:0] v_rdy_q;
    wire [3:0]  vr = v_r[3:0];
    wire        v_empty = (v_w == v_r);
    // a slot's fields, from the fetcher's write port: a band's marker, an entry's primitive, the frame's end
    always @(posedge clk) if (vq_we) begin
        v_kind[vq_wa] <= vq_wkind;
        if (vq_wkind == V_BAND) begin v_band[vq_wa] <= vq_wband; v_nb[vq_wa] <= vq_wnb; v_nv[vq_wa] <= vq_wnv; end
        if (vq_wkind == V_PRIM) begin v_first[vq_wa] <= vq_wfirst; v_tid[vq_wa] <= vq_wtid; end
    end
    always @(posedge clk) begin
        if (rt_hdr) v_hdr[rt_slot] <= rd_data;
        if (rt_z) v_zq[rt_slot] <= rd_data[191:64];
        hdr_q <= v_hdr[vr]; zq_q <= v_zq[vr]; hdr_q_a <= vr; v_rdy_q <= v_rdy;
    end

    // ---- the walk (the rasterizer's side)
    reg  [BANDW-1:0] band; reg [10:0] y0;
    reg  [10:0] ny0; reg nyv;                      // the next band's first row (nyv: a next band follows), for the BAND item
    reg  [IDX_W-1:0] tid;
    reg  [255:0] hdr;
    reg          vfirst; reg [6:0] vbeats;         // the visit's primitive is in its first band; its TRI item's record beats (11 + 5 nv)
    reg  [127:0] cur_zq; reg [2:0] cur_zc; reg cur_vis;   // the visit's depth-bound words, coarse-depth flags, a toggle per visit
    // the reference edge values at the centre of pixel (0, 0) — (8, 8) in 1/16 pixel — shifted by s and truncated to 32 bits (B
    // reconstructs a quad's values modulo 2^32: the true value of an emitted quad fits, A's s guarantees it)
    reg signed [17:0] cxr, cyr;                    // 8 - x0, 8 - y0
    reg signed [EW-1:0] ex1, ex2;                  // the reference values e1, e2 before the shift
    reg  [31:0]  er [0:2];
    wire [1:0]  esh = hdr[17:16];
    wire [1:0]  prim = hdr[27:26];                 // 0 triangle, 1 line, 2 point
    wire [6:0]  lw = hdr[24:18];                   // a line's width (pixels)
    wire [10:0] ps = hdr[96 +: 11];                // a point's size (1/16 pixel)
    wire [7:0]  varmask = hdr[15:8];
    wire signed [15:0] SX0 = hdr[128 +: 16], SY0 = hdr[144 +: 16], SX1 = hdr[160 +: 16], SY1 = hdr[176 +: 16],
                       SX2 = hdr[192 +: 16], SY2 = hdr[208 +: 16];
    wire [BANDW-1:0] band_lo = hdr[224 +: BANDW];
    wire signed [17:0] PX18 = hdr[160 +: 18], PY18 = hdr[192 +: 18];   // a point's centre before the 16-bit saturation
    wire        a2_neg = hdr[127];                 // sign of a2 >> s (= sign of a2)
    // the primitive's rectangle [x0, x1) x [y0, y1) in pixels (a_setup hdr_word: its draw's scissor box cut to
    // the target, the whole target without one, never empty): the walk's bounds. Board B's scissor test masks everything
    // outside it, so nothing outside is walked or sent.
    wire [11:0] h_rx0 = hdr[52 +: 12], h_ry0 = hdr[84 +: 12], h_rx1 = {hdr[250 +: 6], hdr[234 +: 6]}, h_ry1 = {hdr[7:0], hdr[80 +: 4]};

    // ---- the rasterizer's primitive state (triangles and points share the quad walk)
    reg signed [16:0] dx1, dy1, dx2, dy2;
    reg signed [23:0] A [0:2], B [0:2];            // per-pixel edge steps (x, y), 1/256 pixel^2
    reg signed [EW-1:0] q1, q2, a2;
    reg front; reg tl [0:2];
    reg signed [17:0] xmin_u, xmax_u, ymin_u, ymax_u;   // 1/16 pixel; a point's square may leave 16 bits
    reg [11:0] xmin_px, xmax_px, ymin_px, ymax_px; reg bbox_ok;
    // a triangle's / point's bounding box is in the target (the sequencer's S2); bbox_ok is a line's (W_LS2B). Two registers
    // with one writer each (one register written by both puts a mux level on the line walk's scr_w -> lc_hi -> bbox_ok
    // path)
    reg tbox_ok;
    // after the visit's entry: lines to their walk, the others to the quad rows (the setup sequencer is done by then —
    // tbox_ok is its S2's)
    st_t tri_end;
    always @* tri_end = (prim == 2'd1) ? W_LS1 : (tbox_ok ? W_ROW : W_NEXT);
    reg [10:0] qx, qx_max, qy; reg [2:0] rows_left;    // quad rows left in the band (nl / 2: 2 or 4)
    reg signed [17:0] cxo, cyo;                    // (centre - vertex 0) of the band's first row's first quad pixel 0
    reg signed [EW-1:0] p1, p2, p3, p4, Ec [0:2];
    // rs: the edge values at pixel 0 of the first quad of quad row qy (every row of a visit starts at xmin_px & ~1). The
    // sequencer sets them for the band's first row (SP_W3); each step of qy adds two pixel rows' y steps, 2 B_k — exact:
    // the row values are linear in cyo (+32 per quad row), B_1 = -16 dx2, B_2 = 16 dx1, B_0 = -B_1 - B_2, a point's
    // square B = (0, 0, -16); all EW-bit integers
    reg signed [EW-1:0] rs [0:2];
    // the other three lanes' edge values as RUNNING SUMS (Ec + A, Ec + B, Ec + A + B), stepped with Ec: the coverage
    // compare then has no adder in front of it (Ec -> adders -> compares -> cov is too long a path)
    reg signed [EW-1:0] EcA [0:2], EcB [0:2], EcAB [0:2];
    // B's form of edges 1 and 2 at a quad's pixel 0 (the coarse depth's bound lane takes them): the references plus the
    // shifted steps at (2 qx, 2 qy), modulo 2^32 — equal to the exact values >> s for s = 0, off by the steps' dropped bits
    // otherwise, as on B. rb = the row's first quad, eb = the quad being evaluated, both stepped as rs / Ec are
    reg signed [23:0] asx [1:2], bsy [1:2];        // A_k >>> s, B_k >>> s
    reg  [31:0] pbx [1:2], pby [1:2];              // the first row's products (A_k >>> s) (xmin_px & ~1), (B_k >>> s) y0
    reg  [31:0] rb [1:2], eb [1:2];
    reg signed [17:0] pxl, pyt;                    // a point's left edge, top edge (1/16 pixel)
    function automatic signed [15:0] min3(input signed [15:0] a, b, c); min3 = (a < b) ? ((a < c) ? a : c) : ((b < c) ? b : c); endfunction
    function automatic signed [15:0] max3(input signed [15:0] a, b, c); max3 = (a > b) ? ((a > c) ? a : c) : ((b > c) ? b : c); endfunction
    function automatic [11:0] clampx(input signed [17:0] u, input [11:0] lo, input [11:0] hi);   // pixel of a 1/16 coordinate, clamped to lo .. hi - 1
        reg signed [17:0] r; r = u >>> 4;
        clampx = (r < $signed({6'd0, lo})) ? lo : (r >= $signed({6'd0, hi})) ? hi - 1'b1 : r[11:0];
    endfunction
    // a pixel of the quad at (qx, qy) is inside the box xmin_px .. xmax_px, ymin_px .. ymax_px (the primitive's bounding
    // box cut to its rectangle; a covered pixel is in the bounding box anyway, so this is the rectangle's test and so
    // the target's). No compare on the walk's path: the rows' two bits are registered as the row is entered
    // (W_ROW); a column below xmin_px can only be the left one of the row's first quad (xmin_px odd), one above xmax_px
    // only the right one of its last (xmax_px even), and `qx < qx_max` is the compare the row's end already makes.
    reg         row_ok0, row_ok1, x_first;
    wire        xok0 = !(x_first && xmin_px[0]);
    wire        xok1 = (qx < qx_max) || xmax_px[0];
    // ---- EVAL: the 4 lanes' edge values, coverage with the tie rule (triangles) or the square (points)
    wire signed [EW-1:0] eL [0:3][0:2];
    genvar gk;
    generate for (gk = 0; gk < 3; gk = gk + 1) begin : g_lane
        assign eL[0][gk] = Ec[gk];
        assign eL[1][gk] = EcA[gk];
        assign eL[2][gk] = EcB[gk];
        assign eL[3][gk] = EcAB[gk];
    end endgenerate
    // the tie rule from signs alone (a 36-bit negation, then a compare, would be two carry chains: too slow):
    // n = (fr ? e : -e) > 0 is fr ? (e > 0) : (e < 0), n == 0 is e == 0 — exact for |e| < 2^35 (the edge range)
    function automatic edge_ok(input signed [EW-1:0] e, input fr, input t);
        reg z; z = (e == '0);
        edge_ok = (fr ? (!e[EW-1] && !z) : e[EW-1]) || (z && t);
    endfunction
    // a point's square: 0 <= e < ps and 0 < e <= ps with ps < 2^11 — the high bits zero, then an 11-bit compare
    function automatic pt_in(input signed [EW-1:0] e, input [10:0] s, input open_lo);
        pt_in = (e[EW-1:11] == '0) && (open_lo ? (e[10:0] != 11'd0 && e[10:0] <= s) : (e[10:0] < s));
    endfunction
    reg  [3:0] cov_c;
    always @* begin
        for (int p = 0; p < 4; p++)
            cov_c[p] = (p[0] ? xok1 : xok0) && (p[1] ? row_ok1 : row_ok0) &&
                       ((prim == 2'd2) ? (pt_in(eL[p][1], ps, 1'b0) && pt_in(eL[p][2], ps, 1'b1))
                                       : (edge_ok(eL[p][0], front, tl[0]) && edge_ok(eL[p][1], front, tl[1]) && edge_ok(eL[p][2], front, tl[2])));
    end
    // the quad loop's second stage (one quad position per cycle): the position evaluated last cycle,
    // pushed while the next one is evaluated
    reg p_v; reg [3:0] p_cov; reg [31:0] p_eb [1:2]; reg [10:0] p_qx, p_qy;
    wire p_push = p_v && (p_cov != 4'd0);
    // a row ends early once both of its pixel rows are past the triangle: at the quad's right pixel (lanes 1 and 3) some edge
    // is outside (normalised value < 0) and does not grow with x (normalised step <= 0), so no later quad of the row is covered
    // (exact: the tie rule needs a value of 0, not < 0). Points have no such edges: their square is their box.
    // (signs only, as edge_ok; e_nogrow registered per row in W_ROW: the step's sign does not change within a primitive)
    reg  [2:0] e_nogrow; wire [2:0] dead_t, dead_b;
    generate for (gk = 0; gk < 3; gk = gk + 1) begin : g_dead
        assign dead_t[gk] = e_nogrow[gk] && (front ? EcA[gk][EW-1] : (!EcA[gk][EW-1] && EcA[gk] != '0));
        assign dead_b[gk] = e_nogrow[gk] && (front ? EcAB[gk][EW-1] : (!EcAB[gk][EW-1] && EcAB[gk] != '0));
    end endgenerate
    wire row_dead = (prim != 2'd2) && (|dead_t) && (|dead_b);
    function automatic [31:0] shr_s(input signed [EW-1:0] e, input [1:0] s);
        reg signed [EW-1:0] r; r = e >>> s; shr_s = r[31:0];
    endfunction

    // ---- lines: the major / minor walk
    reg         xmaj;                              // x-major: columns walked, rows computed
    reg signed [15:0] ma, na;                      // the start's major / minor coordinate (1/16 pixel)
    reg signed [16:0] dm, dn;                      // b - a along the major / minor axis
    reg signed [EW-1:0] len2;                      // dx^2 + dy^2 (1/256 pixel^2)
    reg [11:0]  lc_lo, lc_hi, cc;                  // the major pixel range, the current major pixel
    reg signed [21:0] den, lstep;                  // 16 |dm|; 16 dn sign(dm): the numerator's step per major pixel
    reg signed [EW-1:0] num;                       // (na - 8 (lw - 1)) dm + (16 c + 8 - ma) dn, sign(dm) applied
    reg signed [EW-1:0] lp1, lp2;
    reg signed [EW-1:0] lq1, lq2;                  // dx^2, dy^2 for the reference values (the sequencer's; lp1 / lp2 are the walk's)
    reg signed [17:0] nlw;                         // na - 8 (lw - 1): the numerator's first factor (W_LS2B)
    reg signed [17:0] lo_rq, hi_rq;                // the major range before the clamps (registered: timing)
    reg         lp_empty;                          // the pair has no quad in the band (W_LPAIR -> W_LPAIR2)
    reg [EW-1:0] dv_n, dv_q; reg [21:0] dv_r; reg [5:0] dv_i; reg dv_neg;   // the restoring divider: |num| / den
    reg signed [13:0] q_n; reg signed [21:0] r_n;  // the current major pixel's first minor pixel and the remainder
    reg signed [13:0] coln [0:1]; reg colv [0:1];  // the pair's two major pixels: first minor pixel, in range
    reg [10:0]  qm, qn, qn_lo, qn_hi;              // the quad along the major / minor axis and the minor range
    reg signed [13:0] lo_nq, hi_nq;                // the pair's minor quad range before the clamps (registered: timing)
    reg signed [17:0] l_lo, l_hi;                  // the major pixel range's bounds, the minor quad range's (W_LS2): the rectangle,
    reg signed [13:0] n_lo, n_hi;                  //   its rows cut to the band's
    wire [11:0] b_ylo  = (h_ry0 > {1'b0, y0}) ? h_ry0 : {1'b0, y0};                       // the band's rows in the rectangle
    wire [11:0] b_yend = {1'b0, y0} + 12'(nl) - 12'd1;
    wire [11:0] b_yhi  = ((h_ry1 - 12'd1) < b_yend) ? (h_ry1 - 12'd1) : b_yend;
    wire signed [13:0] lw14 = $signed({7'd0, lw});
    wire signed [13:0] nmin = (colv[0] && colv[1]) ? ((coln[0] < coln[1]) ? coln[0] : coln[1]) : colv[0] ? coln[0] : coln[1];
    wire signed [13:0] nmax = ((colv[0] && colv[1]) ? ((coln[0] < coln[1]) ? coln[1] : coln[0]) : colv[0] ? coln[0] : coln[1]) + lw14 - 14'sd1;
    wire [11:0] lqx_c = xmaj ? 12'(qm) : 12'(qn), lqy_c = xmaj ? 12'(qn) : 12'(qm);
    reg  [11:0] lqx, lqy;                          // the quad's x / y: registered in W_LQ0
    reg  [3:0] lcov_c;
    always @* begin
        for (int p = 0; p < 4; p++) begin : LC
            reg [11:0] px, py; reg [0:0] ci; reg signed [13:0] mn;
            px = {lqx[10:0], p[0]}; py = {lqy[10:0], p[1]};
            ci = xmaj ? p[0] : p[1];                                       // the lane's major pixel within the pair
            mn = xmaj ? 14'(py) : 14'(px);                                 // the lane's minor pixel
            lcov_c[p] = colv[ci] && (mn >= coln[ci]) && (mn < coln[ci] + lw14) && (px >= h_rx0) && (px < h_rx1) && (py >= h_ry0) && (py < h_ry1);
        end
    end
    wire signed [21:0] r_step = r_n + lstep;       // the remainder after one major pixel (|lstep| <= den: one adjust)
    reg  [3:0] lcov;

    // ================================================================ the rasterizer
    // Its items go into the output queue (oq_push: a BAND / QUAD / FRAME_END beat, or a visit's entry: the two reference
    // beats and the TRI item's facts), which runs them past the bound lane and the coarse depth and out as the render stream
    // (ar_cz, ar_out).
    wire        oq_room = (oq_wp - oq_rp) < 5'(OQD);
    wire        q_stall = p_push && !oq_room;          // the quad loop: the queue is full, both stages hold
    reg          soft_pend;                                   // a soft abort waits for a visit boundary (f_stop: the fetcher)
    // synthesis translate_off
    reg  [1:0]  oq_pt;                                        // the pushed entry's type (the write port's check below)
    // synthesis translate_on
    // a push: the pointer, and the record that carries the beats and the lane's inputs one cycle later (the entry's type
    // and flags leave in this cycle: the write port below)
    task automatic oq_push(input [1:0] t, input [63:0] b0, input [63:0] b1);
        oq_wp <= oq_wp + 5'd1;
        oq_pv <= 1'b1; oq_pa <= oq_wp[3:0]; oq_pb0 <= b0; oq_pb1 <= b1; oq_pzq <= cur_zq;
        // synthesis translate_off
        oq_pt <= t;
        // synthesis translate_on
    endtask
    // the entry write port: the type and the visit's flags of the entry a push allocates, in the push's own cycle — the
    // branches of the walk below that push, the later one winning as their assignments would
    reg         oq_we_c; reg [1:0] oq_wt_c;
    always @* begin
        oq_we_c = 1'b0; oq_wt_c = Q_QUAD;
        if (p_push && oq_room) begin oq_we_c = 1'b1; oq_wt_c = Q_QUAD; end
        case (st)
            W_VISIT: if (!scrub && soft_pend && oq_room) begin oq_we_c = 1'b1; oq_wt_c = Q_FEND; end
            W_BANDB: if (oq_room) begin oq_we_c = 1'b1; oq_wt_c = Q_BAND; end
            W_SWAIT: if (!sp_busy && oq_room) begin oq_we_c = 1'b1; oq_wt_c = Q_VIS; end
            W_LQA:   if (lcov != 4'd0 && oq_room) begin oq_we_c = 1'b1; oq_wt_c = Q_QUAD; end
            W_FEND:  if (oq_room) begin oq_we_c = 1'b1; oq_wt_c = Q_FEND; end
            default: ;
        endcase
    end
    assign oq_we = oq_we_c && !rst_q && !abort;
    assign oq_wa = oq_wp[3:0];
    assign oq_wt = oq_wt_c;
    assign oq_wzc = cur_zc;
    assign oq_wvis = cur_vis;
    // the frame starts in the walk and the fetcher at once (the output resets its read side of the burst FIFO with it)
    assign fr_start = (st == W_IDLE) && (go || go_pend) && f_start_ok;
    always @(posedge clk) begin
        oq_pv <= 1'b0; f_stop <= 1'b0;
        if (rst_q) begin
            st <= W_IDLE; c_quads <= 0; c_tris <= 0; c_vis <= 0; go_pend <= 1'b0; v_r <= 5'd0; oq_wp <= 5'd0;
            soft_pend <= 1'b0; p_v <= 1'b0; sp <= SP_IDLE; cur_vis <= 1'b0;
        end else if (abort) begin                                // the dispatcher gives the frame up
            st <= W_IDLE; go_pend <= 1'b0; v_r <= 5'd0; oq_wp <= 5'd0; soft_pend <= 1'b0; p_v <= 1'b0;   // (the queue's other pointers: their parts)
            sp <= SP_IDLE;
        end else begin
          if (abort_soft && st != W_IDLE && st != W_ABWAIT) soft_pend <= 1'b1;
          // the quad loop's second stage: the position evaluated last cycle goes into the queue if it covers a pixel (only
          // W_EVAL fills it; W_ROW, which follows it, pushes nothing and leaves the band only once it is empty: no other push
          // meets it). The beat, and B's edges 1 and 2 at its pixel 0 for the bound lane
          if (p_push && oq_room) begin
              oq_push(Q_QUAD, {32'd0, 4'd1, p_cov, 12'(p_qy), 12'(p_qx)}, {p_eb[2], p_eb[1]}); c_quads <= c_quads + 1; p_v <= 1'b0;
          end else if (p_v && !p_push) p_v <= 1'b0;
          case (st)
            W_IDLE: begin
                if (go) go_pend <= 1'b1;
                if (fr_start) begin                              // the fetcher starts this cycle too
                    go_pend <= 1'b0; c_quads <= 0; c_tris <= 0; v_r <= 5'd0; st <= W_VISIT;
                end
            end
            // ---------------------------------------------------------------- the next visit: a band marker, a primitive, the end
            // (not before the frame's scrub of the coarse depth has finished.) A soft abort ends the frame here, between two
            // visits (the stream is at an item boundary): FRAME_END with its abort bit; the fetcher stops once the output has
            // used the bursts of every visit before it (W_ABWAIT). A primitive waits for its header and depth-bound words.
            W_VISIT: if (scrub) ;
                     else if (soft_pend) begin
                        if (oq_room) begin oq_push(Q_FEND, {32'h0, 4'd5, 27'd0, 1'b1}, 64'd0); soft_pend <= 1'b0; st <= W_ABWAIT; end
                     end else if (!v_empty && v_rdy[vr] && (v_kind[vr] != V_PRIM || (v_rdy_q[vr] && hdr_q_a == vr))) begin
                        if (v_kind[vr] == V_BAND) begin
                            band <= v_band[vr]; y0 <= 11'(v_band[vr]) << nlsh; ny0 <= v_nv[vr] ? 11'(v_nb[vr]) << nlsh : 11'd0; nyv <= v_nv[vr];
                            st <= W_BANDB;
                        end
                        else if (v_kind[vr] == V_END) begin v_r <= v_r + 5'd1; st <= W_FEND; end
                        else begin : VP
                            reg [6:0] nvb_c;
                            nvb_c = 7'd5 * 7'(4'(hdr_q[8]) + 4'(hdr_q[9]) + 4'(hdr_q[10]) + 4'(hdr_q[11]) +
                                              4'(hdr_q[12]) + 4'(hdr_q[13]) + 4'(hdr_q[14]) + 4'(hdr_q[15]));
                            hdr <= hdr_q; tid <= v_tid[vr]; vfirst <= v_first[vr]; v_r <= v_r + 5'd1;
                            vbeats <= 7'd11 + nvb_c;
                            cur_zq <= zq_q; cur_zc <= hdr_q[79:77]; cur_vis <= ~cur_vis;   // (header word 2 [15:13])
                            st <= W_SWAIT; sp <= SP_S1;                  // the setup sequencer, then the visit's entry
                        end
                     end
            W_ABWAIT: if (oq_wp == oq_rp && o_idle) begin f_stop <= 1'b1; st <= W_IDLE; end
            W_BANDB: if (oq_room) begin                                  // the BAND item {4, 1, next band follows, its y0, 0, y0}
                        oq_push(Q_BAND, {32'h0, 4'd4, 1'b1, nyv, ny0, 4'd0, y0}, 64'd0); v_r <= v_r + 5'd1; st <= W_VISIT;
                     end
            // ---------------------------------------------------------------- the visit's entry, once the sequencer is done: the
            // reference beats {er1, er0}, {0, er2} with the TRI item's facts in the second beat's high word {first, record beats,
            // tid} (the output sends the TRI item from the burst FIFO, holds it or drops it)
            W_SWAIT: if (!sp_busy && oq_room) begin
                        oq_push(Q_VIS, {er[1], er[0]}, {vfirst, vbeats, 24'(tid), er[2]});
                        st <= tri_end;
                     end
            // ---------------------------------------------------------------- a quad row of the band: its first quad from rs
            // (one cycle a row: no origin, products, sums or lanes of its own, and no wait for the previous row's last
            // quad). A row that is entered goes to W_EVAL at once — its first position
            // pushes the previous row's last quad as within a row; only the band's end waits for that quad (W_NEXT is
            // followed by pushes of other items).
            W_ROW:  if (rows_left == 2'd0) begin if (!p_v) st <= W_NEXT; end
                    else begin
                        rows_left <= rows_left - 2'd1;
                        // the tie-rule owners (normalised steps > 0, or 0 with y > 0)
                        for (int i = 0; i < 3; i++) tl[i] <= front ? (A[i] > 0 || (A[i] == 0 && B[i] > 0)) : (A[i] < 0 || (A[i] == 0 && B[i] < 0));
                        for (int i = 0; i < 3; i++) e_nogrow[i] <= front ? (A[i] <= 0) : (A[i] >= 0);   // the normalised x step <= 0
                        if ({qy, 1'b1} < ymin_px || {qy, 1'b0} > ymax_px) begin   // the row misses the primitive
                            qy <= qy + 11'd1;
                            for (int i = 0; i < 3; i++) rs[i] <= rs[i] + EW'(B[i] <<< 1);
                            for (int i = 1; i < 3; i++) rb[i] <= rb[i] + 32'(bsy[i] <<< 1);
                        end else begin
                            qx <= 11'(xmin_px >> 1); x_first <= 1'b1;
                            row_ok0 <= ({qy, 1'b0} >= ymin_px) && ({qy, 1'b0} <= ymax_px);   // the row's two pixel rows in the box
                            row_ok1 <= ({qy, 1'b1} >= ymin_px) && ({qy, 1'b1} <= ymax_px);
                            for (int i = 0; i < 3; i++) begin
                                Ec[i] <= rs[i]; EcA[i] <= rs[i] + EW'(A[i]); EcB[i] <= rs[i] + EW'(B[i]); EcAB[i] <= rs[i] + EW'(A[i]) + EW'(B[i]);
                            end
                            for (int i = 1; i < 3; i++) eb[i] <= rb[i];
                            st <= W_EVAL;
                        end
                    end
            // ---------------------------------------------------------------- the quads of the row, one position per cycle: the
            // coverage and B's edge values of this position into the second stage (p_*), which pushes the previous
            // one at the top of this block
            W_EVAL: if (!q_stall) begin
                p_v <= 1'b1; p_cov <= cov_c; p_qx <= qx; p_qy <= qy;
                for (int i = 1; i < 3; i++) p_eb[i] <= eb[i];
                if (qx < qx_max && !row_dead) begin
                    qx <= qx + 11'd1; x_first <= 1'b0;
                    for (int i = 0; i < 3; i++) begin
                        Ec[i] <= Ec[i] + EW'(A[i] <<< 1); EcA[i] <= EcA[i] + EW'(A[i] <<< 1);
                        EcB[i] <= EcB[i] + EW'(A[i] <<< 1); EcAB[i] <= EcAB[i] + EW'(A[i] <<< 1);
                    end
                    for (int i = 1; i < 3; i++) eb[i] <= eb[i] + 32'(asx[i] <<< 1);
                end else begin
                    qy <= qy + 11'd1; st <= W_ROW;
                    for (int i = 0; i < 3; i++) rs[i] <= rs[i] + EW'(B[i] <<< 1);   // the next row's first quad
                    for (int i = 1; i < 3; i++) rb[i] <= rb[i] + 32'(bsy[i] <<< 1);
                end
            end
            // ---------------------------------------------------------------- lines: setup, the major range, the first division
            W_LS1: begin
                lp1 <= dx1 * dx1; lp2 <= dy1 * dy1;
                xmaj <= ((dx1 < 0) ? -dx1 : dx1) >= ((dy1 < 0) ? -dy1 : dy1);
                st <= W_LS2;
            end
            // (three cycles: the range, its clamps, the numerator's second product — one cycle would be far too long)
            W_LS2: begin : LS2
                reg signed [15:0] a_m, b_m, a_n; reg signed [16:0] d_m, d_n;
                len2 <= lp1 + lp2;
                if (xmaj) begin a_m = SX0; b_m = SX1; a_n = SY0; d_m = dx1; d_n = dy1; end
                else      begin a_m = SY0; b_m = SY1; a_n = SX0; d_m = dy1; d_n = dx1; end
                ma <= a_m; na <= a_n; dm <= d_m; dn <= d_n;
                // the major pixels whose centres lie in [a, b) (d_m > 0) or (b, a] (d_m < 0) — clamped next cycle
                if (d_m > 0) begin lo_rq <= (18'(a_m) + 18'sd7) >>> 4; hi_rq <= (18'(b_m) - 18'sd9) >>> 4; end
                else         begin lo_rq <= (18'(b_m) + 18'sd8) >>> 4; hi_rq <= (18'(a_m) - 18'sd8) >>> 4; end
                den <= 22'((d_m < 0) ? -d_m : d_m) <<< 4;
                lstep <= (d_m < 0) ? -(22'(d_n) <<< 4) : (22'(d_n) <<< 4);
                // the walk's bounds along the major and the minor axis, registered a cycle ahead of their clamps: the
                // rectangle's columns, and its rows cut to the band's (b_ylo .. b_yhi, never empty: a_setup bins a primitive
                // only into the bands its rectangle covers)
                l_lo <= xmaj ? $signed({6'd0, h_rx0}) : $signed({6'd0, b_ylo});
                l_hi <= xmaj ? $signed({6'd0, h_rx1}) - 18'sd1 : $signed({6'd0, b_yhi});
                n_lo <= xmaj ? $signed({3'd0, b_ylo[11:1]}) : $signed({3'd0, h_rx0[11:1]});
                n_hi <= xmaj ? $signed({3'd0, b_yhi[11:1]}) : $signed(14'((h_rx1 - 12'd1) >> 1));
                st <= W_LS2B;
            end
            W_LS2B: begin : LS2B                                         // the clamps to the rectangle (y-major: to the band's rows in it)
                reg signed [17:0] lo_c, hi_c;
                lo_c = (lo_rq < l_lo) ? l_lo : lo_rq;
                hi_c = (hi_rq > l_hi) ? l_hi : hi_rq;
                lc_lo <= lo_c[11:0]; lc_hi <= hi_c[11:0]; cc <= lo_c[11:0];
                bbox_ok <= !(lo_c > hi_c) && !(hi_rq < 0);
                // the numerator at the first major pixel: (na - 8 (lw - 1)) dm + (16 lo + 8 - ma) dn — the first factor
                // registered here (timing: the line width's subtract in front of the DSP is too long), both products next
                nlw <= 18'(na) - $signed(18'({lw, 3'd0})) + 18'sd8;
                st <= W_LS2C;
            end
            W_LS2C: begin                                                // the numerator's two products
                lp1 <= nlw * dm;
                lp2 <= ($signed(18'({lc_lo, 4'd8})) - 18'(ma)) * dn;
                st <= W_LS3;
            end
            W_LS3: if (!bbox_ok) st <= W_NEXT;
                   else begin num <= (dm < 0) ? -(lp1 + lp2) : (lp1 + lp2); st <= W_LDIV0; end
            W_LDIV0: begin                                               // |num| / den, restoring, EW cycles
                dv_neg <= num[EW-1]; dv_n <= num[EW-1] ? -num : num; dv_q <= '0; dv_r <= '0; dv_i <= 6'(EW); st <= W_LDIV;
            end
            W_LDIV: begin : DIV
                reg [22:0] t;
                t = {dv_r[21:0], dv_n[EW-1]};
                if (t >= {1'b0, den[21:0]}) begin dv_r <= 22'(t - {1'b0, den[21:0]}); dv_q <= {dv_q[EW-2:0], 1'b1}; end
                else begin dv_r <= t[21:0]; dv_q <= {dv_q[EW-2:0], 1'b0}; end
                dv_n <= {dv_n[EW-2:0], 1'b0};
                dv_i <= dv_i - 6'd1;
                if (dv_i == 6'd1) st <= W_LDIV1;
            end
            W_LDIV1: begin                                               // floor for a negative numerator
                if (dv_neg) begin
                    q_n <= (dv_r != 0) ? -14'(dv_q) - 14'd1 : -14'(dv_q);
                    r_n <= (dv_r != 0) ? $signed(den) - $signed({1'b0, dv_r[21:0]}) : 22'sd0;
                end else begin q_n <= 14'(dv_q); r_n <= $signed({1'b0, dv_r[21:0]}); end
                colv[0] <= 1'b0; colv[1] <= 1'b0; st <= W_LCOL;
            end
            // ---------------------------------------------------------------- lines: a major pixel's first minor pixel, the pair's quads
            W_LCOL: begin
                coln[cc[0]] <= q_n; colv[cc[0]] <= 1'b1;
                if (cc[0] == 1'b1 || cc == lc_hi) st <= W_LPAIR;
                else begin                                               // the next major pixel: + lstep, one adjust
                    if (r_step >= den) begin r_n <= r_step - den; q_n <= q_n + 14'd1; end
                    else if (r_step < 0) begin r_n <= r_step + den; q_n <= q_n - 14'd1; end
                    else r_n <= r_step;
                    cc <= cc + 12'd1;
                end
            end
            W_LPAIR: begin                                               // the pair's minor quad range before the clamps (timing: the
                qm <= 11'(cc >> 1);                                      // two columns' min / max + the clamps are too long for one cycle)
                lo_nq <= nmin >>> 1; hi_nq <= nmax >>> 1;
                st <= W_LPAIRB;
            end
            W_LPAIRB: begin : LP                                         // the clamps: x-major to the band's quad rows in the rectangle, y-major to its columns
                reg signed [13:0] lo_q, hi_q;                            // (n_lo / n_hi: registered in W_LS2)
                lo_q = lo_nq; hi_q = hi_nq;
                if (lo_q < n_lo) lo_q = n_lo;
                if (hi_q > n_hi) hi_q = n_hi;
                qn_lo <= lo_q[10:0]; qn_hi <= hi_q[10:0]; qn <= lo_q[10:0];
                lp_empty <= (lo_q > hi_q);                               // registered: the compare would feed the state decode
                st <= W_LPAIR2;
            end
            W_LPAIR2: st <= lp_empty ? W_LPEND : W_LQ0;
            W_LQ0: begin                                                 // the quad's position, registered
                lqx <= lqx_c; lqy <= lqy_c;
                st <= W_LQ;
            end
            W_LQ: begin                                                  // the quad's coverage, registered
                lcov <= lcov_c;
                st <= W_LQA;
            end
            W_LQA: if (lcov == 4'd0 || oq_room) begin
                       // one beat; a line has no depth bounds (its pixels' mu may leave [0, 1]): no edge values for the lane
                       if (lcov != 4'd0) begin oq_push(Q_QUAD, {32'd0, 4'd1, lcov, lqy, lqx}, 64'd0); c_quads <= c_quads + 1; end
                       if (qn < qn_hi) begin qn <= qn + 11'd1; st <= W_LQ0; end
                       else st <= W_LPEND;
                   end
            W_LPEND: begin
                colv[0] <= 1'b0; colv[1] <= 1'b0;
                if (cc < lc_hi) begin                                    // on to the next pair's first major pixel
                    if (r_step >= den) begin r_n <= r_step - den; q_n <= q_n + 14'd1; end
                    else if (r_step < 0) begin r_n <= r_step + den; q_n <= q_n - 14'd1; end
                    else r_n <= r_step;
                    cc <= cc + 12'd1; st <= W_LCOL;
                end else st <= W_NEXT;
            end
            // ---------------------------------------------------------------- next visit
            W_NEXT: st <= W_VISIT;
            W_FEND: if (oq_room) begin oq_push(Q_FEND, {32'h0, 4'd5, 28'd0}, 64'd0); st <= W_IDLE; end   // done: when it leaves the queue
            default: st <= W_IDLE;
          endcase
          // ---------------------------------------------------------------- the setup sequencer, started by W_VISIT (W_SWAIT
          // waits for it): the setup, the reference edge values, the band's first quad row (five cycles)
          case (sp)
            SP_S1: begin                                                 // triangles, points and lines
                c_tris <= c_tris + 1; c_vis <= c_vis + 1;
                dx1 <= SX1 - SX0; dy1 <= SY1 - SY0; dx2 <= SX2 - SX0; dy2 <= SY2 - SY0;
                pxl <= PX18 - 18'(ps >> 1); pyt <= PY18 - 18'(ps >> 1) + 18'(ps);
                if (prim == 2'd2) begin                                  // the square around the point's 18-bit centre (record words 5 / 6)
                    xmin_u <= PX18 - 18'(ps >> 1); xmax_u <= PX18 - 18'(ps >> 1) + 18'(ps) - 18'd1;
                    ymin_u <= PY18 - 18'(ps >> 1); ymax_u <= PY18 - 18'(ps >> 1) + 18'(ps) - 18'd1;
                end else begin
                    xmin_u <= 18'(min3(SX0, SX1, SX2)); xmax_u <= 18'(max3(SX0, SX1, SX2)); ymin_u <= 18'(min3(SY0, SY1, SY2)); ymax_u <= 18'(max3(SY0, SY1, SY2));
                end
                cxr <= 18'sd8 - 18'(SX0); cyr <= 18'sd8 - 18'(SY0);
                cyo <= 18'({y0, 4'd8}) - 18'(SY0);                      // 16 * y0 + 8 - y0(vertex): the band's first quad row
                sp <= SP_S2;
            end
            SP_S2: begin
                q1 <= dx1 * dy2; q2 <= dx2 * dy1;
                if (prim == 2'd2) begin A[1] <= 24'sd16; B[1] <= 24'sd0; A[2] <= 24'sd0; B[2] <= -24'sd16; end
                else begin A[1] <= $signed({dy2, 4'd0}); B[1] <= -$signed({dx2, 4'd0}); A[2] <= -$signed({dy1, 4'd0}); B[2] <= $signed({dx1, 4'd0}); end
                xmin_px <= clampx(xmin_u, h_rx0, h_rx1); xmax_px <= clampx(xmax_u, h_rx0, h_rx1);       // the bounding box cut to the rectangle
                ymin_px <= clampx(ymin_u, h_ry0, h_ry1); ymax_px <= clampx(ymax_u, h_ry0, h_ry1);
                tbox_ok <= !(xmax_u < $signed({2'b00, h_rx0, 4'd0})) && !(ymax_u < $signed({2'b00, h_ry0, 4'd0})) &&
                           !(xmin_u >= $signed({2'b00, h_rx1, 4'd0})) && !(ymin_u >= $signed({2'b00, h_ry1, 4'd0}));
                // the products of the reference edge values at pixel (0, 0)
                if (prim == 2'd1) begin p1 <= cxr * dx1; p2 <= cyr * dy1; lq1 <= dx1 * dx1; lq2 <= dy1 * dy1; end   // e1 = (c - a) . (b - a)
                else begin p1 <= cxr * dy2; p2 <= dx2 * cyr; p3 <= dx1 * cyr; p4 <= cxr * dy1; end
                sp <= SP_S3;
            end
            SP_S3: begin
                a2 <= q1 - q2; front <= !a2_neg;
                if (prim == 2'd2) begin A[0] <= 24'sd0; B[0] <= 24'sd0; end
                else begin A[0] <= -A[1] - A[2]; B[0] <= -B[1] - B[2]; end
                qy <= 11'(y0 >> 1); rows_left <= 3'(nl >> 1); qx_max <= 11'(xmax_px >> 1);
                // the reference values before the shift (the square: cx - xl, yt - cy)
                if (prim == 2'd2) begin ex1 <= EW'(18'sd8 - pxl); ex2 <= EW'(pyt - 18'sd8); end
                else if (prim == 2'd1) begin ex1 <= p1 + p2; ex2 <= '0; len2 <= lq1 + lq2; end
                else begin ex1 <= p1 - p2; ex2 <= p3 - p4; end
                cxo <= 18'({xmin_px[11:1], 1'b0, 4'd8}) - 18'(SX0);       // 16 * (xmin_px & ~1) + 8 - x0
                for (int i = 1; i < 3; i++) begin asx[i] <= A[i] >>> esh; bsy[i] <= B[i] >>> esh; end
                sp <= SP_W2;
            end
            // the shifted references; the band's first quad row at xmin_px & ~1: the products (exact, and B's form)
            SP_W2: begin
                er[1] <= shr_s(ex1, esh); er[2] <= shr_s(ex2, esh);
                er[0] <= shr_s((prim == 2'd2) ? EW'(ps) : (prim == 2'd1) ? len2 - ex1 : a2 - ex1 - ex2, esh);
                p1 <= cxo * dy2; p2 <= dx2 * cyo; p3 <= dx1 * cyo; p4 <= cxo * dy1;
                for (int i = 1; i < 3; i++) begin
                    pbx[i] <= 32'(asx[i] * $signed({1'b0, xmin_px[11:1], 1'b0}));
                    pby[i] <= 32'(bsy[i] * $signed({2'b00, y0}));
                end
                sp <= (prim == 2'd1) ? SP_IDLE : SP_W3;                  // a line walks on its own (W_LS1..)
            end
            SP_W3: begin
                if (prim == 2'd2) begin                                  // the square: e1 = cx - xl, e2 = yt - cy, e0 = ps
                    rs[1] <= EW'($signed(18'({xmin_px[11:1], 1'b0, 4'd8})) - pxl); rs[2] <= EW'(pyt - $signed(18'({qy, 1'b0, 4'd8}))); rs[0] <= EW'(ps);
                end else begin rs[1] <= p1 - p2; rs[2] <= p3 - p4; rs[0] <= a2 - (p1 - p2) - (p3 - p4); end
                for (int i = 1; i < 3; i++) rb[i] <= er[i] + pbx[i] + pby[i];
                sp <= SP_IDLE;
            end
            default: ;
          endcase
        end
    end
    // the render side as a whole: a frame in the walk, the fetcher, the queue, the output or the coarse depth's scrub
    assign busy = (st != W_IDLE) || !f_idle || (oq_wp != oq_rp) || !o_idle || scrub;
    // synthesis translate_off
    // the setup sequencer's results are read only once it is idle: a walk state that reads them while it runs
    // would take the previous visit's values
    always @(posedge clk) if (!rst_q && !abort && sp_busy && st != W_SWAIT)
        $fatal(1, "ar_walk: walk state %s while the setup sequencer runs (%s)", st.name(), sp.name());
    // the entry write port restates the branches that push: one cycle later its strobe, entry and type are the push record's
    reg oq_we_q; reg [3:0] oq_wa_q; reg [1:0] oq_wt_q;
    always @(posedge clk) begin
        oq_we_q <= oq_we; oq_wa_q <= oq_wa; oq_wt_q <= oq_wt;
        if (!rst_q && (oq_we_q != oq_pv || (oq_pv && (oq_wa_q != oq_pa || oq_wt_q != oq_pt))))
            $fatal(1, "ar_walk: the output queue's entry write port and the push disagree");
    end
    // synthesis translate_on
    wire _unused = &{1'b0, hdr, q1, q2, varmask, lp1, lp2, band, band_lo};
endmodule
`default_nettype wire
