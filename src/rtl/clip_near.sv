// clip_near — clipping of one triangle against the clip volume (ES 2.0 §2.13). Sutherland-Hodgman, SEVEN planes in
// order: plane 0 w ≥ 2⁻⁷ (the guard against the division), plane 1 z + w ≥ 0 (near;
// with z0 set it is z ≥ 0: the volume 0 ≤ z ≤ w of a library that keeps depth reversed, model clip(.., z0)),
// plane 2 w − z ≥ 0 (far), then the GUARD BAND: plane 3 gxhi·w − x ≥ 0, plane 4
// x − gxlo·w ≥ 0, plane 5 gyhi·w − y ≥ 0, plane 6 y − gylo·w ≥ 0 — the four constants (gb, FP24, VS_STATE words 9..12) are
// the NDC values whose window coordinate is ±2040 px, inside vtx_setup2's 16-bit saturation, so a vertex far outside the
// view is clipped exactly instead of being moved by the saturation. A vertex = NATTR scalars (x, y, z,
// w, then NVAR varyings). Per plane the signed distances of all polygon vertices are issued ONE PER CYCLE (two fetch
// ports: w and z / x / y of the vertex; the guard planes multiply first, the products feed the subtracter as they land)
// and collected in order; a plane every vertex is inside leaves the polygon as it is (no walk); otherwise the edges are
// walked: an inside start vertex is kept, a crossing edge appends the intersection with every ENABLED attribute lerped
// FROM THE INSIDE vertex: t = d_in / (d_in − d_out), new = v_in + t · (v_out − v_in) (the same point for
// both triangles sharing the edge). The lerp is PIPELINED (done one attribute at a time it costs a clipped triangle
// ~900 cycles of setup): the enabled attributes' differences are issued one per cycle, each is multiplied by t as it
// lands and added to the inside value as that lands (the adder is shared: an addition goes first, the walk waits a
// cycle); a masked-out varying of an intersection is not written at all, it READS as 0. The polygon grows by at most one
// vertex per plane (≤ 10); the original vertices stay
// in verts_in and the ≤ 14 intersections live in a small RAM, the polygon is a list of references. The triangles of the
// fan (0, k, k + 1), up to 8, are emitted one at a time — TWO attributes per cycle into tri_out — tri_valid, then the
// caller's tri_ack asks for the next; done when none is left (also when the polygon vanished). verts_in is sampled at
// start. Model: tools/a_setup_ref.py clip().
//   THE CLIP FORMAT. A vertex far outside the view — a coordinate of 2^18 beside a w of 2^3 — leaves the shader format
// no bits for the part of an edge that is inside: the plane distances, t and the intersections need the difference of
// two such numbers to a fraction of a pixel. So everything between the vertices in and the vertices out is of a format
// of the clipper's own: the shader format's sign and exponent with a mantissa of CM_W bits. The vertices are extended
// exactly on the way in (zeros below the mantissa), every distance, t and every stored intersection has the wide
// mantissa, and a vertex is rounded to the shader format (to nearest even) once, in the output copy. t: the shader
// format's reciprocal unit on the denominator rounded to that format, r0, then one Newton step and the product in the
// clip format: t = d_in · r0 · (2 − den · r0) (model clip_t).
//   LINES (line): the two ends are vertices 0 and 1 (vertex 2 = vertex 0, the caller's copy). The same planes: both
// ends outside one -> done without a result; one outside -> it moves onto the plane (the edge 0 -> 1 alone is walked, so
// end 0 stays end 0); the result is ONE output (0, 1, 0), pass when no end moved. Model: clip_line().
`default_nettype none
module clip_near #(
    parameter int EXP_W = 7,
    parameter int MAN_W = 16,
    parameter int NVAR  = 32,
    parameter int CM_W  = 31                     // the clip format's mantissa
)(
    input  wire clk,
    input  wire rst,
    input  wire start,
    input  wire line,                            // with start: a line (vertices 0, 1), not a triangle
    input  wire [3*(4+NVAR)*(EXP_W+MAN_W+1)-1:0] verts_in,
    input  wire [NVAR/4-1:0] vmask,              // the varyings to lerp (the others of an intersection read 0)
    input  wire [4*(EXP_W+MAN_W+1)-1:0] gb,      // {gyhi, gylo, gxhi, gxlo}: the guard band's NDC bounds
    input  wire z0,                              // plane 1 is z >= 0, not z + w >= 0: the clip volume 0 <= z <= w (the
                                                 // depth kept reversed by the libraries, far at z = 0; stable while busy)
    output reg  busy,
    output reg  tri_valid,                       // one cycle: tri_out holds a triangle; held until tri_ack
    input  wire tri_ack,                         // the caller took it: emit the next (or done)
    output wire [3*(4+NVAR)*(EXP_W+MAN_W+1)-1:0] tri_out,
    output reg  pass,                            // with tri_valid: the input triangle passes untouched — tri_out is NOT written,
                                                 // the caller keeps its own copy (the 54-cycle output copy is the
                                                 // largest single cost per triangle, and the common case needs none)
    output reg  done,                            // one cycle: no triangle (left)
    output wire look_in,                         // combinational, from verts_in: a triangle certainly inside all seven planes —
                                                 // a start would answer pass at once, so the caller may leave the clipper out
    // profile taps (registered, a cycle late): the clipper is working on a primitive that is not trivially accepted (the
    // prescan, the planes, the lerps, the output copies — not idle and not holding a result for the caller); a primitive
    // entered that path (one cycle per primitive)
    output reg  prof_work,
    output reg  prof_full
);
    localparam int W     = 1+EXP_W+MAN_W;
    localparam int WC    = 1+EXP_W+CM_W;         // a number of the clip format
    localparam int XB    = CM_W-MAN_W;           // its mantissa bits below the shader format's
    localparam int NATTR = 4+NVAR;
    localparam int VB    = NATTR*W;
    localparam int BIAS  = (1<<(EXP_W-1))-1;
    localparam int INF_E = (1<<EXP_W)-1;
    localparam int NP    = 10;                   // polygon vertices at most (3 + one per plane)
    localparam int XS    = 14;                   // intersection slots (≤ 2 per plane)
    localparam int NPAIR = NATTR/2;              // attribute pairs of the output copy
    localparam [W-1:0] WEPS = (BIAS-7) << MAN_W; // 2^-7
    localparam [WC-1:0] TWO = WC'(BIAS+1) << CM_W;   // 2.0 in the clip format
    if (NATTR % 2 != 0) $error("clip_near: NATTR must be even");
    if (XB < 2) $error("clip_near: CM_W must exceed MAN_W by 2 at least");
    // the shader format -> the clip format, exactly; and back: to nearest even, a mantissa that rounds up to 2 raises
    // the exponent, past the largest one the result is Inf
    function automatic [WC-1:0] cw(input [W-1:0] v); cw = {v, {XB{1'b0}}}; endfunction
    function automatic [W-1:0] c24(input [WC-1:0] v);
        reg [MAN_W:0] q; reg [EXP_W:0] e;
        q = {1'b0, v[CM_W-1:XB]} + (MAN_W+1)'(v[XB-1] & ((|v[XB-2:0]) | v[XB]));
        e = {1'b0, v[WC-2:CM_W]} + (EXP_W+1)'(q[MAN_W]);
        if (v[WC-2:CM_W] == '0)      c24 = {v[WC-1], {(W-1){1'b0}}};
        else if (&v[WC-2:CM_W])      c24 = {v[WC-1], {EXP_W{1'b1}}, |v[CM_W-1:0], {(MAN_W-1){1'b0}}};
        else if (e >= (EXP_W+1)'(INF_E)) c24 = {v[WC-1], {EXP_W{1'b1}}, {MAN_W{1'b0}}};
        else                         c24 = {v[WC-1], e[EXP_W-1:0], q[MAN_W-1:0]};
    endfunction

    // ---- the polygon: references {is_intersection, index[3:0]}; the intersections' attributes in a small RAM
    reg [4:0] pin [0:NP-1], pout [0:NP-1]; reg [3:0] n_in, n_out, xs;
    reg ln;                                      // a line is being clipped
    reg [WC-1:0] dv [0:NP-1];                    // the plane distance of every polygon vertex
    (* ram_style="distributed" *) reg [WC-1:0] xmem [0:511];
    // the place of slot s's attribute k: 32 words a slot, attributes 32 .. 35 in the 64 words past slot 13 (no adder in
    // front of the RAM)
    function automatic [8:0] xad(input [3:0] s, input [5:0] k);
        xad = k[5] ? {3'b111, s, k[1:0]} : {s, k[4:0]};
    endfunction
    if (NATTR > 36 || XS > 14) $error("clip_near: the intersections' RAM holds 14 slots of 36 attributes");
    function automatic aen(input [5:0] ak);     // attribute enabled: x y z w always, a varying when its vec4 is masked in
        aen = (ak < 6'd4) ? 1'b1 : vmask[(ak - 6'd4) >> 2];
    endfunction
    // the input vertices, captured at start (the caller reuses its vertex registers for the triangles it gets back), as
    // WORDS, an array per vertex: each reads as a NATTR : 1 mux per bit on the attribute alone, the vertex selects behind
    // them; the part-select of one flat vector with a computed offset synthesises to ~2000 LUTs per port
    reg  [W-1:0] vw0 [0:NATTR-1], vw1 [0:NATTR-1], vw2 [0:NATTR-1];
    // two fetch ports: attribute ak of reference ra, attribute akb of reference rb (registered one cycle before use)
    reg  [4:0] ra, rb; reg [5:0] ak, akb;
    wire [W-1:0] oa0 = vw0[ak],  oa1 = vw1[ak],  oa2 = vw2[ak],  oa = ra[1] ? oa2 : ra[0] ? oa1 : oa0;
    wire [W-1:0] ob0 = vw0[akb], ob1 = vw1[akb], ob2 = vw2[akb], ob = rb[1] ? ob2 : rb[0] ? ob1 : ob0;
    wire [WC-1:0] xa = aen(ak) ? xmem[xad(ra[3:0], ak)] : '0,   xb = aen(akb) ? xmem[xad(rb[3:0], akb)] : '0;   // a masked varying of an intersection reads 0 (never written)
    wire [WC-1:0] atta = ra[4] ? xa : cw(oa), attb = rb[4] ? xb : cw(ob);   // (an input vertex: extended)
    // the output triangle as words too (even / odd attribute of the pair written per cycle): a 54-way write decode each
    // instead of the flat vector's computed-offset write (~3800 LUTs)
    reg  [W-1:0] twe [0:3*NPAIR-1], two [0:3*NPAIR-1];             // written at word pair ov * NPAIR + pr (O_PAIR)
    genvar gp;
    generate for (gp = 0; gp < 3*NPAIR; gp = gp + 1) begin : TO
        assign tri_out[(2*gp)*W +: W] = twe[gp];
        assign tri_out[(2*gp+1)*W +: W] = two[gp];
    end endgenerate
    // the output pair goes through two registers before the write (timing: the port's address arithmetic -> the vertex /
    // intersection RAM read -> the rounding -> the 54-way write is too long for one cycle): the two fetched words with
    // the pair they go to (ow_*), then the words rounded to the shader format with a one-hot of the pair (or_*); the last
    // pair lands with tri_valid (O_LAND and O_VALID are one cycle each)
    reg  ow_v; reg [6:0] ow_i; reg [WC-1:0] ow_a, ow_b;
    reg [3*NPAIR-1:0] or_oh; reg [W-1:0] or_a, or_b;          // (or_oh: zero in a cycle without a pair)
    wire [W-1:0] gxlo = gb[0*W +: W], gxhi = gb[1*W +: W], gylo = gb[2*W +: W], gyhi = gb[3*W +: W];

    // ---- shared float units: the adder and the multiplier of the clip format, the reciprocal of the shader format
    reg as_in, as_op; reg [WC-1:0] as_a, as_b; wire as_v; wire [WC-1:0] as_r;
    float_addsub_w #(EXP_W,CM_W) U_AS(.clk,.rst,.in_valid(as_in),.a(as_a),.b(as_b),.op(as_op),.out_valid(as_v),.result(as_r));
    reg mu_in; reg [WC-1:0] mu_a, mu_b; wire mu_v; wire [WC-1:0] mu_r;
    float_mul_w #(EXP_W,CM_W) U_MU(.clk,.rst,.in_valid(mu_in),.a(mu_a),.b(mu_b),.out_valid(mu_v),.result(mu_r));
    reg rc_in; reg [W-1:0] rc_x; wire rc_v; wire [W-1:0] rc_r;
    float_sfu #(.EXP_W(EXP_W),.MAN_W(MAN_W),.K(EXP_W==7?12:8),.KLOG(EXP_W==7?11:8),
        .RCP_MEM(EXP_W==7?"tools/gen/fp24_rcp_seed.mem":"tools/gen/fp16_rcp_seed.mem"),
        .RSQRT_MEM(EXP_W==7?"tools/gen/fp24_rsqrt_seed.mem":"tools/gen/fp16_rsqrt_seed.mem"),
        .LOG2_MEM(EXP_W==7?"tools/gen/fp24_log2_lut.mem":"tools/gen/fp16_log2_lut.mem"),
        .EXP2_MEM(EXP_W==7?"tools/gen/fp24_exp2_lut.mem":"tools/gen/fp16_exp2_lut.mem"))
      U_RC(.clk,.rst,.in_valid(rc_in),.op(3'd0),.x(rc_x),.out_valid(rc_v),.result(rc_r));

    typedef enum logic [5:0] {S_IDLE,
        X_PREP, X_ISS, X_COL, X_JUDGE,                    // the cheap look's verdict; the prescan: the distances of the input triangle to the planes that need it
        D_START, D_ISS, D_COL, D_JUDGE,                   // the distances of the polygon's vertices (pipelined), the verdict
        E_EDGE,                                           // the edge walk
        T_DEN, T_DENW, T_RCPW, T_N1W, T_N2W, T_N3W, T_MULW,   // t of a crossing edge
        L_START, L_RUN, L_DRAIN,                          // the pipelined lerp of the enabled attributes
        P_NEXT, P_SKIP,                                   // the plane is done (walked / untouched)
        O_START, O_PAIR, O_LAND, O_VALID, O_HOLD,         // the output triangles
        S_DONE} st_t; st_t cs;
    reg [2:0] plane; reg [3:0] vi, ei, ok, ci;           // vertex / edge / output triangle / collected index
    reg [1:0] ov; reg [4:0] pr;                           // output vertex 0..2, attribute pair
    reg       fvv;                                        // D_ISS: the fetched vertex vi's operands are on the ports
    reg [4:0] rin, rout; reg [WC-1:0] din, dout, treg;
    reg [WC-1:0] den, r0;                                 // t's denominator d_in - d_out and its first reciprocal
    // the pipelined lerp: the walk over the enabled attributes (l_ak on the fetch ports), the queues that carry the inside
    // value and the attribute from the subtraction's issue to the addition's (inq) and from the addition's issue to its
    // result (outq), and the kind of every adder result in issue order (kq: 0 = a difference -> the multiplier, 1 = final).
    // 16 entries each: an inq entry lives the adder's latency + the multiplier's + 2 cycles (13), and the walk issues one
    // a cycle until the first product lands.
    reg        l_iss; reg [5:0] l_ak, l_n_iss, l_n_fin;
    reg [WC-1:0] inq [0:15]; reg [5:0] inq_ak [0:15]; reg [3:0] inq_wp, inq_rp;
    reg [5:0]  outq [0:15]; reg [3:0] outq_wp, outq_rp;
    reg        kq [0:15]; reg [3:0] kq_wp, kq_rp;
    function automatic [5:0] nxt_ak(input [5:0] a);    // the next enabled attribute after a (NATTR when none is left)
        nxt_ak = 6'(NATTR);
        for (int k = NATTR-1; k > 0; k--) if (6'(k) > a && aen(6'(k))) nxt_ak = 6'(k);
    endfunction
    // the output copy walks only the ENABLED attribute pairs: a masked-out varying's words of tri_out keep
    // what they held, which the caller never reads (a_setup's difference stream and record take fsmask's
    // varyings only; the clipper itself lerps and fetches enabled attributes only). With two varyings 6 pairs of 18.
    function automatic [4:0] nxt_pr(input [4:0] p);    // the next enabled pair after p (NPAIR when none is left)
        nxt_pr = 5'(NPAIR);
        for (int k = NPAIR-1; k > 0; k--) if (5'(k) > p && aen(6'(2*k))) nxt_pr = 5'(k);
    endfunction
    reg [WC-1:0] xyq [0:15]; reg xyq_hi [0:15]; reg [3:0] xy_wp, xy_rp;   // the x / y operands of the guard planes, in issue order (the mul's latency); hi: a g_hi plane
    reg       any_out, all_out;
    // the prescan (the input triangle against the planes in one pipelined batch, three issues a plane): per plane the three
    // distances and whether any / every vertex is outside; while the polygon is still the input triangle (orig) a plane
    // without an outside vertex is skipped at once and the first clipping plane uses the prescanned distances. (A line's
    // vertex 2 is its vertex 0: any / every over the three is any / every over the two ends.)
    // THE CHEAP LOOK comes first (below, with the trivial accept): a plane every vertex is certainly inside is not
    // scanned (x_need clear: its verdict is "untouched", as the scan would find), and a triangle with every vertex
    // certainly outside one of planes 0..2 is dropped without a scan (x_rej: the scan would find that plane's x_all).
    // The scan issues the planes of x_need in order, three vertices each.
    reg [6:0] x_any, x_all, x_need; reg orig, x_rej;
    reg [2:0] xi_pl, xc_pl; reg [1:0] xi_v, xc_v;        // issue / collect: plane (7: none left), vertex
    // the prescanned distances: per vertex a small RAM over the planes, written as the results land; read, the three
    // vertices of one plane at once, when the first clipping plane is taken: plane 0 at the verdict (X_JUDGE), the plane
    // after the current one while planes are skipped (P_SKIP)
    wire [2:0] xd_ra = (cs == X_JUDGE) ? 3'd0 : plane + 3'd1;
    wire [WC-1:0] xd [0:2];
    genvar gx;
    generate for (gx = 0; gx < 3; gx = gx + 1) begin : XD
        (* ram_style="distributed" *) reg [WC-1:0] m [0:7];
        always @(posedge clk) if ((cs == X_ISS || cs == X_COL) && as_v && xc_v == 2'(gx)) m[xc_pl] <= as_r;
        assign xd[gx] = m[xd_ra];
    end endgenerate
    function automatic [2:0] nxt_pl(input [2:0] p, input [6:0] need);   // the next plane to scan after p (7 when none is left)
        nxt_pl = 3'd7;
        for (int k = 6; k > 0; k--) if (3'(k) > p && need[k]) nxt_pl = 3'(k);
    endfunction
    function automatic [5:0] akb_of(input [2:0] p);       // the second fetch port's attribute for plane p: w, z, x or y
        akb_of = (p == 3'd1 || p == 3'd2) ? 6'd2 : (p == 3'd3 || p == 3'd4) ? 6'd0 : (p >= 3'd5) ? 6'd1 : 6'd3;
    endfunction
    wire [3:0] nxt = (ei == n_in - 4'd1) ? 4'd0 : ei + 4'd1;
    wire ia = ~dv[ei][WC-1], ib = ~dv[nxt][WC-1];
    wire gplane = plane[2] | (plane == 3'd3);            // planes 3..6: a product first
    wire [5:0] akb_of_plane = (plane == 3'd1 || plane == 3'd2) ? 6'd2 : (plane == 3'd3 || plane == 3'd4) ? 6'd0 : 6'd1;
    function automatic [4:0] tri_ref(input [1:0] v, input [3:0] k);   // the fan's triangle k: vertices 0, k, k + 1 (a line: 0, 1, 0)
        tri_ref = (v == 2'd0) ? pin[0] : (v == 2'd1) ? pin[k] : ln ? pin[0] : pin[k + 4'd1];
    endfunction
    // TRIVIAL ACCEPT: a triangle certainly inside all seven planes passes at once, without the 21-issue prescan
    // (as long as the rest of a small triangle's setup). Per vertex: w >= 2^-7 (plane 0) from its sign and exponent;
    // |z| <= w (planes 1, 2) from the two magnitudes compared as integers — exact, because the depth of a perspective
    // view is a little below w with w's exponent for every vertex beyond a few near distances: z + w and w - z are then
    // positive or exactly zero, and the adder's zero is +0; |x| < 2^kx w (planes 3, 4) from the exponents with
    // 2^kx <= min(gxhi, -gxlo), i.e. kx = min(e(gxhi), e(gxlo)) - B for gxhi > 0 > gxlo: e(x) < e(w) + kx; y likewise.
    // The prescan would find no vertex outside either: the result is the same, only sooner. An infinite or NaN z is left
    // to the prescan.
    //   The same tests, kept apart per plane, are the cheap look at a triangle that is not accepted at once. A vertex
    // with w >= 2^-7 is CERTAINLY INSIDE plane 0; plane 1 as well when its z is zero, positive, or (not z0) negative
    // with |z| <= w; plane 2 when its z is zero, negative, or positive with |z| <= w; planes 3, 4 by the x rule and
    // planes 5, 6 by the y rule above. A vertex is CERTAINLY OUTSIDE plane 0 when w is finite and negative or of an
    // exponent below 2^-7's; outside plane 1 with z0 when z is finite, negative and not zero, without z0 when z and w
    // are finite and either w is negative (not zero) with z negative or zero — the sum of two negatives — or z is
    // negative, at least 2^-7 in magnitude and larger than a w that is not negative (the difference is far above the
    // smallest number, so its sign is z's); outside plane 2 when w >= 2^-7 and z is finite, positive and |z| > w. Each
    // is the sign the plane's distance would have (model: quick_planes(), checked against the distances by
    // check_quick_accept()).
    function automatic [EXP_W-1:0] ex(input [W-1:0] v); ex = v[MAN_W +: EXP_W]; endfunction
    wire [EXP_W:0] kxe = (ex(gxhi) < ex(gxlo)) ? {1'b0, ex(gxhi)} : {1'b0, ex(gxlo)};   // min exponent (+ B)
    wire [EXP_W:0] kye = (ex(gyhi) < ex(gylo)) ? {1'b0, ex(gyhi)} : {1'b0, ex(gylo)};
    // the rules' constants kx and ky and whether they hold at all are REGISTERS: gb is a level, set a cycle before the look
    // at the latest
    reg gx_ok, gy_ok; reg signed [EXP_W+1:0] kx, ky;
    always @(posedge clk) begin
        gx_ok <= !gxhi[W-1] && ex(gxhi) != 0 && gxlo[W-1] && ex(gxlo) != 0;
        gy_ok <= !gyhi[W-1] && ex(gyhi) != 0 && gylo[W-1] && ex(gylo) != 0;
        kx <= $signed({1'b0, kxe}) - $signed((EXP_W+2)'(BIAS)); ky <= $signed({1'b0, kye}) - $signed((EXP_W+2)'(BIAS));
    end
    wire [2:0] v_c0, v_c1, v_c2, v_cx, v_cy, v_o0, v_o1, v_o2;     // per vertex: certainly inside plane 0 / 1 / 2 / 3, 4 / 5, 6; certainly outside 0 / 1 / 2
    genvar gv;
    generate for (gv = 0; gv < 3; gv = gv + 1) begin : TA
        wire [W-1:0] vx = verts_in[(gv*NATTR + 0)*W +: W], vy = verts_in[(gv*NATTR + 1)*W +: W],
                     vz = verts_in[(gv*NATTR + 2)*W +: W], vw4 = verts_in[(gv*NATTR + 3)*W +: W];
        wire signed [EXP_W+1:0] ewx = $signed({2'b00, ex(vw4)}) + kx, ewy = $signed({2'b00, ex(vw4)}) + ky;   // e(w) + kx, ky
        wire wok = !vw4[W-1] && ex(vw4) >= EXP_W'(BIAS - 7);          // w >= 2^-7
        wire zz  = ex(vz) == 0, zfin = ex(vz) != EXP_W'(INF_E), zs = vz[W-1];
        wire wz  = ex(vw4) == 0, wfin = ex(vw4) != EXP_W'(INF_E), ws = vw4[W-1];
        wire zle = vz[W-2:0] <= vw4[W-2:0];                          // |z| <= |w|, the magnitudes as integers
        assign v_c0[gv] = wok;
        assign v_c1[gv] = wok && (zz || (zfin && (!zs || (!z0 && zle))));   // z0: a negative z is outside plane 1 (z + 0 keeps its sign; a zero adds to +0)
        assign v_c2[gv] = wok && (zz || (zfin && (zs || zle)));
        assign v_cx[gv] = wok && (ex(vx) == 0 || $signed({2'b00, ex(vx)}) < ewx);
        assign v_cy[gv] = wok && (ex(vy) == 0 || $signed({2'b00, ex(vy)}) < ewy);
        assign v_o0[gv] = wfin && (ws || ex(vw4) < EXP_W'(BIAS - 7));
        assign v_o1[gv] = zfin && (z0 ? (zs && !zz)
                                      : (wfin && ((ws && !wz && (zs || zz)) ||
                                                  (zs && !zz && ex(vz) >= EXP_W'(BIAS - 7) && (!ws || wz) && !zle))));
        assign v_o2[gv] = wok && !zz && zfin && !zs && !zle;
    end endgenerate
    wire t_accept = gx_ok && gy_ok && (&v_c0) && (&v_c1) && (&v_c2) && (&v_cx) && (&v_cy);
    assign look_in = t_accept;
    wire [6:0] q_need = {{2{!(gy_ok && (&v_cy))}}, {2{!(gx_ok && (&v_cx))}}, !(&v_c2), !(&v_c1), !(&v_c0)};
    wire       q_rej  = (&v_o0) || (&v_o1) || (&v_o2);

    always @(posedge clk) begin
        if (rst) begin cs<=S_IDLE; busy<=0; tri_valid<=0; done<=0; as_in<=0; mu_in<=0; rc_in<=0; pass<=0; end
        else begin
            tri_valid<=0; done<=0; as_in<=0; mu_in<=0; rc_in<=0;
            // the distance phase's collection (results may land while later vertices are still being issued) and, for the
            // guard planes, the subtraction as each product lands
            if ((cs == D_ISS || cs == D_COL) && mu_v) begin
                as_in<=1'b1; as_op<=1'b1; xy_rp<=xy_rp+4'd1;                // planes 3, 5: g_hi w - x / y; 4, 6: x / y - g_lo w
            end
            if ((cs == D_ISS || cs == D_COL) && as_v) begin
                dv[ci]<=as_r; any_out<=any_out | as_r[WC-1]; all_out<=all_out & as_r[WC-1]; ci<=ci+4'd1;
            end
            // ---- the lerp pipeline (L_RUN / L_DRAIN): the adder's results in issue order, their kind from kq; a product lands
            //      -> its addition is issued at once (ahead of the walk, whose ports hold their attribute meanwhile)
            if ((cs == L_RUN || cs == L_DRAIN) && as_v) begin
                kq_rp<=kq_rp+4'd1;
                if (!kq[kq_rp]) mu_in<=1'b1;                                                        // t (out - in)
                else begin xmem[xad(xs, outq[outq_rp])]<=as_r; outq_rp<=outq_rp+4'd1; l_n_fin<=l_n_fin+6'd1; end   // in + t (out - in)
            end
            if (cs == L_RUN || cs == L_DRAIN) begin
                if (mu_v) begin
                    as_in<=1'b1; as_op<=1'b0; inq_rp<=inq_rp+4'd1;
                    outq[outq_wp]<=inq_ak[inq_rp]; outq_wp<=outq_wp+4'd1; kq[kq_wp]<=1'b1; kq_wp<=kq_wp+4'd1;
                end else if (cs == L_RUN && l_iss) begin : LW                                        // the walk: out - in of l_ak
                    reg [5:0] na; na = nxt_ak(l_ak);
                    as_in<=1'b1; as_op<=1'b1;
                    inq[inq_wp]<=atta; inq_ak[inq_wp]<=l_ak; inq_wp<=inq_wp+4'd1; kq[kq_wp]<=1'b0; kq_wp<=kq_wp+4'd1;
                    l_n_iss<=l_n_iss+6'd1;
                    if (na >= 6'(NATTR)) l_iss<=1'b0;
                    else begin l_ak<=na; ak<=na; akb<=na; end
                end
            end
            // the prescan's products (planes 3..6, in issue order: the x / y operand waits in xyq) and its collection
            if ((cs == X_ISS || cs == X_COL) && mu_v) begin
                as_in<=1'b1; as_op<=1'b1; xy_rp<=xy_rp+4'd1;
            end
            if ((cs == X_ISS || cs == X_COL) && as_v) begin
                x_any[xc_pl]<=x_any[xc_pl] | as_r[WC-1]; x_all[xc_pl]<=x_all[xc_pl] & as_r[WC-1];
                if (xc_v == 2'd2) begin xc_v<=2'd0; xc_pl<=nxt_pl(xc_pl, x_need); end
                else xc_v<=xc_v+2'd1;
            end
            case (cs)
                S_IDLE: if (start) begin
                    for (int i = 0; i < NATTR; i++) begin vw0[i]<=verts_in[i*W +: W]; vw1[i]<=verts_in[(NATTR + i)*W +: W]; vw2[i]<=verts_in[(2*NATTR + i)*W +: W]; end
                    busy<=1; pin[0]<=5'd0; pin[1]<=5'd1; pin[2]<=5'd2; n_in<=line ? 4'd2 : 4'd3; ln<=line; n_out<=4'd0; xs<=4'd0; plane<=3'd0; orig<=1'b1;
                    x_need<=q_need; x_rej<=q_rej; x_any<=7'd0; x_all<=q_need; xy_wp<=4'd0; xy_rp<=4'd0;   // (a plane not scanned: no vertex outside)
                    if (t_accept) begin ok<=4'd1; pass<=1'b1; cs<=O_VALID; end              // trivially inside: as X_JUDGE's pass
                    else cs<=X_PREP;
                end
                // ---- the cheap look's verdict: dropped at once, or the prescan of the planes that need it (the ports set
                //      for vertex 0 of the first one)
                X_PREP: begin : XP
                    reg [2:0] p0; p0 = x_need[0] ? 3'd0 : nxt_pl(3'd0, x_need);
                    xi_pl<=p0; xi_v<=2'd0; xc_pl<=p0; xc_v<=2'd0;
                    ra<=5'd0; rb<=5'd0; ak<=6'd3; akb<=akb_of(p0);
                    if (x_rej) cs<=S_DONE;                                // every vertex outside one of planes 0..2: nothing
                    else if (x_need == 7'd0) begin ok<=4'd1; pass<=1'b1; cs<=O_VALID; end
                    else cs<=X_ISS;
                end
                // ---- the prescan: issue (plane, vertex) = (xi_pl, xi_v) one per cycle, the ports set a cycle ahead for the next
                X_ISS: begin : XI
                    reg [2:0] npl; npl = nxt_pl(xi_pl, x_need);
                    case (xi_pl)
                        3'd0:    begin as_in<=1'b1; as_op<=1'b1; end      // w - eps
                        3'd1:    begin as_in<=1'b1; as_op<=1'b0; end      // z + w (z0: z + 0)
                        3'd2:    begin as_in<=1'b1; as_op<=1'b1; end      // w - z
                        default: begin mu_in<=1'b1; xyq[xy_wp]<=attb; xyq_hi[xy_wp]<=xi_pl[0]; xy_wp<=xy_wp+4'd1; end
                    endcase
                    if (xi_v != 2'd2) begin xi_v<=xi_v+2'd1; ra<=5'(xi_v+2'd1); rb<=5'(xi_v+2'd1); end
                    else if (npl == 3'd7) cs<=X_COL;
                    else begin xi_pl<=npl; xi_v<=2'd0; ra<=5'd0; rb<=5'd0; akb<=akb_of(npl); end
                end
                X_COL: if (xc_pl == 3'd7) cs<=X_JUDGE;
                X_JUDGE: begin                                           // the input triangle's verdict per plane
                    if (|x_all) cs<=S_DONE;                              // entirely outside one plane: nothing
                    else if (x_any == 7'd0) begin ok<=4'd1; pass<=1'b1; cs<=O_VALID; end   // inside everything: the triangle as it is, no copy
                    else if (x_any[0]) begin                             // plane 0 clips: its prescanned distances
                        for (int i = 0; i < 3; i++) dv[i]<=xd[i];
                        any_out<=1'b1; all_out<=1'b0; ei<=4'd0; n_out<=4'd0; cs<=E_EDGE;
                    end else cs<=P_SKIP;                                 // plane 0 untouched: P_SKIP advances to the first clipping plane
                end
                // ---- the distances of vertices 0 .. n_in - 1 to the plane, one issue per cycle: the ports are set for
                //      vertex vi one cycle ahead (D_START: vertex 0), D_ISS issues vi and addresses vi + 1
                D_START: begin
                    ra<=pin[0]; rb<=pin[0]; ak<=6'd3; akb<=akb_of_plane; vi<=4'd0; fvv<=1'b1; ci<=4'd0;
                    xy_wp<=4'd0; xy_rp<=4'd0; any_out<=1'b0; all_out<=1'b1; cs<=D_ISS;
                end
                D_ISS: begin
                    if (fvv) begin
                        case (plane)
                            3'd0:    begin as_in<=1'b1; as_op<=1'b1; end      // w - eps
                            3'd1:    begin as_in<=1'b1; as_op<=1'b0; end      // z + w (z0: z + 0)
                            3'd2:    begin as_in<=1'b1; as_op<=1'b1; end      // w - z
                            default: begin mu_in<=1'b1; xyq[xy_wp]<=attb; xyq_hi[xy_wp]<=plane[0]; xy_wp<=xy_wp+4'd1; end   // g w, then - x / y
                        endcase
                    end
                    if (vi == n_in - 4'd1) begin fvv<=1'b0; cs<=D_COL; end
                    else begin vi<=vi+4'd1; ra<=pin[vi+4'd1]; rb<=pin[vi+4'd1]; end
                end
                D_COL: if (ci == n_in) cs<=D_JUDGE;                      // every result collected (above, in issue order)
                D_JUDGE: begin
                    if (all_out) cs<=S_DONE;                             // nothing left
                    else if (!any_out) cs<=P_SKIP;                       // untouched: the polygon stays
                    else begin ei<=4'd0; n_out<=4'd0; cs<=E_EDGE; end
                end
                // ---- the edge walk: ei -> nxt (a line: the edge 0 -> 1 alone crosses; at end 1 only that end is kept)
                E_EDGE: begin
                    if (ia) begin pout[n_out]<=pin[ei]; n_out<=n_out+4'd1; end
                    if (ia != ib && !(ln && ei != 4'd0)) begin                        // a crossing: lerp from the inside vertex
                        rin<=ia ? pin[ei] : pin[nxt]; rout<=ia ? pin[nxt] : pin[ei];
                        din<=ia ? dv[ei] : dv[nxt];  dout<=ia ? dv[nxt] : dv[ei];
                        cs<=T_DEN;
                    end else if (ei == n_in - 4'd1) cs<=P_NEXT;
                    else ei<=ei+4'd1;
                end
                // t = d_in / (d_in - d_out): den, r0 = rcp(den rounded to the shader format), then in the clip format
                // den r0, 2 - den r0, r0 (2 - den r0), and d_in times that
                T_DEN:  begin as_op<=1'b1; as_in<=1'b1; cs<=T_DENW; end
                T_DENW: if (as_v) begin den<=as_r; rc_x<=c24(as_r); rc_in<=1'b1; cs<=T_RCPW; end
                T_RCPW: if (rc_v) begin r0<=cw(rc_r); mu_in<=1'b1; cs<=T_N1W; end
                T_N1W:  if (mu_v) begin as_op<=1'b1; as_in<=1'b1; cs<=T_N2W; end
                T_N2W:  if (as_v) begin mu_in<=1'b1; cs<=T_N3W; end
                T_N3W:  if (mu_v) begin mu_in<=1'b1; cs<=T_MULW; end
                T_MULW: if (mu_v) begin treg<=mu_r; cs<=L_START; end
                // the lerp xmem[xs][k] = in + t (out - in) of every enabled attribute k, pipelined (the block above the case)
                L_START: begin                                            // attribute 0 (x) on the ports, the queues empty
                    ak<=6'd0; akb<=6'd0; ra<=rin; rb<=rout; l_ak<=6'd0; l_iss<=1'b1; l_n_iss<=6'd0; l_n_fin<=6'd0;
                    inq_wp<=4'd0; inq_rp<=4'd0; outq_wp<=4'd0; outq_rp<=4'd0; kq_wp<=4'd0; kq_rp<=4'd0; cs<=L_RUN;
                end
                L_RUN:   if (!l_iss) cs<=L_DRAIN;                        // the last difference is issued
                L_DRAIN: if (l_n_fin == l_n_iss) begin                   // every result is in the intersection's slot
                    pout[n_out]<={1'b1, xs}; n_out<=n_out+4'd1; xs<=xs+4'd1;
                    if (ei == n_in - 4'd1) cs<=P_NEXT; else begin ei<=ei+4'd1; cs<=E_EDGE; end
                end
                // ---- the plane is done: the output polygon becomes the input of the next plane (P_NEXT) or stays (P_SKIP);
                //      after the last plane the fan goes out. While the polygon is still the input triangle (orig) the next
                //      plane's verdict comes from the prescan: skipped, or walked with the prescanned distances
                P_NEXT: begin
                    for (int i = 0; i < NP; i++) pin[i]<=pout[i];
                    n_in<=n_out; orig<=1'b0;
                    if (n_out < (ln ? 4'd2 : 4'd3)) cs<=S_DONE;
                    else if (plane == 3'd6) begin ok<=4'd1; cs<=O_START; end
                    else begin plane<=plane+3'd1; cs<=D_START; end
                end
                P_SKIP: begin : PS
                    reg [2:0] pn; pn = plane + 3'd1;
                    if (plane == 3'd6) begin ok<=4'd1; cs<=O_START; end
                    else if (!orig) begin plane<=pn; cs<=D_START; end
                    else if (!x_any[pn]) begin plane<=pn; cs<=P_SKIP; end   // untouched: on to the plane after
                    else begin                                                // the first clipping plane: its prescanned distances
                        plane<=pn; for (int i = 0; i < 3; i++) dv[i]<=xd[i];
                        any_out<=1'b1; all_out<=1'b0; ei<=4'd0; n_out<=4'd0; cs<=E_EDGE;
                    end
                end
                // ---- output: triangle ok of the fan (0, ok, ok + 1), two attributes per cycle (the ports set a cycle ahead)
                O_START: begin ov<=2'd0; pr<=5'd0; ra<=tri_ref(2'd0, ok); rb<=tri_ref(2'd0, ok); ak<=6'd0; akb<=6'd1; pass<=1'b0; cs<=O_PAIR; end
                O_PAIR: begin : OP                                  // (the pair itself: the ow_* block below)
                    reg [4:0] np; np = nxt_pr(pr);
                    if (np >= 5'(NPAIR)) begin                      // the vertex's last enabled pair
                        pr<=5'd0; ak<=6'd0; akb<=6'd1;
                        if (ov == 2'd2) cs<=O_LAND;
                        else begin ov<=ov+2'd1; ra<=tri_ref(ov+2'd1, ok); rb<=tri_ref(ov+2'd1, ok); end
                    end else begin pr<=np; ak<=6'(2*np); akb<=6'(2*np+1); end
                end
                O_LAND:  cs<=O_VALID;                                // (the last pair is being rounded)
                O_VALID: begin tri_valid<=1'b1; cs<=O_HOLD; end
                O_HOLD:  if (tri_ack) begin
                    if (ok + 4'd2 >= n_in) cs<=S_DONE;                                  // (0, k, k+1) was the last
                    else begin ok<=ok+4'd1; cs<=O_START; end
                end
                S_DONE:  begin busy<=0; done<=1'b1; cs<=S_IDLE; end
                default: cs<=S_DONE;
            endcase
        end
    end
    always @(posedge clk) begin
        prof_work <= (cs != S_IDLE) && (cs != O_VALID) && (cs != O_HOLD) && (cs != S_DONE);
        prof_full <= (cs == S_IDLE) && start && !t_accept;
    end
    // the output pair's registers and write (no reset: a stray write after a reset lands in words no triangle is read from)
    always @(posedge clk) begin
        ow_v <= (cs == O_PAIR); ow_i <= 7'(ov)*7'(NPAIR) + 7'(pr); ow_a <= atta; ow_b <= attb;
        or_a <= c24(ow_a); or_b <= c24(ow_b);
        for (int g = 0; g < 3*NPAIR; g++) begin
            or_oh[g] <= ow_v && (ow_i == 7'(g));
            if (or_oh[g]) begin twe[g] <= or_a; two[g] <= or_b; end
        end
    end
    // the operands of the two shared units, loaded every cycle (as_in / mu_in say when they count). The fetch ports' words
    // come last in the selection. The adder: a product as it lands (the lerp: in + t (out - in); t: 2 - den r0; a guard
    // plane: its subtraction), else t's denominator, the lerp's difference or the distance of plane 0, 1 or 2; the
    // multiplier: a guard plane's product, else a step of t or of the lerp
    wire        iss   = (cs == X_ISS) | (cs == D_ISS);
    wire [2:0]  ipl   = (cs == X_ISS) ? xi_pl : plane;
    wire        lrp   = (cs == L_RUN) | (cs == L_DRAIN);
    wire [W-1:0]  ig  = (ipl == 3'd3) ? gxhi : (ipl == 3'd4) ? gxlo : (ipl == 3'd5) ? gyhi : gylo;
    wire [WC-1:0] xyh = xyq[xy_rp];
    wire        xyh_hi = xyq_hi[xy_rp];
    wire        sa_a  = ~mu_v & iss & ~ipl[0];                                        // as_a: port a (planes 0, 2)
    wire        sa_b  = ~mu_v & ((cs == L_RUN) | (iss & ipl[0]));                     //       port b (the lerp, plane 1)
    wire        sb_a  = ~mu_v & ((cs == L_RUN) | (iss & ipl[0] & ~z0));               // as_b: port a (the lerp, plane 1: z + w)
    wire        sb_b  = ~mu_v & iss & ipl[1];                                         //       port b (plane 2)
    wire [WC-1:0] a_oth = mu_v ? (lrp ? inq[inq_rp] : (cs == T_N1W) ? TWO : xyh_hi ? mu_r : xyh) : (cs == T_DEN) ? din : '0;
    wire [WC-1:0] b_oth = mu_v ? ((lrp | (cs == T_N1W) | ~xyh_hi) ? mu_r : xyh) : (cs == T_DEN) ? dout :
                          (iss & (ipl == 3'd0)) ? cw(WEPS) : '0;
    wire [WC-1:0] m_oth = iss ? '0 : (cs == T_RCPW) ? cw(rc_r) : (cs == T_N3W) ? mu_r : as_r;
    always @(posedge clk) begin
        as_a <= ({WC{sa_a}} & atta) | ({WC{sa_b}} & attb) | a_oth;
        as_b <= ({WC{sb_a}} & atta) | ({WC{sb_b}} & attb) | b_oth;
        mu_a <= iss ? cw(ig) : (cs == T_RCPW) ? den : (cs == T_N2W) ? r0 : (cs == T_N3W) ? din : treg;
        mu_b <= ({WC{iss}} & atta) | m_oth;
    end
    // synthesis translate_off
    // the lerp's queues: a write never lands on an entry still waiting, a read never finds its queue empty
    always @(posedge clk) if (!rst && (cs == L_RUN || cs == L_DRAIN)) begin
        if (4'(inq_wp - inq_rp) == 4'd15 || 4'(outq_wp - outq_rp) == 4'd15 || 4'(kq_wp - kq_rp) == 4'd15)
            $fatal(1, "clip_near: a lerp queue is full (inq %0d, outq %0d, kq %0d)", 4'(inq_wp - inq_rp), 4'(outq_wp - outq_rp), 4'(kq_wp - kq_rp));
        if (as_v && kq_wp == kq_rp) $fatal(1, "clip_near: an adder result that no issue owns");
        if (mu_v && inq_wp == inq_rp) $fatal(1, "clip_near: a product that no difference owns");
    end
    // a product never lands in the cycle of an issue of plane 0, 1 or 2 or of t's denominator: the adder takes one pair
    always @(posedge clk) if (!rst && mu_v && ((cs == T_DEN) || (cs == X_ISS && xi_pl < 3'd3) || (cs == D_ISS && fvv && plane < 3'd3)))
        $fatal(1, "clip_near: a product lands in the cycle of another issue to the adder");
    // synthesis translate_on
endmodule
`default_nettype wire
