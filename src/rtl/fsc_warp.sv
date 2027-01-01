// fsc_warp — one warp slot of the fragment core (a part of shader_core_fs2's frame; the frame has NWARP): the S stage's
// per-warp state. The prefetch queue with its head and next-word registers and their decoded classes, the head
// micro-op's fields (decoded one cycle ahead), the scoreboard (a pending bit per scalar register) with the registered
// operand hazards, the active / killed lane masks, the IF and loop stacks, the control flow, and the decision whether
// the head micro-op can issue this cycle (ready) — with this warp's grant: ready and no warp ahead of it in retire
// order ready.
//   Protocols. launch (with ap, in_active), retire (with rp), pre_start (with ap): strobes. rdy_i: every warp's ready
//   bit (this warp's own bit is not read: it is formed here), combinational; rdy_o / grant_o: this warp's, combinational
//   from the shared state's registers and the other warps' ready bits. The head micro-op's bundle (ins_o .. xc_o): levels,
//   valid under the grant. fq_*: the fetched word, a strobe (fq_v) with the warp and the epoch it was fetched for;
//   fgo_r / fsel_r: this cycle's program read is fsel_r's; qreq_o / qlow_o / qfpc_o / qep_o: the fetch request, its
//   address and epoch (levels). ec_* / bw_*: scoreboard clears, strobe + {warp, register}. The shared S state (write
//   slots, feeder, in-flight flags, predicate, accumulator readiness, TEX owner): levels, registers of their parts.
`default_nettype none
module fsc_warp import fsc_pkg::*; #(
    parameter int G = 0,                        // this warp slot
    parameter int NL = 16,
    parameter int NWARP = 4, WW = 2,            // warps; a warp index
    parameter int AW = 12,                      // a program address
    parameter int QD = 4,                       // prefetch queue depth
    parameter int MADD_LAT = 6, ADDSUB_LAT = 3,
    parameter int LDV_MODE = 0,
    parameter bit TEX2 = 1'b0,
    parameter bit STO2 = 1'b1,
    parameter int WR_LATE = 1,
    parameter bit QR_UNI = 1'b1,                // every kind's feed is equally long
    parameter int DT_SFU = 22, DT_SC = 19, DT_CVT = 9, DT_IMUL = 10, TKW = 23,   // the collectors' take cycles after an issue
    parameter int HW = 3                        // the feeder's hold count
)(
    input  wire clk, rst,
    // the slots
    input  wire        launch,
    input  wire [WW-1:0] ap, rp,
    input  wire [NL-1:0] in_active,
    input  wire        pre_start,
    input  wire        retire,
    input  wire        ol_own_w,                // this slot's output store is still being read
    // the arbiter
    input  wire [NWARP-1:0] rdy_i,
    output wire        rdy_o, grant_o,
    // the prefetch
    input  wire        fgo_r,
    input  wire [WW-1:0] fsel_r,
    input  wire        fq_v,
    input  wire [WW-1:0] fq_w,
    input  wire [1:0]  fq_ep,
    input  wire [63:0] fq_ins,
    input  wire [CLS_W-1:0] fq_cls,
    output wire        qreq_o, qlow_o,
    output wire [AW-1:0] qfpc_o,
    output wire [1:0]  qep_o,
    // scoreboard clears: a scheduled result one cycle before its write, a buffered result at its write
    input  wire        ec_v,
    input  wire [WW-1:0] ec_w,
    input  wire [6:0]  ec_a,
    input  wire        bw_v,
    input  wire [WW-1:0] bw_w,
    input  wire [6:0]  bw_a,
    // this warp's predicate and accumulator readiness; a chain step's landing
    input  wire [NL-1:0] pred_w,
    input  wire        pred_pend_w, acc1_rdy_w, acc2_rdy_w,
    input  wire [3:0]  ldv_rdy_w,
    input  wire        ldv_land,
    input  wire [WW-1:0] acc_land_w,
    input  wire [1:0]  ldv_land_c,
    // TEX: the coordinate staging is owned / every entry is live
    input  wire        tex_own_v, tex_full,
    // write slots, LDV_MODE 1's hold, the quarter-rate feeder and in-flight flags
    input  wire [WBW-1:0] wb_busy,
    input  wire        mblk_i,
    input  wire [TKW-1:0] tk,
    input  wire [HW-1:0] qr_hold,
    input  wire        qf_sfu, qf_sc, qf_cvt, qf_imul, inf_idiv, idiv_ready,
    // the warp's levels and its head micro-op's bundle
    output wire        busy_o, fin_o, err_o, first_o, last_o, tex1_o, two_o, late_o, pa_o, ph_o,
    output wire [3:0]  xc_o,
    output wire [WBW-1:0] wbm_o,
    output wire [63:0] ins_o,
    output wire [CLS_W-1:0] cls_o,
    output wire [1:0]  rc_o, wc_o,
    output wire [2:0]  mk_o,
    output wire [NL-1:0] am_o, sm_o, kill_o
);
    localparam int gw = G;
    localparam bit LDV1 = (LDV_MODE != 0), LDVR = (LDV_MODE == 1), LDV2P = (LDV_MODE == 2);   // one issued micro-op / the ring / the second adder
    localparam int QCW = $clog2(QD + 1);
    localparam int QPW = (QD > 1) ? $clog2(QD) : 1;             // queue pointers (QD a power of two)
    // micro-ops of an instruction
    function automatic [3:0] n_uops(input [CLS_W-1:0] cls, input [3:0] wm);
        if (cls[C_DP4]) n_uops = 4'd4 + 4'(popc(wm));
        else if (cls[C_DP]) n_uops = 4'd3 + 4'(popc(wm));
        // LDV1: one micro-op per component (its lambda2 step is not issued); else lambda1 steps at ui = 0.., lambda2 at ui = 4..
        else if (cls[C_LDVI]) n_uops = LDV1 ? 4'(popc(wm)) : (4'd4 + 4'(popc(wm)));
        else if (cls[C_STO]) n_uops = STO2 ? 4'd2 : 4'd4;
        // TEX (wm = the coordinate set here, uop_dec): TEX2 one micro-op per PAIR (x y / z w) the set touches, else one per
        // component — and at least two: the micro-ops carry the checks for earlier writers of rd, three components in the
        // first and the fourth in the second (a one-coordinate set repeats its coordinate; no compiler emits one)
        else if (cls[C_TEX]) n_uops = TEX2 ? (4'(|wm[1:0]) + 4'(|wm[3:2])) : ((popc(wm) < 3'd2) ? 4'd2 : 4'(popc(wm)));
        else if (cls[C_WR]) n_uops = 4'(popc(wm));
        else n_uops = 4'd1;
    endfunction
    function automatic [UW-1:0] uop_dec(input [63:0] w, input [CLS_W-1:0] c, input [2:0] ui);
        reg [3:0] wm, tm, nu; reg [2:0] nst, mk; reg dpfin, last, sto2, tex2, tex1, pr; reg [1:0] dp_rc, cur, wc, rc, c2;
        reg [5:0] oth;
        wm = c[C_STO] ? 4'hF : f_wm(w);
        sto2 = STO2 & c[C_STO];
        tex2 = TEX2 & c[C_TEX];
        tex1 = ~TEX2 & c[C_TEX];
        // TEX: one micro-op per component of its coordinate set (ISA bits [9:6]; 0 = all four, the legacy encoding):
        // a 2D sampler's TEX fetches s, t (+ the bias / lod in w) only — 2 or 3 micro-ops instead of 4
        tm = c[C_TEX] ? ((f_cm(w) == 4'd0) ? 4'hF : f_cm(w)) : wm;
        nu = n_uops(c, tm);
        last = (4'(ui) + 4'd1 == nu);
        nst = c[C_DP4] ? 3'd4 : 3'd3;                               // DP: accumulator steps before the finals
        dpfin = c[C_DP] & (ui >= nst);
        dp_rc = (ui == 3'd0) ? 2'd0 : (ui == 3'd1) ? 2'd2 : (ui == 3'd2) ? 2'd1 : 2'd3;
        cur = c[C_DP] ? 2'(ui - nst) : ui[1:0];
        if (tex1 && (3'(ui) >= popc(tm))) cur = 2'(popc(tm) - 3'd1);  // (a one-coordinate set's second micro-op: the coordinate again)
        wc = comp_of(tm, cur);                                      // TEX micro-op k: the k-th coordinate of its set
        // TEX, the earlier writers of rd (WAW). A TEX reads one register, so the hazard bits of sources 1 and 2 are free:
        // their addresses name components of rd — the first micro-op checks the three components other than the set's
        // first (that one through rda, as always), every later one the remaining fourth. Each bit counts only if the TEX
        // writes that component (masked with wm where the hazard bits load). Complete for every coordinate set
        // (tests/fs2_texwaw.sasm).
        oth = rd_others(comp_of(tm, 2'd0));
        // STO2: micro-op k stores components 2k (source 0's address: rs0[swz[2k]]) and 2k + 1 (source 1's address:
        // rs0[swz[2k + 1]], read through copy 1 with source 0's modifier)
        if (sto2) wc = {ui[0], 1'b0};
        // TEX2: one micro-op per coordinate PAIR the set touches (pair 0 = x y, pair 1 = z w): the even component
        // through source 0 / read copy 0, the odd one through source 1's address rs0[swz[odd]] / read copy 1
        // — so each staging component has ONE source (pairing in set order would put a 2 : 1 mux on its 1 536
        // bits). A pair with one component in the set reads it on both (wc = c2). The 2D set is one micro-op, .xyw /
        // .xyz / all four are two. c2 travels to X in source 2's component field, which a TEX does not use. (The
        // earlier writers of rd: hzr below.)
        c2 = wc;
        if (tex2) begin
            pr = ui[0] | ~(|tm[1:0]);                                // the micro-op's pair: the first present one, then pair 1
            wc = tm[{pr, 1'b0}] ? {pr, 1'b0} : {pr, 1'b1};
            c2 = tm[{pr, 1'b1}] ? {pr, 1'b1} : {pr, 1'b0};
        end
        rc = (c[C_DP] & ~dpfin) ? dp_rc : wc;
        mk = MK_N;
        if (c[C_DP]) mk = dpfin ? MK_F : (ui == 3'd0) ? MK_P1 : (ui == 3'd1) ? MK_P2 : (ui == 3'd2) ? MK_A1 : MK_A2;
        else if (c[C_LDVI]) mk = ui[2] ? MK_L1 : MK_L0;
        uop_dec = {(ui == 3'd0), last, dpfin, mk, rc, wc,
                   f_rs(w, 2'd0), swz_c(f_swz(w, 2'd0), rc),
                   tex2 ? {f_rs(w, 2'd0), swz_c(f_swz(w, 2'd0), c2)} :
                   tex1 ? {f_rd(w), (ui == 3'd0) ? oth[1:0] : oth[5:4]} :
                   sto2 ? {f_rs(w, 2'd0), swz_c(f_swz(w, 2'd0), rc | 2'd1)} : {f_rs(w, 2'd1), swz_c(f_swz(w, 2'd1), rc)},
                   tex2 ? {f_rd(w), c2} :
                   tex1 ? {f_rd(w), (ui == 3'd0) ? oth[3:2] : oth[5:4]} : {f_rs(w, 2'd2), swz_c(f_swz(w, 2'd2), rc)}, f_rd(w), wc};
    endfunction
    // the index of the micro-op after ui, kept in a register of its own so uop_dec starts from a register: an LDV goes
    // from its last lambda1 step to ui = 4 (a compare + subtract inside uop_dec costs ≈ 1 ns in the hz paths)
    function automatic [2:0] uop_nxt(input [63:0] w, input [CLS_W-1:0] c, input [2:0] ui);
        uop_nxt = (!LDV1 && c[C_LDVI] && (ui + 3'd1 == popc(f_wm(w)))) ? 3'd4 : ui + 3'd1;
    endfunction
    wire mblk = LDVR & mblk_i;                                      // (a constant without LDV_MODE 1)
    // oldest ready warp first. The grant is formed per warp (the select, then "sel == gw" per warp, then
    // the pending updates would be one long path): grant[w] = w ready and no warp ahead of it in rp order ready — a
    // function of rdy_v and rp only; sel / issue follow from the grants
    function automatic [NWARP-1:0] older_of(input int w, input int r);  // the warps ahead of w in the order rp, rp+1, ..
        older_of = '0;
        for (int v = 0; v < NWARP; v++) if ((v - r + NWARP) % NWARP < (w - r + NWARP) % NWARP) older_of[v] = 1'b1;
    endfunction
    wire [NWARP-1:0] rdy_v;                                         // every warp's ready bit: this warp's own from here
    genvar gk;
    generate for (gk = 0; gk < NWARP; gk = gk + 1) begin : RV
        assign rdy_v[gk] = (gk == G) ? rdy_o : rdy_i[gk];
    end endgenerate
    // the grant twice, each with its own logic: one drives this warp's registers, the other leaves for the issue bus
    (* keep = "true" *) wire grant_w = rdy_v[G] & ~|(rdy_v & older_of(G, int'(rp)));
    (* keep = "true" *) wire grant_x = rdy_v[G] & ~|(rdy_v & older_of(G, int'(rp)));
    assign grant_o = grant_x;
    (* keep = "true" *) reg rst_w = 1'b1;                       // the warp slot's own reset register
    always @(posedge clk) rst_w <= rst;
    reg busy, fin, err;
    reg [NL-1:0] active, killed;
    reg [127:0] pending;                                        // one bit per scalar register {reg, comp}
    reg [2:0]  uidx;                                            // the index of the micro-op after u (uop_nxt)
    reg [NL-1:0] st_ent [0:7], st_then [0:7]; reg [3:0] ssp;    // IF stack
    reg ssp_z, ssp_f;                                           // ssp == 0 / == 8, registers (keeps the compares out of
                                                                // the issue chain), as lsp_z / lsp_f
    reg [15:0] lcnt [0:3]; reg [AW-1:0] lpc [0:3]; reg [2:0] lsp; // loop stack: the levels BELOW the top (see lt_*)
    reg [NL-1:0] lent [0:3], lmask [0:3], cmask [0:3];          // entering / still looping / continued lanes
    // the loop stack's top as REGISTERS (otherwise `lsp` -> the lsp-1 index -> the loop-live mask
    // and the ENDL decision -> ready -> the grant -> the masks' writes is one long path):
    // lt_* = entry lsp-1 whenever lsp > 0; a push writes the old top back into the arrays at lsp-1, a pop reloads the
    // top from entry lsp-2; BRK / CONT / a repeated ENDL change the top only. lsp_z / lsp_f = lsp == 0 / == 4.
    reg [15:0] lt_cnt; reg [NL-1:0] lt_ent, lt_mask, lt_cmask; reg [AW-1:0] lt_pc; reg lsp_z, lsp_f;
    wire       lt_again = (lt_cnt > 16'd1) & (lt_mask != '0);      // the ENDL repeats
    // circular prefetch queue (head = entry q_rp, writes at q_wp; a pop moves the read pointer, not the entries:
    // moving them fans the pop's enable out to every queue register), the classes decoded at
    // the queue write
    reg [63:0] q_ins [0:QD-1]; reg [CLS_W-1:0] q_cls [0:QD-1];
    reg [QCW-1:0] q_cnt, q_alloc; reg [AW-1:0] q_fpc; reg [1:0] q_ep;
    reg [QPW-1:0] q_rp, q_wp;
    reg [QPW-1:0] q_rp1, q_rp2;                                 // q_rp + 1 / + 2, registers
    // the head word and the word after it are REGISTERS mirroring q_ins[q_rp] / q_ins[q_rp1] (they cut the path
    // pointer -> LUTRAM read -> uop_dec -> the 128 : 1 pending lookup -> hz, mostly route; q_rp1 is a register
    // for the same path). A pop moves
    // the next word up and refills the next from entry q_rp2 (or the word being written); a write into an empty /
    // one-entry queue lands in them directly. Cycle-exact: every read of ins / nx_ins sees the same values.
    reg [63:0] h_ins, n_ins; reg [CLS_W-1:0] n_cls;
    wire [63:0] ins = h_ins;
    // the address of the word after the head, read by a LOOP (the first word of its body): the words from the head to the
    // next fetch address are the q_alloc ones present or in flight (a head is there: q_alloc >= 1)
    wire [AW-1:0] ipc1 = q_fpc - AW'(q_alloc - QCW'(1));
    // the head's classes and write mask are REGISTERS, loaded with u (`q_cls[q_rp]`, an asynchronous LUTRAM
    // read, would head the select paths — 1.9 ns from the pointer to the first LUT of the ready logic); the
    // control ops are class bits too, so nothing on the ready path decodes the opcode
    reg  [CLS_W-1:0] cls; reg [3:0] wm;
    reg         iv;                                             // = (q_cnt != 0), a register
    wire [15:0] imm = ins[15:0];
    // the head micro-op's fields (registered: loaded with the next micro-op's at issue, with the next head's at
    // a pop, with the first word's when the queue was empty)
    reg  [UW-1:0] u;
    wire        first = u[37], last = u[36], dpfin = u[35];
    wire [2:0]  mk = u[34:32];
    wire [1:0]  rc = u[31:30], wc = u[29:28];
    wire [6:0]  s0a = u[27:21], s1a = u[20:14], s2a = u[13:7], rda = u[6:0];
    wire [63:0] nx_ins = (q_cnt > QCW'(1)) ? n_ins : fq_ins;   // the word after the head (the queue's refill of h_ins)
    wire [3:0]  n_wm  = n_cls[C_STO]  ? 4'hF : f_wm(n_ins);
    wire [3:0]  fq_wm = fq_cls[C_STO] ? 4'hF : f_wm(fq_ins);
    // what the head micro-op needs for its issue, decoded from its class and fields and REGISTERED with them (the ready
    // logic — every warp's ready bit, the arbiter and the enables of this warp's registers in one cycle — then starts
    // from one bit per condition)
    localparam int ND_G = 0, ND_M = 1,                          // it writes rd.wc; it is a multiply-add
                   ND_R0 = 2, ND_R1 = 3, ND_R2 = 4, ND_R3 = 5,  // the hazard bits that count
                   ND_A1 = 6, ND_A2 = 7,                        // the DP accumulators
                   ND_TX = 8, ND_PR = 9, ND_ST = 10,            // a TEX's first micro-op; the predicate; the output store
                   ND_LC = 11, ND_W1 = 12, ND_WM = 13, ND_WL = 14,   // its write cycle: one-cycle that may go late; one-cycle;
                                                                // the multiply-add's; LDV_MODE 2's second adder's
                   ND_NX = 15,                                  // never issues (END, an unsupported operation)
                   ND_VE = 16, ND_VL = 17,                      // needs an open IF; an open loop
                   NDW = 18;
    function automatic [NDW-1:0] need_dec(input [CLS_W-1:0] c, input [UW-1:0] x);
        reg fst, dpf, madd, gpr, r0, sch, one; reg [2:0] k;
        fst = x[37]; dpf = x[35]; k = x[34:32];
        madd = c[C_MADD] | c[C_DP] | c[C_LDVI];
        // it writes rd.wc (LDV1: an LDV's one micro-op does, through its automatic second step)
        gpr = c[C_WR] & ~(c[C_DP] & ~dpf) & ~(c[C_LDVI] & (k == MK_L0) & ~LDV1);
        r0 = ~c[C_N0] & ~dpf & ~c[C_LDVI];                      // reads rs0 (TEX: coordinate k)
        // scheduled writes reserve their write cycle; quarter-rate (IMUL, SFU, SIN / COS, converts) and divider
        // results are buffered (LDV1: an LDV's write slot is taken when its second step starts, not at the issue)
        sch = gpr & (madd | c[C_CMP] | c[C_ONE]) & ~(LDVR & c[C_LDVI]);
        one = sch & ((WR_LATE >= 1 && c[C_ONE]) | (WR_LATE >= 2 && c[C_CMP]));
        need_dec = '0;
        need_dec[ND_G] = gpr; need_dec[ND_M] = madd;
        need_dec[ND_R0] = r0;
        need_dec[ND_R1] = (r0 & ~c[C_N1] & ~(c[C_TEX] & ~TEX2)) | c[C_TEX];   // (TEX2: the second coordinate)
        need_dec[ND_R2] = c[C_N3] | c[C_TEX];
        need_dec[ND_R3] = gpr | c[C_TEX];
        need_dec[ND_A1] = (k == MK_A1) | (k == MK_F); need_dec[ND_A2] = (k == MK_A2) | (k == MK_F);
        need_dec[ND_TX] = c[C_TEX] & fst;
        need_dec[ND_PR] = c[C_SETP] | c[C_IF] | c[C_BRK] | c[C_CONT];
        need_dec[ND_ST] = c[C_STO] | c[C_STOZ];
        need_dec[ND_LC] = one;
        need_dec[ND_W1] = sch & ~one & ~madd;
        need_dec[ND_WM] = sch & ~one & madd & ~(LDV2P & c[C_LDVI]);
        need_dec[ND_WL] = sch & ~one & LDV2P & c[C_LDVI];
        need_dec[ND_NX] = c[C_END] | c[C_BAD];
        need_dec[ND_VE] = c[C_ELSE] | c[C_ENDIF];
        need_dec[ND_VL] = c[C_ENDL] | c[C_BRK] | c[C_CONT];
    endfunction
    reg  [NDW-1:0] nd;                                          // = need_dec(cls, u) whenever the head is valid
    wire madd_u = nd[ND_M], gpr_u = nd[ND_G];
    // TEX micro-op k reads its coordinate(s) (the RAW checks of s0a and, TEX2, s1a) and the TEX waits for every
    // earlier writer of a component of rd it writes (the WAW check on all of rd.wm: through the hazard bits of
    // sources 1 / 2 and rda, whose addresses uop_dec points at rd's components — see there; TEX2, whose one
    // micro-op has no free bits left for it: hzr below). rd.wm turns pending at the LAST micro-op (so TEX rd,
    // rd.xxxx cannot deadlock on its own bits; nothing of this warp issues in between, so a component checked at
    // any one micro-op stays clear). The first micro-op also needs the coordinate staging unowned and a live slot.
    // (Checking rd.k at micro-op k alone is not enough with coordinate sets: a 2D TEX would check rd.x and rd.y
    // only, and an earlier write to rd.z / rd.w still
    // in flight — a multiply-add or a TEX of the other arm of an IF — would clear the TEX's pending bit when it lands,
    // so a later read would take that value instead of the texel: tests/fs2_texwaw.sasm.)
    wire        tex_first = nd[ND_TX];
    wire        tex_h = tex_first & (tex_own_v | tex_full);     // tex_full: the registered compare
    // registered operand hazards (otherwise pending[s0a] (a 128:1 lookup) -> stall -> arbiter -> the other warps'
    // pending updates is one 14-level path): hz[k] = pending[address k of u] for s0a, s1a,
    // s2a, rda. Recomputed (hc) from the micro-op u is about to load — u_cand = what u gets at an issue or at an
    // empty-queue fill — with this cycle's scoreboard clears and this warp's own sets applied; while u holds, the
    // clears of its addresses take the bits down (sets come only from this warp's issue, which reloads u)
    wire iss;
    // the hazard candidate's addresses are REGISTERS (otherwise the next-word select -> uop_dec ->
    // the 128 : 1 pending lookup -> hz is one 12-level path): sa_r = the addresses of the micro-op after u in
    // the same instruction, na_r = those of the next word's first micro-op (mirroring n_ins), fa_r = those of a word that
    // arrived into a dry queue. Such a word's head micro-op loads ONE CYCLE after it arrives (fill_d; the queue is dry
    // only after a launch or a taken branch), so every load of u / hz reads the addresses from registers.
    reg  fill_d; reg [27:0] sa_r, na_r, fa_r;                  // (fill_q / pop_dry / u_load below, after q_wr)
    // the micro-op u loads: the same instruction's next (iss, not last), the next word's first (iss, last) or the
    // arrived word's first (fill_d); sa_n = the micro-op after that one (next cycle's u_same). BOTH candidates are
    // decoded from registers and the grant only selects between finished results (with the select in front of the
    // decodes, the grant -> the word select -> uop_nxt -> uop_dec -> sa_r is 11 levels). The select
    // itself is registers only: fill_d
    // (no issue that cycle, hv is off) picks the same word at index 0, else `last` picks the next word.
    wire [2:0]       us_i  = fill_d ? 3'd0 : uidx;
    wire [UW-1:0]    us_ld = uop_dec(ins, cls, us_i);           // the same word's micro-op us_i
    wire [2:0]       us_in = uop_nxt(ins, cls, us_i);
    wire [UW-1:0]    us_sa = uop_dec(ins, cls, us_in);
    wire [UW-1:0]    un_ld = uop_dec(n_ins, n_cls, 3'd0);       // the next word's first micro-op
    wire [2:0]       un_in = uop_nxt(n_ins, n_cls, 3'd0);
    wire [UW-1:0]    un_sa = uop_dec(n_ins, n_cls, un_in);
    wire             ul_nx = last & ~fill_d;                     // = (iss & last) whenever u_load
    wire [UW-1:0]    u_ld  = ul_nx ? un_ld : us_ld;
    wire [2:0]       ul_in = ul_nx ? un_in : us_in;
    wire [UW-1:0]    sa_n  = ul_nx ? un_sa : us_sa;
    wire [UW-1:0]    na_src = uop_dec((q_cnt > QCW'(2)) ? q_ins[q_rp2] : fq_ins, (q_cnt > QCW'(2)) ? q_cls[q_rp2] : fq_cls, 3'd0);   // n_ins at a pop
    wire [UW-1:0]    fq_dec = uop_dec(fq_ins, fq_cls, 3'd0);     // the arriving word's first micro-op
    wire [UW-1:0] u_cand = u_ld;                                 // (hl_c's c_wc / c_mk only)
    wire [27:0] ca_r = fill_d ? fa_r : (last ? na_r : sa_r);     // = u_ld's addresses whenever u loads: u takes them from here
    wire [6:0] ca [0:3], ua [0:3];
    assign ca[0] = ca_r[27:21]; assign ca[1] = ca_r[20:14]; assign ca[2] = ca_r[13:7]; assign ca[3] = ca_r[6:0];
    assign ua[0] = s0a; assign ua[1] = s1a; assign ua[2] = s2a; assign ua[3] = rda;
    wire ecw = ec_v & (ec_w == WW'(gw)), bww = bw_v & (bw_w == WW'(gw));
    reg [3:0] hz, hc, hclr;
    // the scoreboard SET one cycle late (iss — the end of the arbiter's chain over every warp's
    // readiness — would reach the 128 pending flops of each warp through the rda decode):
    // the issue records {rda, the TEX last micro-op's rd.wm} in registers and pending takes them next cycle. Cycle-exact:
    // hc sees the set in flight (a u load the cycle after an issue = an empty-queue fill), drained counts it, and no clear
    // of the same register can land in that cycle (a WAW issue needs the earlier write's clear this cycle or before, and
    // only this warp's issue writes)
    reg set_v, set_tv; reg [6:0] set_a; reg [4:0] set_ta; reg [3:0] set_tm;
    // the set's address one-hot in two halves (set_a's 7 -> 128 decode into the pending flops of warps
    // placed far away is too long for one cycle): set_hoh = rda[6:2] (shared by the scalar set and the
    // TEX set, whose set_ta is rda[6:2] too), set_loh = rda[1:0]
    reg [31:0] set_hoh; reg [3:0] set_loh;
    // the launch's clear of the 128 pending bits one cycle after the launch (it goes to 1 024 flops across
    // 8 warps); the first fetch lands two cycles later still, and no set or clear of
    // this slot's new occupant can exist that cycle (the previous one retired drained)
    reg lclr;
    // the LDV lambda2 hazard as a register too: set when u loads a lambda2 step whose component's lambda1
    // step has not reached its landing stage (this cycle's landing and this warp's own lambda1 issue applied), cleared
    // when it does; the per-component ldv_rdy bits are read only here, off the issue path
    reg  hl;
    wire [1:0] c_wc = u_cand[29:28]; wire [2:0] c_mk = u_cand[34:32];
    wire ldv_lw = ldv_land & (acc_land_w == WW'(gw));
    wire hl_c = ~LDV1 & (c_mk == MK_L1) & ~((ldv_rdy_w[c_wc] | (ldv_lw & (ldv_land_c == c_wc))) & ~(iss & (mk == MK_L0) & (wc == c_wc)));
    wire hl_clr = ldv_lw & (ldv_land_c == wc);
    always @* for (int k = 0; k < 4; k++) begin
        hc[k]   = (pending[ca[k]] & ~((ecw & (ec_a == ca[k])) | (bww & (bw_a == ca[k])))) |
                  (iss & ((gpr_u & (rda == ca[k])) | (cls[C_TEX] & last & wm[ca[k][1:0]] & (rda[6:2] == ca[k][6:2])))) |
                  (set_v & (set_a == ca[k])) | (set_tv & set_tm[ca[k][1:0]] & (set_ta == ca[k][6:2]));   // last cycle's set, landing now
        hclr[k] = (ecw & (ec_a == ua[k])) | (bww & (bw_a == ua[k]));
    end
    // a TEX's WAW checks. The hazard bits whose address names a component of rd — rda always, sources 1 and 2 without
    // TEX2 (uop_dec), source 2 with it — count only where the TEX writes that component: masked here, where the bits
    // load, with the candidate's class and write mask, so the stall term takes them as they are.
    wire       c_tex = ul_nx ? n_cls[C_TEX] : cls[C_TEX];        // the micro-op u loads is a TEX's; its write mask
    wire [3:0] c_wm  = ul_nx ? n_wm : wm;
    reg  [3:0] hcm;
    always @* begin
        hcm = hc;
        if (c_tex) begin
            hcm[3] = hc[3] & c_wm[ca[3][1:0]];
            hcm[2] = hc[2] & c_wm[ca[2][1:0]];
            if (!TEX2) hcm[1] = hc[1] & c_wm[ca[1][1:0]];
        end
    end
    // TEX2 only (its one micro-op of a 2D TEX has two bits for rd, not four): hzr[c] = the head is a TEX that writes
    // rd.c and an earlier write to rd.c is in flight — the same construction as hz[3], once per component of rd.
    // Without TEX2 the registers are constant 0 and fold away.
    reg  [3:0] hzr, hcr, hrclr;
    wire [4:0] car = ca[3][6:2], uar = rda[6:2];
    always @* for (int c = 0; c < 4; c++) begin
        hcr[c]   = TEX2 & c_tex & c_wm[c] &
                   ((pending[{car, 2'(c)}] & ~((ecw & (ec_a == {car, 2'(c)})) | (bww & (bw_a == {car, 2'(c)})))) |
                    (iss & ((gpr_u & (rda == {car, 2'(c)})) | (cls[C_TEX] & last & wm[c] & (rda[6:2] == car)))) |
                    (set_v & (set_a == {car, 2'(c)})) | (set_tv & set_tm[c] & (set_ta == car)));
        hrclr[c] = (ecw & (ec_a == {uar, 2'(c)})) | (bww & (bw_a == {uar, 2'(c)}));
    end
    wire stall = (nd[ND_R0] & hz[0]) | (nd[ND_R1] & hz[1]) | (nd[ND_R2] & hz[2]) |
                 (nd[ND_R3] & hz[3]) | (|hzr) |
                 (nd[ND_A1] & ~acc1_rdy_w) | hl | (nd[ND_A2] & ~acc2_rdy_w) | tex_h |
                 (nd[ND_PR] & pred_pend_w) |
                 (nd[ND_ST] & ol_own_w);                        // this slot's output store is still being read
    // the write lands 2 + latency cycles after S (latency from X2: 1, the multiply-add's MADD_LAT, LDV2P's second adder
    // behind it). WR_LATE: a one-cycle result whose own write cycle (S + 3) is taken goes to the one a multiply-add issued
    // now would get (S + MADD_LAT + 2): reserved by no other issue, since the multiply-add's is the longest fixed
    // latency and one micro-op issues a cycle — only an LDV's second step of LDV_MODE 1 / 2 can hold it, and then
    // the operation waits
    wire late = nd[ND_LC] & wb_busy[3];
    wire wbc = (nd[ND_LC] & wb_busy[3] & wb_busy[MADD_LAT + 2]) | (nd[ND_W1] & wb_busy[3]) |
               (nd[ND_WM] & wb_busy[MADD_LAT + 2]) | (LDV2P & nd[ND_WL] & wb_busy[MADD_LAT + ADDSUB_LAT + 2]);
    wire mbc = madd_u & mblk;                                    // LDV1: the lanes are kept free for waiting second steps
    // (feeds of different lengths: the collector's take cycle is another micro-op's)
    wire tkb = !QR_UNI & ((cls[C_SFU] & tk[DT_SFU]) | (cls[C_SC] & tk[DT_SC]) | (cls[C_CVT] & tk[DT_CVT]) | (cls[C_IMUL] & tk[DT_IMUL]));
    // (each of these classes is a quarter-rate one: the class bit C_QR is read for the feeder's hold only)
    wire ubusy = (cls[C_QR] & (qr_hold != '0)) | (cls[C_SFU] & qf_sfu) | (cls[C_SC] & qf_sc) |
                 (cls[C_CVT] & qf_cvt) | (cls[C_IMUL] & qf_imul) |
                 (cls[C_IDIV] & (inf_idiv | ~idiv_ready)) | tkb;
    // stack violations and unsupported ops (IOP): the instruction does not issue, the warp is killed and retires
    wire sv_st = (cls[C_IF] & ssp_f) | (nd[ND_VE] & ssp_z) | (cls[C_LOOP] & lsp_f) | (nd[ND_VL] & lsp_z);
    wire sviol = sv_st | cls[C_BAD];
    wire is_end = cls[C_END];
    // a taken branch flushes the queue one cycle after its issue (q_flush_d): the warp does not issue meanwhile
    // and the stale head is ignored
    reg  q_flush_d; reg [AW-1:0] npc_d;
    wire hv = busy & ~fin & ~err & iv & ~q_flush_d & ~fill_d;    // a valid head (loaded: not the cycle it fills)
    // (fin and err are not read here: a warp finishes at an END or after a violation, and that head stays where it is and
    // does not issue by itself)
    wire hv_r = busy & iv & ~q_flush_d & ~fill_d;
    assign rdy_o = hv_r & ~nd[ND_NX] & ~sv_st & ~stall & ~wbc & ~ubusy & ~mbc;
    wire drained = (pending == '0) & ~set_v & ~set_tv & ~pred_pend_w;
    assign iss = grant_w;
    // control flow: jump = the instruction, if it issues, is followed by the word at npc, not by the next one (npc is
    // read under jump only)
    wire [NL-1:0] loop_live = lsp_z ? {NL{1'b1}} : (lt_mask & ~lt_cmask);
    wire [AW-1:0] npc = cls[C_ENDL] ? lt_pc : imm[AW-1:0];
    reg jump;
    always @* begin
        jump = 1'b0;
        if (cls[C_BRA]) jump = 1'b1;
        else if (cls[C_ENDL] && ~lsp_z && lt_again) jump = 1'b1;
        else if (cls[C_IF] && (active & pred_w) == '0) jump = 1'b1;
        else if (cls[C_ELSE] && (st_ent[ssp-1] & ~st_then[ssp-1] & loop_live) == '0) jump = 1'b1;
    end
    wire q_pop   = iss & last;
    wire q_fet   = fgo_r & (fsel_r == WW'(gw));                 // the registered grant: this cycle's RAM read is ours
    wire q_wr    = fq_v & (fq_w == WW'(gw)) & (fq_ep == q_ep) & ~q_flush_d;
    wire fill_q  = q_wr & (q_cnt == '0);                        // a word arrives into an empty queue
    wire pop_dry = iss & last & (q_cnt == QCW'(1));             // the head leaves with at most the arriving word behind it
    wire u_load  = (iss & ~pop_dry) | fill_d;                   // u / hz / hl load this cycle
    // the request counts the read being made this cycle (the grant is a register, see fgo_r)
    wire [QCW-1:0] q_alloc_n = q_alloc + QCW'(q_fet);
    // pf: the slot is idle and its next warp's program is being fetched ahead of the launch (pre_start .. launch):
    // the queue fills and the head micro-op loads exactly as after a launch — the slot's scoreboard is clear (the
    // previous warp retired drained), so the hazard bits it loads are the launch's zeros — and nothing issues (hv
    // needs busy). The launch then only starts the execution state.
    reg  pf;
    wire pre = pre_start & (ap == WW'(gw)) & ~busy & ~pf;
    assign qreq_o = (pf | (busy & ~fin & ~err)) & (q_alloc_n < QCW'(QD));
    assign qlow_o = q_alloc_n < QCW'(2);
    assign qfpc_o = q_fpc; assign qep_o = q_ep;
    assign ins_o = ins; assign cls_o = cls; assign rc_o = rc; assign wc_o = wc; assign mk_o = mk;
    assign am_o = active; assign sm_o = active & ~killed; assign kill_o = killed;
    assign busy_o = busy; assign fin_o = fin; assign err_o = err; assign first_o = first; assign last_o = last;
    // the wb_busy bit this warp's issue would set
    assign wbm_o = ((nd[ND_W1] | (nd[ND_LC] & ~wb_busy[3])) ? (WBW'(1) << 2) : WBW'(0)) |
                   ((nd[ND_WM] | late) ? (WBW'(1) << (MADD_LAT + 1)) : WBW'(0)) |
                   ((LDV2P & nd[ND_WL]) ? (WBW'(1) << (MADD_LAT + ADDSUB_LAT + 1)) : WBW'(0));
    assign late_o = late;
    assign tex1_o = tex_first;
    assign pa_o = busy & ~fin & ~err; assign ph_o = iv & ~q_flush_d & ~fill_d;
    assign two_o = (STO2 & cls[C_STO]) | (TEX2 & cls[C_TEX]); assign xc_o = {s1a[1:0], s2a[1:0]};
    always @(posedge clk) begin
        if (rst_w) begin busy<=1'b0; fin<=1'b0; err<=1'b0; q_cnt<='0; q_alloc<='0; q_ep<=2'd0; q_flush_d<=1'b0;
                       q_rp<='0; q_rp1<=QPW'(1); q_rp2<=QPW'(2); q_wp<='0; lclr<=1'b0; fill_d<=1'b0; pf<=1'b0; iv<=1'b0; end
        else if (launch & (ap == WW'(gw)) & ~pf) begin           // a launch without a fetch ahead: the queue restarts here
            busy<=1'b1; fin<=1'b0; err<=1'b0; q_cnt<='0; iv<=1'b0; q_alloc<='0; q_fpc<='0; q_ep<=q_ep+2'd1; q_flush_d<=1'b0;
            q_rp<='0; q_rp1<=QPW'(1); q_rp2<=QPW'(2); q_wp<='0; fill_d<=1'b0;
            lclr<=1'b1; set_v<=1'b0; set_tv<=1'b0; hz<=4'd0; hzr<=4'd0; hl<=1'b0; active<=in_active; killed<='0; ssp<=4'd0; lsp<=3'd0;
            lsp_z<=1'b1; lsp_f<=1'b0; ssp_z<=1'b1; ssp_f<=1'b0;
        end else begin
            lclr <= 1'b0;
            if (retire & (rp == WW'(gw))) begin busy<=1'b0; fin<=1'b0; end
            // queue: pop the head (read pointer) / take the fetched word (write pointer) / the deferred redirect
            q_flush_d <= iss & jump; npc_d <= npc;
            if (q_flush_d) begin q_cnt<='0; iv<=1'b0; q_alloc<='0; q_fpc<=npc_d; q_ep<=q_ep+2'd1; q_rp<='0; q_rp1<=QPW'(1); q_rp2<=QPW'(2); q_wp<='0; end
            else begin
                q_cnt   <= q_cnt + QCW'(q_wr) - QCW'(q_pop);
                iv      <= q_wr | (q_cnt > QCW'(1)) | (iv & ~q_pop);
                q_alloc <= q_alloc + QCW'(q_fet) - QCW'(q_pop);
                if (q_fet) q_fpc <= q_fpc + 1'b1;
                if (q_pop) begin
                    q_rp <= q_rp1; q_rp1 <= q_rp2; q_rp2 <= q_rp2 + QPW'(1);
                    // the head and next registers move up: the next head = nx_ins (entry q_rp1, or the word arriving
                    // into a one-entry queue), the next next = entry q_rp2 when it exists, else the word arriving
                    h_ins <= nx_ins;
                    n_ins <= (q_cnt > QCW'(2)) ? q_ins[q_rp2] : fq_ins;
                    n_cls <= (q_cnt > QCW'(2)) ? q_cls[q_rp2] : fq_cls;
                    na_r  <= na_src[27:0];
                end else if (q_wr) begin
                    if (q_cnt == '0) h_ins <= fq_ins;
                    if (q_cnt == QCW'(1)) begin n_ins <= fq_ins; n_cls <= fq_cls; na_r <= fq_dec[27:0]; end
                end
                if (q_wr) begin q_ins[q_wp]<=fq_ins; q_cls[q_wp]<=fq_cls; q_wp<=q_wp + QPW'(1); end
            end
            // the head micro-op's fields for the next cycle (and the head's classes / write mask when the head moves);
            // a word arriving into a dry queue (fill_q, or pop_dry with the word arriving) sets the classes and fa_r
            // now and loads u next cycle (fill_d)
            if (u_load) begin
                u <= {u_ld[UW-1:28], ca_r}; uidx <= ul_in; sa_r <= sa_n[27:0];   // (the addresses: decoded once, ca_r)
                if (iss & last) begin cls <= n_cls; wm <= n_wm; end
                nd <= ul_nx ? need_dec(n_cls, un_ld) : need_dec(cls, us_ld);
            end
            if (pop_dry | fill_q) begin cls <= fq_cls; wm <= fq_wm; end
            fa_r <= fq_dec[27:0];                               // (read under fill_d only: the cycle after the word's arrival)
            fill_d <= ((pop_dry & q_wr) | fill_q) & ~(iss & jump);
            if (u_load) begin hz <= hcm; hzr <= hcr; hl <= hl_c; end
            else begin hz <= hz & ~hclr; hzr <= hzr & ~hrclr; hl <= hl & ~hl_clr; end
            if (hv & sviol) begin err<=1'b1; killed<={NL{1'b1}}; end
            if (busy & ~fin & drained & ((hv & is_end) | err)) fin<=1'b1;
            begin : PEND
                reg [127:0] pn;
                pn = pending;
                if (ec_v && ec_w == WW'(gw)) pn[ec_a] = 1'b0;
                if (bw_v && bw_w == WW'(gw)) pn[bw_a] = 1'b0;
                // last cycle's issue (see set_v): the scalar set at {set_hoh, set_loh} = set_a, the TEX set at
                // {set_hoh, set_tm} = {set_ta, the written components}
                for (int h = 0; h < 32; h++) for (int c = 0; c < 4; c++)
                    if (set_hoh[h] & ((set_v & set_loh[c]) | (set_tv & set_tm[c]))) pn[h*4 + c] = 1'b1;
                pending <= lclr ? '0 : pn;
                set_v <= iss & gpr_u; set_a <= rda; set_tv <= iss & cls[C_TEX] & last; set_tm <= wm; set_ta <= rda[6:2];
                set_hoh <= 32'd1 << rda[6:2]; set_loh <= 4'd1 << rda[1:0];
            end
            // the stack arrays are written while a LOOP / an IF is at the head, whether it issues this cycle or not (the
            // issue does not reach their write enables): the entry a push fills — the loop stack's lsp-1, the IF stack's
            // ssp — holds nothing live until the push, and the cycle of the push writes it last
            if (cls[C_LOOP] & ~lsp_z) begin
                lcnt[2'(lsp-3'd1)]<=lt_cnt; lpc[2'(lsp-3'd1)]<=lt_pc; lent[2'(lsp-3'd1)]<=lt_ent;
                lmask[2'(lsp-3'd1)]<=lt_mask; cmask[2'(lsp-3'd1)]<=lt_cmask;
            end
            if (cls[C_IF] & ~ssp_f) begin st_ent[ssp[2:0]] <= active; st_then[ssp[2:0]] <= active & pred_w; end
            // control flow, masks, stacks at issue
            if (iss) begin
                if (cls[C_DISC]) killed <= killed | active;
                if (cls[C_LOOP]) begin                      // push: the old top goes back into the arrays, the loop on top
                    lt_cnt<=imm; lt_pc<=ipc1; lt_ent<=active; lt_mask<=active; lt_cmask<='0;
                    lsp<=lsp+1'b1; lsp_z<=1'b0; lsp_f<=(lsp == 3'd3);
                end
                if (cls[C_BRK])  begin lt_mask <= lt_mask & ~(active & pred_w); active <= active & ~pred_w; end
                if (cls[C_CONT]) begin lt_cmask <= lt_cmask | (active & pred_w);  active <= active & ~pred_w; end
                if (cls[C_ENDL]) begin
                    if (lt_again) begin
                        lt_cnt <= lt_cnt - 1'b1; active <= lt_mask; lt_cmask <= '0;
                    end else begin                          // pop: the level below becomes the top
                        lsp <= lsp - 1'b1; active <= lt_ent; lsp_z <= (lsp == 3'd1); lsp_f <= 1'b0;
                        lt_cnt <= lcnt[2'(lsp-3'd2)]; lt_pc <= lpc[2'(lsp-3'd2)]; lt_ent <= lent[2'(lsp-3'd2)];
                        lt_mask <= lmask[2'(lsp-3'd2)]; lt_cmask <= cmask[2'(lsp-3'd2)];
                    end
                end
                if (cls[C_IF]) begin ssp <= ssp + 1'b1;
                                     ssp_z <= 1'b0; ssp_f <= (ssp == 4'd7); active <= active & pred_w; end
                if (cls[C_ELSE])  active <= st_ent[ssp-1] & ~st_then[ssp-1] & loop_live;
                if (cls[C_ENDIF]) begin active <= st_ent[ssp-1] & loop_live; ssp <= ssp - 1'b1; ssp_z <= (ssp == 4'd1); ssp_f <= 1'b0; end
            end
            // the fetch ahead of the launch (after everything above: these assignments win). pre: the idle slot's queue
            // restarts at word 0 under a new epoch (a stale fetch of the previous warp is dropped by the epoch, as at a
            // launch), the fetch requests begin, and the scoreboard is cleared (lclr: it is clear already when the
            // previous warp retired drained, but not after a reset mid-frame; the first word lands >= 3 cycles later,
            // so the head micro-op's hazard bits are loaded from a clear scoreboard). The launch of a slot that fetched
            // ahead keeps the queue, the head micro-op and its hazard bits and starts only the execution state; a word
            // arriving in that very cycle is taken by the queue logic above.
            if (launch & (ap == WW'(gw))) begin
                busy<=1'b1; fin<=1'b0; err<=1'b0; active<=in_active; killed<='0; ssp<=4'd0; lsp<=3'd0;
                lsp_z<=1'b1; lsp_f<=1'b0; ssp_z<=1'b1; ssp_f<=1'b0; pf<=1'b0;
            end else if (pre) begin
                pf<=1'b1; q_cnt<='0; iv<=1'b0; q_alloc<='0; q_fpc<='0; q_ep<=q_ep+2'd1; q_flush_d<=1'b0; lclr<=1'b1;
                q_rp<='0; q_rp1<=QPW'(1); q_rp2<=QPW'(2); q_wp<='0; fill_d<=1'b0; hz<=4'd0; hzr<=4'd0; hl<=1'b0;
            end
        end
    end
    // synthesis translate_off
    reg [AW-1:0] pc_s;                                          // the head's address, followed word by word
    always @(posedge clk)
        if ((launch & (ap == WW'(gw)) & ~pf) | pre) pc_s <= '0;
        else if (q_flush_d) pc_s <= npc_d;
        else if (q_pop) pc_s <= pc_s + 1'b1;
    // the fetch ahead relies on the idle slot's scoreboard being clear and on one pre_start per warp
    always @(posedge clk) if (!rst_w) begin
        // one writer in flight per register component: a pending bit is set only when it is clear or being cleared
        // (the WAW checks hz[3] / hzr; two writers on one bit let the first one's landing clear the second's mark)
        if (busy && !lclr && (set_v || set_tv))
            for (int h = 0; h < 32; h++) for (int c = 0; c < 4; c++)
                if (set_hoh[h] && ((set_v && set_loh[c]) || (set_tv && set_tm[c])) && pending[h*4 + c] &&
                    !(ec_v && ec_w == WW'(gw) && ec_a == 7'(h*4 + c)) && !(bw_v && bw_w == WW'(gw) && bw_a == 7'(h*4 + c)))
                    $fatal(1, "shader_core_fs2: warp %0d sets pending r%0d.%0d while an earlier write to it is in flight", gw, h, c);
        if (launch && ap == WW'(gw) && pf && fill_d === 1'b0 && iv && (hz != 4'd0 || hzr != 4'd0 || hl))
            $fatal(1, "shader_core_fs2: warp %0d fetched ahead and launches with a hazard bit set (hz %b hl %b)", gw, hz, hl);
        if (launch && ap == WW'(gw) && pf && (pending != '0 || set_v || set_tv))
            $fatal(1, "shader_core_fs2: warp %0d fetched ahead and launches with its scoreboard not clear", gw);
        if (pre_start && ap == WW'(gw) && (busy || pf))
            $fatal(1, "shader_core_fs2: pre_start for warp %0d which is %s", gw, busy ? "busy" : "already fetching ahead");
        if (pf && busy) $fatal(1, "shader_core_fs2: warp %0d runs with its fetch-ahead flag set", gw);
        if (u_load && ca_r !== u_ld[27:0])
            $fatal(1, "shader_core_fs2: warp %0d loads a micro-op whose addresses are not the registered ones (%h, %h)", gw, u_ld[27:0], ca_r);
        // the decoded needs, the "queue holds a word" bit and the shorter form of the valid head stand for what they replace
        if (hv && nd !== need_dec(cls, u))
            $fatal(1, "shader_core_fs2: warp %0d holds decoded needs %h, its head micro-op has %h", gw, nd, need_dec(cls, u));
        if (iv !== (q_cnt != '0)) $fatal(1, "shader_core_fs2: warp %0d iv %b with %0d words queued", gw, iv, q_cnt);
        if (rdy_o && !hv) $fatal(1, "shader_core_fs2: warp %0d is ready without a valid head (fin %b err %b)", gw, fin, err);
        if (hv && ipc1 != pc_s + 1'b1)
            $fatal(1, "shader_core_fs2: warp %0d takes %0d for the word after its head at %0d", gw, ipc1, pc_s);
    end
    // synthesis translate_on
endmodule
`default_nettype wire
