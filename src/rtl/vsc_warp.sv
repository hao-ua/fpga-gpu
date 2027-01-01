// vsc_warp — one warp slot of the vertex core (a part of shader_core_vs2's frame; the frame has NWARP): the S stage's
// per-warp state. The prefetch queue with its head and next-word registers and their decoded classes, the head
// micro-op's fields (decoded one cycle ahead), the scoreboard (a pending bit per scalar register) with the registered
// operand hazards, the active lane mask, the IF and loop stacks, the control flow, and the decision whether the head
// micro-op can issue this cycle (ready).
//   Protocols. launch (with ap, in_active), retire (with rp): strobes. rdy_o: this warp's ready bit, combinational
//   from the shared state's registers; rdy_i: every warp's — this warp's micro-op issues when it is the oldest ready
//   one in retire order (the arbiter's answer, vsc_issue, formed here again for this warp's own registers). The head
//   micro-op's bundle (ins_o .. am_o, wbm_o): levels, read under
//   the grant. fq_*: the fetched word, a strobe (fq_v) with the warp and the epoch it was fetched for; fgo / fsel:
//   this cycle's program read is fsel's; qreq_o / qlow_o / qfpc_o / qep_o: the fetch request, the request of a warp with
//   fewer than two words, the address and the epoch
//   (levels, registers). ec_* / bw_*: scoreboard clears, strobe + {warp, register}. The shared S state (write slots, feeder,
//   take cycles, in-flight counts, predicate, accumulator readiness): levels, registers of their parts. idiv_ready:
//   the divider units' level. busy_o, fin_o, err_o, first_o: levels (registers).
`default_nettype none
module vsc_warp import vsc_pkg::*; #(
    parameter int G = 0,                        // this warp slot
    parameter int NL = 16,
    parameter int NWARP = 4, WW = 2,            // warps; a warp index
    parameter int AW = 12,                      // a program address
    parameter int QD = 4,                       // prefetch queue depth
    parameter int MADD_LAT = 6,
    parameter bit QR_UNI = 1'b1,                // every kind's feed is equally long
    parameter int DT_SFU = 19, DT_SC = 19, DT_CVT = 9, DT_IMUL = 10, TKW = 20,   // the collectors' take cycles after an issue
    parameter int HW = 3                        // the feeder's hold count
)(
    input  wire clk, rst,
    // the slots
    input  wire        launch,
    input  wire [WW-1:0] ap, rp,
    input  wire [NL-1:0] in_active,
    input  wire        retire,
    // the arbiter
    input  wire [NWARP-1:0] rdy_i,
    output wire        rdy_o,
    // the prefetch
    input  wire        fgo,
    input  wire [WW-1:0] fsel,
    input  wire        fq_v,
    input  wire [WW-1:0] fq_w,
    input  wire [1:0]  fq_ep,
    input  wire [AW-1:0] fq_pc,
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
    // this warp's predicate and accumulator readiness
    input  wire [NL-1:0] pred_w,
    input  wire        pred_pend_w, acc1_rdy_w, acc2_rdy_w,
    // write slots, the quarter-rate feeder, the collectors' take cycles and the in-flight counts
    input  wire [15:0] wb_busy,
    input  wire [TKW-1:0] tk,
    input  wire [HW-1:0] qr_hold,
    input  wire [1:0]  inf_sfu, inf_sc, inf_cvt, inf_imul,
    input  wire        inf_idiv, idiv_ready,
    // the warp's levels and its head micro-op's bundle
    output wire        busy_o, fin_o, err_o, first_o,
    output wire [15:0] wbm_o,                   // the wb_busy bit the warp's issue would set
    output wire [63:0] ins_o,
    output wire [CLS_W-1:0] cls_o,
    output wire [1:0]  rc_o, wc_o,
    output wire [2:0]  mk_o,
    output wire [NL-1:0] am_o
);
    localparam int gw = G;
    localparam int QCW = $clog2(QD + 1);
    localparam int QPW = (QD > 1) ? $clog2(QD) : 1;             // queue pointers (QD a power of two)
    // micro-ops of an instruction (STO / STV 4)
    function automatic [3:0] n_uops(input [CLS_W-1:0] cls, input [3:0] wm);
        if (cls[C_DP4]) n_uops = 4'd4 + 4'(popc(wm));
        else if (cls[C_DP]) n_uops = 4'd3 + 4'(popc(wm));
        else if (cls[C_STO]) n_uops = 4'd4;
        else if (cls[C_WR]) n_uops = 4'(popc(wm));
        else n_uops = 4'd1;
    endfunction
    function automatic [UW-1:0] uop_dec(input [63:0] w, input [CLS_W-1:0] c, input [2:0] ui);
        reg [3:0] wm, nu; reg [2:0] nst, mk; reg dpfin, last; reg [1:0] dp_rc, cur, wc, rc;
        wm = c[C_STO] ? 4'hF : f_wm(w);
        nu = n_uops(c, wm);
        last = (4'(ui) + 4'd1 == nu);
        nst = c[C_DP4] ? 3'd4 : 3'd3;                               // DP: accumulator steps before the finals
        dpfin = c[C_DP] & (ui >= nst);
        dp_rc = (ui == 3'd0) ? 2'd0 : (ui == 3'd1) ? 2'd2 : (ui == 3'd2) ? 2'd1 : 2'd3;
        cur = c[C_DP] ? 2'(ui - nst) : ui[1:0];
        wc = comp_of(wm, cur);
        rc = (c[C_DP] & ~dpfin) ? dp_rc : wc;
        mk = MK_N;
        if (c[C_DP]) mk = dpfin ? MK_F : (ui == 3'd0) ? MK_P1 : (ui == 3'd1) ? MK_P2 : (ui == 3'd2) ? MK_A1 : MK_A2;
        uop_dec = {(ui == 3'd0), last, dpfin, mk, rc, wc,
                   f_rs(w, 2'd0), swz_c(f_swz(w, 2'd0), rc), f_rs(w, 2'd1), swz_c(f_swz(w, 2'd1), rc),
                   f_rs(w, 2'd2), swz_c(f_swz(w, 2'd2), rc), f_rd(w), wc};
    endfunction
    (* keep = "true" *) reg rst_w = 1'b1;                       // the warp slot's own reset register
    always @(posedge clk) rst_w <= rst;
    reg busy, fin, err;
    reg [NL-1:0] active;
    reg [127:0] pending;                                        // one bit per scalar register {reg, comp}
    reg [2:0]  uidx;                                            // micro-ops of the head instruction issued
    reg [NL-1:0] st_ent [0:7], st_then [0:7]; reg [3:0] ssp;    // IF stack
    reg ssp_z, ssp_f;                                           // ssp == 0 / == 8, registers
    reg [15:0] lcnt [0:3]; reg [AW-1:0] lpc [0:3]; reg [2:0] lsp; // loop stack: the levels BELOW the top (see lt_*)
    reg [NL-1:0] lent [0:3], lmask [0:3], cmask [0:3];          // entering / still looping / continued lanes
    // the loop stack's top as REGISTERS (as the fragment core; timing at 120 MHz: `lsp` -> the lsp-1 index -> the
    // loop-live mask / the ENDL decision -> the next PC is too long otherwise): lt_* = entry lsp-1
    // whenever lsp > 0; a push writes the old top back into the arrays at lsp-1, a pop reloads the top from entry
    // lsp-2; BRK / CONT / a repeated ENDL change the top only. lsp_z / lsp_f = lsp == 0 / == 4.
    reg [15:0] lt_cnt; reg [NL-1:0] lt_ent, lt_mask, lt_cmask; reg [AW-1:0] lt_pc; reg lsp_z, lsp_f;
    wire       lt_again = (lt_cnt > 16'd1) & (lt_mask != '0);      // the ENDL repeats
    // circular prefetch queue (head = entry q_rp, writes at q_wp; a pop moves the read pointer, not the entries),
    // the classes decoded at the queue write
    reg [63:0] q_ins [0:QD-1]; reg [AW-1:0] q_pc [0:QD-1]; reg [CLS_W-1:0] q_cls [0:QD-1];
    reg [QCW-1:0] q_cnt, q_alloc; reg [AW-1:0] q_fpc; reg [1:0] q_ep;
    reg [QPW-1:0] q_rp, q_wp;
    reg [QPW-1:0] q_rp1, q_rp2;                                 // q_rp + 1 / + 2, registers
    // the head word and the word after it are REGISTERS mirroring q_ins[q_rp] / q_ins[q_rp1] (as the fragment core;
    // timing at 120 MHz: q_rp -> the LUTRAM read -> uop_dec -> the 128 : 1 pending lookup -> hz is 14 logic levels
    // otherwise). A pop moves the next word up and refills the next from entry
    // q_rp2 (or the word being written); a write into an empty / one-entry queue lands in them directly. Cycle-exact.
    reg [63:0] h_ins, n_ins; reg [CLS_W-1:0] n_cls;
    wire [63:0] ins = h_ins;
    wire [AW-1:0] ipc = q_pc[q_rp];
    // the head's classes are a REGISTER, loaded with u (not `q_cls[q_rp]`, an asynchronous LUTRAM read in front of
    // the ready logic); the control ops are class bits too, so nothing on the ready path decodes the opcode
    reg  [CLS_W-1:0] cls;
    reg         iv;                                             // = (q_cnt != 0), a register
    wire [15:0] imm = ins[15:0];
    // the head micro-op's fields (registered: loaded with the next micro-op's at issue, with the next head's at
    // a pop, with the first word's when the queue was empty)
    reg  [UW-1:0] u;
    wire        first = u[37], last = u[36], dpfin = u[35];
    wire [2:0]  mk = u[34:32];
    wire [1:0]  rc = u[31:30], wc = u[29:28];
    wire [6:0]  s0a = u[27:21], s1a = u[20:14], s2a = u[13:7], rda = u[6:0];
    wire [63:0] nx_ins = (q_cnt > QCW'(1)) ? n_ins : fq_ins;
    wire [CLS_W-1:0] nx_cls = (q_cnt > QCW'(1)) ? n_cls : fq_cls;
    wire [UW-1:0] u_same = uop_dec(ins, cls, uidx + 3'd1);
    wire [UW-1:0] u_next = uop_dec(nx_ins, nx_cls, 3'd0);
    // what the head micro-op needs for its issue, decoded from its class and fields and REGISTERED with them (the
    // fragment core's scheme: the ready logic starts from one bit per condition)
    localparam int ND_G = 0,                                    // it writes rd.wc
                   ND_R0 = 1, ND_R1 = 2, ND_R2 = 3,             // the operand hazards that count
                   ND_A1 = 4, ND_A2 = 5, ND_PR = 6,             // the DP accumulators; the predicate
                   ND_W1 = 7, ND_W2 = 8, ND_WM = 9,             // its write cycle: a 1-cycle path's, LDPX's, the multiply-add's
                   ND_NX = 10,                                  // never issues (END, an unsupported operation)
                   ND_VE = 11, ND_VL = 12,                      // needs an open IF; an open loop
                   NDW = 13;
    function automatic [NDW-1:0] need_dec(input [CLS_W-1:0] c, input [UW-1:0] x);
        reg dpf, madd, gpr, r0; reg [2:0] k;
        dpf = x[35]; k = x[34:32];
        madd = c[C_MADD] | c[C_DP];
        gpr = c[C_WR] & ~(c[C_DP] & ~dpf);
        r0 = ~c[C_N0] & ~dpf;
        need_dec = '0;
        need_dec[ND_G] = gpr;
        need_dec[ND_R0] = r0;
        need_dec[ND_R1] = (r0 & ~c[C_N1]) | c[C_LDPX];          // rs1: the second operand, or LDPX's index
        need_dec[ND_R2] = c[C_N3];
        need_dec[ND_A1] = (k == MK_A1) | (k == MK_F); need_dec[ND_A2] = (k == MK_A2) | (k == MK_F);
        need_dec[ND_PR] = c[C_SETP] | c[C_IF] | c[C_BRK] | c[C_CONT];
        // scheduled writes reserve their write cycle; quarter-rate (IMUL, SFU, SIN / COS, converts) and divider
        // results are buffered
        need_dec[ND_WM] = gpr & madd;
        need_dec[ND_W2] = gpr & ~madd & c[C_LDPX];
        need_dec[ND_W1] = gpr & ~madd & ~c[C_LDPX] & (c[C_CMP] | c[C_ONE]);
        need_dec[ND_NX] = c[C_END] | c[C_BAD];
        need_dec[ND_VE] = c[C_ELSE] | c[C_ENDIF];
        need_dec[ND_VL] = c[C_ENDL] | c[C_BRK] | c[C_CONT];
    endfunction
    reg  [NDW-1:0] nd;                                          // = need_dec(cls, u) whenever the head is valid
    wire gpr_u  = nd[ND_G];
    // registered operand hazards (the fragment core's scheme; timing at 120 MHz: pending[s0a] — a 128:1 lookup from
    // the micro-op register — -> stall -> the arbiter -> every warp's pending / mask / stack updates is far too long
    // for one cycle): hz[k] = pending[address k of u] for s0a, s1a, s2a,
    // rda. Recomputed (hc) from the micro-op u is about to load — u_cand = what u gets at an issue or at an empty-queue
    // fill — with this cycle's scoreboard clears and this warp's own set applied; while u holds, the clears of its
    // addresses take the bits down (sets come only from this warp's issue, which reloads u). Cycle-exact.
    wire [UW-1:0] u_cand = (last | (q_cnt == '0)) ? u_next : u_same;
    wire [6:0] ca [0:3], ua [0:3];
    assign ca[0] = u_cand[27:21]; assign ca[1] = u_cand[20:14]; assign ca[2] = u_cand[13:7]; assign ca[3] = u_cand[6:0];
    assign ua[0] = s0a; assign ua[1] = s1a; assign ua[2] = s2a; assign ua[3] = rda;
    wire ecw = ec_v & (ec_w == WW'(gw)), bww = bw_v & (bw_w == WW'(gw));
    wire iss;
    // the scoreboard set lands a cycle after the issue (the fragment core's scheme; timing at 120 MHz: the issue ->
    // rda decode into the 128 pending bits). Cycle-exact:
    // hc sees the set in flight, drained counts it, and no clear of the same register can land in that cycle (a WAW
    // issue needs the earlier write's clear this cycle or before, and only this warp's issue writes)
    reg set_v; reg [6:0] set_a;
    reg [3:0] hz, hc, hclr;
    always @* for (int k = 0; k < 4; k++) begin
        hc[k]   = (pending[ca[k]] & ~((ecw & (ec_a == ca[k])) | (bww & (bw_a == ca[k])))) | (iss & gpr_u & (rda == ca[k])) |
                  (set_v & (set_a == ca[k]));                                                   // last cycle's set, landing now
        hclr[k] = (ecw & (ec_a == ua[k])) | (bww & (bw_a == ua[k]));
    end
    wire stall = (nd[ND_R0] & hz[0]) | (nd[ND_R1] & hz[1]) | (nd[ND_R2] & hz[2]) | (gpr_u & hz[3]) |
                 (nd[ND_A1] & ~acc1_rdy_w) | (nd[ND_A2] & ~acc2_rdy_w) | (nd[ND_PR] & pred_pend_w);
    // the write lands 2 + latency cycles after S (latency from X2: 1, LDPX's 2, the multiply-add's MADD_LAT)
    wire wbc = (nd[ND_W1] & wb_busy[3]) | (nd[ND_W2] & wb_busy[4]) | (nd[ND_WM] & wb_busy[MADD_LAT + 2]);
    // (feeds of different lengths: the collector's take cycle is another micro-op's)
    wire tkb = !QR_UNI & ((cls[C_SFU] & tk[DT_SFU]) | (cls[C_SC] & tk[DT_SC]) | (cls[C_CVT] & tk[DT_CVT]) | (cls[C_IMUL] & tk[DT_IMUL]));
    // (each of these classes is a quarter-rate one: the class bit C_QR is read for the feeder's hold only)
    wire ubusy = (cls[C_QR] & (qr_hold != '0)) | (cls[C_SFU] & inf_sfu[1]) | (cls[C_SC] & inf_sc[1]) |
                 (cls[C_CVT] & inf_cvt[1]) | (cls[C_IMUL] & inf_imul[1]) |
                 (cls[C_IDIV] & (inf_idiv | ~idiv_ready)) | tkb;
    // stack violations and unsupported ops (IOP): the instruction does not issue, the warp stops (err) and retires
    // when drained
    wire sv_st = (cls[C_IF] & ssp_f) | (nd[ND_VE] & ssp_z) | (cls[C_LOOP] & lsp_f) | (nd[ND_VL] & lsp_z);
    wire sviol = sv_st | cls[C_BAD];
    wire is_end = cls[C_END];
    // a taken branch flushes the queue one cycle after its issue (q_flush_d): the warp does not issue meanwhile
    // and the stale head is ignored
    reg  q_flush_d; reg [AW-1:0] npc_d;
    wire hv = busy & ~fin & ~err & iv & ~q_flush_d;              // a valid head
    // (fin and err are not read here: a warp finishes at an END or after a violation, and that head stays where it is and
    // does not issue by itself)
    wire hv_r = busy & iv & ~q_flush_d;
    assign rdy_o = hv_r & ~nd[ND_NX] & ~sv_st & ~stall & ~wbc & ~ubusy;
    wire drained = (pending == '0) & ~set_v & ~pred_pend_w;
    function automatic [NWARP-1:0] older_of(input int w, input int r);  // the warps ahead of w in the order rp, rp+1, ..
        older_of = '0;
        for (int v = 0; v < NWARP; v++) if ((v - r + NWARP) % NWARP < (w - r + NWARP) % NWARP) older_of[v] = 1'b1;
    endfunction
    // this warp's grant, apart from the issue bus's (vsc_issue forms the same one)
    (* keep = "true" *) wire grant_w = rdy_i[G] & ~|(rdy_i & older_of(G, int'(rp)));
    assign iss = grant_w;
    // control flow: the next PC if this instruction issues (jump = not the next word)
    wire [NL-1:0] loop_live = lsp_z ? {NL{1'b1}} : (lt_mask & ~lt_cmask);
    reg [AW-1:0] npc; reg jump;
    always @* begin
        npc = ipc + 1'b1; jump = 1'b1;
        if (cls[C_BRA]) npc = imm[AW-1:0];
        else if (cls[C_ENDL] && ~lsp_z && lt_again) npc = lt_pc;
        else if (cls[C_IF] && (active & pred_w) == '0) npc = imm[AW-1:0];
        else if (cls[C_ELSE] && (st_ent[ssp-1] & ~st_then[ssp-1] & loop_live) == '0) npc = imm[AW-1:0];
        else jump = 1'b0;
    end
    wire q_pop   = iss & last;
    wire q_fet   = fgo & (fsel == WW'(gw));
    wire q_wr    = fq_v & (fq_w == WW'(gw)) & (fq_ep == q_ep) & ~q_flush_d;
    // the fetch request: registers that hold busy & ~fin & ~err & (q_alloc < QD) and, for the first class, the same with
    // q_alloc < 2 (the request -> the grant -> the program RAM's address is one cycle): computed from the next values
    reg  qreq_r, qlow_r;
    wire fin_set = busy & ~fin & drained & ((hv & is_end) | err);
    wire live_nx = busy & ~fin & ~err & ~(retire & (rp == WW'(gw))) & ~(hv & sviol) & ~fin_set;
    wire room_nx = q_pop ? (~q_fet | (q_alloc < QCW'(QD))) : q_fet ? (q_alloc < QCW'(QD - 1)) : (q_alloc < QCW'(QD));
    wire low_nx  = (q_pop & ~q_fet) ? (q_alloc < QCW'(3)) : (q_pop | ~q_fet) ? (q_alloc < QCW'(2)) : (q_alloc < QCW'(1));
    assign qreq_o = qreq_r;
    assign qlow_o = qlow_r;
    assign qfpc_o = q_fpc; assign qep_o = q_ep;
    assign ins_o = ins; assign cls_o = cls; assign rc_o = rc; assign wc_o = wc; assign mk_o = mk;
    assign am_o = active;
    assign busy_o = busy; assign fin_o = fin; assign err_o = err; assign first_o = first;
    // the wb_busy bit this warp's issue would set
    assign wbm_o = (nd[ND_W1] ? 16'd4 : 16'd0) | (nd[ND_W2] ? 16'd8 : 16'd0) | (nd[ND_WM] ? (16'd1 << (MADD_LAT + 1)) : 16'd0);
    always @(posedge clk) begin
        if (rst_w) begin busy<=1'b0; fin<=1'b0; err<=1'b0; q_cnt<='0; iv<=1'b0; q_alloc<='0; q_ep<=2'd0; uidx<=3'd0; q_flush_d<=1'b0;
                       q_rp<='0; q_rp1<=QPW'(1); q_rp2<=QPW'(2); q_wp<='0; set_v<=1'b0; qreq_r<=1'b0; qlow_r<=1'b0; end
        else if (launch & (ap == WW'(gw))) begin
            busy<=1'b1; fin<=1'b0; err<=1'b0; q_cnt<='0; iv<=1'b0; q_alloc<='0; q_fpc<='0; q_ep<=q_ep+2'd1; uidx<=3'd0; q_flush_d<=1'b0;
            q_rp<='0; q_rp1<=QPW'(1); q_rp2<=QPW'(2); q_wp<='0; qreq_r<=1'b1; qlow_r<=1'b1;
            pending<='0; set_v<=1'b0; hz<=4'd0; active<=in_active; ssp<=4'd0; ssp_z<=1'b1; ssp_f<=1'b0;
            lsp<=3'd0; lsp_z<=1'b1; lsp_f<=1'b0;
        end else begin
            qreq_r <= live_nx & (q_flush_d | room_nx); qlow_r <= live_nx & (q_flush_d | low_nx);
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
                end else if (q_wr) begin
                    if (q_cnt == '0) h_ins <= fq_ins;
                    if (q_cnt == QCW'(1)) begin n_ins <= fq_ins; n_cls <= fq_cls; end
                end
                if (q_wr) begin q_ins[q_wp]<=fq_ins; q_pc[q_wp]<=fq_pc; q_cls[q_wp]<=fq_cls; q_wp<=q_wp + QPW'(1); end
            end
            // the head micro-op's fields for the next cycle (and the head's classes when the head moves)
            if (iss) begin
                u <= last ? u_next : u_same; if (last) cls <= nx_cls;
                nd <= last ? need_dec(nx_cls, u_next) : need_dec(cls, u_same);
            end else if (q_wr && q_cnt == '0) begin u <= u_next; cls <= nx_cls; nd <= need_dec(nx_cls, u_next); end
            if (iss || (q_wr && q_cnt == '0)) hz <= hc; else hz <= hz & ~hclr;   // (u_cand = the value u loads)
            if (hv & sviol) err<=1'b1;
            if (fin_set) fin<=1'b1;
            if (iss) uidx <= last ? 3'd0 : uidx + 3'd1;
            begin : PEND
                reg [127:0] pn;
                pn = pending;
                if (ec_v && ec_w == WW'(gw)) pn[ec_a] = 1'b0;
                if (bw_v && bw_w == WW'(gw)) pn[bw_a] = 1'b0;
                if (set_v) pn[set_a] = 1'b1;                                                  // last cycle's issue (see set_v)
                pending <= pn;
                set_v <= iss & gpr_u; set_a <= rda;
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
                if (cls[C_LOOP]) begin                      // push: the old top goes back into the arrays, the loop on top
                    lt_cnt<=imm; lt_pc<=ipc+1'b1; lt_ent<=active; lt_mask<=active; lt_cmask<='0;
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
                if (cls[C_IF]) begin ssp <= ssp + 1'b1; ssp_z <= 1'b0; ssp_f <= (ssp == 4'd7);
                                     active <= active & pred_w; end
                if (cls[C_ELSE])  active <= st_ent[ssp-1] & ~st_then[ssp-1] & loop_live;
                if (cls[C_ENDIF]) begin active <= st_ent[ssp-1] & loop_live; ssp <= ssp - 1'b1;
                                        ssp_z <= (ssp == 4'd1); ssp_f <= 1'b0; end
            end
        end
    end
    // synthesis translate_off
    // the registers that stand for a function of others
    always @(posedge clk) if (!rst_w && !rst) begin
        if (iv !== (q_cnt != '0)) $fatal(1, "shader_core_vs2: warp %0d iv %b with %0d words queued", gw, iv, q_cnt);
        if (qreq_r !== (busy & ~fin & ~err & (q_alloc < QCW'(QD))) || qlow_r !== (busy & ~fin & ~err & (q_alloc < QCW'(2))))
            $fatal(1, "shader_core_vs2: warp %0d request %b %b with busy %b fin %b err %b alloc %0d", gw, qreq_r, qlow_r, busy, fin, err, q_alloc);
        if (busy && (ssp_z !== (ssp == 4'd0) || ssp_f !== (ssp == 4'd8))) $fatal(1, "shader_core_vs2: warp %0d ssp %0d z %b f %b", gw, ssp, ssp_z, ssp_f);
        if (hv && nd !== need_dec(cls, u))
            $fatal(1, "shader_core_vs2: warp %0d holds decoded needs %h, its head micro-op has %h", gw, nd, need_dec(cls, u));
        if (rdy_o && !hv) $fatal(1, "shader_core_vs2: warp %0d is ready without a valid head (fin %b err %b)", gw, fin, err);
    end
    // synthesis translate_on
endmodule
`default_nettype wire
