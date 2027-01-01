// shader_core_vs2 — board A's vertex core on the scalar fragment core's pattern (the 64-bit ISA, vertex flavour).
//   A warp = 16 lanes = 16 VERTICES (independent: no quads, no derivatives); NWARP
//   warps in flight, each with its own PC / prefetch queue, active mask, predicate, stacks, scoreboard and 32 vec4
//   registers. One instruction = one vec4 operation executed as one MICRO-OP per written component (x, y, z, w order),
//   each micro-op = the same scalar op on all 16 lanes; a source's swizzle is only an address (component swz_k[c] of
//   register rs_k). The stages F (prefetch) | S (select: oldest ready warp, hazards, control flow) | X (register / uniform /
//   attribute addresses) | X2 (operands, routing, dispatch) | W (one write per cycle), the scheduled / buffered write
//   rules, the chains for DP3 / DP4 (two accumulators per warp, bit-identical to float_dot4_sum's (p0 + p1) + (p2 + p3)),
//   the quarter-rate units (SFU, SIN / COS, convert, IMUL, the divider as 4 rounds of 4 lanes; no IOP: no language of
//   the GL <= 2.0 era can express it) and the control flow (IF / ELSE / ENDIF,
//   LOOP / ENDL / BREAK / CONT, BRA, SETP; a stack violation or an IOP stops the warp with err, err_stack sticky) are
//   those of shader_core_fs2 — see its header; so are the one-hot issue grant and the registered head classes.
//   What differs:
//   - INPUTS: 16 vertex attributes per lane. LDV i (i = 0..15, swizzled per component) reads the ATTRIBUTE STORE: per four
//     lanes four block RAM banks of {warp, attribute, component}, component c of lane l in bank (l + c) mod 4, written one
//     attribute of one lane per cycle (va_*) for the warp being filled (in_warp), read in X at {warp, i, the swizzled
//     component} — LDV is a 1-cycle-path op, as LDP.
//     256 uniforms.
//   - LDPX rd.wm, i.swz0, rs1.swz1 (op 57; ES2 Appendix A.5: a vertex shader indexes uniform arrays with ANY
//     integer expression): rd.c = params[(i + rs1[swz1[c]]) mod 256][swz0[c]] PER LANE — a 16-way gather from 16 copies
//     of the uniform store (one block RAM per lane, both banks), addressed in X2 from the lane's register (the int's low
//     8 bits + the immediate), the component picked in X3, written in W one cycle after a 1-cycle-path op (the 2-cycle
//     path: a scheduled write with lat 2). The index register is read through copy 1 (rs1) and checked for hazards as
//     such; the FS core has no LDPX (ES2: constant-index expressions only there).
//   - OUTPUTS: STV i (i = 0..15), STO 0 (gl_Position) and STO 1 (gl_PointSize) write the OUTPUT STORE, per lane a block RAM
//     of {warp, slot[4:0], component} (slot 0..15 the varyings, 16 the position, 17 the point size), 4 micro-ops each,
//     active lanes only. The retiring warp's rows are read through out_sel = {slot, comp} -> out_row (that component of all
//     16 lanes), REGISTERED: valid the cycle after out_sel.
//   - NOT HERE: TEX, DDX / DDY, DISCARD and the kill mask, STOZ, the triangle store, LDV interpolation, the built-in rows.
//     Op 21 (the 32-bit vertex core's BRP) is not an instruction of this core — a scalar branch cannot serve 16 vertices
//     whose predicates disagree; the compilers emit IF / ELSE for both shader stages on the 64-bit ISA. It and the
//     FS-only opcodes decode as NOPs (the assembler rejects them in a vertex program).
//   Structure: this module is the FRAME and holds no logic of its own — only the parts' instances and the wires between
//   them. The parts: vsc_slots (the warp slots, the oldest warp's result flags, the attribute write's decode),
//   vsc_warp (one per warp: its prefetch queue, head micro-op, scoreboard, mask and stacks, its ready), vsc_fetch
//   (the program memory and the prefetch), vsc_issue (the grant, the issue bus, the micro-op in X, the write slots
//   and the quarter-rate reservations), vsc_flags (the predicates and the accumulators' readiness), vsc_x2 (the X2
//   pre-decode, the delay lines to the write, the scoreboard clears of scheduled results), vsc_qcol (the collectors'
//   control), vsc_bufw (the result queue and the buffered writes); the lanes: NL / 4 lane modules (vs_lane4, four
//   vertices each); the quarter-rate units, each kind with its own count (shu_sfu, shu_sincos, shu_cvt, shu_int: the
//   fragment core's unit modules), with an operand select (vsc_usel) in front of a unit that serves several lane
//   modules and the SFUs' function tables, one set per two units (sfu_tab2).
//   What the parts share and no parameter changes — opcodes, instruction fields, class bits — is the package
//   vsc_pkg. Every part states the protocol of each of its ports.
//   Nothing is broadcast. A lane module carries a micro-op through X, X2 and W by itself, from its own copy of the
//   micro-op in X (loaded from the issue bus, as vsc_issue's copy is), its own pre-decode (vs_xdec), delay lines, feed
//   counter, collector and queue control with the results' meta, and its own write port decisions; the frame's parts
//   keep the same control for the scoreboard, and the copies agree cycle for cycle (the benches compare them). What
//   a lane module is sent ends in one register or one memory's write port there: the issue bus, the launch and the
//   retire, the loads (uniforms, attributes). A unit takes its controls from the lane module it is attached to.
//   Every part, every lane module and every unit has its own reset register (one cycle behind the reset input), and
//   only control bits are reset.
//   What still crosses from outside into every lane module without a register: the output row's read address
//   (out_sel, a block-RAM read for the result buffer).
`default_nettype none
module shader_core_vs2 import vsc_pkg::*; #(
    parameter int EXP_W = 7,
    parameter int MAN_W = 16,
    parameter int NL = 16,                      // lanes per warp = vertices per warp = 4 x the attached lane modules
                                                // (vs_lane4): 4, 8, 16 or 32. Every micro-op runs on all of them; the
                                                // frame's masks and stores follow, its control is the same at every NL
    // the quarter-rate units, a count per kind (as the fragment core's): -1 = one per lane module (lane 4k+i through
    // unit k in cycle i of a 4-cycle feed), else 1, 2, 4 or 8 units, a divisor of NL / 4 — unit u then serves the lane
    // modules u, u + N, u + 2N .. one after the other and the kind's feed is 4 x (NL / 4) / N cycles; 0 = no unit of
    // that kind: its opcodes stop the warp as an IOP does (C_BAD) and the compiler lowers them
    parameter int NSFU = -1,                    // SFU: RCP RSQRT LOG2 EXP2; at least 1
    parameter int NSC  = -1,                    // SIN / COS
    parameter int NCVT = -1,                    // convert: FTOI ITOF FTOU UTOF TRUNC FLR CEIL RNDE; at least 1
    parameter int NINT = -1,                    // integer: IMUL and the divider (IDIV IMOD UDIV UMOD); 0: neither
    parameter bit INT_DIV = 1'b1,               // the integer units' divider; 0: none, IDIV / IMOD / UDIV / UMOD stop the warp
    parameter int NWARP = 4,                    // warps in flight (2..4)
    parameter int NPARAM = 256,                 // uniforms (vec4)
    parameter int NATTR = 16,                   // vertex attributes (vec4) per lane
    parameter int IRAM_DEPTH = 4096,            // instructions (64-bit words)
    parameter int QD = 4,                       // prefetch queue depth per warp
    parameter bit SFU_SPLIT1B = 1'b1,           // 1: float_sfu's S1 outputs registered once more (the seed ROM's block RAM read
                                                //    straight into the squaring DSP cascade is too slow at 120 MHz)
    parameter bit SFU_SPLIT6 = 1'b1,            // 1: float_sfu's round add in its own stage (latency 11); both on: SFU latency
                                                //    12 in the vertex core, as in the fragment core
    parameter bit ADD3 = 1'b1,                  // the lanes' adders in 3 stages instead of 5 (float_addsub TWO_PATH, a DSP48
                                                //    each): the multiply-add and every chain step in 6 cycles instead of 8,
                                                //    bit-identical
    parameter     RCP_MEM = "tools/gen/fp24_rcp_seed.mem", RSQRT_MEM = "tools/gen/fp24_rsqrt_seed.mem",
                  LOG2_MEM = "tools/gen/fp24_log2_lut.mem", EXP2_MEM = "tools/gen/fp24_exp2_lut.mem",
                  SIN_MEM = "tools/gen/fp24_sin_lut.mem"
)(
    input  wire clk, rst,
    // program load (while idle); uniforms: TWO BANKS — a write goes to bank param_bank, a
    // warp reads the bank it was launched with (in_bank), so the next draw's uniforms load while this draw's warps run
    input  wire        iram_we,
    input  wire [$clog2(IRAM_DEPTH)-1:0] iram_waddr,
    input  wire [63:0] iram_wdata,
    input  wire        param_we,
    input  wire        param_bank,
    input  wire [$clog2(NPARAM)-1:0] param_idx,
    input  wire [4*(EXP_W+MAN_W+1)-1:0] param_data,
    // attributes of the warp being filled (in_warp): attribute va_idx of lane va_lane, one vec4 per write (component c at
    // [c*W +: W]), in any order; not in the cycle of in_start (the write would go to the launching warp)
    input  wire        va_we,
    input  wire [$clog2(NL)-1:0] va_lane,
    input  wire [$clog2(NATTR)-1:0] va_idx,
    input  wire [4*(EXP_W+MAN_W+1)-1:0] va_data,
    // launch (in order): in_ready for warp in_warp, in_start launches it with its active lanes
    output wire        in_ready,
    output wire [1:0]  in_warp,
    input  wire        in_start,
    input  wire        in_bank,                 // the uniform bank of the launching warp
    input  wire [NL-1:0] in_active,
    output wire [NWARP-1:0] busy_warps,         // per warp slot: launched and not retired (a_vertex's draw-parity check)
    // results in launch order: out_valid for the oldest finished warp; its rows are read by out_sel = {slot[4:0],
    // comp[1:0]} (slot 0..15 = STV i, 16 = gl_Position, 17 = gl_PointSize) -> out_row = that component of the 16 lanes
    // (lane l at [l*W +: W]), registered (valid the cycle after out_sel); out_ack retires the warp
    output wire        out_valid,
    input  wire        out_ack,
    input  wire [6:0]  out_sel,
    output wire [NL*(EXP_W+MAN_W+1)-1:0] out_row,
    output wire        out_err,
    output wire        err_stack,
    output wire        idle
);
    localparam int W = 1 + EXP_W + MAN_W;                           // a scalar
    localparam int NQ = NL / 4;                                     // lane modules
    localparam int LNW = $clog2(NL);                                // a lane index
    // the units per kind, the lane modules a unit serves in turn
    localparam int NU_SFU = (NSFU < 0) ? NQ : NSFU, NU_SC = (NSC < 0) ? NQ : NSC,
                   NU_CVT = (NCVT < 0) ? NQ : NCVT, NU_INT = (NINT < 0) ? NQ : NINT;
    localparam int R_SFU = (NU_SFU > 0) ? NQ / NU_SFU : 1, R_SC = (NU_SC > 0) ? NQ / NU_SC : 1,
                   R_CVT = (NU_CVT > 0) ? NQ / NU_CVT : 1, R_INT = (NU_INT > 0) ? NQ / NU_INT : 1;
    localparam int R_MAX = imax(imax(R_SFU, R_SC), imax(R_CVT, R_INT));
    localparam int FIW = $clog2(4*R_MAX);                           // a feed cycle's index (2 bits at one unit per lane module)
    localparam bit HAS_SC = (NU_SC > 0), HAS_INT = (NU_INT > 0), HAS_DIV = HAS_INT && INT_DIV;
    localparam bit QR_UNI = (R_CVT == R_SFU) && (!HAS_SC || R_SC == R_SFU) && (!HAS_INT || R_INT == R_SFU);   // every kind's feed is equally long
    if (NL != 4 && NL != 8 && NL != 16 && NL != 32) $error("shader_core_vs2: NL is 4, 8, 16 or 32");
    if (!unit_ok(NU_SFU, NQ) || !unit_ok(NU_CVT, NQ)) $error("shader_core_vs2: NSFU and NCVT are 1, 2, 4 or 8, a divisor of NL / 4");
    if ((HAS_SC && !unit_ok(NU_SC, NQ)) || (HAS_INT && !unit_ok(NU_INT, NQ))) $error("shader_core_vs2: NSC and NINT are 0, 1, 2, 4 or 8, a divisor of NL / 4");
    localparam int AW = $clog2(IRAM_DEPTH), WW = (NWARP > 1) ? $clog2(NWARP) : 1;
    localparam int GAW = WW + 7;                                    // {warp, reg[4:0], comp[1:0]}
    localparam int ADDSUB_LAT = (MAN_W <= 10 || ADD3) ? 3 : 5, MADD_LAT = 3 + ADDSUB_LAT;   // float_addsub's latency policy
    localparam [W-1:0] ONE1 = (((1 << (EXP_W-1)) - 1) << MAN_W);
    // quarter-rate feeder / in-flight accounting (S reads these)
    localparam int HW = (FIW > 3) ? FIW : 3;
    // Kinds with feeds of different lengths (QR_UNI 0): a collector fills a fixed time after its micro-op's issue (the
    // kind's feed length and its unit's latency) and must be taken into the result queue in the next cycle, DT cycles
    // after the issue — the queue takes one collector per cycle — so a quarter-rate micro-op reserves that cycle at
    // its issue and waits at the head while it is another's (tk: bit j = a take j cycles from now). With equal feeds
    // no reservation is made (see the collectors).
    localparam int QL_SFU = 10 + int'(SFU_SPLIT6) + int'(SFU_SPLIT1B), QL_SC = 12, QL_CVT = 2, QL_IMUL = 3;
    localparam int DT_SFU = 3 + 4*R_SFU + QL_SFU, DT_SC = 3 + 4*R_SC + QL_SC, DT_CVT = 3 + 4*R_CVT + QL_CVT, DT_IMUL = 3 + 4*R_INT + QL_IMUL;
    localparam int TKW = imax(imax(DT_SFU, DT_SC), imax(DT_CVT, DT_IMUL)) + 1;
    if ((QD & (QD - 1)) != 0) $error("shader_core_vs2: QD must be a power of 2");
    localparam int DU_SC = HAS_SC ? NU_SC : 1, DU_INT = HAS_INT ? NU_INT : 1;
    // ================================================================ the wires between the parts
    // the slots (vsc_slots)
    wire        launch, retire;
    wire [WW-1:0] ap, rp;                           // allocate / retire pointers
    wire [NQ-1:0] va_we_q;                          // an attribute write for one of the lane module's lanes
    wire [4*W-1:0] va_bank;                         // ... its components turned to the banks of the lane modules' stores
    // the warps (vsc_warp): ready, the warps' levels, the head micro-ops' bundles, the fetch requests
    wire [NWARP-1:0] rdy_v, busy_v, fin_v, err_v, first_v;
    wire [NWARP*16-1:0] wbm_f;                      // the wb_busy bit the warp's issue would set
    wire [NWARP*64-1:0] ins_f;
    wire [NWARP*CLS_W-1:0] cls_f;
    wire [NWARP*2-1:0] rc_f, wc_f;
    wire [NWARP*3-1:0] mk_f;
    wire [NWARP*NL-1:0] am_f;
    wire [NWARP-1:0] qreq_v, qlow_v;
    wire [NWARP*AW-1:0] qfpc_f;
    wire [NWARP*2-1:0] qep_f;
    // the prefetch (vsc_fetch)
    wire        fgo; wire [WW-1:0] fsel;
    wire        fq_v; wire [WW-1:0] fq_w; wire [1:0] fq_ep; wire [AW-1:0] fq_pc; wire [63:0] fq_ins; wire [CLS_W-1:0] fq_cls;
    // the issue (vsc_issue): the grant, the issue bus, the micro-op in X, the shared reservations
    wire [NWARP-1:0] grant;
    wire        issue; wire [WW-1:0] sel;
    wire [63:0] s_ins; wire [NL-1:0] s_am; wire [2:0] s_mk; wire [1:0] s_rc, s_wc;
    wire        x_valid; wire [WW-1:0] x_w; wire [63:0] x_ins; wire [1:0] x_rc, x_wc; wire [2:0] x_mk;
    wire [15:0] wb_busy; wire [HW-1:0] qr_hold; wire [TKW-1:0] tk;
    wire [1:0]  inf_sfu, inf_sc, inf_cvt, inf_imul; wire inf_idiv;
    // the flags (vsc_flags)
    wire [NWARP*NL-1:0] pred_f; wire [NWARP-1:0] pred_pend, acc1_rdy, acc2_rdy;
    // X2 and the delay lines (vsc_x2)
    wire        x2_valid; wire [WW-1:0] x2_w; wire [1:0] x2_wc; wire [4:0] x2_rd;
    wire        x2_qr, x2_sfu, x2_sc, x2_cvt, x2_imul, x2_idiv;
    wire        cdl_v, cdl_setp; wire [WW-1:0] cdl_w;
    wire        acc1_land, acc2_land; wire [WW-1:0] acc_land_w;     // a chain step lands in an accumulator
    wire        ec_v; wire [WW-1:0] ec_w; wire [6:0] ec_a;          // scoreboard clears: a scheduled result one cycle before its write
    wire        sched_w;                                            // a scheduled result is written this cycle
    wire [GAW-1:0] x2_reg = {x2_w, x2_rd, x2_wc};                   // the register the micro-op in X2 writes
    // the collectors' control (vsc_qcol), the buffered writes (vsc_bufw)
    wire        rq_push; wire [1:0] rq_sel; wire [4*GAW-1:0] qc_m_f;
    wire bw_sfu, bw_sc, bw_cvt, bw_imul, bw_idiv;                  // a buffered class writes this cycle
    wire        bw_v; wire [WW-1:0] bw_w; wire [6:0] bw_a;          // a buffered result at its write
    // what the lane modules hand back
    wire [NL-1:0] cmp_nz;                           // a lane's compare result is not zero (the cycle after its X2)
    // a lane module's port for the quarter-rate units: the lane it offers this feed cycle and the units' controls
    wire [NQ*W-1:0] ux_f, ux2_f;
    wire [NQ-1:0] l_sfu_v, l_sc_v, l_cvt_v, l_mul_v, l_div_v, l_cos;
    wire [1:0]    l_sfuop [0:NQ-1], l_divmode [0:NQ-1]; wire [2:0] l_cvtop [0:NQ-1]; wire [NQ*FIW-1:0] l_qi_f;
    // the lane modules' own copies of the write decisions (simulation checks, vsc_bufw)
    wire [NQ-1:0] m_rq_push, m_bw_q, m_bw_idiv; wire [NQ*2-1:0] m_rq_sel; wire [NQ*GAW-1:0] m_gpr_wa;
    wire idiv_ready, v_div;

    // ================================================================ the frame's parts
    vsc_slots #(.W(W), .NWARP(NWARP), .WW(WW), .NQ(NQ), .LNW(LNW)) u_slots (
        .clk, .rst, .in_start, .in_ready, .in_warp, .launch, .ap, .rp, .va_we, .va_lane, .va_data, .va_we_q, .va_bank,
        .busy_v, .fin_v, .err_v, .busy_warps, .retire, .out_ack, .out_valid, .out_err, .err_stack, .idle);
    genvar gw;
    generate for (gw = 0; gw < NWARP; gw = gw + 1) begin : WRP
        vsc_warp #(.G(gw), .NL(NL), .NWARP(NWARP), .WW(WW), .AW(AW), .QD(QD), .MADD_LAT(MADD_LAT), .QR_UNI(QR_UNI),
                   .DT_SFU(DT_SFU), .DT_SC(DT_SC), .DT_CVT(DT_CVT), .DT_IMUL(DT_IMUL), .TKW(TKW), .HW(HW)) u_wp (
            .clk, .rst, .launch, .ap, .rp, .in_active, .retire,
            .rdy_i(rdy_v), .rdy_o(rdy_v[gw]),
            .fgo, .fsel, .fq_v, .fq_w, .fq_ep, .fq_pc, .fq_ins, .fq_cls,
            .qreq_o(qreq_v[gw]), .qlow_o(qlow_v[gw]), .qfpc_o(qfpc_f[gw*AW +: AW]), .qep_o(qep_f[gw*2 +: 2]),
            .ec_v, .ec_w, .ec_a, .bw_v, .bw_w, .bw_a,
            .pred_w(pred_f[gw*NL +: NL]), .pred_pend_w(pred_pend[gw]), .acc1_rdy_w(acc1_rdy[gw]), .acc2_rdy_w(acc2_rdy[gw]),
            .wb_busy, .tk, .qr_hold, .inf_sfu, .inf_sc, .inf_cvt, .inf_imul, .inf_idiv, .idiv_ready,
            .busy_o(busy_v[gw]), .fin_o(fin_v[gw]), .err_o(err_v[gw]), .first_o(first_v[gw]),
            .wbm_o(wbm_f[gw*16 +: 16]), .ins_o(ins_f[gw*64 +: 64]), .cls_o(cls_f[gw*CLS_W +: CLS_W]),
            .rc_o(rc_f[gw*2 +: 2]), .wc_o(wc_f[gw*2 +: 2]), .mk_o(mk_f[gw*3 +: 3]), .am_o(am_f[gw*NL +: NL]));
    end endgenerate
    vsc_fetch #(.NWARP(NWARP), .WW(WW), .IRAM_DEPTH(IRAM_DEPTH), .AW(AW),
                .HAS_SC(HAS_SC), .HAS_INT(HAS_INT), .HAS_DIV(HAS_DIV)) u_fetch (
        .clk, .rst, .iram_we, .iram_waddr, .iram_wdata, .qreq_v, .qlow_v, .qfpc_f, .qep_f,
        .fgo, .fsel, .fq_v, .fq_w, .fq_ep, .fq_pc, .fq_ins, .fq_cls);
    vsc_issue #(.NL(NL), .NWARP(NWARP), .WW(WW), .QR_UNI(QR_UNI),
                .R_SFU(R_SFU), .R_SC(R_SC), .R_CVT(R_CVT), .R_INT(R_INT),
                .DT_SFU(DT_SFU), .DT_SC(DT_SC), .DT_CVT(DT_CVT), .DT_IMUL(DT_IMUL), .TKW(TKW), .HW(HW)) u_issue (
        .clk, .rst, .rdy_v, .rp, .grant, .ins_f, .am_f, .wbm_f, .mk_f, .rc_f, .wc_f, .cls_f,
        .bw_sfu, .bw_sc, .bw_cvt, .bw_imul, .bw_idiv,
        .issue, .sel, .s_ins, .s_am, .s_mk, .s_rc, .s_wc,
        .x_valid, .x_w, .x_ins, .x_rc, .x_wc, .x_mk,
        .wb_busy, .qr_hold, .tk, .inf_sfu, .inf_sc, .inf_cvt, .inf_imul, .inf_idiv);
    vsc_flags #(.NL(NL), .NWARP(NWARP), .WW(WW)) u_flags (
        .clk, .rst, .grant, .cls_f, .mk_f, .cdl_v, .cdl_setp, .cdl_w, .cmp_nz,
        .acc1_land, .acc2_land, .acc_land_w, .pred_f, .pred_pend, .acc1_rdy, .acc2_rdy);
    vsc_x2 #(.EXP_W(EXP_W), .MAN_W(MAN_W), .NWARP(NWARP), .WW(WW), .NPARAM(NPARAM), .MADD_LAT(MADD_LAT)) u_x2 (
        .clk, .rst, .x_valid, .x_w, .x_ins, .x_rc, .x_wc, .x_mk,
        .x2_valid, .x2_w, .x2_wc, .x2_rd, .x2_qr, .x2_sfu, .x2_sc, .x2_cvt, .x2_imul, .x2_idiv,
        .cdl_v, .cdl_setp, .cdl_w, .acc1_land, .acc2_land, .acc_land_w, .ec_v, .ec_w, .ec_a, .sched_w);
    // ================================================================ quarter-rate units
    // X2 starts the feed: every lane module captures its operands and runs the feed by itself — the feed counter, the
    // lane offered each cycle, the units' controls. With a unit per lane module the feed is 4 cycles: cycle i sends
    // lane 4k+i to unit k. A kind with N units for more lane modules feeds them group by group — cycle i sends lane
    // i[1:0] of lane module (i >> 2) * N + u to unit u — and its feed is 4 x (NL / 4) / N cycles.
    // A unit is attached to a lane module: unit u takes its controls from lane module u's port (every lane module's
    // copy says the same) and, where it serves several, the operand of the group the feed is in.
    // The units (the fragment core's unit modules), each kind with its own count: SFU, SIN / COS, convert, integer
    // (IMUL: one DSP, latency 3; the divider: a warp's lanes are 4 x (NL / 4) / NINT lanes per unit, W + 2 cycles each
    // and one division in flight: ≈ 108 cycles for 16 lanes on 4 units), their results buffered. A kind's units run in
    // step: unit 0's valids and ready stand for all. Unit u's results come back in the feed's order, so the same count
    // that fed lane module (i >> 2) * N + u hands them back to it. Every result array has one entry per unit and at
    // least one (index 0 of a kind that is not attached: zero). Each unit has its own reset register (rst = the
    // core's reset input).
    wire [NU_SFU-1:0] u_sfu_ov; wire [NU_CVT-1:0] u_cvt_ov; wire [DU_SC-1:0] u_sc_ov; wire [DU_INT-1:0] u_imul_ov, u_div_rdy, u_div_ov;
    wire [W-1:0] u_sfu_y [0:NU_SFU-1], u_sc_y [0:DU_SC-1], u_cvt_y [0:NU_CVT-1], u_imul_y [0:DU_INT-1], u_div_y [0:DU_INT-1];
    // the SFUs' function tables: one set per pair of units (2p and 2p + 1), a read port for each
    localparam int SFK = (EXP_W >= 7) ? 12 : 8, SFL = (EXP_W >= 7) ? 11 : 8;   // the seeds' and the LOG2 / EXP2 index widths
    localparam int TBA = 3*SFL - 1 + 2*SFK, TBQ = 4*24 + 2*(MAN_W+2);
    wire [TBA-1:0] sfu_ta [0:NU_SFU]; wire [TBQ-1:0] sfu_tq [0:NU_SFU];   // (entry NU_SFU: the partner of a single unit)
    assign sfu_ta[NU_SFU] = '0;
    genvar gu;
    generate
        for (gu = 0; gu < NU_SFU; gu = gu + 2) begin : UST
            sfu_tab2 #(.MAN_W(MAN_W), .K(SFK), .KLOG(SFL),
                .RCP_MEM(RCP_MEM), .RSQRT_MEM(RSQRT_MEM), .LOG2_MEM(LOG2_MEM), .EXP2_MEM(EXP2_MEM)) u_tab (
                .clk, .a0(sfu_ta[gu]), .a1(sfu_ta[gu+1]), .q0(sfu_tq[gu]), .q1(sfu_tq[gu+1]));
        end
        for (gu = 0; gu < NU_SFU; gu = gu + 1) begin : USF
            wire [W-1:0] sx;
            if (R_SFU == 1) begin : D assign sx = ux_f[gu*W +: W]; end
            else begin : G
                vsc_usel #(.W(W), .NQ(NQ), .NU(NU_SFU), .GU(gu), .R(R_SFU), .FIW(FIW)) u_sel (
                    .qi(l_qi_f[gu*FIW +: FIW]), .a(ux_f), .b(ux_f), .x(sx), .x2());
            end
            shu_sfu #(.EXP_W(EXP_W), .MAN_W(MAN_W), .XSFU(1'b0), .QR_SHORT(1'b0), .SPLIT6(SFU_SPLIT6), .SPLIT1B(SFU_SPLIT1B),
                .EXT_TAB(1'b1), .K(SFK), .KLOG(SFL)) u_sfu (
                .clk, .rst, .in_valid(l_sfu_v[gu]), .op(l_sfuop[gu]), .x(sx),
                .feed(l_sfu_v[gu]), .x2({W{1'b0}}), .fm(1'b0), .sq(1'b0),
                .out_valid(u_sfu_ov[gu]), .y(u_sfu_y[gu]), .tab_a(sfu_ta[gu]), .tab_q(sfu_tq[gu]));
        end
        if (HAS_SC) begin : SCU
            for (gu = 0; gu < NU_SC; gu = gu + 1) begin : USC
                wire [W-1:0] sx;
                if (R_SC == 1) begin : D assign sx = ux_f[gu*W +: W]; end
                else begin : G
                    vsc_usel #(.W(W), .NQ(NQ), .NU(NU_SC), .GU(gu), .R(R_SC), .FIW(FIW)) u_sel (
                        .qi(l_qi_f[gu*FIW +: FIW]), .a(ux_f), .b(ux_f), .x(sx), .x2());
                end
                shu_sincos #(.EXP_W(EXP_W), .MAN_W(MAN_W), .FAST(1'b0), .SIN_MEM(SIN_MEM)) u_sc (
                    .clk, .rst, .in_valid(l_sc_v[gu]), .cos(l_cos[gu]), .x(sx), .out_valid(u_sc_ov[gu]), .y(u_sc_y[gu]));
            end
        end else begin : NOSC
            assign u_sc_ov = 1'b0; assign u_sc_y[0] = '0;
        end
        for (gu = 0; gu < NU_CVT; gu = gu + 1) begin : UCV
            wire [W-1:0] sx;
            if (R_CVT == 1) begin : D assign sx = ux_f[gu*W +: W]; end
            else begin : G
                vsc_usel #(.W(W), .NQ(NQ), .NU(NU_CVT), .GU(gu), .R(R_CVT), .FIW(FIW)) u_sel (
                    .qi(l_qi_f[gu*FIW +: FIW]), .a(ux_f), .b(ux_f), .x(sx), .x2());
            end
            shu_cvt #(.EXP_W(EXP_W), .MAN_W(MAN_W)) u_cvt (
                .clk, .rst, .in_valid(l_cvt_v[gu]), .op(l_cvtop[gu]), .x(sx), .out_valid(u_cvt_ov[gu]), .y(u_cvt_y[gu]));
        end
        if (HAS_INT) begin : INU
            for (gu = 0; gu < NU_INT; gu = gu + 1) begin : UIN
                wire [W-1:0] sx, sx2;
                if (R_INT == 1) begin : D assign sx = ux_f[gu*W +: W]; assign sx2 = ux2_f[gu*W +: W]; end
                else begin : G
                    vsc_usel #(.W(W), .NQ(NQ), .NU(NU_INT), .GU(gu), .R(R_INT), .FIW(FIW)) u_sel (
                        .qi(l_qi_f[gu*FIW +: FIW]), .a(ux_f), .b(ux2_f), .x(sx), .x2(sx2));
                end
                shu_int #(.W(W), .ONE(ONE1), .DSEQ(4*R_INT), .DIV(INT_DIV)) u_int (
                    .clk, .rst, .a(sx), .b(sx2),
                    .mul_valid(l_mul_v[gu]), .v_mul(u_imul_ov[gu]), .y_mul(u_imul_y[gu]),
                    .div_valid(l_div_v[gu]), .div_mode(l_divmode[gu]), .div_ready(u_div_rdy[gu]), .v_div(u_div_ov[gu]), .y_div(u_div_y[gu]));
            end
        end else begin : NOIN
            assign u_imul_ov = 1'b0; assign u_div_rdy = 1'b0; assign u_div_ov = 1'b0; assign u_imul_y[0] = '0; assign u_div_y[0] = '0;
        end
    endgenerate
    assign idiv_ready = u_div_rdy[0];
    assign v_div = u_div_ov[0];
    wire int4_vm = u_imul_ov[0];
    wire [3:0] qc_ov = {int4_vm, u_cvt_ov[0], u_sc_ov[0], u_sfu_ov[0]};
    vsc_qcol #(.GAW(GAW), .FIW(FIW), .QR_UNI(QR_UNI), .R_SFU(R_SFU), .R_SC(R_SC), .R_CVT(R_CVT), .R_INT(R_INT)) u_qc (
        .clk, .rst, .qc_ov, .x2_valid, .x2_qr, .x2_sfu, .x2_sc, .x2_cvt, .x2_imul, .x2_reg, .rq_push, .rq_sel, .qc_m_f);
    vsc_bufw #(.NWARP(NWARP), .WW(WW), .NQ(NQ), .GAW(GAW), .FIW(FIW), .R_INT(R_INT)) u_bufw (
        .clk, .rst, .rq_push, .rq_sel, .qc_m_f, .sched_w, .x2_valid, .x2_idiv, .x2_reg, .v_div,
        .bw_sfu, .bw_sc, .bw_cvt, .bw_imul, .bw_idiv, .bw_v, .bw_w, .bw_a,
        .chk_rq_push(m_rq_push), .chk_bw_q(m_bw_q), .chk_bw_idiv(m_bw_idiv), .chk_rq_sel(m_rq_sel), .chk_gpr_wa(m_gpr_wa));
    // ================================================================ the lanes: one four-lane module per four lanes
    // Every signal the frame sends ends in one register (or one memory's write port) of the module; the module's own
    // copies of the control drive its lanes. Lane module gm is in group gm / N of a kind with N units and is served by
    // unit gm mod N; the first group's lane modules have the collectors' shadow.
    genvar gm;
    generate for (gm = 0; gm < NQ; gm = gm + 1) begin : LQ
        vs_lane4 #(.EXP_W(EXP_W), .MAN_W(MAN_W), .NWARP(NWARP), .NPARAM(NPARAM), .NATTR(NATTR), .RQD(8), .ADD3(ADD3),
                   .FIW(FIW), .QR_UNI(QR_UNI), .FL_SFU(4*R_SFU), .FL_SC(4*R_SC), .FL_CVT(4*R_CVT), .FL_INT(4*R_INT),
                   .G_SFU(gm / NU_SFU), .G_SC(gm / DU_SC), .G_CVT(gm / NU_CVT), .G_INT(gm / DU_INT)) u_ln (
            .clk, .rst,
            .launch(launch), .in_bank(in_bank), .retire(retire),
            .va_we(va_we_q[gm]), .va_lane(va_lane[1:0]), .va_idx(va_idx), .va_data(va_bank),
            .param_we(param_we), .param_a({param_bank, param_idx}), .param_data(param_data),
            .issue(issue), .s_w(sel), .s_ins(s_ins), .s_rc(s_rc), .s_wc(s_wc), .s_mk(s_mk), .s_am(s_am[gm*4 +: 4]),
            .cmp_nz(cmp_nz[gm*4 +: 4]),
            .out_sel(out_sel), .out_row(out_row[gm*4*W +: 4*W]),
            .u_sfu_v(l_sfu_v[gm]), .u_sc_v(l_sc_v[gm]), .u_cvt_v(l_cvt_v[gm]), .u_mul_v(l_mul_v[gm]), .u_div_v(l_div_v[gm]),
            .u_sfuop(l_sfuop[gm]), .u_divmode(l_divmode[gm]), .u_cos(l_cos[gm]), .u_cvtop(l_cvtop[gm]), .u_qi(l_qi_f[gm*FIW +: FIW]),
            .ux(ux_f[gm*W +: W]), .ux2(ux2_f[gm*W +: W]),
            .uov({u_imul_ov[gm % DU_INT], u_cvt_ov[gm % NU_CVT], u_sc_ov[gm % DU_SC], u_sfu_ov[gm % NU_SFU]}),
            .uy({u_imul_y[gm % DU_INT], u_cvt_y[gm % NU_CVT], u_sc_y[gm % DU_SC], u_sfu_y[gm % NU_SFU]}),
            .v_div(u_div_ov[gm % DU_INT]), .y_div(u_div_y[gm % DU_INT]),
            .chk_rq_push(m_rq_push[gm]), .chk_rq_sel(m_rq_sel[gm*2 +: 2]), .chk_bw_q(m_bw_q[gm]), .chk_bw_idiv(m_bw_idiv[gm]),
            .chk_gpr_wa(m_gpr_wa[gm*GAW +: GAW]));
    end endgenerate

    wire _unused = &{1'b0, u_div_rdy, x_rc, x_mk, l_sc_v, l_cvt_v, l_mul_v, l_div_v, l_cos};
endmodule
`default_nettype wire
