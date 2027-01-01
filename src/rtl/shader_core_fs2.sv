// shader_core_fs2 — board B's scalar fragment core (ISA: tools/isa64.py).
//   A warp = NL lanes = NL / 4 quads (NL 4, 8, 16 or 32; lane l: quad l >> 2, pixel l & 3 = TL TR BL BR); NWARP warps
//   in flight, each with its own PC / prefetch queue, masks, predicate, stacks, scoreboard and 32 vec4 registers. One
//   instruction = one vec4 operation executed as one MICRO-OP per written component (x, y, z, w order), each micro-op =
//   the same scalar op on all NL lanes; a source's swizzle is only an address (component swz_k[c] of register rs_k).
//   A lane's result never depends on the lanes of other quads (DDX / DDY stay inside a quad), so NL changes no pixel.
//   Stages: F prefetch (per-warp queues from the 64-bit iram, the instruction classes decoded at the queue write) |
//   S select (oldest ready warp; the micro-op's hazards on the per-scalar-register scoreboard, unit and write-slot
//   availability; control flow; the head micro-op's fields are registered one cycle ahead and a taken branch
//   flushes the queue one cycle after its issue) | X register addresses {warp, reg, comp} to the three block-RAM copies, params /
//   varin / triangle-store addresses | X2 operands, routing, dispatch to the units | W one write per cycle (NL lanes x
//   W bits, per-lane enables = the active mask at issue). A fixed-latency ("scheduled") result frees its scalar
//   register one cycle before its write (a block-RAM read presented in the write's cycle returns the new value); a
//   buffered result frees it at the write.
//   Scheduled paths (latency from X2): madd 6 (8 without ADD3; ADD SUB MUL MAD DDX DDY and the chain micro-ops), cmp 1 (MIN MAX SET;
//   SETP into the predicate), the 1-cycle path (MOV MOVI LDP LDV of a built-in SEL IADD ISUB ISLT ISGE ISEQ ISNE),
//   IMUL 3 (a quarter-rate unit). WR_LATE: a 1-cycle-path result whose write cycle is taken is written at the madd's latency
//   instead (its value waits in a delay line), so such an operation never waits for a write cycle.
//   Chains: DP4 = 4 madd micro-ops into two per-warp accumulators (p0 -> acc1, p2 -> acc2, p1 + acc1
//   -> acc1, p3 + acc2 -> acc2) then acc1 + acc2 written to every wm component (bit-identical to float_dot4_sum's
//   (p0 + p1) + (p2 + p3)); DP3 the same without p3; LDV of a user varying = a wavefront: the lambda1 *
//   D1 + f0 -> acc1.c steps of all written components back to back, then, once the last one has landed, the lambda2 *
//   D2 + acc1.c -> rd.c steps back to back (each component's two steps are at least madd + 1 cycles apart, so the components
//   must not run one after the other), with lambda per lane in built-in row 3 and {f0, D1, D2} per quad in
//   the triangle store (a block-RAM copy per quad of the warp, addressed by the quad's slot). Accumulator steps never touch
//   the write port; the accumulators live in LUTRAM (read in X): acc1 has one entry per {warp, component} for LDV, a DP
//   uses entry 0.
//   Built-ins: per lane two LUTRAMs hold the launch rows' two components (gl_FragCoord.xy / .zw, gl_PointCoord, the
//   lambdas); gl_FrontFacing is a bit per quad; LDV 9 / 10 form (front, 0, 0, 0) / (mu1, mu2, 0, 1) on the read.
//   Outputs: STO / STOZ write one LUTRAM per lane ({warp, component | depth}); STO2: a STO is 2 micro-ops
//   of two components each (x y, then z w; the odd one read through copy 1) into an even and an odd LUTRAM per lane,
//   read by out_sel (x, z, depth) and out_sel2 (y, w). The oldest finished warp retires into the
//   output latch as soon as the latch is free or being freed, which frees its slot at once; its rows stay in the
//   slot's output store and are read through out_sel ({quad, idx}) as 4 pixels each until out_ack, and the slot's next
//   warp may run but stalls at its first STO / STOZ until then.
//   Quarter-rate paths (by default a unit of each kind per quad: lane 4k+i through unit k in cycle i of a 4-cycle
//   feed, results collected into one NL-lane write; a kind with fewer units, NSFU / NSC / NCVT / NINT, feeds its lane
//   modules group by group and its feed is that much longer): SFU (RCP RSQRT LOG2 EXP2 and, with XSFU, their products:
//   15 + 4 from the feed register's cycle
//   — the unit's 12 and 3 for the multiplier; 13 + 4 with QR_SHORT), SIN / COS (12 + 4; 9 + 4 with QR_SHORT),
//   convert (FTOI ITOF FTOU UTOF TRUNC FLR
//   CEIL RNDE, 2 + 4), IMUL (3 + 4), the divider (4 rounds of W + 2, one in flight; no IOP unit). One shared
//   feeder: a quarter-rate micro-op issues every 4th cycle at most (a feed apart), up to
//   QR_INF in flight per class; results wait in one shared queue of 4 x QR_INF entries
//   and take free write cycles. The divider (IDIV
//   IMOD UDIV UMOD, NL lanes, W + 2 cycles a round, one in flight) also returns a buffered result.
//   Control flow (S stage, NL-lane masks, as shader_core_fs): IF / ELSE / ENDIF with the 8-deep reconvergence stack,
//   LOOP / ENDL / BREAK / CONT with the 4-deep loop stack (entering, loop and continue masks), BRA, DISCARD into the
//   kill mask, SETP into the per-lane predicate; a taken branch flushes the warp's prefetch queue. A stack violation
//   (push on a full / pop on an empty stack) does not issue: the warp is killed, err set, err_stack sticky.
//   TEX: 4 coordinate micro-ops (k = 0..3 read rs0[swz[k]] of all NL lanes into the coordinate
//   staging, owned by one TEX from its first micro-op to its last request), then one request per quad with an active
//   lane to the texture unit (tmu24's interface, one per cycle when ready, lanes 4q..4q+3 = pixels TL TR BL BR; a TEX
//   without active lanes sends nothing); results return in order and are written over 4 cycles (one component row
//   each) into the result staging (a LUTRAM quad-block per quad x TEXQ entries x 4 components) by the writer of the quad's
//   class (TEXW2: two writers, even / odd quads — a writer takes one result per 4 cycles, tmu24 paces by class; with
//   one writer, and always with one quad per warp, every result is 4 cycles after the last). A request carries its
//   quad's sample mask (in_tmask: the texture unit returns zeros for the other pixels). A complete entry drains
//   through the buffered write path, one NL-lane write per wm component. Non-blocking: micro-op k checks coordinate k (RAW) and rd.k (WAW);
//   rd.wm is pending from the last micro-op to each component's write (so TEX rd, rd works); TEXQ TEXes live at once
//   (issued, texels not all written). TEX2: a coordinate micro-op hands TWO coordinates of the set to
//   the staging (the second through read copy 1, its WAW check through source 2's hazard bit): a 2D lookup is one
//   micro-op, a set of 3 or 4 two.
//   Structure: this module is the FRAME and holds no logic of its own — only the parts' instances and the wires between
//   them. The parts: fsc_slots (the warp slots and the output latch), fsc_triw (the triangle store's writer), fsc_warp
//   (one per warp: its prefetch queue, head micro-op, scoreboard, masks and stacks, its ready and grant), fsc_fetch
//   (the program memory and the prefetch), fsc_issue (the issue bus, the micro-op in X, the write slots and the
//   quarter-rate reservations), fsc_flags (the predicates and the accumulators' readiness), fsc_x2 (the X2
//   pre-decode, the delay lines to the write, the scoreboard clears of scheduled results), fsc_uni (the uniforms: one
//   memory for the core), fsc_qcol (the collectors' control), fsc_bufw (the result queue and the buffered writes),
//   fsc_tex (the texture requests and results),
//   fsc_prof (the profile events); the lanes: NL / 4 lane modules (fs_lane4, a quad each); the quarter-rate units,
//   each kind with its own count (shu_sfu, shu_sincos, shu_cvt, shu_int: NSFU, NSC, NCVT, NINT; a kind may be left
//   out where the compiler lowers its operations), with an operand select (fsc_usel) in front of a unit that serves
//   several lane modules and the SFUs' function tables, one set per two units (sfu_tab2).
//   What the parts share and no parameter changes — opcodes, instruction fields, class bits —
//   is the package fsc_pkg. Every part states the protocol of each of its ports.
//   Nothing is broadcast. A lane module carries a micro-op through X, X2 and W by itself, from its own copy of the
//   micro-op in X (loaded from the issue bus, as fsc_issue's copy is), its own pre-decode (fs_xdec), delay lines, feed
//   counter, collector and queue control, and write decisions; the frame's parts keep the same control for the
//   scoreboard, and the copies agree cycle for cycle (the benches compare them). What a lane module is sent ends in
//   one register or one memory's write port there: the issue bus, the launch, the loads (built-in rows, the triangle
//   store), the uniform component of the micro-op in X2 (into the one-cycle result's register), a buffered write's
//   address and lanes, a texture result's rows and "entry complete" events. A
//   unit takes its controls from the lane module it is attached to. Every part, every lane module and every unit has
//   its own reset register (one cycle behind the reset input), and only control bits are reset.
//   What still crosses from outside into every lane module without a register: the output rows' read address
//   (out_sel, a LUTRAM read for the back end), the launcher's own signal.
`default_nettype none
module shader_core_fs2 import fsc_pkg::*; #(
    parameter int EXP_W = 7,
    parameter int MAN_W = 16,
    parameter int NL = 16,                      // lanes per warp = 4 x the attached lane modules (fs_lane4, a quad each):
                                                // 4, 8, 16 or 32. Every micro-op runs on all of them; the frame's masks,
                                                // quad lists and stores follow, its control is the same at every NL
    // the quarter-rate units, a count per kind: -1 = one per lane module (lane 4k+i through unit k in cycle i of a
    // 4-cycle feed), else 1, 2, 4 or 8 units, a divisor of NL / 4 — unit u then serves the lane modules u, u + N,
    // u + 2N .. one after the other and the kind's feed is 4 x (NL / 4) / N cycles (the shared feeder is busy that long);
    // 0 = no unit of that kind: its opcodes kill the warp as an IOP does (C_BAD) and the compiler lowers them
    parameter int NSFU = -1,                    // SFU: RCP RSQRT LOG2 EXP2 (and XSFU's products); at least 1
    parameter int NSC  = -1,                    // SIN / COS; 0: the compiler lowers them to a range reduction and a polynomial
    parameter int NCVT = -1,                    // convert: FTOI ITOF FTOU UTOF TRUNC FLR CEIL RNDE; at least 1
    parameter int NINT = -1,                    // integer: IMUL and the divider (IDIV IMOD UDIV UMOD); 0: neither
    parameter bit INT_DIV = 1'b1,               // the integer units' divider; 0: none, IDIV / IMOD / UDIV / UMOD kill the warp
                                                // (the compiler lowers integer division to float operations)
    parameter int NWARP = 4,                    // warps in flight (2..4)
    parameter int NPARAM = 64,                  // uniforms (vec4)
    parameter int IRAM_DEPTH = 4096,            // instructions (64-bit words)
    parameter int QD = 4,                       // prefetch queue depth per warp
    parameter int NTS = 8,                      // triangle slots
    parameter int TEXQ = 8,                     // TEX instructions live at once (issued, texels not yet all written; four warps x two live samples)
    parameter bit TEXW2 = 1'b1,                 // two texture-result writers (even / odd quads of a warp:
                                                // quads with a sample mask return faster than one per 4 cycles); 0 = one
    parameter bit TEX2 = 1'b0,                  // a TEX hands a coordinate PAIR per micro-op to the coordinate staging (a 2D lookup: 1
                                                // micro-op instead of 2; the odd component through read copy 1). 0 = one
                                                // coordinate each. OFF on the boards: with L_FAST and
                                                // BE_NOZ it costs ≈ 1.1 k LUT for little speed
    parameter bit STO2 = 1'b1,                  // STO in 2 micro-ops (x y, then z w: the second component through read copy 1, the
                                                // output store in an even and an odd half). out_sel then reads idx 0 / 2 / 4
                                                // only and out_sel2 idx 1 / 3 only. 0 = 4 micro-ops
    parameter int LDV_MODE = 0,                 // LDV of a user varying (lambda1 * D1 + f0, then lambda2 * D2 + that)
                                                // (the default is the boards': no second multiplier / adder):
                                                // 0 = two ISSUED micro-ops per component (the lambda1 / lambda2 wavefront through
                                                //     acc1).
                                                // 1 = one issued micro-op; the second step is not issued: the first results wait
                                                //     in a ring (acc1's entries above the warps' DP entries, D2 and the write's
                                                //     address beside them) and the oldest enters the SAME multiply-add lanes in
                                                //     the first cycle the micro-op in X2 does not use them (a STO, a TEX
                                                //     coordinate, a one-cycle op, a bubble) and its write slot is free;
                                                //     multiply-add micro-ops are held back only when LDV_TH results wait or the
                                                //     oldest has waited LDV_WT cycles (mblk).
                                                // 2 = one issued micro-op and a SECOND multiplier + adder per lane: lambda2 * D2
                                                //     beside the multiply-add, its product added to the multiply-add's result —
                                                //     one fixed-latency result (MADD_LAT + ADDSUB_LAT), a lane cycle per component.
                                                // All three bit-identical.
    parameter int LDV_TH = 4, LDV_WT = 12,
    // Two fused operations (SFU times an operand, and clamp), each ONE micro-op per component and
    // bit for bit the sequence it replaces (tools/isa64.py OPS; tests/fs2_xsfu.sasm, fs2_clamp.sasm):
    parameter bit XSFU = 1'b1,                  // SQRT rd, x (= RSQRT, MUL, SEL), RCPM rd, x, y = y * RCP(x) (a divide: RCP, MUL),
                                                // RSQM rd, x, y = y * RSQRT(x): a multiplier behind each of the four units takes the
                                                // unit's result and a second operand that travelled beside it; every result of the
                                                // unit passes that stage (+3 cycles), so the stream stays in order
    parameter bit XCLAMP = 1'b0,                // CLAMP rd, x, lo, hi = MIN(MAX(x, lo), hi) (MAX, MIN): float_cmp3 per lane.
                                                // OFF on the boards (float_cmp3 is 182 LUT against
                                                // float_cmp's 78, +1 664 on 16 lanes, for one micro-op per clamp); tb_fs2 has it on
                                                // (either parameter 0 = its opcodes kill the warp, as an IOP does: C_BAD)
    parameter int QR_INF = 8,                   // micro-ops in flight per quarter-rate class (SFU, SIN / COS, convert, IMUL): 2, 4 or 8.
                                                // A sin / cos is ~21 cycles in flight (issue, the 4 feed cycles, the unit, the
                                                // collector, the result queue, a free write cycle; ~18 with QR_SHORT), so a
                                                // class takes at most QR_INF micro-ops per ~21 cycles: one per ~10.5 with 2, ~5.3
                                                // with 4; with 8 the shared feeder's one per 4 is the limit. Sizes: a collector's meta queue of
                                                // QR_INF entries, the shared result queue of 4 x QR_INF (LUTRAM)
    parameter bit PROF = 1'b0,                  // the profile events (prof_ev) for the board's cycle counters (b_render PROF)
    parameter bit ADD_DSP = 1'b0,               // the lanes' adders (the multiply-add's and LDV_MODE 2's second one) do their alignment
                                                // shift on a DSP48 each (float_addsub DSP_ALIGN): LUTs for DSPs, bit-identical
    parameter bit ADD3 = 1'b1,                  // the lanes' adders in 3 stages instead of 5 (float_addsub TWO_PATH, a DSP48 each):
                                                // the multiply-add 6 instead of 8. Bit-identical
    parameter bit QR_SHORT = 1'b0,              // 1: the SFU path 13 stages from the feed instead of 15, SIN / COS 9 instead of 12
                                                // (bit-identical): both units take a lane one cycle before the feed register
                                                // hands it over (the starting micro-op's first lanes straight from X2's
                                                // operand), sincos_sfu runs its 10-stage form, and XSFU's multiplier takes the
                                                // SFU's result as it is being packed (float_sfu's unpacked view). Three
                                                // collectors can then fill in one cycle: they are taken SFU first and
                                                // SIN / COS last, the order in which one shadow slot each still suffices.
                                                // OFF on the boards: the early feed puts the register file's RAM output and
                                                // the way to the units' RAM / DSP columns into one cycle, which a full
                                                // device does not close at 120 MHz (the feed register's cycle is that way)
    parameter int WR_LATE = 1,                  // a one-cycle result whose write cycle (3 after its issue) an earlier
                                                // multiply-add has reserved: 0 = the operation waits at the head for an issue
                                                // cycle whose write cycle is free (behind a warp in a chain of vec4
                                                // multiply-adds that is one issue cycle in MADD_LAT + 2); 1 = it issues
                                                // and its result is written in the cycle a multiply-add issued with it
                                                // would write (no other issue can hold that one), waiting for it in a
                                                // delay line — the 1-cycle path's results (MOV MOVI LDP, LDV of a
                                                // built-in, SEL, the integer operations); 2 = those of MIN / MAX / SET
                                                // too (one more select of 16 lanes in front of the delay line)
    parameter     RCP_MEM = "tools/gen/fp24_rcp_seed.mem", RSQRT_MEM = "tools/gen/fp24_rsqrt_seed.mem",
                  LOG2_MEM = "tools/gen/fp24_log2_lut.mem", EXP2_MEM = "tools/gen/fp24_exp2_lut.mem",
                  SIN_MEM = "tools/gen/fp24_sin_lut.mem"
)(
    input  wire clk, rst,
    // program / uniform load: two banks — {bank, address}; a warp runs on the bank it was
    // launched with (in_bank), so the other bank may be loaded while warps run
    input  wire        iram_we,
    input  wire [$clog2(IRAM_DEPTH):0] iram_waddr,
    input  wire [63:0] iram_wdata,
    input  wire        param_we,
    input  wire [$clog2(NPARAM):0] param_idx,
    input  wire [4*(EXP_W+MAN_W+1)-1:0] param_data,
    // built-in rows of the warp being launched (in_warp), two components per pixel, one quad per write (pixel p:
    // component 0 at [p*2W +: W], 1 at [p*2W+W +: W]): row 0 gl_FragCoord.xy, 1 gl_FragCoord.zw, 2 gl_PointCoord
    // (mu1, mu2), 3 the interpolation weights (lambda1, lambda2); gl_FrontFacing comes with the launch (in_front, one
    // bit per quad). LDV 8 reads rows 0 / 1, LDV 9 = (front ? 1.0 : 0, 0, 0, 0), LDV 10 = (mu1, mu2, 0, 1.0), LDV 11..15
    // = 0 (the only built-ins of the board-B core; user varyings 0..7 come from the triangle store). vw_quad < NL / 4
    // (a quad index is 2 bits wide up to 16 lanes, 3 at 32)
    input  wire        vw_we,
    input  wire [1:0]  vw_row,
    input  wire [((NL > 16) ? 3 : 2)-1:0] vw_quad,
    input  wire [8*(EXP_W+MAN_W+1)-1:0] vw_data,
    // triangle store: {D2, D1, f0} (vec4 each) of user varying tri_vidx in slot tri_slot; accepted when tri_ready
    // (the write takes 4 cycles: one per component); a slot is rewritten only when no warp in the core uses it
    input  wire        tri_we,
    output wire        tri_ready,
    input  wire [$clog2(NTS)-1:0] tri_slot,
    input  wire [2:0]  tri_vidx,
    input  wire [12*(EXP_W+MAN_W+1)-1:0] tri_data,
    // launch (in order): in_ready for warp in_warp, in_start launches it with its active lanes and its quads' slots
    output wire        in_ready,
    output wire        in_ready_nx,                     // the warp slot after in_warp is free too: the launcher may fill it from
                                                        // the cycle of in_start on (its rows land after the launch moved the slot)
    output wire [1:0]  in_warp,
    input  wire        in_start,
    input  wire        in_bank,                                      // the warp's program / uniform / sampler bank
    input  wire [NL-1:0] in_active,
    input  wire [NL/4-1:0] in_front,                                // gl_FrontFacing of quad q
    input  wire [NL/4*$clog2(NTS)-1:0] in_tslot,                    // quad q's slot at [q*TSW +: TSW]
    // the lanes whose texels are USED: a TEX request carries its quad's 4 bits
    // as the sample mask (tex_req_mask) and the texture unit returns zeros for the others. The launcher passes a quad's
    // coverage only when the warp's program cannot tell the difference (b_render's program scan: no derivative of,
    // texture coordinate from, or control flow that reaches either through a value derived from a texel), all ones
    // otherwise. The core itself runs every lane.
    input  wire [NL-1:0] in_tmask = {NL{1'b1}},
    // pre_start (optional; a pulse at least one cycle before the launch, with warp in_warp idle): the launcher has begun
    // to fill warp in_warp with quads of bank pre_bank, so its program fetch starts now and the first instruction is at
    // the queue's head when the launch comes (it hides the 5 cycles between a launch
    // and the first issue). The launch must follow with in_bank = pre_bank, and that bank's program must not be
    // rewritten in between (b_render: the forming warp's quads keep the bank from being reloaded). Without a pre_start
    // the fetch starts at the launch.
    input  wire        pre_start = 1'b0,
    input  wire        pre_bank = 1'b0,
    // texture unit (tmu24's request / result interface): one quad per request, pixel p's s, t at uv[p*2W +: W] and
    // [p*2W+W +: W], r, q in zw; the NL / 4 quads of a TEX in order; one quad's 16 texels per res_valid (pixel p, component c
    // at [(p*4+c)*W +: W]) in request order; results of the same tex_req_cls AT LEAST 4 CYCLES APART (the core writes a
    // result into its staging over 4 cycles of that class's writer; tmu24 paces by the class it was given with the
    // request; a bench assertion checks it)
    output wire        tex_req_valid,
    input  wire        tex_req_ready,
    output wire [4:0]  tex_req_sampler,                 // {the warp's bank, sampler[3:0]}
    output wire [1:0]  tex_req_mode,
    output wire [3:0]  tex_req_mask,                    // the quad's pixels to sample (in_tmask of its warp)
    output wire        tex_req_cls,                     // the result writer the quad's texels will take (TEXW2: its index's bit 0)
    output wire [8*(EXP_W+MAN_W+1)-1:0] tex_req_uv, tex_req_zw,
    input  wire        tex_res_valid,
    input  wire [16*(EXP_W+MAN_W+1)-1:0] tex_res_texels,
    // results in launch order: out_valid for the warp in the output latch; its colour and depth are read row by row —
    // out_sel = {quad, idx[2:0]} (idx 0..3 = colour component, 4 = gl_FragDepth; quad < NL / 4, 2 bits up to 16 lanes
    // and 3 at 32) selects out_row = the quad's 4
    // pixels (pixel p at [p*W +: W]); the output store is LUTRAM, so a row is a combinational read. in_ready can rise
    // before the out_ack of the warp that held the slot: a launcher keeps per-warp data of up to NWARP + 1 warps
    output wire        out_valid,
    input  wire        out_ack,
    input  wire [((NL > 16) ? 3 : 2)+2:0] out_sel,
    output wire [4*(EXP_W+MAN_W+1)-1:0] out_row,
    input  wire [((NL > 16) ? 3 : 2)+2:0] out_sel2,     // a second read of the output store (the back
    output wire [4*(EXP_W+MAN_W+1)-1:0] out_row2,       // end reads two rows per cycle)
    output wire        out_depthw,                      // the program wrote gl_FragDepth
    output wire [NL-1:0] out_kill,
    output wire        out_err,
    output wire        err_stack,
    output wire        idle,
    // profile events, two cycles behind the cycle t they describe (registered off the issue path; PROF):
    // {an issue in t, warps waiting with a texture lookup outstanding [3:0], warps waiting otherwise [3:0], warps whose
    // head micro-op is not loaded (program fetch) [3:0], busy warps [3:0], live TEXes [4:0]} — the three waiting counts
    // leave out the warp that issued in t; a busy warp in none of them has finished (waits to retire) or was killed
    output wire [21:0] prof_ev
);
    localparam int W = 1 + EXP_W + MAN_W;                           // a scalar
    localparam int NQ = NL / 4;                                     // lane modules = quads per warp
    localparam int QSW = (NL > 16) ? 3 : 2;                         // a quad index at the ports
    localparam int QXW = (NQ > 1) ? $clog2(NQ) : 1;                 // a quad index inside
    // the units per kind, the lane modules a unit serves in turn, and the kind's feed length less 1
    localparam int NU_SFU = (NSFU < 0) ? NQ : NSFU, NU_SC = (NSC < 0) ? NQ : NSC,
                   NU_CVT = (NCVT < 0) ? NQ : NCVT, NU_INT = (NINT < 0) ? NQ : NINT;
    localparam int R_SFU = (NU_SFU > 0) ? NQ / NU_SFU : 1, R_SC = (NU_SC > 0) ? NQ / NU_SC : 1,
                   R_CVT = (NU_CVT > 0) ? NQ / NU_CVT : 1, R_INT = (NU_INT > 0) ? NQ / NU_INT : 1;
    localparam int R_MAX = imax(imax(R_SFU, R_SC), imax(R_CVT, R_INT));
    localparam int FIW = $clog2(4*R_MAX);                           // a feed cycle's index (2 bits at one unit per lane module)
    localparam bit HAS_SC = (NU_SC > 0), HAS_INT = (NU_INT > 0), HAS_DIV = HAS_INT && INT_DIV;
    localparam bit QR_UNI = (R_CVT == R_SFU) && (!HAS_SC || R_SC == R_SFU) && (!HAS_INT || R_INT == R_SFU);   // every kind's feed is equally long
    if (NL != 4 && NL != 8 && NL != 16 && NL != 32) $error("shader_core_fs2: NL is 4, 8, 16 or 32");
    if (!unit_ok(NU_SFU, NQ) || !unit_ok(NU_CVT, NQ)) $error("shader_core_fs2: NSFU and NCVT are 1, 2, 4 or 8, a divisor of NL / 4");
    if ((HAS_SC && !unit_ok(NU_SC, NQ)) || (HAS_INT && !unit_ok(NU_INT, NQ))) $error("shader_core_fs2: NSC and NINT are 0, 1, 2, 4 or 8, a divisor of NL / 4");
    if (QR_SHORT && !(R_SFU == 1 && (!HAS_SC || R_SC == 1))) $error("shader_core_fs2: QR_SHORT needs an SFU and a SIN / COS unit per lane module");
    localparam int AW = $clog2(IRAM_DEPTH), WW = (NWARP > 1) ? $clog2(NWARP) : 1;
    localparam int TSW = $clog2(NTS);                               // a triangle slot
    localparam int GAW = WW + 7;                                    // {warp, reg[4:0], comp[1:0]}
    localparam int MW = WW + 7 + NL;                                // result meta {warp, scalar address, lanes}
    localparam int TQW = (TEXQ > 1) ? $clog2(TEXQ) : 1, TLW = $clog2(TEXQ + 1);   // TEX entry pointers / live count
    localparam int TMW = WW + 5 + 4 + NL;                           // TEX meta {warp, rd, wm, lanes}
    localparam int ADDSUB_LAT = (MAN_W <= 10 || ADD3) ? 3 : 5, MADD_LAT = 3 + ADDSUB_LAT;   // float_addsub's latency policy
    localparam bit LDVR = (LDV_MODE == 1);                          // LDV_MODE 1: the ring of waiting second steps
    localparam [W-1:0] ONE1 = (((1 << (EXP_W-1)) - 1) << MAN_W);
    // chain accumulators in LUTRAM (the lane modules; read in X for the X2 operand network, written at a chain step's
    // landing): acc1 per {warp, component} (a DP uses entry 0), acc2 per warp
    // LDV1: acc1 = one DP entry per warp (address = the warp) and above them a ring of RN entries for the LDVs' first
    // results (the ring pointers are acc1 addresses NWARP .. ADEP-1); else one entry per {warp, component}
    localparam int ADEP = LDVR ? (NWARP + RN) : (NWARP * 4), AAW = $clog2(ADEP);
    // quarter-rate feeder / in-flight accounting (S reads these)
    localparam int HW = (FIW > 3) ? FIW : 3;
    // Kinds with feeds of different lengths (QR_UNI 0): a collector fills a fixed time after its micro-op's issue (the
    // kind's feed length and its unit's latency) and must be taken into the result queue in the next cycle, DT cycles
    // after the issue — the queue takes one collector per cycle — so a quarter-rate micro-op reserves that cycle at
    // its issue and waits at the head while it is another's (tk: bit j = a take j cycles from now). With equal feeds
    // no reservation is made: at most two collectors fill within two cycles (see the collectors).
    localparam int QL_SFU = 12 + (XSFU ? 3 : 0) - (QR_SHORT ? (XSFU ? 2 : 1) : 0), QL_SC = QR_SHORT ? 9 : 12, QL_CVT = 2, QL_IMUL = 3;
    localparam int DT_SFU = 3 + 4*R_SFU + QL_SFU, DT_SC = 3 + 4*R_SC + QL_SC, DT_CVT = 3 + 4*R_CVT + QL_CVT, DT_IMUL = 3 + 4*R_INT + QL_IMUL;
    localparam int TKW = imax(imax(DT_SFU, DT_SC), imax(DT_CVT, DT_IMUL)) + 1;
    if ((QD & (QD - 1)) != 0) $error("shader_core_fs2: QD must be a power of 2");
    localparam int RQD = 4*QR_INF;                                  // the result queue: every class's QR_INF results
    // the order collectors that filled together are taken in (place k's class at [2k +: 2], the first place first), and
    // the classes whose collector has the shadow
    localparam [7:0] QORD = QR_SHORT ? {2'd1, 2'd3, 2'd2, 2'd0} : {2'd3, 2'd2, 2'd1, 2'd0};
    localparam [3:0] QSH  = QR_SHORT ? 4'b1110 : 4'b1111;
    localparam int DU_SC = HAS_SC ? NU_SC : 1, DU_INT = HAS_INT ? NU_INT : 1;
    // ================================================================ the wires between the parts
    // the slots (fsc_slots)
    wire        launch, retire;
    wire [WW-1:0] ap, rp;                           // allocate / retire pointers
    wire [NWARP-1:0] bank;                          // the warps' banks
    wire [NQ-1:0] vw_we_q;
    wire        ol_v; wire [WW-1:0] ol_w; wire [NWARP-1:0] ol_own;
    // the triangle store's writer (fsc_triw)
    wire        tw_run; wire [1:0] tw_c; wire [TSW-1:0] tw_slot; wire [2:0] tw_vidx; wire [3*W-1:0] tw_entry;
    // the warps (fsc_warp): ready and grant, the warps' levels, the head micro-ops' bundles, the fetch requests
    wire [NWARP-1:0] rdy_v, grant, busy_v, fin_v, err_v, first_v, last_v, tex1_v, two_v;
    wire [NWARP-1:0] late_v;                        // WR_LATE: the warp's issue would take the late write cycle
    wire [NWARP-1:0] pa_v, ph_v;                    // (profile) the warp runs (busy, not finished, not killed) / its head micro-op is loaded
    wire [NWARP*4-1:0] xc_f;                        // {s1a[1:0], s2a[1:0]} of each warp's head micro-op
    wire [NWARP*WBW-1:0] wbm_f;                     // the wb_busy bit the warp's issue would set
    wire [NWARP*64-1:0] ins_f;
    wire [NWARP*CLS_W-1:0] cls_f;
    wire [NWARP*2-1:0] rc_f, wc_f;
    wire [NWARP*3-1:0] mk_f;
    wire [NWARP*NL-1:0] am_f, sm_f, kill_f;
    wire [NWARP-1:0] qreq_v, qlow_v;
    wire [NWARP*AW-1:0] qfpc_f;
    wire [NWARP*2-1:0] qep_f;
    // the prefetch (fsc_fetch)
    wire        fgo_r; wire [WW-1:0] fsel_r;
    wire        fq_v; wire [WW-1:0] fq_w; wire [1:0] fq_ep; wire [63:0] fq_ins; wire [CLS_W-1:0] fq_cls;
    // the issue (fsc_issue): the issue bus, the micro-op in X, the shared reservations
    wire        issue; wire [WW-1:0] sel;
    wire [63:0] s_ins; wire [NL-1:0] s_am, s_sm; wire [2:0] s_mk; wire [1:0] s_rc, s_wc;
    wire        s_first, s_last, s_two, s_late, s_tex1; wire [3:0] s_xc;
    wire        x_valid; wire [WW-1:0] x_w; wire [63:0] x_ins; wire [1:0] x_rc, x_wc; wire [2:0] x_mk; wire [NL-1:0] x_am;
    wire        x_first, x_last, x_two, x_late; wire [1:0] x_c2;
    wire [WBW-1:0] wb_busy; wire [HW-1:0] qr_hold; wire [TKW-1:0] tk;
    wire        qf_sfu, qf_sc, qf_cvt, qf_imul, inf_idiv;
    // the flags (fsc_flags)
    wire [NWARP*NL-1:0] pred_f; wire [NWARP-1:0] pred_pend, acc1_rdy, acc2_rdy; wire [NWARP*4-1:0] ldv_rdy_f;
    // X2 and the delay lines (fsc_x2)
    wire        x2_valid; wire [WW-1:0] x2_w; wire [1:0] x2_wc; wire [4:0] x2_rd; wire [NL-1:0] x2_am;
    wire        x2_qr, x2_sfu, x2_sc, x2_cvt, x2_imul, x2_idiv;
    wire        x2_tex, x2_tlast; wire [1:0] x2_mode; wire [3:0] x2_samp;
    wire        cdl_v, cdl_setp; wire [WW-1:0] cdl_w;
    wire        acc1_land, acc2_land, ldv_land; wire [WW-1:0] acc_land_w; wire [1:0] ldv_land_c;
    wire        ec_v; wire [WW-1:0] ec_w; wire [6:0] ec_a;      // scoreboard clears: a scheduled result one cycle before its write
    wire        fire_n; wire [WW-1:0] fire_w; wire [AAW-1:0] rg_a, rg_l, rg_r; wire [MW-1:0] au_m; wire mblk;
    wire [MW-1:0] x2_meta = {x2_w, x2_rd, x2_wc, x2_am};          // whose write the micro-op in X2 is
    wire [W-1:0] pq_c;                              // the uniform component of the micro-op in X2 (fsc_uni)
    // the collectors' control (fsc_qcol), the buffered writes (fsc_bufw)
    wire        rq_push; wire [1:0] rq_sel; wire [4*MW-1:0] qc_m_f;
    wire        bw_q, bw_sfu, bw_sc, bw_cvt, bw_imul, bw_idiv, bw_tex;
    wire        bn_v; wire [GAW-1:0] bn_a; wire [NL-1:0] bn_l;   // the buffered write decided now
    wire        bw_v; wire [WW-1:0] bw_w; wire [6:0] bw_a;       // a buffered result at its write
    // TEX (fsc_tex)
    wire        tex_own_v, tex_full; wire [TLW-1:0] tex_live;
    wire        tmw_v; wire [TQW-1:0] tmw_e; wire [TMW-1:0] tmw_d; wire [TQW-1:0] tm_own;
    wire        seq_done, null_done, rr_endl; wire [TQW-1:0] rr_ende, rx_e, rs_rp;
    wire [NQ-1:0] rx_mine; wire [NQ*4*W-1:0] tr_wd_f; wire [TEXQ-1:0] tc_done;
    wire [WW-1:0] tm_w; wire [4:0] tm_rd; wire [1:0] tex_wc; wire [NL-1:0] tm_l; wire tex_last;
    // what the lane modules hand back, quad by quad
    wire [NL-1:0] cmp_nz;                           // a lane's set-compare is true (the cycle after its X2; meaningful for a SETP)
    wire [NQ*4*W-1:0] orow_f, orow2_f;              // the output store's rows of the warp in the output latch
    wire [NQ*8*W-1:0] tq_uv_f, tq_zw_f;             // a quad's coordinates in the TEX staging
    // a lane module's port for the quarter-rate units: the lane it offers this feed cycle and the units' controls
    wire [NQ*W-1:0] ux_f, ux2_f, uxe_f;
    wire [NQ-1:0] l_sfu_v, l_sc_v, l_cvt_v, l_mul_v, l_div_v, l_cos, l_feed, l_fm, l_sq;
    wire [1:0]    l_sfuop [0:NQ-1], l_divmode [0:NQ-1]; wire [2:0] l_cvtop [0:NQ-1]; wire [NQ*FIW-1:0] l_qi_f;
    // the lane modules' own copies of the write decisions (simulation checks, fsc_bufw)
    wire [NQ-1:0] m_rq_push, m_bw_q, m_bw_idiv, m_bw_tex; wire [NQ*2-1:0] m_rq_sel;
    wire idiv_ready, v_div;

    // ================================================================ the frame's parts
    fsc_slots #(.W(W), .NL(NL), .NWARP(NWARP), .WW(WW), .NQ(NQ), .QSW(QSW), .QXW(QXW), .STO2(STO2)) u_slots (
        .clk, .rst, .in_start, .in_bank, .pre_start, .pre_bank, .in_ready, .in_ready_nx, .in_warp, .launch,
        .ap, .rp, .bank, .vw_we, .vw_quad, .vw_we_q, .busy_v, .fin_v, .err_v, .kill_f, .retire, .out_ack, .out_valid,
        .idle, .ol_v, .ol_w, .ol_own, .out_depthw, .out_kill, .out_err, .err_stack, .x_valid, .x_w, .x_ins,
        .out_sel, .out_sel2, .orow_f, .orow2_f, .out_row, .out_row2);
    fsc_triw #(.W(W), .NTS(NTS)) u_triw (
        .clk, .rst, .tri_we, .tri_ready, .tri_slot, .tri_vidx, .tri_data, .tw_run, .tw_c, .tw_slot, .tw_vidx, .tw_entry);
    genvar gw;
    generate for (gw = 0; gw < NWARP; gw = gw + 1) begin : WRP
        fsc_warp #(.G(gw), .NL(NL), .NWARP(NWARP), .WW(WW), .AW(AW), .QD(QD), .MADD_LAT(MADD_LAT), .ADDSUB_LAT(ADDSUB_LAT),
                   .LDV_MODE(LDV_MODE), .TEX2(TEX2), .STO2(STO2), .WR_LATE(WR_LATE), .QR_UNI(QR_UNI),
                   .DT_SFU(DT_SFU), .DT_SC(DT_SC), .DT_CVT(DT_CVT), .DT_IMUL(DT_IMUL), .TKW(TKW), .HW(HW)) u_wp (
            .clk, .rst, .launch, .ap, .rp, .in_active, .pre_start, .retire, .ol_own_w(ol_own[gw]),
            .rdy_i(rdy_v), .rdy_o(rdy_v[gw]), .grant_o(grant[gw]),
            .fgo_r, .fsel_r, .fq_v, .fq_w, .fq_ep, .fq_ins, .fq_cls,
            .qreq_o(qreq_v[gw]), .qlow_o(qlow_v[gw]), .qfpc_o(qfpc_f[gw*AW +: AW]), .qep_o(qep_f[gw*2 +: 2]),
            .ec_v, .ec_w, .ec_a, .bw_v, .bw_w, .bw_a,
            .pred_w(pred_f[gw*NL +: NL]), .pred_pend_w(pred_pend[gw]), .acc1_rdy_w(acc1_rdy[gw]), .acc2_rdy_w(acc2_rdy[gw]),
            .ldv_rdy_w(ldv_rdy_f[gw*4 +: 4]), .ldv_land, .acc_land_w, .ldv_land_c,
            .tex_own_v, .tex_full, .wb_busy, .mblk_i(mblk), .tk, .qr_hold,
            .qf_sfu, .qf_sc, .qf_cvt, .qf_imul, .inf_idiv, .idiv_ready,
            .busy_o(busy_v[gw]), .fin_o(fin_v[gw]), .err_o(err_v[gw]), .first_o(first_v[gw]), .last_o(last_v[gw]),
            .tex1_o(tex1_v[gw]), .two_o(two_v[gw]), .late_o(late_v[gw]), .pa_o(pa_v[gw]), .ph_o(ph_v[gw]),
            .xc_o(xc_f[gw*4 +: 4]), .wbm_o(wbm_f[gw*WBW +: WBW]), .ins_o(ins_f[gw*64 +: 64]),
            .cls_o(cls_f[gw*CLS_W +: CLS_W]), .rc_o(rc_f[gw*2 +: 2]), .wc_o(wc_f[gw*2 +: 2]), .mk_o(mk_f[gw*3 +: 3]),
            .am_o(am_f[gw*NL +: NL]), .sm_o(sm_f[gw*NL +: NL]), .kill_o(kill_f[gw*NL +: NL]));
    end endgenerate
    fsc_fetch #(.NWARP(NWARP), .WW(WW), .IRAM_DEPTH(IRAM_DEPTH), .AW(AW), .XSFU(XSFU), .XCLAMP(XCLAMP),
                .HAS_SC(HAS_SC), .HAS_INT(HAS_INT), .HAS_DIV(HAS_DIV), .STO2(STO2)) u_fetch (
        .clk, .rst, .iram_we, .iram_waddr, .iram_wdata, .bank, .qreq_v, .qlow_v, .qfpc_f, .qep_f,
        .fgo_r, .fsel_r, .fq_v, .fq_w, .fq_ep, .fq_ins, .fq_cls);
    fsc_issue #(.NL(NL), .NWARP(NWARP), .WW(WW), .MADD_LAT(MADD_LAT), .LDV_MODE(LDV_MODE), .QR_INF(QR_INF), .QR_UNI(QR_UNI),
                .R_SFU(R_SFU), .R_SC(R_SC), .R_CVT(R_CVT), .R_INT(R_INT),
                .DT_SFU(DT_SFU), .DT_SC(DT_SC), .DT_CVT(DT_CVT), .DT_IMUL(DT_IMUL), .TKW(TKW), .HW(HW)) u_issue (
        .clk, .rst, .rdy_v, .grant, .ins_f, .am_f, .sm_f, .wbm_f, .mk_f, .rc_f, .wc_f,
        .first_v, .last_v, .tex1_v, .two_v, .late_v, .cls_f, .xc_f, .fire_n_i(fire_n),
        .bw_sfu, .bw_sc, .bw_cvt, .bw_imul, .bw_idiv,
        .issue, .sel, .s_ins, .s_am, .s_sm, .s_mk, .s_rc, .s_wc, .s_first, .s_last, .s_two, .s_late, .s_tex1, .s_xc,
        .x_valid, .x_w, .x_ins, .x_rc, .x_wc, .x_mk, .x_am, .x_first, .x_last, .x_two, .x_c2, .x_late,
        .wb_busy, .qr_hold, .tk, .qf_sfu, .qf_sc, .qf_cvt, .qf_imul, .inf_idiv);
    fsc_flags #(.NL(NL), .NWARP(NWARP), .WW(WW)) u_flags (
        .clk, .rst, .grant, .cls_f, .mk_f, .wc_f, .cdl_v, .cdl_setp, .cdl_w, .cmp_nz,
        .acc1_land, .acc2_land, .ldv_land, .acc_land_w, .ldv_land_c,
        .pred_f, .pred_pend, .acc1_rdy, .acc2_rdy, .ldv_rdy_f);
    fsc_x2 #(.EXP_W(EXP_W), .MAN_W(MAN_W), .NL(NL), .NWARP(NWARP), .WW(WW), .XSFU(XSFU), .XCLAMP(XCLAMP), .WR_LATE(WR_LATE),
             .LDV_MODE(LDV_MODE), .LDV_TH(LDV_TH), .LDV_WT(LDV_WT), .MADD_LAT(MADD_LAT), .ADDSUB_LAT(ADDSUB_LAT),
             .ADEP(ADEP), .AAW(AAW)) u_x2 (
        .clk, .rst, .x_valid, .x_w, .x_ins, .x_rc, .x_wc, .x_mk, .x_two, .x_c2, .x_first, .x_last, .x_late, .x_am, .wb_busy,
        .x2_valid, .x2_w, .x2_wc, .x2_rd, .x2_am, .x2_qr, .x2_sfu, .x2_sc, .x2_cvt, .x2_imul, .x2_idiv,
        .x2_tex, .x2_tlast, .x2_mode, .x2_samp, .cdl_v, .cdl_setp, .cdl_w,
        .acc1_land, .acc2_land, .ldv_land, .acc_land_w, .ldv_land_c, .ec_v, .ec_w, .ec_a,
        .fire_n, .fire_w, .rg_a, .rg_l, .rg_r, .au_m, .mblk,
        .chk_bn_v(bn_v), .chk_ol_v(ol_v), .chk_ol_w(ol_w));
    fsc_uni #(.W(W), .NPARAM(NPARAM), .NWARP(NWARP), .WW(WW)) u_uni (
        .clk, .param_we, .param_idx, .param_data, .bank, .x_w, .x_ins, .x_rc, .pq_c);
    // ================================================================ quarter-rate units
    // X2 starts the feed: every lane module captures its operands and runs the feed by itself — the feed counter, the
    // lane offered each cycle, the units' controls. With a unit per lane module the feed is 4 cycles: cycle i sends
    // lane 4k+i to unit k. A kind with N units for more lane modules feeds them group by group — cycle i sends lane
    // i[1:0] of lane module (i >> 2) * N + u to unit u — and its feed is 4 x (NL / 4) / N cycles.
    // A unit is attached to a lane module: unit u takes its controls from lane module u's port (every lane module's
    // copy says the same) and, where it serves several, the operand of the group the feed is in.
    // The units, each kind with its own count: SFU (RCP RSQRT LOG2 EXP2 and, XSFU, the result times an operand), SIN /
    // COS, convert, integer (IMUL: one DSP, latency 3; the divider: a warp's lanes are 4 x (NL / 4) / NINT lanes per
    // unit, W + 2 cycles each and one division in flight: ≈ 108 cycles for 16 lanes on 4 units). A kind's units run
    // in step: unit 0's valids and ready stand for all. Unit u's results come back in the feed's order, so the same
    // count that fed lane module (i >> 2) * N + u hands them back to it (the collectors, the divider's result).
    // Every result array has one entry per unit and at least one (index 0 of a kind that is not attached: zero).
    // Each unit has its own reset register (rst = the core's reset input).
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
            wire [W-1:0] sx, sx2;
            if (R_SFU == 1) begin : D assign sx = uxe_f[gu*W +: W]; assign sx2 = ux2_f[gu*W +: W]; end
            else begin : G
                fsc_usel #(.W(W), .NQ(NQ), .NU(NU_SFU), .GU(gu), .R(R_SFU), .FIW(FIW)) u_sel (
                    .qi(l_qi_f[gu*FIW +: FIW]), .a(uxe_f), .b(ux2_f), .x(sx), .x2(sx2));
            end
            shu_sfu #(.EXP_W(EXP_W), .MAN_W(MAN_W), .XSFU(XSFU), .QR_SHORT(QR_SHORT), .SPLIT6(1'b1), .SPLIT1B(1'b1),   // SPLIT1B: splits the rsqrt seed RAM -> squaring DSPs path (timing at 120 MHz)
                .EXT_TAB(1'b1), .K(SFK), .KLOG(SFL)) u_sfu (
                .clk, .rst, .in_valid(l_sfu_v[gu]), .op(l_sfuop[gu]), .x(sx),
                .feed(l_feed[gu]), .x2(sx2), .fm(l_fm[gu]), .sq(l_sq[gu]),
                .out_valid(u_sfu_ov[gu]), .y(u_sfu_y[gu]), .tab_a(sfu_ta[gu]), .tab_q(sfu_tq[gu]));
        end
        if (HAS_SC) begin : SCU
            for (gu = 0; gu < NU_SC; gu = gu + 1) begin : USC
                wire [W-1:0] sx;
                if (R_SC == 1) begin : D assign sx = uxe_f[gu*W +: W]; end
                else begin : G
                    fsc_usel #(.W(W), .NQ(NQ), .NU(NU_SC), .GU(gu), .R(R_SC), .FIW(FIW)) u_sel (
                        .qi(l_qi_f[gu*FIW +: FIW]), .a(uxe_f), .b(uxe_f), .x(sx), .x2());
                end
                shu_sincos #(.EXP_W(EXP_W), .MAN_W(MAN_W), .FAST(QR_SHORT), .SIN_MEM(SIN_MEM)) u_sc (
                    .clk, .rst, .in_valid(l_sc_v[gu]), .cos(l_cos[gu]), .x(sx), .out_valid(u_sc_ov[gu]), .y(u_sc_y[gu]));
            end
        end else begin : NOSC
            assign u_sc_ov = 1'b0; assign u_sc_y[0] = '0;
        end
        for (gu = 0; gu < NU_CVT; gu = gu + 1) begin : UCV
            wire [W-1:0] sx;
            if (R_CVT == 1) begin : D assign sx = ux_f[gu*W +: W]; end
            else begin : G
                fsc_usel #(.W(W), .NQ(NQ), .NU(NU_CVT), .GU(gu), .R(R_CVT), .FIW(FIW)) u_sel (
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
                    fsc_usel #(.W(W), .NQ(NQ), .NU(NU_INT), .GU(gu), .R(R_INT), .FIW(FIW)) u_sel (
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
    fsc_qcol #(.MW(MW), .QR_INF(QR_INF), .FIW(FIW), .QR_UNI(QR_UNI), .R_SFU(R_SFU), .R_SC(R_SC), .R_CVT(R_CVT), .R_INT(R_INT),
               .QSH(QSH), .QORD(QORD)) u_qc (
        .clk, .rst, .qc_ov, .x2_valid, .x2_qr, .x2_sfu, .x2_sc, .x2_cvt, .x2_imul, .x2_meta, .rq_push, .rq_sel, .qc_m_f);
    fsc_bufw #(.NL(NL), .NWARP(NWARP), .WW(WW), .NQ(NQ), .MW(MW), .QR_INF(QR_INF), .TEXQ(TEXQ), .TQW(TQW), .FIW(FIW),
               .R_INT(R_INT)) u_bufw (
        .clk, .rst, .rq_push, .rq_sel, .qc_m_f, .wb_busy, .x2_valid, .x2_idiv, .x2_meta, .v_div,
        .tc_done, .rs_rp, .tm_w, .tm_rd, .tex_wc, .tm_l,
        .bw_q, .bw_sfu, .bw_sc, .bw_cvt, .bw_imul, .bw_idiv, .bw_tex, .bn_v, .bn_a, .bn_l, .bw_v, .bw_w, .bw_a,
        .chk_rq_push(m_rq_push), .chk_bw_q(m_bw_q), .chk_bw_idiv(m_bw_idiv), .chk_bw_tex(m_bw_tex), .chk_rq_sel(m_rq_sel));
    fsc_tex #(.W(W), .NL(NL), .NWARP(NWARP), .WW(WW), .NQ(NQ), .QXW(QXW), .TEXQ(TEXQ), .TQW(TQW), .TLW(TLW),
              .TEXW2(TEXW2)) u_tex (
        .clk, .rst, .launch, .ap, .in_tmask, .bank, .s_tex1, .sel, .s_ins, .s_am,
        .x2_valid, .x2_tex, .x2_tlast, .x2_samp, .x2_mode, .x2_w, .x2_am,
        .tex_req_valid, .tex_req_ready, .tex_req_sampler, .tex_req_mode, .tex_req_mask, .tex_req_cls,
        .tex_req_uv, .tex_req_zw, .tq_uv_f, .tq_zw_f, .tex_res_valid, .tex_res_texels, .bw_tex,
        .tex_own_v, .tex_live, .tex_full, .tmw_v, .tmw_e, .tmw_d, .tm_own, .seq_done, .null_done, .rr_endl, .rr_ende,
        .rx_mine, .rx_e, .tr_wd_f, .tc_done, .rs_rp, .tm_w, .tm_rd, .tex_wc, .tm_l, .tex_last);
    fsc_prof #(.NWARP(NWARP), .WW(WW), .TLW(TLW), .TMW(TMW), .PROF(PROF)) u_prof (
        .clk, .rst, .x_valid, .x_w, .pa_v, .ph_v, .busy_v, .tmw_v, .tmw_d, .bw_tex, .tex_last, .tm_w, .tex_live, .prof_ev);
    // ================================================================ the lanes: one four-lane module per quad
    // Every signal the frame sends ends in one register (or one memory's write port) of the module; the module's own
    // copies of the control drive its lanes. Lane module gm is in group gm / N of a kind with N units and is served by
    // unit gm mod N; the first group's lane modules have the collectors' shadow.
    genvar gm;
    generate for (gm = 0; gm < NQ; gm = gm + 1) begin : LQ
        fs_lane4 #(.EXP_W(EXP_W), .MAN_W(MAN_W), .NWARP(NWARP), .NTS(NTS), .TEXQ(TEXQ), .TEX2(TEX2), .STO2(STO2),
                   .LDV_MODE(LDV_MODE), .XSFU(XSFU), .XCLAMP(XCLAMP), .RQD(RQD), .ADEP(ADEP), .ADD_DSP(ADD_DSP), .ADD3(ADD3),
                   .QR_SHORT(QR_SHORT), .WR_LATE(WR_LATE), .FIW(FIW), .QR_UNI(QR_UNI),
                   .FL_SFU(4*R_SFU), .FL_SC(4*R_SC), .FL_CVT(4*R_CVT), .FL_INT(4*R_INT),
                   .G_SFU(gm / NU_SFU), .G_SC(gm / DU_SC), .G_CVT(gm / NU_CVT), .G_INT(gm / DU_INT),
                   .QSH(QSH), .QORD(QORD)) u_ln (
            .clk, .rst,
            .launch(launch), .in_tslot(in_tslot[gm*TSW +: TSW]), .in_front(in_front[gm]),
            .vw_we(vw_we_q[gm]), .vw_row(vw_row), .vw_data(vw_data),
            .tw_run(tw_run), .tw_a({tw_slot, tw_vidx, tw_c}), .tw_entry(tw_entry),
            .pq_c(pq_c),
            .issue(issue), .s_w(sel), .s_ins(s_ins), .s_rc(s_rc), .s_wc(s_wc), .s_mk(s_mk), .s_two(s_two), .s_xc(s_xc),
            .s_first(s_first), .s_last(s_last), .s_late(s_late), .s_am(s_am[gm*4 +: 4]), .s_sm(s_sm[gm*4 +: 4]),
            .fire_n(fire_n), .rg_r(rg_r), .rg_a(rg_a), .rg_l(rg_l), .fire_w(fire_w),
            .au_w(au_m[MW-1 -: WW]), .au_a(au_m[NL +: 7]), .au_l(au_m[gm*4 +: 4]),
            .bn_a(bn_a), .bn_l(bn_l[gm*4 +: 4]),
            .tcs_r(rr_endl), .tcs_n(null_done), .tcs_re(rr_ende), .tcs_ne(tm_own),
            .retire(retire), .rp(rp), .out_idx(out_sel[2:0]), .out_idx2(out_sel2[2:0]),
            .orow(orow_f[gm*4*W +: 4*W]), .orow2(orow2_f[gm*4*W +: 4*W]), .cmp_nz(cmp_nz[gm*4 +: 4]),
            .tmw_v(tmw_v), .tmw_e(tmw_e), .tmw_wm(tmw_d[NL +: 4]),
            .tq_uv(tq_uv_f[gm*8*W +: 8*W]), .tq_zw(tq_zw_f[gm*8*W +: 8*W]),
            .tex_res_valid(tex_res_valid), .rx_mine(rx_mine[gm]), .rx_e(rx_e), .tr_wd(tr_wd_f[gm*4*W +: 4*W]),
            .u_sfu_v(l_sfu_v[gm]), .u_sc_v(l_sc_v[gm]), .u_cvt_v(l_cvt_v[gm]), .u_mul_v(l_mul_v[gm]), .u_div_v(l_div_v[gm]),
            .u_sfuop(l_sfuop[gm]), .u_divmode(l_divmode[gm]), .u_cos(l_cos[gm]), .u_cvtop(l_cvtop[gm]),
            .u_feed(l_feed[gm]), .u_fm(l_fm[gm]), .u_sq(l_sq[gm]), .u_qi(l_qi_f[gm*FIW +: FIW]),
            .ux(ux_f[gm*W +: W]), .ux2(ux2_f[gm*W +: W]), .uxe(uxe_f[gm*W +: W]),
            .uov({u_imul_ov[gm % DU_INT], u_cvt_ov[gm % NU_CVT], u_sc_ov[gm % DU_SC], u_sfu_ov[gm % NU_SFU]}),
            .uy({u_imul_y[gm % DU_INT], u_cvt_y[gm % NU_CVT], u_sc_y[gm % DU_SC], u_sfu_y[gm % NU_SFU]}),
            .v_div(u_div_ov[gm % DU_INT]), .y_div(u_div_y[gm % DU_INT]),
            .chk_rq_push(m_rq_push[gm]), .chk_rq_sel(m_rq_sel[gm*2 +: 2]), .chk_bw_q(m_bw_q[gm]), .chk_bw_idiv(m_bw_idiv[gm]),
            .chk_bw_tex(m_bw_tex[gm]));
    end endgenerate

    wire _unused = &{1'b0, u_div_rdy, l_sc_v, l_cvt_v, l_mul_v, l_div_v, l_cos, l_feed, l_fm, l_sq};
endmodule
`default_nettype wire
