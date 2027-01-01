// fs_lane4 — four lanes of the fragment core (shader_core_fs2): one quad, lane p = pixel p (TL TR BL BR). An
// attachable part: the core has one per quad of a warp, and every micro-op runs on all of them at once.
//   The frame decides (which micro-op issues, hazards, write cycles, what the queues take); the module carries the
//   micro-op through X, X2 and W for its lanes by itself. Nothing the frame sends drives the lanes directly: every
//   signal ends in ONE register of the module — its own reset register, its own copy of the X registers (the read
//   addresses), of the X2 controls (fs_xdec), of the delay lines behind them (the write address and lanes), of the
//   feed counter, the collectors' slot counters and the queue pointers — and fans out from there, inside the module.
//   The copies have the frame's inputs, so they hold the frame's values cycle for cycle.
//   Inside, per lane unless said otherwise:
//   - the register file: 3 read copies in block RAM, {warp, reg, comp}, one write port (a copy's memories hold the four
//     lanes together);
//   - the built-in rows (two LUTRAMs, {warp, row}, component 0 / 1), gl_FrontFacing and the triangle slot per warp
//     (the quad's), the quad's copy of the triangle store (block RAM, read in X at the quad's slot); the uniforms are
//     the frame's (one memory for the core): the micro-op's component arrives in X2 and ends in the one-cycle
//     result's register;
//   - X2: the operands with their modifiers, the multiply-add (and LDV_MODE 2's second multiplier and adder), the
//     compare, the 1-cycle path (MOV MOVI LDP LDV SEL and the integer slot), DDX / DDY inside the quad;
//   - the chain accumulators acc1 / acc2 (LUTRAM; LDV_MODE 1: with the ring's D2 beside them);
//   - the 1-cycle result's register and WR_LATE's delay line;
//   - the output store (LUTRAM; STO2: an even and an odd half);
//   - the quarter-rate feed: the operands captured at a feed's start, the feed counter, the lane offered to the
//     units with their controls (the units attached to this module take them from here), the collectors' slots of
//     the four classes with their shadow, this quad's part of the result queue and of the divider's result;
//   - the TEX coordinate staging and the result staging of the quad, with its writer and its drain pointer;
//   - the buffered-write register in front of the register file.
//   A kind of unit shared by several lane modules (FL_x > 4): the feed runs group by group; this module is group
//   G_x of the kind, takes that kind's results while the slot count is in its group, and (group 0) has the shadow.
`default_nettype none
module fs_lane4 #(
    parameter int EXP_W = 7,
    parameter int MAN_W = 16,
    parameter int NWARP = 4,
    parameter int NTS = 8,                      // triangle slots
    parameter int TEXQ = 8,                     // TEX entries of the result staging
    parameter bit TEX2 = 1'b0,
    parameter bit STO2 = 1'b1,
    parameter int LDV_MODE = 0,
    parameter bit XSFU = 1'b1,
    parameter bit XCLAMP = 1'b0,
    parameter int RQD = 32,                     // result queue entries
    parameter int ADEP = 16,                    // acc1 entries
    parameter bit ADD_DSP = 1'b0,
    parameter bit ADD3 = 1'b1,
    parameter bit QR_SHORT = 1'b0,
    parameter int WR_LATE = 1,
    parameter int FIW = 2,                      // a feed cycle's index
    parameter bit QR_UNI = 1'b1,                // every kind's feed is equally long
    parameter int FL_SFU = 4, FL_SC = 4, FL_CVT = 4, FL_INT = 4,   // the kinds' feed lengths
    parameter int G_SFU = 0, G_SC = 0, G_CVT = 0, G_INT = 0,       // this module's group in each kind's feed
    parameter [3:0] QSH = 4'b1111,              // the classes whose collector has the shadow
    parameter [7:0] QORD = {2'd3, 2'd2, 2'd1, 2'd0}   // the order collectors that filled together are taken in
)(
    input  wire clk, rst,
    // launch of the next warp slot: the quad's triangle slot, gl_FrontFacing
    input  wire                         launch,
    input  wire [$clog2(NTS)-1:0]       in_tslot,
    input  wire                         in_front,
    // its built-in rows (two components per pixel)
    input  wire                         vw_we,
    input  wire [1:0]                   vw_row,
    input  wire [8*(EXP_W+MAN_W+1)-1:0] vw_data,
    // triangle store write: entry {slot, vidx, comp} = {D2.c, D1.c, f0.c}
    input  wire                         tw_run,
    input  wire [$clog2(NTS)+4:0]       tw_a,
    input  wire [3*(EXP_W+MAN_W+1)-1:0] tw_entry,
    // the uniform component of the micro-op in X2 (the frame's memory)
    input  wire [EXP_W+MAN_W:0]         pq_c,
    // S: the micro-op that issues this cycle
    input  wire                         issue,
    input  wire [((NWARP > 1) ? $clog2(NWARP) : 1)-1:0] s_w,
    input  wire [63:0]                  s_ins,
    input  wire [1:0]                   s_rc, s_wc,
    input  wire [2:0]                   s_mk,
    input  wire                         s_two,
    input  wire [3:0]                   s_xc,                     // {its source-1 component, a TEX's second coordinate}
    input  wire                         s_first, s_last, s_late,
    input  wire [3:0]                   s_am, s_sm,               // the quad's active / active and unkilled lanes
    // LDV_MODE 1: the oldest waiting second step starts next cycle (ring entry rg_r, its warp, register and lanes);
    // a first step in X2 leaves D2 in entry rg_a; a first result lands in entry rg_l
    input  wire                         fire_n,
    input  wire [$clog2(ADEP)-1:0]      rg_r, rg_a, rg_l,
    input  wire [((NWARP > 1) ? $clog2(NWARP) : 1)-1:0] fire_w,
    input  wire [((NWARP > 1) ? $clog2(NWARP) : 1)-1:0] au_w,
    input  wire [6:0]                   au_a,
    input  wire [3:0]                   au_l,
    // W: the address and lanes of the buffered write decided this cycle (the decision itself: the module's own copy)
    input  wire [((NWARP > 1) ? $clog2(NWARP) : 1)+6:0] bn_a,
    input  wire [3:0]                   bn_l,
    // TEX entries that become complete this cycle: the last row of an entry's last quad, an entry without requests
    input  wire                         tcs_r, tcs_n,
    input  wire [((TEXQ > 1) ? $clog2(TEXQ) : 1)-1:0] tcs_re, tcs_ne,
    // the output latch takes warp rp; the output store's rows of the latched warp
    input  wire                         retire,
    input  wire [((NWARP > 1) ? $clog2(NWARP) : 1)-1:0] rp,
    input  wire [2:0]                   out_idx, out_idx2,
    output wire [4*(EXP_W+MAN_W+1)-1:0] orow, orow2,
    // a set-compare's result is not zero (the cycle after X2; meaningful for a SETP): the predicate
    output wire [3:0]                   cmp_nz,
    // TEX: an issued TEX's write mask (entry tmw_e); the quad's request; a result for this quad (entry rx_e) and its rows
    input  wire                         tmw_v,
    input  wire [((TEXQ > 1) ? $clog2(TEXQ) : 1)-1:0] tmw_e,
    input  wire [3:0]                   tmw_wm,
    output wire [8*(EXP_W+MAN_W+1)-1:0] tq_uv, tq_zw,
    input  wire                         tex_res_valid, rx_mine,
    input  wire [((TEXQ > 1) ? $clog2(TEXQ) : 1)-1:0] rx_e,
    input  wire [4*(EXP_W+MAN_W+1)-1:0] tr_wd,
    // the quarter-rate units: the lane offered this feed cycle with the units' controls, their results
    output wire                         u_sfu_v, u_sc_v, u_cvt_v, u_mul_v, u_div_v,
    output wire [1:0]                   u_sfuop, u_divmode,
    output wire                         u_cos,
    output wire [2:0]                   u_cvtop,
    output wire                         u_feed, u_fm, u_sq,
    output wire [FIW-1:0]               u_qi,                     // the feed cycle (its group selects the lane module)
    output wire [EXP_W+MAN_W:0]         ux, ux2, uxe,
    input  wire [3:0]                   uov,                      // class c's unit delivers a result
    input  wire [4*(EXP_W+MAN_W+1)-1:0] uy,
    input  wire                         v_div,
    input  wire [EXP_W+MAN_W:0]         y_div,
    // this module's own copies of decisions the frame takes too (what the result queue takes, the buffered write of
    // this cycle), for the frame's simulation check that both decide alike
    output wire                         chk_rq_push,
    output wire [1:0]                   chk_rq_sel,
    output wire                         chk_bw_q, chk_bw_idiv, chk_bw_tex
);
    localparam int W = 1 + EXP_W + MAN_W, QW = 4*W;                 // scalar, one component of the 4 lanes
    localparam int WW = (NWARP > 1) ? $clog2(NWARP) : 1;
    localparam int TSW = $clog2(NTS), TAW = TSW + 5;                 // triangle store address {slot, vidx, comp}
    localparam int GAW = WW + 7;                                    // {warp, reg[4:0], comp[1:0]}
    localparam int VAW = WW + 2, AAW = $clog2(ADEP), RQW = $clog2(RQD);
    localparam int TQW = (TEXQ > 1) ? $clog2(TEXQ) : 1;
    localparam int ADDSUB_LAT = (MAN_W <= 10 || ADD3) ? 3 : 5, MADD_LAT = 3 + ADDSUB_LAT;   // float_addsub's latency policy
    localparam bit LDVR = (LDV_MODE == 1), LDV2P = (LDV_MODE == 2);
    localparam [W-1:0] ONE1 = (((1 << (EXP_W-1)) - 1) << MAN_W);
    localparam [QW-1:0] ONEL = {4{ONE1}}, ZEROL = '0;
    localparam [2:0] MK_N = 0, MK_P1 = 1, MK_P2 = 2, MK_A1 = 3, MK_A2 = 4, MK_F = 5, MK_L0 = 6, MK_L1 = 7;
    localparam ADD=3, SUB=4;

    // the module's own reset register: one cycle behind the core's reset input, as the frame's; synthesis replicates
    // it near its loads
    (* max_fanout = 64 *) reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;

    function automatic [QW-1:0] applymod(input [QW-1:0] v, input [1:0] m);
        for (int k = 0; k < 4; k++) begin
            applymod[k*W +: W] = v[k*W +: W];
            if (m == 2'b01) applymod[k*W+W-1] = ~v[k*W+W-1];
            else if (m == 2'b10) applymod[k*W+W-1] = 1'b0;
            else if (m == 2'b11) applymod[k*W+W-1] = 1'b1;
        end
    endfunction
    // integer slot (one adder per lane) and SEL
    function automatic [QW-1:0] int_alu(input [QW-1:0] a, input [QW-1:0] b, input [2:0] iop);
        reg [W-1:0] x, z; reg [W:0] d; reg sub, r;
        sub = (iop != 3'd0);
        for (int k = 0; k < 4; k++) begin
            x = a[k*W +: W]; z = b[k*W +: W];
            d = {x[W-1], x} + ({z[W-1], z} ^ {(W+1){sub}}) + (W+1)'(sub);
            case (iop)
                3'd2: r = d[W];  3'd3: r = ~d[W];  3'd4: r = (x == z);  default: r = (x != z);
            endcase
            int_alu[k*W +: W] = (iop[2] | iop[1]) ? (r ? ONE1 : {W{1'b0}}) : d[W-1:0];
        end
    endfunction
    function automatic [QW-1:0] selv(input [QW-1:0] c, input [QW-1:0] a, input [QW-1:0] b);
        for (int k = 0; k < 4; k++) selv[k*W +: W] = (c[k*W+W-2 -: EXP_W] != 0) ? a[k*W +: W] : b[k*W +: W];
    endfunction
    function automatic [4:0] f_rs (input [63:0] w, input [1:0] k);
        case (k) 2'd0: f_rs = w[47:43]; 2'd1: f_rs = w[32:28]; default: f_rs = w[17:13]; endcase
    endfunction
    function automatic [7:0] f_swz(input [63:0] w, input [1:0] k);
        case (k) 2'd0: f_swz = w[42:35]; 2'd1: f_swz = w[27:20]; default: f_swz = w[12:5]; endcase
    endfunction
    function automatic [1:0] swz_c(input [7:0] swz, input [1:0] c); swz_c = swz[2*c +: 2]; endfunction
    function automatic [WW-1:0] nxt(input [WW-1:0] p); nxt = (p == WW'(NWARP-1)) ? '0 : p + 1'b1; endfunction

    // ================================================================ the warp slots (the frame's allocate pointer, here)
    // built-in storage: per lane two LUTRAMs (component 0 / 1 of a row) x {warp, row}; written one quad-row per cycle
    // for the warp being launched (ap), read in X2 at the registered address; gl_FrontFacing = one bit per warp
    (* keep = "true" *) reg [WW-1:0] ap;                            // (keep: the module's own copy)
    reg  [TSW-1:0] ts [0:NWARP-1];                                  // the quad's triangle slot per warp
    reg  [NWARP-1:0] ffq;
    always @(posedge clk) begin
        if (rst_q) ap <= '0;
        else if (launch) begin ap <= nxt(ap); ts[ap] <= in_tslot; ffq[ap] <= in_front; end
    end
    // ================================================================ S -> X: the module's copy of the micro-op in X
    // (keep, here and on the other copies below: the lane modules' copies hold equal values, and synthesis would merge
    // them into one register that drives every module)
    // (x_w addresses every lane's register-file copies and the accumulators: max_fanout lets synthesis replicate it next
    // to its loads)
    (* keep = "true" *) reg x_valid; (* keep = "true", max_fanout = 32 *) reg [WW-1:0] x_w; (* keep = "true" *) reg [63:0] x_ins;
    (* keep = "true" *) reg [1:0] x_rc, x_wc, x_s1c; (* keep = "true" *) reg [2:0] x_mk; (* keep = "true" *) reg x_first, x_two, x_late;
    reg  [3:0]  x_am, x_sm; reg x_last; reg [1:0] x_c2;             // (the lanes' masks differ; the last two: TEX2's)
    // (the fields load every cycle — the issue bus is zero in a cycle without an issue — so the issue decision ends in
    // one register here, x_valid, and enables nothing)
    always @(posedge clk) begin
        if (rst_q) x_valid <= 1'b0; else x_valid <= issue;
        x_w <= s_w; x_ins <= s_ins; x_rc <= s_rc; x_wc <= s_wc; x_mk <= s_mk;
        x_first <= s_first; x_last <= s_last; x_two <= s_two; x_s1c <= s_xc[3:2]; x_c2 <= s_xc[1:0];
        x_am <= s_am; x_sm <= s_sm; x_late <= s_late;
    end
    // ================================================================ X: addresses
    wire [6:0] x_op = x_ins[63:57];
    // copy 2 reads rs2 (MAD, SEL) — or rs1 for ADD / SUB, whose addend then arrives on the c operand without a mux
    wire [1:0] x_k2 = ((x_op == ADD) || (x_op == SUB)) ? 2'd1 : 2'd2;
    // copy 1 reads rs1 — or, for a two-component micro-op, the second component of rs0 (x_s1c)
    wire [GAW-1:0] ra0 = {x_w, f_rs(x_ins, 2'd0), swz_c(f_swz(x_ins, 2'd0), x_rc)};
    wire [GAW-1:0] ra1 = x_two ? {x_w, f_rs(x_ins, 2'd0), x_s1c}
                               : {x_w, f_rs(x_ins, 2'd1), swz_c(f_swz(x_ins, 2'd1), x_rc)};
    wire [GAW-1:0] ra2 = {x_w, f_rs(x_ins, x_k2), swz_c(f_swz(x_ins, x_k2), x_rc)};
    // X2: the module's copy of the control registers (the last line: not read here, trimmed)
    (* keep = "true" *) wire x2_valid; (* keep = "true" *) wire [WW-1:0] x2_w; (* keep = "true" *) wire [1:0] x2_wc;
    (* keep = "true" *) wire [4:0] x2_rd; (* keep = "true" *) wire [2:0] x2_mk;
    (* keep = "true" *) wire x2_madd, x2_cmp, x2_setp, x2_one, x2_sto, x2_stoz, x2_int, x2_sel, x2_ldp, x2_ldv, x2_movi, x2_sub, x2_ddx, x2_ddy;
    (* keep = "true" *) wire x2_qr, x2_sfu, x2_sc, x2_cvt, x2_imul, x2_idiv, x2_late, x2_sfum, x2_sqrt, x2_cos;
    (* keep = "true" *) wire [1:0] x2_cmpop, x2_m0, x2_m1, x2_m2, x2_madm, x2_sfuop, x2_divmode, x2_tgt;
    (* keep = "true" *) wire [2:0] x2_intop, x2_cvtop, x2_cc; (* keep = "true" *) wire [W-1:0] x2_imm;
    (* keep = "true" *) wire x2_tex, x2_tfirst; (* keep = "true" *) wire [1:0] x2_tc;
    (* keep = "true" *) wire [VAW-1:0] x2_va; (* keep = "true" *) wire x2_vh; (* keep = "true" *) wire [1:0] x2_vk;
    wire x2_ll, x2_tlast; wire [1:0] x2_tc2, x2_mode; wire [3:0] x2_samp;
    fs_xdec #(.EXP_W(EXP_W), .MAN_W(MAN_W), .NWARP(NWARP), .XSFU(XSFU), .XCLAMP(XCLAMP), .WR_LATE(WR_LATE)) u_xd (
        .clk, .rst(rst_q), .x_valid, .x_w, .x_ins, .x_rc, .x_wc, .x_mk, .x_two, .x_c2, .x_first, .x_last, .x_late,
        .fire_n, .fire_w,
        .x2_valid, .x2_w, .x2_wc, .x2_rd, .x2_mk, .x2_ll, .x2_madd, .x2_cmp, .x2_setp, .x2_one, .x2_sto, .x2_stoz, .x2_int, .x2_sel,
        .x2_ldp, .x2_ldv, .x2_movi, .x2_sub, .x2_ddx, .x2_ddy, .x2_qr, .x2_sfu, .x2_sc, .x2_cvt, .x2_imul, .x2_idiv, .x2_late,
        .x2_sfum, .x2_sqrt, .x2_cmpop, .x2_m0, .x2_m1, .x2_m2, .x2_sc_c(), .x2_madm, .x2_sfuop, .x2_divmode, .x2_tgt, .x2_intop,
        .x2_cvtop, .x2_cos, .x2_imm, .x2_cc, .x2_tex, .x2_tfirst, .x2_tlast, .x2_tc, .x2_tc2, .x2_mode, .x2_samp, .x2_va, .x2_vh, .x2_vk);
    (* keep = "true" *) reg [3:0] x2_am, x2_sm;
    always @(posedge clk) begin
        x2_am <= x_am; x2_sm <= x_sm;
    end
    // the built-in rows' write, registered in the module with the slot it is for: it reaches the LUTRAMs a cycle after the
    // port, before the warp's first micro-op can read them (even when the launch comes in the cycle of the last row)
    reg          vq_v = 1'b0; (* keep = "true", max_fanout = 32 *) reg [VAW-1:0] vq_a; (* keep = "true" *) reg [8*W-1:0] vq_d;
    always @(posedge clk) begin vq_v <= vw_we; vq_a <= {ap, vw_row}; vq_d <= vw_data; end
    wire [QW-1:0] ve_q, vo_q;
    genvar gl, gk;
    generate for (gl = 0; gl < 4; gl = gl + 1) begin : VL
        (* ram_style="distributed" *) reg [W-1:0] ve [0:NWARP*4-1];
        (* ram_style="distributed" *) reg [W-1:0] vo [0:NWARP*4-1];
        always @(posedge clk) if (vq_v) begin
            ve[vq_a] <= vq_d[gl*2*W +: W]; vo[vq_a] <= vq_d[gl*2*W + W +: W];
        end
        assign ve_q[gl*W +: W] = ve[x2_va]; assign vo_q[gl*W +: W] = vo[x2_va];
    end endgenerate
    // the quad's copy of the triangle store, read in X at the quad's slot
    (* ram_style="block" *) reg [3*W-1:0] tmem [0:NTS*32-1];
    reg  [3*W-1:0] trd;
    wire [TAW-1:0] t_ra = {ts[x_w], x_ins[2:0], ra0[1:0]};
    always @(posedge clk) begin
        if (tw_run) tmem[tw_a] <= tw_entry;
        trd <= tmem[t_ra];
    end

    // ================================================================ register file: 3 copies of the 4 lanes, block RAM
    // a copy = three memories of four-byte words at {warp, reg, comp}, a write enable per byte (a scalar is three bytes):
    // memory r holds lane r in bytes 0 .. 2 and lane 3's byte r in byte 3. The lanes of a copy share the read address, so
    // the split is wiring only.
    localparam int BW = (W + 2) / 3;                // a byte (8 bits at a 24-bit scalar)
    wire [QW-1:0] ar, br, cr;                       // X2 operands (register copies 0, 1, 2)
    reg         gpr_we; reg [GAW-1:0] gpr_wa; reg [3:0] gpr_wl; reg [QW-1:0] gpr_wd;
    wire [3*BW-1:0] gpr_w3 = (3*BW)'(gpr_wd[3*W +: W]);
    generate for (gk = 0; gk < 3; gk = gk + 1) begin : GPRC
        wire [GAW-1:0] a = (gk == 0) ? ra0 : (gk == 1) ? ra1 : ra2;
        wire [3*BW-1:0] q3;                         // lane 3, gathered
        wire [QW-1:0] rq;
        for (gl = 0; gl < 3; gl = gl + 1) begin : RM
            (* ram_style="block" *) reg [4*BW-1:0] m [0:NWARP*128-1];
            reg  [4*BW-1:0] q;
            wire [4*BW-1:0] d = {gpr_w3[gl*BW +: BW], (3*BW)'(gpr_wd[gl*W +: W])};
            wire [3:0] we = {gpr_we & gpr_wl[3], {3{gpr_we & gpr_wl[gl]}}};
            always @(posedge clk) begin
                for (int b = 0; b < 4; b++) if (we[b]) m[gpr_wa][b*BW +: BW] <= d[b*BW +: BW];
                q <= m[a];
            end
            assign rq[gl*W +: W] = q[W-1:0];
            assign q3[gl*BW +: BW] = q[3*BW +: BW];
        end
        assign rq[3*W +: W] = q3[W-1:0];
    end endgenerate
    assign ar = GPRC[0].rq; assign br = GPRC[1].rq; assign cr = GPRC[2].rq;
`ifndef SYNTHESIS
    // simulation view: scalar register a = {warp, reg, comp} of lane l
    function automatic [W-1:0] gpr_peek(input int l, input int a);
        case (l)
            0: gpr_peek = W'(GPRC[0].RM[0].m[a]);   1: gpr_peek = W'(GPRC[0].RM[1].m[a]);   2: gpr_peek = W'(GPRC[0].RM[2].m[a]);
            default: gpr_peek = W'({GPRC[0].RM[2].m[a][3*BW +: BW], GPRC[0].RM[1].m[a][3*BW +: BW], GPRC[0].RM[0].m[a][3*BW +: BW]});
        endcase
    endfunction
`endif

    // ================================================================ X2: operands, the lanes' units
    wire [QW-1:0] a_m = applymod(ar, x2_m0);
    wire [QW-1:0] b_m = applymod(br, x2_m1);
    wire [QW-1:0] c_m = applymod(cr, x2_m2);
    reg  [QW-1:0] vr_c;                                             // the built-in component of every lane (also lambda)
    always @* for (int l = 0; l < 4; l++)
        case (x2_vk)
            2'd0:    vr_c[l*W +: W] = x2_vh ? vo_q[l*W +: W] : ve_q[l*W +: W];
            2'd1:    vr_c[l*W +: W] = '0;
            2'd2:    vr_c[l*W +: W] = ONE1;
            default: vr_c[l*W +: W] = ffq[x2_w] ? ONE1 : '0;
        endcase
    wire [QW-1:0] t_f0 = {4{trd[0 +: W]}}, t_d1 = {4{trd[W +: W]}}, t_d2 = {4{trd[2*W +: W]}};   // the triangle store's values
    // the delay lines X2 -> W (the module's copies): madd (MADD_LAT, with the target), cmp (1), the 1-cycle path (1).
    // WR_LATE: a one-cycle micro-op that took the late write cycle travels the multiply-add's line as a register
    // write (target 0) marked mdl_o; its value comes from the late line.
    wire x2_lw = x2_late & (x2_one | x2_cmp);
    reg  au_r;                                                      // LDV_MODE 1: a second step is at the lanes' inputs
    (* keep = "true", shreg_extract = "no" *) reg [MADD_LAT-1:0] mdl_v;
    (* keep = "true" *) reg [WW-1:0] mdl_w [0:MADD_LAT-1]; (* keep = "true" *) reg [6:0] mdl_a [0:MADD_LAT-1]; reg [3:0] mdl_l [0:MADD_LAT-1];
    (* keep = "true" *) reg [1:0] mdl_t [0:MADD_LAT-1]; (* keep = "true" *) reg mdl_o [0:MADD_LAT-1];
    reg cdl_v, cdl_setp, cdl_late; reg [WW-1:0] cdl_w; reg [6:0] cdl_a; reg [3:0] cdl_l;
    reg sdl_v; reg [WW-1:0] sdl_w; reg [6:0] sdl_a; reg [3:0] sdl_l;
    always @(posedge clk) begin
        if (rst_q) begin mdl_v <= '0; cdl_v <= 1'b0; sdl_v <= 1'b0; au_r <= 1'b0; end
        else begin
            mdl_v <= {mdl_v[MADD_LAT-2:0], (x2_valid & (x2_madd | x2_lw)) | au_r};
            cdl_v <= x2_valid & (x2_cmp | x2_setp);
            sdl_v <= x2_valid & x2_one & ~x2_lw;
            au_r <= fire_n;
        end
        for (int i = MADD_LAT-1; i > 0; i--) begin mdl_w[i] <= mdl_w[i-1]; mdl_a[i] <= mdl_a[i-1]; mdl_l[i] <= mdl_l[i-1]; mdl_t[i] <= mdl_t[i-1]; mdl_o[i] <= mdl_o[i-1]; end
        mdl_w[0] <= x2_w; mdl_a[0] <= {x2_rd, x2_wc}; mdl_l[0] <= x2_am; mdl_t[0] <= x2_tgt;
        mdl_o[0] <= x2_valid & x2_lw; cdl_late <= x2_lw & x2_cmp;
        // LDV_MODE 1: an LDV's second step is a register write with the meta its first step left in the ring
        if (au_r) begin mdl_w[0] <= au_w; mdl_a[0] <= au_a; mdl_l[0] <= au_l; mdl_t[0] <= 2'd0; end
        cdl_w <= x2_w; cdl_a <= {x2_rd, x2_wc}; cdl_l <= x2_am; cdl_setp <= x2_setp;
        sdl_w <= x2_w; sdl_a <= {x2_rd, x2_wc}; sdl_l <= x2_am;
    end
    // chain accumulators in LUTRAM (read in X for the X2 operand network, written at a chain step's landing): acc1
    // per {warp, component} (a DP uses entry 0), acc2 per warp. LDV_MODE 1: acc1 = one DP entry per warp and above
    // them the ring of the LDVs' first results, with D2 of each beside it. The write ports' address and enables: the
    // module's registers, one delay-line stage ahead of the landing. Each of them reaches the address or enable pins
    // of every LUTRAM of the accumulators: max_fanout lets synthesis replicate them next to their loads.
    (* ram_style="distributed" *) reg [QW-1:0] acc1 [0:ADEP-1];
    (* ram_style="distributed" *) reg [QW-1:0] acc2 [0:NWARP-1];
    reg  [QW-1:0] acc1_x, acc2_x;
    wire [QW-1:0] y_madd;
    wire [AAW-1:0] acc1_ra = fire_n ? rg_r : LDVR ? AAW'(x_w) : AAW'({x_w, (x_mk == MK_L1) ? x_wc : 2'd0});
    (* max_fanout = 32 *) reg [WW-1:0] accw_w;
    (* max_fanout = 32 *) reg [AAW-1:0] accw_a;
    (* max_fanout = 32 *) reg accw_1, accw_2;
    wire ld3 = mdl_v[MADD_LAT-2] & (mdl_t[MADD_LAT-2] == 2'd3);
    always @(posedge clk) begin
        acc1_x <= acc1[acc1_ra]; acc2_x <= acc2[x_w];
        accw_w <= mdl_w[MADD_LAT-2];
        accw_a <= !LDVR ? AAW'({mdl_w[MADD_LAT-2], (mdl_t[MADD_LAT-2] == 2'd3) ? mdl_a[MADD_LAT-2][1:0] : 2'd0})
                        : ld3 ? rg_l : AAW'(mdl_w[MADD_LAT-2]);
        accw_1 <= ~rst_q & mdl_v[MADD_LAT-2] & (LDV2P ? (mdl_t[MADD_LAT-2] == 2'd1) : mdl_t[MADD_LAT-2][0]);   // (LDV2P: target 3 goes on to the second adder)
        accw_2 <= ~rst_q & mdl_v[MADD_LAT-2] & (mdl_t[MADD_LAT-2] == 2'd2);
        if (accw_1) acc1[accw_a] <= y_madd;
        if (accw_2) acc2[accw_w] <= y_madd;
    end
    wire rg_cap = LDVR && x2_valid && x2_madd && (x2_mk == MK_L0);  // a first step in X2: its D2 goes into ring entry rg_a
    wire [W-1:0] d2_r;
    generate if (LDVR) begin : RG
        (* ram_style="distributed" *) reg [W-1:0] d2s [0:ADEP-1];
        reg [W-1:0] r;
        always @(posedge clk) begin
            if (rg_cap) d2s[rg_a] <= trd[2*W +: W];
            if (fire_n) r <= d2s[rg_r];
        end
        assign d2_r = r;
    end else begin : NRG
        assign d2_r = '0;
    end endgenerate
    wire [QW-1:0] d2_q = {4{d2_r}};
    // madd operands: ADD a*1+b, SUB a*1-b (b read through copy 2: it is the c operand), MUL a*b+0, MAD a*b+c, DDX /
    // DDY right/bottom*1 - left/top (in the quad); chain steps: products with ZERO / an accumulator as the addend, the
    // DP final acc1*1 + acc2, LDV lambda*D + f0 / acc1 (LDV_MODE 1: the second step's D2 from the ring)
    wire [2:0] m_mk = au_r ? MK_L1 : x2_mk;
    reg  [QW-1:0] ma, mb, mc;
    always @* begin
        ma = a_m; mb = b_m; mc = c_m;
        case (m_mk)
            MK_P1, MK_P2: mc = ZEROL;
            MK_A1: mc = acc1_x;
            MK_A2: mc = acc2_x;
            MK_F:  begin ma = acc1_x; mb = ONEL; mc = acc2_x; end
            MK_L0: begin ma = vr_c; mb = t_d1; mc = t_f0; end
            MK_L1: begin ma = vr_c; mb = LDVR ? d2_q : t_d2; mc = acc1_x; end
            default: begin
                case (x2_madm)
                    2'd1: begin mb = ONEL; end
                    2'd3: begin mc = ZEROL; end
                    default: ;
                endcase
                if (x2_ddx | x2_ddy)
                    for (int p = 0; p < 4; p++) begin : dd
                        int hi, lo;
                        hi = x2_ddx ? (p | 1) : (p | 2); lo = x2_ddx ? (p & ~1) : (p & ~2);
                        ma[p*W +: W] = a_m[hi*W +: W]; mb[p*W +: W] = ONE1; mc[p*W +: W] = a_m[lo*W +: W];
                    end
            end
        endcase
    end
    wire [3:0] vm, vc;
    wire [QW-1:0] y_cmp;
    wire [2:0] cmp_op = (x2_cmpop == 2'd2) ? x2_cc : (x2_cmpop == 2'd3) ? 3'd6 : {1'b0, x2_cmpop};   // float_cmp: 0 MIN 1 MAX 2 SLT 3 SGE 4 SEQ 5 SNE; float_cmp3: 6 CLAMP
    generate for (gl = 0; gl < 4; gl = gl + 1) begin : LANE
        float_madd #(.EXP_W(EXP_W), .MAN_W(MAN_W), .DSP_ALIGN(ADD_DSP), .ADD_TP(ADD3)) u_madd (.clk, .rst(rst_q), .in_valid((x2_valid & x2_madd) | au_r), .sub(x2_sub & (m_mk == MK_N)),
            .a(ma[gl*W +: W]), .b(mb[gl*W +: W]), .c(mc[gl*W +: W]), .out_valid(vm[gl]), .result(y_madd[gl*W +: W]), .prod_o());
        if (XCLAMP) begin : C3                                      // CLAMP rd, x, lo, hi: the third operand is its upper bound
            float_cmp3 #(EXP_W, MAN_W) u_cmp (.clk, .rst(rst_q), .in_valid(x2_valid & (x2_cmp | x2_setp)), .op(cmp_op),
                .a(a_m[gl*W +: W]), .b(b_m[gl*W +: W]), .c(c_m[gl*W +: W]), .out_valid(vc[gl]), .result(y_cmp[gl*W +: W]));
        end else begin : C2
            float_cmp #(EXP_W, MAN_W) u_cmp (.clk, .rst(rst_q), .in_valid(x2_valid & (x2_cmp | x2_setp)), .op(cmp_op),
                .a(a_m[gl*W +: W]), .b(b_m[gl*W +: W]), .out_valid(vc[gl]), .result(y_cmp[gl*W +: W]));
        end
        assign cmp_nz[gl] = y_cmp[gl*W + MAN_W];                    // a SETP's result is 1.0 or 0: one exponent bit of 1.0 tells
    end endgenerate
    // LDV_MODE 2: an LDV's second multiplier and adder per lane. In the micro-op's X2 cycle t the multiply-add takes
    // lambda1 * D1 + f0 and this multiplier lambda2 * D2 — lambda2 is the odd half of built-in row 3, read beside
    // lambda1, D2 comes out of the triangle store beside D1 and f0. The product (t + 3) waits ADDSUB_LAT cycles for
    // the multiply-add's result (t + MADD_LAT) and the adder gives product + result at t + MADD_LAT + ADDSUB_LAT; the
    // entry goes on from the madd line's tail (target 3) through the adder's stages, its write the cycle after
    // stage L2 - 2.
    localparam int L2 = ADDSUB_LAT;
    wire [QW-1:0] y_ldv;
    reg [L2-1:0] l2_v; reg [WW-1:0] l2_w [0:L2-1]; reg [6:0] l2_a [0:L2-1]; reg [3:0] l2_l [0:L2-1];
    reg ldv_gw;
    always @(posedge clk) begin
        if (rst_q) begin l2_v <= '0; ldv_gw <= 1'b0; end
        else begin
            l2_v <= {l2_v[L2-2:0], LDV2P & mdl_v[MADD_LAT-1] & (mdl_t[MADD_LAT-1] == 2'd3)};
            ldv_gw <= l2_v[L2-2];
        end
        l2_w[0] <= mdl_w[MADD_LAT-1]; l2_a[0] <= mdl_a[MADD_LAT-1]; l2_l[0] <= mdl_l[MADD_LAT-1];
        for (int i = 1; i < L2; i++) begin l2_w[i] <= l2_w[i-1]; l2_a[i] <= l2_a[i-1]; l2_l[i] <= l2_l[i-1]; end
    end
    generate if (LDV2P) begin : L2P
        for (gl = 0; gl < 4; gl = gl + 1) begin : LN
            wire [W-1:0] p2;
            float_mul #(EXP_W, MAN_W) u_mul2 (.clk, .rst(rst_q), .in_valid(1'b1), .a(vo_q[gl*W +: W]), .b(t_d2[gl*W +: W]),
                .in_ready(), .out_valid(), .result(p2));
            reg [W-1:0] p2d [0:ADDSUB_LAT-1];
            always @(posedge clk) begin
                p2d[0] <= p2;
                for (int i = 1; i < ADDSUB_LAT; i++) p2d[i] <= p2d[i-1];
            end
            float_addsub #(.EXP_W(EXP_W), .MAN_W(MAN_W), .DSP_ALIGN(ADD_DSP), .TWO_PATH(ADD3)) u_add2 (.clk, .rst(rst_q), .in_valid(1'b1), .op(1'b0), .a(p2d[ADDSUB_LAT-1]),
                .b(y_madd[gl*W +: W]), .in_ready(), .out_valid(), .result(y_ldv[gl*W +: W]));
        end
    end else begin : NL2P
        assign y_ldv = '0;
    end endgenerate
    reg [QW-1:0] one_y;                                             // the 1-cycle path
    always @* begin
        one_y = a_m;                                                // MOV
        if (x2_movi) one_y = {4{x2_imm}};
        else if (x2_ldp) one_y = {4{pq_c}};
        else if (x2_ldv) one_y = vr_c;
        else if (x2_sel) one_y = selv(ar, br, cr);
        else if (x2_int) one_y = int_alu(ar, br, x2_intop);
    end
    // the 1-cycle result; WR_LATE: the value of a late one — this register or, WR_LATE 2, the compare's result in
    // that same cycle — delayed MADD_LAT - 2 cycles, so it stands at lt_q in the cycle before its write (lt_n)
    reg [QW-1:0] sdl_y;
    always @(posedge clk) sdl_y <= one_y;
    localparam int LTN = MADD_LAT - 2;
    wire lt_n = mdl_v[MADD_LAT-2] & mdl_o[MADD_LAT-2];
    wire [QW-1:0] lt_q;
    generate if (WR_LATE != 0) begin : LT
        reg [QW-1:0] d [0:LTN-1];
        always @(posedge clk) begin
            d[0] <= (WR_LATE >= 2 && cdl_late) ? y_cmp : sdl_y;
            for (int i = 1; i < LTN; i++) d[i] <= d[i-1];
        end
        assign lt_q = d[LTN-1];
    end else begin : NLT
        assign lt_q = '0;
    end endgenerate

    // ================================================================ output store
    // STO / STOZ: colour and depth of the active, unkilled lanes = one LUTRAM per lane, rows {warp, idx} (idx 0..3 the
    // colour component, 4 gl_FragDepth). STO2: a STO micro-op stores two components — x2_wc = 0 / 2 from a_m,
    // x2_wc + 1 from b_m — into an even half, rows {warp, 0 = x, 1 = z, 2 = depth}, read by out_idx (0 / 2 / 4), and an
    // odd half, rows {warp, 0 = y, 1 = w}, read by out_idx2 (1 / 3). Read for the warp in the output latch (ol_w: the
    // module's copy).
    reg  [WW-1:0] ol_w;
    always @(posedge clk) if (retire) ol_w <= rp;
    wire o_we = x2_valid && (x2_sto || x2_stoz), o_we2 = x2_valid && x2_sto;
    wire [2:0] o_idx = x2_stoz ? 3'd4 : {1'b0, x2_wc};
    generate if (STO2) begin : OS2
        wire [1:0] oe_idx = x2_stoz ? 2'd2 : {1'b0, x2_wc[1]};
        for (gl = 0; gl < 4; gl = gl + 1) begin : OL
            (* ram_style="distributed" *) reg [W-1:0] ome [0:NWARP*4-1];
            (* ram_style="distributed" *) reg [W-1:0] omo [0:NWARP*2-1];
            always @(posedge clk) if (o_we && x2_sm[gl]) ome[{x2_w, oe_idx}] <= a_m[gl*W +: W];
            always @(posedge clk) if (o_we2 && x2_sm[gl]) omo[{x2_w, x2_wc[1]}] <= b_m[gl*W +: W];
            assign orow[gl*W +: W]  = ome[{ol_w, out_idx[2:1]}];
            assign orow2[gl*W +: W] = omo[{ol_w, out_idx2[1]}];
        end
    end else begin : OS1
        for (gl = 0; gl < 4; gl = gl + 1) begin : OL
            (* ram_style="distributed" *) reg [W-1:0] omem [0:NWARP*8-1];
            always @(posedge clk) if (o_we && x2_sm[gl]) omem[{x2_w, o_idx}] <= a_m[gl*W +: W];
            assign orow[gl*W +: W]  = omem[{ol_w, out_idx}];
            assign orow2[gl*W +: W] = omem[{ol_w, out_idx2}];
        end
    end endgenerate

    // ================================================================ quarter-rate: the feed, collectors, results
    // X2 captures the operands at a feed's start; feed cycle i offers lane i[1:0] (the module's copy of the feed
    // counter; with a kind's units shared, the cycle's group selects the lane module in the frame). QR_SHORT: uxe is
    // one cycle ahead — lane 0 straight from X2's operand in the start cycle, lanes 1 .. 3 out of the capture in the
    // first three feed cycles.
    wire qr_start = x2_valid & x2_qr;
    reg  qr_run; reg [FIW-1:0] qr_i, qr_flr; reg [4:0] qr_cls; reg [1:0] qr_sfuop; reg qr_cos;
    reg  [2:0] qr_cvtop; reg [1:0] qr_divmode; reg qr_fm, qr_sq;
    reg  [QW-1:0] qr_x, qr_x2;
    wire [FIW-1:0] qr_fl = QR_UNI ? FIW'(FL_SFU - 1) : qr_flr;
    always @(posedge clk) begin
        if (rst_q) begin qr_run <= 1'b0; qr_i <= '0; end
        else if (qr_start) begin qr_run <= 1'b1; qr_i <= '0; end
        else if (qr_run) begin qr_i <= qr_i + FIW'(1); if (qr_i == qr_fl) qr_run <= 1'b0; end
        if (qr_start) begin
            qr_x <= (x2_imul | x2_idiv) ? ar : a_m;               // integers: raw registers
            // the second operand: the integers' raw register; XSFU: what the unit's result is multiplied by — the second
            // source with its modifier (RCPM, RSQM) or the unit's own argument (SQRT)
            qr_x2 <= !x2_sfum ? br : x2_sqrt ? a_m : b_m;
            qr_cls <= {x2_idiv, x2_imul, x2_cvt, x2_sc, x2_sfu}; qr_sfuop <= x2_sfuop; qr_cos <= x2_cos;
            qr_cvtop <= x2_cvtop; qr_divmode <= x2_divmode; qr_fm <= x2_sfum; qr_sq <= x2_sqrt;
            qr_flr <= FIW'(x2_sfu ? FL_SFU - 1 : x2_sc ? FL_SC - 1 : x2_cvt ? FL_CVT - 1 : FL_INT - 1);
        end
    end
    wire qe_run = qr_run & (qr_i != FIW'(3));
    wire [1:0] qe_i = qr_i[1:0] + 2'd1;
    assign u_sfu_v   = QR_SHORT ? (qr_start ? x2_sfu : (qe_run & qr_cls[0])) : (qr_run & qr_cls[0]);
    assign u_sc_v    = QR_SHORT ? (qr_start ? x2_sc  : (qe_run & qr_cls[1])) : (qr_run & qr_cls[1]);
    assign u_sfuop   = (QR_SHORT & qr_start) ? x2_sfuop : qr_sfuop;
    assign u_cos     = (QR_SHORT & qr_start) ? x2_cos : qr_cos;
    assign u_cvt_v   = qr_run & qr_cls[2];
    assign u_cvtop   = qr_cvtop;
    assign u_mul_v   = qr_run & qr_cls[3];
    assign u_div_v   = qr_run & qr_cls[4];
    assign u_divmode = qr_divmode;
    assign u_feed    = qr_run & qr_cls[0];
    assign u_fm      = qr_fm;
    assign u_sq      = qr_sq;
    assign u_qi      = qr_i;
    assign ux  = qr_x [qr_i[1:0]*W +: W];
    assign ux2 = qr_x2[qr_i[1:0]*W +: W];
    assign uxe = !QR_SHORT ? ux : qr_start ? a_m[0 +: W] : qr_x[qe_i*W +: W];
    // collectors: class c's result of feed cycle i lands in slot i[1:0] of the lane modules of the cycle's group;
    // slot 0 of the first group has a shadow (a collector still waiting to be taken when its next results begin); one
    // class per cycle is taken into the result queue, a waiting class first, then in the order QORD. The module keeps
    // the whole of that control itself — the classes' result counts, full and waiting flags, the take — from its
    // units' valids alone: the frame's copy (which queues the results' meta) makes the same decisions.
    function automatic int k_fl(input int c); k_fl = (c == 0) ? FL_SFU : (c == 1) ? FL_SC : (c == 2) ? FL_CVT : FL_INT; endfunction
    function automatic int k_g (input int c); k_g  = (c == 0) ? G_SFU  : (c == 1) ? G_SC  : (c == 2) ? G_CVT  : G_INT;  endfunction
    wire [QW-1:0] qc_col [0:3];
    wire [3:0] qc_full, qc_wait; reg [3:0] qc_take; reg [1:0] rq_sel; reg rq_push;
    wire bw_q, bw_idiv, bw_tex;                                     // the buffered write decided this cycle (W)
    assign chk_rq_push = rq_push; assign chk_rq_sel = rq_sel;
    assign chk_bw_q = bw_q; assign chk_bw_idiv = bw_idiv; assign chk_bw_tex = bw_tex;
    always @* begin
        rq_push = |qc_full; rq_sel = 2'd0; qc_take = 4'd0;
        for (int k = 3; k >= 0; k--) if (qc_full[QORD[2*k +: 2]]) rq_sel = QORD[2*k +: 2];
        for (int k = 3; k >= 0; k--) if (qc_full[QORD[2*k +: 2]] && qc_wait[QORD[2*k +: 2]]) rq_sel = QORD[2*k +: 2];
        qc_take[rq_sel] = rq_push;
    end
    genvar gc;
    generate for (gc = 0; gc < 4; gc = gc + 1) begin : QC
        localparam int FLC = k_fl(gc);
        reg [FIW-1:0] cnt; reg full, waitq; reg [QW-1:0] col;
        always @(posedge clk)
            if (rst_q) begin cnt <= '0; full <= 1'b0; waitq <= 1'b0; end
            else begin
                if (uov[gc]) begin
                    cnt <= cnt + FIW'(1);
                    if (cnt == FIW'(FLC - 1)) begin full <= 1'b1; if (FLC != (1 << FIW)) cnt <= '0; end
                end
                waitq <= full & ~qc_take[gc];
                if (qc_take[gc]) full <= 1'b0;
            end
        assign qc_full[gc] = full; assign qc_wait[gc] = waitq;
        wire mine;                                                  // the count is in this module's group
        if (FLC == 4) begin : D
            assign mine = 1'b1;
        end else begin : G
            assign mine = (cnt[FIW-1:2] == (FIW-2)'(k_g(gc)));
        end
        always @(posedge clk) if (uov[gc] && mine) col[cnt[1:0]*W +: W] <= uy[gc*W +: W];
        if (QSH[gc] && k_g(gc) == 0) begin : SH
            reg [W-1:0] sh0; reg sh_v;
            wire sh_w = uov[gc] & (cnt == '0) & full & ~qc_take[gc];   // the next stream overwrites slot 0 before the take
            always @(posedge clk) begin
                if (rst_q) sh_v <= 1'b0;
                else begin
                    if (sh_w) sh_v <= 1'b1;
                    if (qc_take[gc]) sh_v <= 1'b0;
                end
                if (sh_w) sh0 <= col[0 +: W];
            end
            reg [QW-1:0] col_o;
            always @* begin col_o = col; if (sh_v) col_o[0 +: W] = sh0; end
            assign qc_col[gc] = col_o;
        end else begin : NSH
            assign qc_col[gc] = col;
        end
    end endgenerate
    // the quad's part of the result queue, with the module's copy of the queue's pointers and count
    (* ram_style="distributed" *) reg [QW-1:0] rqd [0:RQD-1];
    reg  [RQW-1:0] rq_wp, rq_rp; reg [RQW:0] rq_cnt;
    always @(posedge clk) begin
        if (rst_q) begin rq_wp <= '0; rq_rp <= '0; rq_cnt <= '0; end
        else begin
            if (rq_push) rq_wp <= rq_wp + RQW'(1);
            if (bw_q) rq_rp <= rq_rp + RQW'(1);
            rq_cnt <= rq_cnt + (RQW+1)'(rq_push) - (RQW+1)'(bw_q);
        end
        if (rq_push) rqd[rq_wp] <= qc_col[rq_sel];
    end
    wire [QW-1:0] rq_hd = rqd[rq_rp];
    // the divider's result, a lane per v_div of the unit, in the feed's order; complete (idiv_pend) after the feed's
    // last lane, until it is written
    reg  [QW-1:0] idiv_y; reg [FIW-1:0] idv_i; reg idiv_pend;
    wire idv_mine;
    generate if (FL_INT == 4) begin : DD
        assign idv_mine = 1'b1;
    end else begin : DG
        assign idv_mine = (idv_i[FIW-1:2] == (FIW-2)'(G_INT));
    end endgenerate
    always @(posedge clk) begin
        if (rst_q) begin idv_i <= '0; idiv_pend <= 1'b0; end
        else if (v_div) begin
            idv_i <= idv_i + FIW'(1);
            if (idv_i == FIW'(FL_INT - 1)) begin idiv_pend <= 1'b1; if (FL_INT != (1 << FIW)) idv_i <= '0; end
        end else if (bw_idiv) idiv_pend <= 1'b0;
        if (v_div && idv_mine) idiv_y[idv_i[1:0]*W +: W] <= y_div;
    end

    // ================================================================ TEX: coordinate staging, result staging
    // Coordinate staging: micro-op k writes its component of the 4 lanes (raw register: no modifiers on TEX); the
    // first micro-op zeroes the components outside the instruction's coordinate set. TEX2: an even component comes
    // from copy 0 (x2_tc), an odd one from copy 1 (x2_tc2) — one source each.
    reg  [QW-1:0] tstg [0:3];
    always @(posedge clk) if (x2_valid & x2_tex)
        for (int c = 0; c < 4; c++) begin
            if (TEX2 && c[0]) begin if (2'(c) == x2_tc2) tstg[c] <= br; else if (x2_tfirst) tstg[c] <= '0; end
            else begin if (2'(c) == x2_tc) tstg[c] <= ar; else if (x2_tfirst) tstg[c] <= '0; end
        end
    genvar gp;
    generate for (gp = 0; gp < 4; gp = gp + 1) begin : TRQ          // pixel gp
        assign tq_uv[gp*2*W +: W]   = tstg[0][gp*W +: W];
        assign tq_uv[gp*2*W+W +: W] = tstg[1][gp*W +: W];
        assign tq_zw[gp*2*W +: W]   = tstg[2][gp*W +: W];
        assign tq_zw[gp*2*W+W +: W] = tstg[3][gp*W +: W];
    end endgenerate
    // result staging: rows {entry, component} x the quad's 4 pixels. A result for this quad is written over 4 cycles,
    // a component row each (the module's writer; the rows come from the frame's latch of the result). The head entry
    // drains one written component per buffered write: the module's copy of the drain pointer, of the components
    // done, of the entries' write masks and of the entries' "complete" flags.
    function automatic [TQW-1:0] nxt_t(input [TQW-1:0] p); nxt_t = (p == TQW'(TEXQ-1)) ? '0 : p + 1'b1; endfunction
    (* ram_style="distributed" *) reg [QW-1:0] rmem [0:TEXQ*4-1];
    (* ram_style="distributed" *) reg [3:0] twm [0:TEXQ-1];
    reg  t_run; reg [1:0] t_c; reg [TQW-1:0] t_e, rs_rp; reg [3:0] tex_done; reg [TEXQ-1:0] tc_done;
    wire [3:0] tex_rem = twm[rs_rp] & ~tex_done;                    // components of the head still to write
    reg  [1:0] tex_wc;
    always @* begin tex_wc = 2'd0; for (int c = 3; c >= 0; c--) if (tex_rem[c]) tex_wc = 2'(c); end
    wire tex_last = ((tex_rem & (tex_rem - 4'd1)) == 4'd0);
    always @(posedge clk) begin
        if (rst_q) begin t_run <= 1'b0; t_c <= 2'd0; rs_rp <= '0; tex_done <= 4'd0; tc_done <= '0; end
        else begin
            if (tex_res_valid && rx_mine) begin t_run <= 1'b1; t_c <= 2'd0; t_e <= rx_e; end
            else if (t_run) begin t_c <= t_c + 2'd1; if (t_c == 2'd3) t_run <= 1'b0; end
            for (int e = 0; e < TEXQ; e++) begin
                if ((tcs_r && tcs_re == TQW'(e)) || (tcs_n && tcs_ne == TQW'(e))) tc_done[e] <= 1'b1;
                else if (bw_tex && tex_last && rs_rp == TQW'(e)) tc_done[e] <= 1'b0;
            end
            if (bw_tex) begin tex_done <= tex_last ? 4'd0 : (tex_done | (4'd1 << tex_wc)); if (tex_last) rs_rp <= nxt_t(rs_rp); end
        end
        if (tmw_v) twm[tmw_e] <= tmw_wm;
        if (t_run) rmem[{t_e, t_c}] <= tr_wd;
    end
    wire [QW-1:0] tex_y = rmem[{rs_rp, tex_wc}];

    // ================================================================ W: the write port
    // A buffered result takes NEXT cycle's write when no scheduled result is written then (the scheduled ones show a
    // cycle ahead in the module's delay lines and X2 registers: the multiply-add's and a late one-cycle result's entry
    // one stage before the line's end, LDV_MODE 2's likewise, a compare or one-cycle micro-op in X2): the result
    // queue's head first, then the divider's result, then a complete TEX entry's next component. The module decides
    // that from its own copies — the frame makes the same decision for the scoreboard and hands over the write's
    // address and lanes — so the selects of the value fan out inside the module only.
    wire wr_n = (mdl_v[MADD_LAT-2] & (mdl_t[MADD_LAT-2] == 2'd0)) | l2_v[L2-2] | (x2_valid & (x2_cmp | x2_one) & ~x2_lw);
    assign bw_q    = ~wr_n & (rq_cnt != '0);
    assign bw_idiv = ~wr_n & ~bw_q & idiv_pend;
    assign bw_tex  = ~wr_n & ~bw_q & ~idiv_pend & tc_done[rs_rp];
    wire bn_v = bw_q | bw_idiv | bw_tex;
    // The write lands next cycle: its address and lanes (the frame's, or a late one-cycle result's from the delay line)
    // and its value — ONE 4 : 1 select per bit: the result queue's head, the divider's result, the TEX staging's row
    // or the late line — in the module's registers.
    (* keep = "true" *) wire [1:0] w2_s = {bw_tex | lt_n, bw_idiv | lt_n};
    reg  w2_v; reg [GAW-1:0] w2_a; reg [3:0] w2_l; reg [QW-1:0] w2_d;
    always @(posedge clk) begin
        if (rst_q) w2_v <= 1'b0; else w2_v <= bn_v | lt_n;
        w2_a <= lt_n ? {mdl_w[MADD_LAT-2], mdl_a[MADD_LAT-2]} : bn_a;
        w2_l <= lt_n ? mdl_l[MADD_LAT-2] : bn_l;
        case (w2_s)
            2'b00:   w2_d <= rq_hd;
            2'b01:   w2_d <= idiv_y;
            2'b10:   w2_d <= tex_y;
            default: w2_d <= lt_q;
        endcase
    end
    // scheduled results first (they never collide: the write slots were reserved at S), then the buffered one
    reg  madd_gw;
    always @(posedge clk) madd_gw <= ~rst_q & mdl_v[MADD_LAT-2] & (mdl_t[MADD_LAT-2] == 2'd0) & ~mdl_o[MADD_LAT-2];
    wire cmp_gw = cdl_v & ~cdl_setp & ~cdl_late;                    // SET (SETP goes to the predicate; a late one writes later)
    always @* begin
        gpr_we = 1'b0; gpr_wa = '0; gpr_wl = 4'd0; gpr_wd = y_madd;
        if (madd_gw)          begin gpr_we = 1'b1; gpr_wa = {mdl_w[MADD_LAT-1], mdl_a[MADD_LAT-1]}; gpr_wl = mdl_l[MADD_LAT-1]; gpr_wd = y_madd; end
        else if (ldv_gw)      begin gpr_we = 1'b1; gpr_wa = {l2_w[L2-1], l2_a[L2-1]}; gpr_wl = l2_l[L2-1]; gpr_wd = y_ldv; end   // LDV2P
        else if (cmp_gw)      begin gpr_we = 1'b1; gpr_wa = {cdl_w, cdl_a}; gpr_wl = cdl_l; gpr_wd = y_cmp; end
        else if (sdl_v)       begin gpr_we = 1'b1; gpr_wa = {sdl_w, sdl_a}; gpr_wl = sdl_l; gpr_wd = sdl_y; end
        else if (w2_v)        begin gpr_we = 1'b1; gpr_wa = w2_a; gpr_wl = w2_l; gpr_wd = w2_d; end
    end

    wire _unused = &{1'b0, vm, vc, o_idx, o_we2, rg_cap, rg_a, rg_l, out_idx, out_idx2, x2_tc2, qe_i, x2_ll, x2_mode, x2_samp, x2_tlast,
                     x2_setp, x_first, x_last, lt_n};
endmodule
`default_nettype wire
