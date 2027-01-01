// vs_lane4 — four lanes of the vertex core (shader_core_vs2): four vertices. An attachable part: the core has one per
// four lanes of a warp, and every micro-op runs on all of them at once.
//   The frame decides which micro-op issues (hazards, write cycles, the units' availability); the module carries the
//   micro-op through X, X2 and W for its lanes by itself. Nothing the frame sends drives the lanes directly: every
//   signal ends in ONE register of the module — its own reset register, its own copy of the micro-op in X (the read
//   addresses), of the X2 controls (vs_xdec), of the delay lines behind them (the write's address and lanes), of the
//   feed counter, of the collectors' and the result queue's control with the results' meta, and of the write port's
//   decisions — and fans out from there, inside the module. The copies have the frame's inputs, so they hold the
//   frame's values cycle for cycle.
//   Inside, per lane unless said otherwise:
//   - the attribute store (four block RAM banks for the four lanes, {warp, attribute, component}, written for the warp
//     being filled, read in X);
//   - the register file: 3 read copies in block RAM, {warp, reg, comp}, one write port (a copy's memories hold the four
//     lanes together);
//   - the uniforms: a copy per module for LDP (block RAM, both banks, read in X) and a copy per lane for LDPX (read in
//     X2 at the lane's own slot);
//   - X2: the operands with their modifiers, the multiply-add, the compare, the 1-cycle path (MOV MOVI LDP LDV SEL
//     and the integer slot), LDPX's component pick in X3;
//   - the chain accumulators acc1 / acc2 (LUTRAM, per warp);
//   - the output store (block RAM, {warp, slot, comp}; the read is registered);
//   - the quarter-rate feed: the operands captured at a feed's start, the feed counter, the lane offered to the units
//     with their controls (the units attached to this module take them from here), the collectors' slots of the four
//     classes with their shadow, the result queue and the divider's result of these lanes.
//   A kind of unit shared by several lane modules (FL_x > 4): the feed runs group by group; this module is group G_x
//   of the kind, takes that kind's results while the slot count is in its group, and (group 0) has the shadow.
`default_nettype none
module vs_lane4 #(
    parameter int EXP_W = 7,
    parameter int MAN_W = 16,
    parameter int NWARP = 4,
    parameter int NPARAM = 256,
    parameter int NATTR = 16,
    parameter int RQD = 8,                      // result queue entries
    parameter bit ADD3 = 1'b1,
    parameter int FIW = 2,                      // a feed cycle's index
    parameter bit QR_UNI = 1'b1,                // every kind's feed is equally long
    parameter int FL_SFU = 4, FL_SC = 4, FL_CVT = 4, FL_INT = 4,   // the kinds' feed lengths
    parameter int G_SFU = 0, G_SC = 0, G_CVT = 0, G_INT = 0        // this module's group in each kind's feed
)(
    input  wire clk, rst,
    // launch of the next warp slot (its uniform bank); the oldest warp retires
    input  wire                         launch, in_bank,
    input  wire                         retire,
    // attributes of the warp being filled: one vec4 of one lane per write, component c at place (va_lane + c) mod 4
    input  wire                         va_we,
    input  wire [1:0]                   va_lane,
    input  wire [$clog2(NATTR)-1:0]     va_idx,
    input  wire [4*(EXP_W+MAN_W+1)-1:0] va_data,
    // uniform load
    input  wire                         param_we,
    input  wire [$clog2(NPARAM):0]      param_a,                  // {bank, index}
    input  wire [4*(EXP_W+MAN_W+1)-1:0] param_data,
    // S: the micro-op that issues this cycle
    input  wire                         issue,
    input  wire [((NWARP > 1) ? $clog2(NWARP) : 1)-1:0] s_w,
    input  wire [63:0]                  s_ins,
    input  wire [1:0]                   s_rc, s_wc,
    input  wire [2:0]                   s_mk,
    input  wire [3:0]                   s_am,                     // these lanes' active bits
    // a set-compare's result is not zero (the cycle after X2; meaningful for a SETP): the predicate
    output wire [3:0]                   cmp_nz,
    // output store: the registered row {slot, comp} of the oldest warp
    input  wire [6:0]                   out_sel,
    output wire [4*(EXP_W+MAN_W+1)-1:0] out_row,
    // the quarter-rate units: the lane offered this feed cycle with the units' controls, their results
    output wire                         u_sfu_v, u_sc_v, u_cvt_v, u_mul_v, u_div_v,
    output wire [1:0]                   u_sfuop, u_divmode,
    output wire                         u_cos,
    output wire [2:0]                   u_cvtop,
    output wire [FIW-1:0]               u_qi,                     // the feed cycle (its group selects the lane module)
    output wire [EXP_W+MAN_W:0]         ux, ux2,
    input  wire [3:0]                   uov,                      // class c's unit delivers a result
    input  wire [4*(EXP_W+MAN_W+1)-1:0] uy,
    input  wire                         v_div,
    input  wire [EXP_W+MAN_W:0]         y_div,
    // this module's own copies of decisions the frame takes too (what the result queue takes, the buffered write of
    // this cycle and the register it writes), for the frame's simulation check that both decide alike
    output wire                         chk_rq_push,
    output wire [1:0]                   chk_rq_sel,
    output wire                         chk_bw_q, chk_bw_idiv,
    output wire [((NWARP > 1) ? $clog2(NWARP) : 1) + 6:0] chk_gpr_wa
);
    localparam int W = 1 + EXP_W + MAN_W, TW = 4*W, QW = 4*W;       // scalar, vec4, one component of the 4 lanes
    localparam int WW = (NWARP > 1) ? $clog2(NWARP) : 1;
    localparam int PAW = $clog2(NPARAM), NAW = $clog2(NATTR), RQW = $clog2(RQD);
    localparam int GAW = WW + 7;                                    // {warp, reg[4:0], comp[1:0]}
    localparam int MW = GAW + 4;                                    // a result's meta: its register and these lanes
    localparam int ADDSUB_LAT = (MAN_W <= 10 || ADD3) ? 3 : 5, MADD_LAT = 3 + ADDSUB_LAT;   // float_addsub's latency policy
    localparam [W-1:0] ONE1 = (((1 << (EXP_W-1)) - 1) << MAN_W);
    localparam [QW-1:0] ONEL = {4{ONE1}}, ZEROL = '0;
    localparam [2:0] MK_N = 0, MK_P1 = 1, MK_P2 = 2, MK_A1 = 3, MK_A2 = 4, MK_F = 5;
    localparam ADD=3, SUB=4;

    // the module's own reset register: one cycle behind the core's reset input, as the frame's
    reg rst_q = 1'b1;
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

    // ================================================================ the warp slots (the frame's pointers, here)
    reg  [WW-1:0] ap, rp;                                           // the slot being filled, the oldest warp
    reg  [NWARP-1:0] pbank;                                         // each warp's uniform bank
    always @(posedge clk) begin
        if (rst_q) begin ap <= '0; rp <= '0; pbank <= '0; end
        else begin
            if (launch) begin ap <= nxt(ap); pbank[ap] <= in_bank; end
            if (retire) rp <= nxt(rp);
        end
    end
    // ================================================================ S -> X: the module's copy of the micro-op in X
    // (the fields load every cycle — the issue bus is zero in a cycle without an issue — so the issue decision ends in
    // one register here, x_valid, and enables nothing)
    // (keep, here and on the other copies below: the lane modules' copies hold equal values, and synthesis would merge
    // them into one register that drives every module)
    // (x_w addresses every lane's register-file copies: max_fanout lets synthesis replicate it next to its loads)
    (* keep = "true" *) reg x_valid; (* keep = "true", max_fanout = 32 *) reg [WW-1:0] x_w; (* keep = "true" *) reg [63:0] x_ins;
    (* keep = "true" *) reg [1:0] x_rc, x_wc; (* keep = "true" *) reg [2:0] x_mk; reg [3:0] x_am;   // (the lanes' masks differ)
    always @(posedge clk) begin
        if (rst_q) x_valid <= 1'b0; else x_valid <= issue;
        x_w <= s_w; x_ins <= s_ins; x_rc <= s_rc; x_wc <= s_wc; x_mk <= s_mk; x_am <= s_am;
    end
    // ================================================================ X: addresses
    wire [6:0] x_op = x_ins[63:57];
    // copy 2 reads rs2 (MAD, SEL) — or rs1 for ADD / SUB, whose addend then arrives on the c operand without a mux
    wire [1:0] x_k2 = ((x_op == ADD) || (x_op == SUB)) ? 2'd1 : 2'd2;
    wire [GAW-1:0] ra0 = {x_w, f_rs(x_ins, 2'd0), swz_c(f_swz(x_ins, 2'd0), x_rc)};
    wire [GAW-1:0] ra1 = {x_w, f_rs(x_ins, 2'd1), swz_c(f_swz(x_ins, 2'd1), x_rc)};
    wire [GAW-1:0] ra2 = {x_w, f_rs(x_ins, x_k2), swz_c(f_swz(x_ins, x_k2), x_rc)};
    // X2: the module's copy of the control registers
    (* keep = "true" *) wire x2_valid; (* keep = "true" *) wire [WW-1:0] x2_w; (* keep = "true" *) wire [1:0] x2_wc;
    (* keep = "true" *) wire [4:0] x2_rd; (* keep = "true" *) wire [2:0] x2_mk;
    (* keep = "true" *) wire x2_madd, x2_cmp, x2_setp, x2_one, x2_sto, x2_int, x2_sel, x2_ldp, x2_ldv, x2_movi, x2_sub, x2_ldpx;
    (* keep = "true" *) wire [PAW-1:0] x2_pidx;
    (* keep = "true" *) wire x2_qr, x2_sfu, x2_sc, x2_cvt, x2_imul, x2_idiv, x2_cos;
    (* keep = "true" *) wire [1:0] x2_cmpop, x2_m0, x2_m1, x2_m2, x2_sc_c, x2_madm, x2_sfuop, x2_divmode, x2_tgt;
    (* keep = "true" *) wire [2:0] x2_intop, x2_cvtop, x2_cc; (* keep = "true" *) wire [W-1:0] x2_imm;
    (* keep = "true" *) wire [4:0] x2_slot;
    vs_xdec #(.EXP_W(EXP_W), .MAN_W(MAN_W), .NWARP(NWARP), .NPARAM(NPARAM)) u_xd (
        .clk, .rst(rst_q), .x_valid, .x_w, .x_ins, .x_rc, .x_wc, .x_mk,
        .x2_valid, .x2_w, .x2_wc, .x2_rd, .x2_mk, .x2_madd, .x2_cmp, .x2_setp, .x2_one, .x2_sto, .x2_int, .x2_sel, .x2_ldp, .x2_ldv,
        .x2_movi, .x2_sub, .x2_ldpx, .x2_pidx, .x2_qr, .x2_sfu, .x2_sc, .x2_cvt, .x2_imul, .x2_idiv,
        .x2_cmpop, .x2_m0, .x2_m1, .x2_m2, .x2_sc_c, .x2_madm, .x2_sfuop, .x2_divmode, .x2_tgt, .x2_intop, .x2_cvtop,
        .x2_cos, .x2_imm, .x2_cc, .x2_slot);
    reg  [3:0] x2_am;
    // the uniform load, registered in the module: it writes every copy of the uniforms here, a cycle after the port
    (* keep = "true" *) reg pw_v = 1'b0; (* keep = "true" *) reg [PAW:0] pw_a; (* keep = "true" *) reg [TW-1:0] pw_d;
    always @(posedge clk) begin pw_v <= param_we; pw_a <= param_a; pw_d <= param_data; end
    // the uniforms for LDP: the module's copy (both banks), read in X at the micro-op's index in its warp's bank
    (* ram_style="block" *) reg [TW-1:0] params [0:2*NPARAM-1];
    reg  [TW-1:0] x2_pq;
    always @(posedge clk) if (pw_v) params[pw_a] <= pw_d;
    always @(posedge clk) begin
        x2_am <= x_am;
        x2_pq <= params[{pbank[x_w], x_ins[PAW-1:0]}];
    end
    wire [W-1:0] pq_c = x2_pq[x2_sc_c*W +: W];

    // ================================================================ attribute store
    // four block RAM banks of scalars at {warp, attribute, component}: component c of lane l is in bank (l + c) mod 4, so
    // the four components of a write (one lane) and the four lanes of a read (one component) both touch every bank once.
    // A write comes with its components already turned to their banks (bank b's at [b*W +: W]) and is registered here
    // with the slot being filled (ap); it reaches the RAMs a cycle after the port, long before the first read of a warp
    // launched right behind it. Read in X at {the micro-op's warp, LDV index, the swizzled component}; X2 turns the
    // banks back to the lanes.
    reg          vq_v = 1'b0; (* keep = "true" *) reg [WW-1:0] vq_w; (* keep = "true" *) reg [1:0] vq_l;
    (* keep = "true" *) reg [NAW-1:0] vq_i; (* keep = "true" *) reg [TW-1:0] vq_d;
    always @(posedge clk) begin vq_v <= va_we; vq_w <= ap; vq_l <= va_lane; vq_i <= va_idx; vq_d <= va_data; end
    wire [TW-1:0] aq;                                               // the banks' words (X2)
    genvar gl, gk;
    generate for (gl = 0; gl < 4; gl = gl + 1) begin : AB
        (* ram_style="block" *) reg [W-1:0] am [0:NWARP*NATTR*4-1];
        reg [W-1:0] q;
        wire [1:0] wc = 2'(gl) - vq_l;                              // the component of lane vq_l this bank holds
        always @(posedge clk) begin
            if (vq_v) am[{vq_w, vq_i, wc}] <= vq_d[gl*W +: W];
            q <= am[{x_w, x_ins[NAW-1:0], ra0[1:0]}];
        end
        assign aq[gl*W +: W] = q;
    end endgenerate

    // ================================================================ register file: 3 copies of the 4 lanes, block RAM
    // a copy = two memories at {warp, reg, comp} with a write enable per byte (a scalar is three bytes): the wide one holds
    // lanes 0 and 1 and lane 3's low two bytes (eight bytes: a 36 Kb block's full width), the narrow one lane 2 and lane
    // 3's third byte (four: an 18 Kb block's). The lanes of a copy share the read address, so the split is wiring only.
    localparam int BW = (W + 2) / 3;                // a byte (8 bits at a 24-bit scalar)
    wire [QW-1:0] ar, br, cr;                       // X2 operands (register copies 0, 1, 2)
    reg         gpr_we; reg [GAW-1:0] gpr_wa; reg [3:0] gpr_wl; reg [QW-1:0] gpr_wd;
    wire [4*BW*3-1:0] gpr_d = {(3*BW)'(gpr_wd[3*W +: W]), (3*BW)'(gpr_wd[2*W +: W]), (3*BW)'(gpr_wd[W +: W]), (3*BW)'(gpr_wd[0 +: W])};
    generate for (gk = 0; gk < 3; gk = gk + 1) begin : GPRC
        (* ram_style="block" *) reg [8*BW-1:0] mw [0:NWARP*128-1];
        (* ram_style="block" *) reg [4*BW-1:0] mn [0:NWARP*128-1];
        reg  [8*BW-1:0] qw; reg [4*BW-1:0] qn;
        wire [GAW-1:0] a = (gk == 0) ? ra0 : (gk == 1) ? ra1 : ra2;
        wire [8*BW-1:0] dw = {gpr_d[9*BW +: 2*BW], gpr_d[0 +: 6*BW]};
        wire [4*BW-1:0] dn = {gpr_d[11*BW +: BW], gpr_d[6*BW +: 3*BW]};
        wire [7:0] wew = {{2{gpr_we & gpr_wl[3]}}, {3{gpr_we & gpr_wl[1]}}, {3{gpr_we & gpr_wl[0]}}};
        wire [3:0] wen = {gpr_we & gpr_wl[3], {3{gpr_we & gpr_wl[2]}}};
        always @(posedge clk) begin
            for (int b = 0; b < 8; b++) if (wew[b]) mw[gpr_wa][b*BW +: BW] <= dw[b*BW +: BW];
            qw <= mw[a];
        end
        always @(posedge clk) begin
            for (int b = 0; b < 4; b++) if (wen[b]) mn[gpr_wa][b*BW +: BW] <= dn[b*BW +: BW];
            qn <= mn[a];
        end
        wire [QW-1:0] rq = {W'({qn[3*BW +: BW], qw[6*BW +: 2*BW]}), W'(qn[0 +: 3*BW]), W'(qw[3*BW +: 3*BW]), W'(qw[0 +: 3*BW])};
    end endgenerate
    assign ar = GPRC[0].rq; assign br = GPRC[1].rq; assign cr = GPRC[2].rq;
    // LDPX: per lane a copy of the uniform store (both banks), read in X2 at the lane's slot = the immediate + the low
    // bits of its index register (copy 1 = rs1) in the warp's bank; pxq valid in X3
    wire [4*TW-1:0] pxq;
    generate for (gl = 0; gl < 4; gl = gl + 1) begin : PL
        (* ram_style="block" *) reg [TW-1:0] pm [0:2*NPARAM-1];
        reg [TW-1:0] q;
        wire [PAW-1:0] slot = x2_pidx + br[gl*W +: PAW];
        always @(posedge clk) begin
            if (pw_v) pm[pw_a] <= pw_d;
            q <= pm[{pbank[x2_w], slot}];
        end
        assign pxq[gl*TW +: TW] = q;
    end endgenerate
`ifndef SYNTHESIS
    // simulation view: scalar register a = {warp, reg, comp} of lane l
    function automatic [W-1:0] gpr_peek(input int l, input int a);
        case (l)
            0: gpr_peek = W'(GPRC[0].mw[a][0 +: 3*BW]);   1: gpr_peek = W'(GPRC[0].mw[a][3*BW +: 3*BW]);
            2: gpr_peek = W'(GPRC[0].mn[a][0 +: 3*BW]);
            default: gpr_peek = W'({GPRC[0].mn[a][3*BW +: BW], GPRC[0].mw[a][6*BW +: 2*BW]});
        endcase
    endfunction
`endif

    // ================================================================ X2: operands, the lanes' units
    wire [QW-1:0] a_m = applymod(ar, x2_m0);
    wire [QW-1:0] b_m = applymod(br, x2_m1);
    wire [QW-1:0] c_m = applymod(cr, x2_m2);
    reg  [QW-1:0] at_c;                                             // the attribute component of every lane
    always @* for (int l = 0; l < 4; l++)
        case (x2_sc_c)                                              // lane l's: bank l + the component
            2'd0:    at_c[l*W +: W] = aq[l*W +: W];
            2'd1:    at_c[l*W +: W] = aq[((l + 1) % 4)*W +: W];
            2'd2:    at_c[l*W +: W] = aq[((l + 2) % 4)*W +: W];
            default: at_c[l*W +: W] = aq[((l + 3) % 4)*W +: W];
        endcase
    // the 2-cycle path (LDPX): X3 picks the swizzled component of every lane's gathered vec4 (addressed in X2); the
    // result is written in W the cycle after
    reg x3_v; reg [WW-1:0] x3_w; reg [6:0] x3_a; reg [3:0] x3_l; reg [1:0] x3_c;
    reg xdl_v; reg [WW-1:0] xdl_w; reg [6:0] xdl_a; reg [3:0] xdl_l;
    always @(posedge clk) begin
        if (rst_q) begin x3_v <= 1'b0; xdl_v <= 1'b0; end
        else begin x3_v <= x2_valid & x2_ldpx; xdl_v <= x3_v; end
        x3_w <= x2_w; x3_a <= {x2_rd, x2_wc}; x3_l <= x2_am; x3_c <= x2_sc_c;
        xdl_w <= x3_w; xdl_a <= x3_a; xdl_l <= x3_l;
    end
    // the delay lines X2 -> W (the module's copies): madd (MADD_LAT, with the target: register / acc1 / acc2), cmp
    // (1), the 1-cycle path (1)
    (* keep = "true" *) reg [MADD_LAT-1:0] mdl_v; (* keep = "true" *) reg [WW-1:0] mdl_w [0:MADD_LAT-1];
    (* keep = "true" *) reg [6:0] mdl_a [0:MADD_LAT-1]; reg [3:0] mdl_l [0:MADD_LAT-1]; (* keep = "true" *) reg [1:0] mdl_t [0:MADD_LAT-1];
    reg cdl_v; reg [WW-1:0] cdl_w; reg [6:0] cdl_a; reg [3:0] cdl_l;
    reg sdl_v; reg [WW-1:0] sdl_w; reg [6:0] sdl_a; reg [3:0] sdl_l;
    always @(posedge clk) begin
        if (rst_q) begin mdl_v <= '0; cdl_v <= 1'b0; sdl_v <= 1'b0; end
        else begin
            mdl_v <= {mdl_v[MADD_LAT-2:0], x2_valid & x2_madd};
            cdl_v <= x2_valid & (x2_cmp | x2_setp);
            sdl_v <= x2_valid & x2_one;
        end
        for (int i = MADD_LAT-1; i > 0; i--) begin mdl_w[i] <= mdl_w[i-1]; mdl_a[i] <= mdl_a[i-1]; mdl_l[i] <= mdl_l[i-1]; mdl_t[i] <= mdl_t[i-1]; end
        mdl_w[0] <= x2_w; mdl_a[0] <= {x2_rd, x2_wc}; mdl_l[0] <= x2_am; mdl_t[0] <= x2_tgt;
        cdl_w <= x2_w; cdl_a <= {x2_rd, x2_wc}; cdl_l <= x2_am;
        sdl_w <= x2_w; sdl_a <= {x2_rd, x2_wc}; sdl_l <= x2_am;
    end
    // chain accumulators per warp in LUTRAM (read in X for the X2 operand network, written at a chain step's landing)
    (* ram_style="distributed" *) reg [QW-1:0] acc1 [0:NWARP-1];
    (* ram_style="distributed" *) reg [QW-1:0] acc2 [0:NWARP-1];
    reg  [QW-1:0] acc1_x, acc2_x;
    wire [QW-1:0] y_madd;
    wire acc1_land = mdl_v[MADD_LAT-1] & (mdl_t[MADD_LAT-1] == 2'd1);
    wire acc2_land = mdl_v[MADD_LAT-1] & (mdl_t[MADD_LAT-1] == 2'd2);
    always @(posedge clk) begin
        acc1_x <= acc1[x_w]; acc2_x <= acc2[x_w];
        if (acc1_land) acc1[mdl_w[MADD_LAT-1]] <= y_madd;
        if (acc2_land) acc2[mdl_w[MADD_LAT-1]] <= y_madd;
    end
    // madd operands: ADD a*1+b, SUB a*1-b (b read through copy 2: it is the c operand), MUL a*b+0, MAD a*b+c; chain
    // steps: products with ZERO / an accumulator as the addend, the DP final acc1*1 + acc2
    reg  [QW-1:0] ma, mb, mc;
    always @* begin
        ma = a_m; mb = b_m; mc = c_m;
        case (x2_mk)
            MK_P1, MK_P2: mc = ZEROL;
            MK_A1: mc = acc1_x;
            MK_A2: mc = acc2_x;
            MK_F:  begin ma = acc1_x; mb = ONEL; mc = acc2_x; end
            default:
                case (x2_madm)
                    2'd1: begin mb = ONEL; end
                    2'd3: begin mc = ZEROL; end
                    default: ;
                endcase
        endcase
    end
    wire [3:0] vm, vc;
    wire [QW-1:0] y_cmp;
    wire [2:0] cmp_op = (x2_cmpop == 2'd2) ? x2_cc : {1'b0, x2_cmpop};   // float_cmp: 0 MIN 1 MAX 2 SLT 3 SGE 4 SEQ 5 SNE
    generate for (gl = 0; gl < 4; gl = gl + 1) begin : LANE
        float_madd #(.EXP_W(EXP_W), .MAN_W(MAN_W), .ADD_TP(ADD3)) u_madd (.clk, .rst(rst_q), .in_valid(x2_valid & x2_madd), .sub(x2_sub & (x2_mk == MK_N)),
            .a(ma[gl*W +: W]), .b(mb[gl*W +: W]), .c(mc[gl*W +: W]), .out_valid(vm[gl]), .result(y_madd[gl*W +: W]), .prod_o());
        float_cmp #(EXP_W, MAN_W) u_cmp (.clk, .rst(rst_q), .in_valid(x2_valid & (x2_cmp | x2_setp)), .op(cmp_op),
            .a(a_m[gl*W +: W]), .b(b_m[gl*W +: W]), .out_valid(vc[gl]), .result(y_cmp[gl*W +: W]));
        assign cmp_nz[gl] = y_cmp[gl*W + MAN_W];                    // a SETP's result is 1.0 or 0: one exponent bit of 1.0 tells
    end endgenerate
    reg [QW-1:0] one_y;                                             // the 1-cycle path
    always @* begin
        one_y = a_m;                                                // MOV
        if (x2_movi) one_y = {4{x2_imm}};
        else if (x2_ldp) one_y = {4{pq_c}};
        else if (x2_ldv) one_y = at_c;
        else if (x2_sel) one_y = selv(ar, br, cr);
        else if (x2_int) one_y = int_alu(ar, br, x2_intop);
    end
    // the 1-cycle result; the 2-cycle path (LDPX): X3 picks the swizzled component of every lane's gathered vec4
    reg  [QW-1:0] sdl_y, xdl_y, x3_y;
    always @* for (int l = 0; l < 4; l++) x3_y[l*W +: W] = pxq[l*TW + x3_c*W +: W];
    always @(posedge clk) begin sdl_y <= one_y; xdl_y <= x3_y; end

    // ================================================================ output store
    // STO / STV: one block RAM per lane, {warp, slot[4:0], comp[1:0]}; a micro-op writes the active lanes; the
    // oldest warp's row is registered (valid the cycle after the read address)
    generate for (gl = 0; gl < 4; gl = gl + 1) begin : OL
        (* ram_style="block" *) reg [W-1:0] om [0:NWARP*128-1];
        reg [W-1:0] oq;
        always @(posedge clk) begin
            if (x2_valid && x2_sto && x2_am[gl]) om[{x2_w, x2_slot, x2_wc}] <= a_m[gl*W +: W];
            oq <= om[{rp, out_sel}];
        end
        assign out_row[gl*W +: W] = oq;
    end endgenerate

    // ================================================================ quarter-rate: the feed, collectors, results
    // X2 captures the operands at a feed's start; feed cycle i offers lane i[1:0] (the module's copy of the feed
    // counter; with a kind's units shared, the cycle's group selects the lane module in the frame).
    wire qr_start = x2_valid & x2_qr;
    wire [MW-1:0] x2_meta = {x2_w, x2_rd, x2_wc, x2_am};
    reg  qr_run; reg [FIW-1:0] qr_i, qr_flr; reg [4:0] qr_cls; reg [1:0] qr_sfuop; reg qr_cos;
    reg  [2:0] qr_cvtop; reg [1:0] qr_divmode;
    reg  [QW-1:0] qr_x, qr_x2;
    wire [FIW-1:0] qr_fl = QR_UNI ? FIW'(FL_SFU - 1) : qr_flr;
    always @(posedge clk) begin
        if (rst_q) begin qr_run <= 1'b0; qr_i <= '0; end
        else if (qr_start) begin qr_run <= 1'b1; qr_i <= '0; end
        else if (qr_run) begin qr_i <= qr_i + FIW'(1); if (qr_i == qr_fl) qr_run <= 1'b0; end
        if (qr_start) begin
            qr_x <= (x2_imul | x2_idiv) ? ar : a_m;               // integers: raw registers
            qr_x2 <= br;
            qr_cls <= {x2_idiv, x2_imul, x2_cvt, x2_sc, x2_sfu}; qr_sfuop <= x2_sfuop; qr_cos <= x2_cos;
            qr_cvtop <= x2_cvtop; qr_divmode <= x2_divmode;
            qr_flr <= FIW'(x2_sfu ? FL_SFU - 1 : x2_sc ? FL_SC - 1 : x2_cvt ? FL_CVT - 1 : FL_INT - 1);
        end
    end
    assign u_sfu_v   = qr_run & qr_cls[0];
    assign u_sc_v    = qr_run & qr_cls[1];
    assign u_cvt_v   = qr_run & qr_cls[2];
    assign u_mul_v   = qr_run & qr_cls[3];
    assign u_div_v   = qr_run & qr_cls[4];
    assign u_sfuop   = qr_sfuop;
    assign u_cos     = qr_cos;
    assign u_cvtop   = qr_cvtop;
    assign u_divmode = qr_divmode;
    assign u_qi      = qr_i;
    assign ux  = qr_x [qr_i[1:0]*W +: W];
    assign ux2 = qr_x2[qr_i[1:0]*W +: W];
    // collectors: class c's result of feed cycle i lands in slot i[1:0] of the lane modules of the cycle's group;
    // slot 0 of the first group has a shadow (a collector still waiting to be taken when its next results begin); one
    // class per cycle is taken, with its micro-op's meta (queued at the feed start), into the result queue, a waiting
    // class first. The module keeps the whole of that control itself, from its units' valids alone: the frame's copy
    // makes the same decisions.
    function automatic int k_fl(input int c); k_fl = (c == 0) ? FL_SFU : (c == 1) ? FL_SC : (c == 2) ? FL_CVT : FL_INT; endfunction
    function automatic int k_g (input int c); k_g  = (c == 0) ? G_SFU  : (c == 1) ? G_SC  : (c == 2) ? G_CVT  : G_INT;  endfunction
    wire [3:0] qc_start = qr_start ? {x2_imul, x2_cvt, x2_sc, x2_sfu} : 4'd0;
    wire [QW-1:0] qc_col [0:3]; wire [MW-1:0] qc_m [0:3];
    wire [3:0] qc_full, qc_wait; reg [3:0] qc_take; reg [1:0] rq_sel; reg rq_push;
    wire bw_q, bw_idiv;                                             // a buffered result is written this cycle (W)
    assign chk_rq_push = rq_push; assign chk_rq_sel = rq_sel;
    assign chk_bw_q = bw_q; assign chk_bw_idiv = bw_idiv; assign chk_gpr_wa = gpr_wa;
    always @* begin
        rq_push = |qc_full; rq_sel = 2'd0; qc_take = 4'd0;
        for (int c = 3; c >= 0; c--) if (qc_full[c]) rq_sel = 2'(c);
        for (int c = 3; c >= 0; c--) if (qc_full[c] && qc_wait[c]) rq_sel = 2'(c);
        qc_take[rq_sel] = rq_push;
    end
    genvar gc;
    generate for (gc = 0; gc < 4; gc = gc + 1) begin : QC
        localparam int FLC = k_fl(gc);
        reg [FIW-1:0] cnt; reg full, waitq; reg [QW-1:0] col;
        reg [MW-1:0] mq [0:1]; reg mq_wp, mq_rp;                    // meta of the ops fed, in order
        always @(posedge clk) begin
            if (rst_q) begin cnt <= '0; full <= 1'b0; waitq <= 1'b0; mq_wp <= 1'b0; mq_rp <= 1'b0; end
            else begin
                if (qc_start[gc]) mq_wp <= ~mq_wp;
                if (uov[gc]) begin
                    cnt <= cnt + FIW'(1);
                    if (cnt == FIW'(FLC - 1)) begin full <= 1'b1; if (FLC != (1 << FIW)) cnt <= '0; end
                end
                waitq <= full & ~qc_take[gc];
                if (qc_take[gc]) begin full <= 1'b0; mq_rp <= ~mq_rp; end
            end
            if (qc_start[gc]) mq[mq_wp] <= x2_meta;
        end
        assign qc_full[gc] = full; assign qc_wait[gc] = waitq; assign qc_m[gc] = mq[mq_rp];
        wire mine;                                                  // the count is in this module's group
        if (FLC == 4) begin : D
            assign mine = 1'b1;
        end else begin : G
            assign mine = (cnt[FIW-1:2] == (FIW-2)'(k_g(gc)));
        end
        always @(posedge clk) if (uov[gc] && mine) col[cnt[1:0]*W +: W] <= uy[gc*W +: W];
        if (k_g(gc) == 0) begin : SH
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
    // the result queue of these lanes: the results and their meta, with the module's own pointers and count
    (* ram_style="distributed" *) reg [QW-1:0] rqd [0:RQD-1];
    (* ram_style="distributed" *) reg [MW-1:0] rqm [0:RQD-1];
    reg  [RQW-1:0] rq_wp, rq_rp; reg [RQW:0] rq_cnt;
    always @(posedge clk) begin
        if (rst_q) begin rq_wp <= '0; rq_rp <= '0; rq_cnt <= '0; end
        else begin
            if (rq_push) rq_wp <= rq_wp + RQW'(1);
            if (bw_q) rq_rp <= rq_rp + RQW'(1);
            rq_cnt <= rq_cnt + (RQW+1)'(rq_push) - (RQW+1)'(bw_q);
        end
        if (rq_push) begin rqd[rq_wp] <= qc_col[rq_sel]; rqm[rq_wp] <= qc_m[rq_sel]; end
    end
    wire [QW-1:0] rq_hd = rqd[rq_rp];
    wire [MW-1:0] rq_hm = rqm[rq_rp];
    // the divider's result, a lane per v_div of the unit, in the feed's order; complete (idiv_pend) after the feed's
    // last lane, until it is written
    reg  [QW-1:0] idiv_y; reg [MW-1:0] idiv_m; reg [FIW-1:0] idv_i; reg idiv_pend;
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
        if (x2_valid & x2_idiv) idiv_m <= x2_meta;
        if (v_div && idv_mine) idiv_y[idv_i[1:0]*W +: W] <= y_div;
    end

    // ================================================================ W: the write port
    // scheduled results first (they never collide: the write slots were reserved at S), then one buffered result: the
    // result queue's head, then the divider's. madd_gw / cmp_gw: registers set a stage ahead.
    reg madd_gw, cmp_gw;
    always @(posedge clk) begin
        if (rst_q) begin madd_gw <= 1'b0; cmp_gw <= 1'b0; end
        else begin madd_gw <= mdl_v[MADD_LAT-2] & (mdl_t[MADD_LAT-2] == 2'd0); cmp_gw <= x2_valid & x2_cmp; end
    end
    wire sched_w = madd_gw | cmp_gw | sdl_v | xdl_v;
    assign bw_q    = ~sched_w & (rq_cnt != '0);
    assign bw_idiv = ~sched_w & ~bw_q & idiv_pend;
    always @* begin
        gpr_we = 1'b0; gpr_wa = '0; gpr_wl = 4'd0; gpr_wd = y_madd;
        if (madd_gw)          begin gpr_we = 1'b1; gpr_wa = {mdl_w[MADD_LAT-1], mdl_a[MADD_LAT-1]}; gpr_wl = mdl_l[MADD_LAT-1]; gpr_wd = y_madd; end
        else if (cmp_gw)      begin gpr_we = 1'b1; gpr_wa = {cdl_w, cdl_a}; gpr_wl = cdl_l; gpr_wd = y_cmp; end
        else if (sdl_v)       begin gpr_we = 1'b1; gpr_wa = {sdl_w, sdl_a}; gpr_wl = sdl_l; gpr_wd = sdl_y; end
        else if (xdl_v)       begin gpr_we = 1'b1; gpr_wa = {xdl_w, xdl_a}; gpr_wl = xdl_l; gpr_wd = xdl_y; end
        else if (bw_q)        begin gpr_we = 1'b1; {gpr_wa, gpr_wl} = rq_hm; gpr_wd = rq_hd; end
        else if (bw_idiv)     begin gpr_we = 1'b1; {gpr_wa, gpr_wl} = idiv_m; gpr_wd = idiv_y; end
    end

    wire _unused = &{1'b0, vm, vc, cdl_v, x2_setp};
endmodule
`default_nettype wire
