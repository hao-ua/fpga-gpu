// fsc_x2 — the fragment core's X2 stage and what follows a micro-op from there to its write, the frame's copy (a part
// of shader_core_fs2's frame; the lanes of a write and its value travel in the lane modules' own copies): the X -> X2
// pre-decode (fs_xdec), the X2 lane mask, the delay lines of the multiply-add (with its target), of LDV_MODE 2's
// second adder and of the compare, the landings that ready the accumulators, the scoreboard clear of a scheduled
// result one cycle before its write, and LDV_MODE 1's ring of waiting second steps (with the hold of multiply-add
// issues and the start of the oldest).
//   Protocols. x_*: the micro-op in X (registers, fsc_issue). x2_*: the X2 controls, registers. cdl_*: the compare
//   one cycle after X2 (strobe). acc1_land / acc2_land / ldv_land with acc_land_w, ldv_land_c: strobes one stage
//   before the landing. ec_*: the scheduled scoreboard clear, strobe + {warp, register}, combinational from the delay
//   lines. fire_n (with fire_w; rg_r, rg_a, rg_l the ring's pointers; au_m the started step's meta a cycle later):
//   strobe, combinational from wb_busy and the micro-op in X. mblk: level. wb_busy: levels (fsc_issue).
//   chk_*: simulation checks only (the buffered write decided this cycle, the output latch).
`default_nettype none
module fsc_x2 import fsc_pkg::*; #(
    parameter int EXP_W = 7,
    parameter int MAN_W = 16,
    parameter int NL = 16,
    parameter int NWARP = 4, WW = 2,            // warps; a warp index
    parameter bit XSFU = 1'b1,
    parameter bit XCLAMP = 1'b0,
    parameter int WR_LATE = 1,
    parameter int LDV_MODE = 0, LDV_TH = 4, LDV_WT = 12,
    parameter int MADD_LAT = 6, ADDSUB_LAT = 3,
    parameter int ADEP = 16, AAW = 4            // acc1 entries (LDV_MODE 1: the warps' and the ring's)
)(
    input  wire clk, rst,
    input  wire        x_valid,
    input  wire [WW-1:0] x_w,
    input  wire [63:0] x_ins,
    input  wire [1:0]  x_rc, x_wc,
    input  wire [2:0]  x_mk,
    input  wire        x_two,
    input  wire [1:0]  x_c2,
    input  wire        x_first, x_last,
    input  wire        x_late,
    input  wire [NL-1:0] x_am,
    input  wire [WBW-1:0] wb_busy,
    output wire        x2_valid,
    output wire [WW-1:0] x2_w,
    output wire [1:0]  x2_wc,
    output wire [4:0]  x2_rd,
    output reg  [NL-1:0] x2_am,
    output wire        x2_qr, x2_sfu, x2_sc, x2_cvt, x2_imul, x2_idiv,
    output wire        x2_tex, x2_tlast,
    output wire [1:0]  x2_mode,
    output wire [3:0]  x2_samp,
    output reg         cdl_v, cdl_setp,
    output reg  [WW-1:0] cdl_w,
    output wire        acc1_land, acc2_land, ldv_land,
    output wire [WW-1:0] acc_land_w,
    output wire [1:0]  ldv_land_c,
    output reg         ec_v,
    output reg  [WW-1:0] ec_w,
    output reg  [6:0]  ec_a,
    output wire        fire_n,
    output wire [WW-1:0] fire_w,
    output reg  [AAW-1:0] rg_a, rg_l, rg_r,
    output reg  [WW+7+NL-1:0] au_m,
    output reg         mblk,
    input  wire        chk_bn_v,
    input  wire        chk_ol_v,
    input  wire [WW-1:0] chk_ol_w
);
    localparam int MW = WW + 7 + NL;                                // result meta {warp, scalar address, lanes}
    localparam bit LDVR = (LDV_MODE == 1), LDV2P = (LDV_MODE == 2);   // the ring / the second adder
    (* keep = "true" *) reg rst_d = 1'b1;                              // this part's own reset register
    always @(posedge clk) rst_d <= rst;
    // the micro-op in X2: the frame's copy of the controls it reads itself (fs_xdec u_xd)
    wire [2:0] x2_mk; wire x2_ll;
    wire x2_madd, x2_cmp, x2_setp, x2_one, x2_sto, x2_stoz, x2_ldv;
    wire x2_late;                                   // WR_LATE: the micro-op's result is written in the late cycle
    wire [1:0] x2_tgt;
    wire x2_tfirst;
    function automatic [AAW-1:0] nxt_r(input [AAW-1:0] p); nxt_r = (p == AAW'(ADEP-1)) ? AAW'(NWARP) : p + 1'b1; endfunction
    // LDV1, the second steps: rg_a = the ring entry the next first step in X2 takes (the write's meta stored there, D2
    // beside it in the lane modules), rg_l = the entry the next first result lands in, rg_r = the oldest waiting one,
    // rg_lq = results landed and not yet started. fire_n: the oldest starts next cycle (au_r: it is at the lanes'
    // inputs, its meta in au_m, D2 and the first result in the lane modules' X2 registers, lambda2 on the built-in
    // read). mblk: no multiply-add micro-op issues.
    reg  au_r;
    reg  [4:0] rg_lq; reg [3:0] rg_wait;
    (* ram_style="distributed" *) reg [MW-1:0]  rmeta [0:ADEP-1];
    // ================================================================ X: pre-decode
    // (the register file's, the uniforms' and the triangle store's addresses are formed in the lane modules, from their
    // own copies of the micro-op in X: copy 1 reads rs1 — or, for a two-component micro-op, the second component of rs0;
    // copy 2 reads rs2 (MAD, SEL) — or rs1 for ADD / SUB, whose addend then arrives on the c operand without a mux)
    wire [6:0] x_op = f_op(x_ins);
    // LDV1: the oldest waiting second step starts next cycle when the micro-op now in X will not use the multiply-add
    // lanes, the accumulator read or the built-in read in X2 (no multiply-add class, no LDV of any kind; a bubble
    // counts) and the write slot MADD_LAT cycles after that is free. It takes the X -> X2 registers a multiply-add
    // step reads: the accumulator (its first result), the built-in row (lambda2 = row 3's odd half).
    wire x_lbusy = x_valid & (is_madd(x_op) | (x_op == DP3) | (x_op == DP4) | (x_op == LDV));
    assign fire_n = LDVR & ~rst_d & (rg_lq != 5'd0) & ~x_lbusy & ~wb_busy[MADD_LAT+1];
    assign fire_w = rmeta[rg_r][MW-1 -: WW];                         // ... and reads lambda2 of its warp
    // the frame's copy of the X2 controls (what its delay lines, queues and TEX control read; the lane modules have
    // their own)
    fs_xdec #(.EXP_W(EXP_W), .MAN_W(MAN_W), .NWARP(NWARP), .XSFU(XSFU), .XCLAMP(XCLAMP), .WR_LATE(WR_LATE)) u_xd (
        .clk, .rst(rst_d), .x_valid, .x_w, .x_ins, .x_rc, .x_wc, .x_mk, .x_two, .x_c2, .x_first, .x_last, .x_late,
        .fire_n, .fire_w,
        .x2_valid, .x2_w, .x2_wc, .x2_rd, .x2_mk, .x2_ll, .x2_madd, .x2_cmp, .x2_setp, .x2_one, .x2_sto, .x2_stoz,
        .x2_int(), .x2_sel(), .x2_ldp(), .x2_ldv, .x2_movi(), .x2_sub(), .x2_ddx(), .x2_ddy(),
        .x2_qr, .x2_sfu, .x2_sc, .x2_cvt, .x2_imul, .x2_idiv, .x2_late, .x2_sfum(), .x2_sqrt(),
        .x2_cmpop(), .x2_m0(), .x2_m1(), .x2_m2(), .x2_sc_c(), .x2_madm(), .x2_sfuop(), .x2_divmode(), .x2_tgt,
        .x2_intop(), .x2_cvtop(), .x2_cos(), .x2_imm(), .x2_cc(), .x2_tex, .x2_tfirst, .x2_tlast,
        .x2_tc(), .x2_tc2(), .x2_mode, .x2_samp, .x2_va(), .x2_vh(), .x2_vk());
    always @(posedge clk) x2_am <= x_am;
    // synthesis translate_off
    always @(posedge clk) if (!rst_d && x2_valid && (x2_sto || x2_stoz) && chk_ol_v && (x2_w == chk_ol_w))
        $fatal(1, "shader_core_fs2: STO into the output store being read (warp %0d)", x2_w);
    // synthesis translate_on
    // delay lines X2 -> W, the frame's copy (who writes which register when: the scoreboard's clears, the
    // accumulators' readiness, the predicate; the lanes of a write and its value travel in the lane modules' copies):
    // madd (MADD_LAT, with the target, x2_tgt), cmp (1)
    (* shreg_extract = "no" *) reg [MADD_LAT-1:0] mdl_v;   // flops (its stages feed the landing / readiness logic)
    reg [WW-1:0] mdl_w [0:MADD_LAT-1]; reg [6:0] mdl_a [0:MADD_LAT-1]; reg [1:0] mdl_t [0:MADD_LAT-1];
    // WR_LATE: a one-cycle micro-op that took the late write cycle travels the multiply-add's delay line as a register
    // write (target 0) marked mdl_o: its scoreboard clear and its write cycle are the multiply-add's, its value comes
    // from the lane modules' late line instead of the lanes. (No LDV second step starts beside it: that step's write
    // cycle would be the same one.)
    wire x2_lw = x2_late & (x2_one | x2_cmp);
    reg  mdl_o [0:MADD_LAT-1];
    always @(posedge clk) begin
        if (rst_d) begin mdl_v <= '0; cdl_v <= 1'b0; end
        else begin
            mdl_v <= {mdl_v[MADD_LAT-2:0], (x2_valid & (x2_madd | x2_lw)) | au_r};
            cdl_v <= x2_valid & (x2_cmp | x2_setp);
        end
        for (int i = MADD_LAT-1; i > 0; i--) begin mdl_w[i] <= mdl_w[i-1]; mdl_a[i] <= mdl_a[i-1]; mdl_t[i] <= mdl_t[i-1]; mdl_o[i] <= mdl_o[i-1]; end
        mdl_w[0] <= x2_w; mdl_a[0] <= {x2_rd, x2_wc}; mdl_t[0] <= x2_tgt;
        mdl_o[0] <= x2_valid & x2_lw;
        // LDV1: an LDV's second step is a register write with the meta its first step left in the ring
        if (au_r) begin mdl_w[0] <= au_m[MW-1 -: WW]; mdl_a[0] <= au_m[NL +: 7]; mdl_t[0] <= 2'd0; end
        cdl_w <= x2_w; cdl_setp <= x2_setp;
    end
    // WR_LATE: the late result's entry is at the delay line's stage MADD_LAT - 2 in the cycle before its write
    wire lt_n = mdl_v[MADD_LAT-2] & mdl_o[MADD_LAT-2];
    // LDV2P: an LDV's entry goes on from the madd delay line's tail (target 3) through the second adder's stages; its
    // write is the cycle after stage L2 - 2, the scoreboard clear at that stage
    localparam int L2 = ADDSUB_LAT;
    reg [L2-1:0] l2_v; reg [WW-1:0] l2_w [0:L2-1]; reg [6:0] l2_a [0:L2-1];
    always @(posedge clk) begin
        if (rst_d) l2_v <= '0;
        else l2_v <= {l2_v[L2-2:0], LDV2P & mdl_v[MADD_LAT-1] & (mdl_t[MADD_LAT-1] == 2'd3)};
        l2_w[0] <= mdl_w[MADD_LAT-1]; l2_a[0] <= mdl_a[MADD_LAT-1];
        for (int i = 1; i < L2; i++) begin l2_w[i] <= l2_w[i-1]; l2_a[i] <= l2_a[i-1]; end
    end
    // readiness one stage ahead of the landing: the step that sees it issues in the landing cycle and
    // reads the accumulator in X, the cycle after the LUTRAM write; the LDV's per component (mdl_a[1:0] = the component)
    assign acc1_land = mdl_v[MADD_LAT-2] & (mdl_t[MADD_LAT-2] == 2'd1);
    assign acc2_land = mdl_v[MADD_LAT-2] & (mdl_t[MADD_LAT-2] == 2'd2);
    assign ldv_land  = mdl_v[MADD_LAT-2] & (mdl_t[MADD_LAT-2] == 2'd3);
    assign acc_land_w = mdl_w[MADD_LAT-2]; assign ldv_land_c = mdl_a[MADD_LAT-2][1:0];
    // (the accumulators' write ports: the lane modules, from their own delay lines)
    reg accw_3;                                                     // LDV1: the landing is an LDV's first result (ring entry rg_l)
    wire ld3 = mdl_v[MADD_LAT-2] & (mdl_t[MADD_LAT-2] == 2'd3);
    always @(posedge clk) accw_3 <= LDVR & ~rst_d & ld3;
    // LDV1, the ring of waiting second steps (declarations and fire_n: with the shared state / in X)
    reg [1:0] rg_cd;
    wire rg_cap = LDVR && x2_valid && x2_madd && (x2_mk == MK_L0);  // a first step in X2: its D2 and meta go into entry rg_a
    wire blk_n = LDVR & ((rg_lq >= 5'(RN / 2)) | (((rg_lq >= 5'(LDV_TH)) | (rg_wait >= 4'(LDV_WT))) & (rg_cd == 2'd0)));
    always @(posedge clk) begin
        if (rst_d) begin rg_a <= AAW'(NWARP); rg_l <= AAW'(NWARP); rg_r <= AAW'(NWARP); rg_lq <= 5'd0; rg_wait <= 4'd0; au_r <= 1'b0; mblk <= 1'b0; rg_cd <= 2'd0; end
        else begin
            if (LDVR && x2_valid && x2_madd && x2_mk == MK_L0) rg_a <= nxt_r(rg_a);
            if (LDVR && ld3) rg_l <= nxt_r(rg_l);
            if (fire_n) rg_r <= nxt_r(rg_r);
            rg_lq <= rg_lq + 5'(accw_3) - 5'(fire_n);              // accw_3: the result is written at this edge, readable from the next cycle
            rg_wait <= (fire_n || rg_lq == 5'd0) ? 4'd0 : (rg_wait != 4'd15) ? rg_wait + 4'd1 : rg_wait;
            au_r <= fire_n;
            // one closed issue cycle frees the lanes for one second step (it starts two cycles later), so the hold is a
            // one-cycle pulse and the state is looked at again once that start shows (rg_cd); a ring half full holds
            // every cycle (in flight behind it: at most the stages S .. the landing)
            mblk <= blk_n;
            rg_cd <= blk_n ? 2'd2 : (rg_cd != 2'd0) ? rg_cd - 2'd1 : 2'd0;
        end
        if (rg_cap) rmeta[rg_a] <= {x2_w, x2_rd, x2_wc, x2_am};
        if (fire_n) au_m <= rmeta[rg_r];
    end
    always @* begin
        // scheduled results clear the scoreboard one cycle before the write
        ec_v = 1'b0; ec_w = '0; ec_a = '0;
        if (mdl_v[MADD_LAT-2] & (mdl_t[MADD_LAT-2] == 2'd0)) begin ec_v = 1'b1; ec_w = mdl_w[MADD_LAT-2]; ec_a = mdl_a[MADD_LAT-2]; end
        else if (l2_v[L2-2]) begin ec_v = 1'b1; ec_w = l2_w[L2-2]; ec_a = l2_a[L2-2]; end
        else if (x2_valid & (x2_cmp | x2_one) & ~x2_lw) begin ec_v = 1'b1; ec_w = x2_w; ec_a = {x2_rd, x2_wc}; end
    end
    // synthesis translate_off
    // the write port as the lane modules drive it (checks only): a multiply-add's, LDV2P's, a compare's, a one-cycle
    // result's write, the write register's
    reg madd_gw, ldv_gw, sdl_v, cdl_late, w2_v;
    always @(posedge clk) begin
        madd_gw <= ~rst_d & mdl_v[MADD_LAT-2] & (mdl_t[MADD_LAT-2] == 2'd0) & ~mdl_o[MADD_LAT-2];
        ldv_gw  <= ~rst_d & l2_v[L2-2];
        sdl_v   <= ~rst_d & x2_valid & x2_one & ~x2_lw;
        cdl_late <= x2_lw & x2_cmp;
        w2_v    <= ~rst_d & (chk_bn_v | lt_n);
    end
    wire cmp_gw  = cdl_v & ~cdl_setp & ~cdl_late;                   // SET (SETP goes to the predicate; a late one writes later)
    wire sched_w = madd_gw | ldv_gw | cmp_gw | sdl_v;
    always @(posedge clk) if (!rst_d && (3'(madd_gw) + 3'(ldv_gw) + 3'(cmp_gw) + 3'(sdl_v) > 3'd1))
        $fatal(1, "shader_core_fs2: two scheduled results in one write cycle");
    always @(posedge clk) if (!rst_d && w2_v && sched_w)
        $fatal(1, "shader_core_fs2: a buffered write (decided a cycle ahead) collides with a scheduled one");
    always @(posedge clk) if (!rst_d && (3'(mdl_v[MADD_LAT-2] & (mdl_t[MADD_LAT-2] == 2'd0)) + 3'(l2_v[L2-2]) + 3'(x2_valid & (x2_cmp | x2_one) & ~x2_lw) > 3'd1))
        $fatal(1, "shader_core_fs2: two scoreboard clears in one cycle");
    // the lane modules read "a scheduled result is written next cycle" off their delay lines: the same as the reserved slot
    always @(posedge clk) if (!rst_d && (ec_v !== wb_busy[1]))
        $fatal(1, "shader_core_fs2: the next cycle's write slot is %s but a scheduled result %s", wb_busy[1] ? "reserved" : "free", ec_v ? "lands" : "does not land");
    always @(posedge clk) if (!rst_d && lt_n && chk_bn_v)
        $fatal(1, "shader_core_fs2: a late one-cycle result and a buffered one take the write register in one cycle");
    always @(posedge clk) if (!rst_d && x2_valid && x2_lw && (au_r || x2_madd || x2_tgt != 2'd0))
        $fatal(1, "shader_core_fs2: a late one-cycle result beside a multiply-add step in the delay line's entry");
    always @(posedge clk) if (!rst_d && au_r && x2_valid && (x2_madd || x2_ldv || x2_mk != MK_N))
        $fatal(1, "shader_core_fs2: a multiply-add micro-op or an LDV in X2 beside an LDV's automatic second step");
    always @(posedge clk) if (!rst_d && LDVR && x2_valid && x2_madd && x2_mk == MK_L0 && nxt_r(rg_a) == rg_r)
        $fatal(1, "shader_core_fs2: the ring of LDV first results is full");
    // synthesis translate_on
    wire _unused = &{1'b0, x2_ll, x2_tfirst, x2_sto, x2_stoz, x2_ldv};
endmodule
`default_nettype wire
