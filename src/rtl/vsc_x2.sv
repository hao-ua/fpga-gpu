// vsc_x2 — the vertex core's X2 stage and what follows a micro-op from there to its write, the frame's copy (a part
// of shader_core_vs2's frame; the lanes of a write and its value travel in the lane modules' own copies): the X -> X2
// pre-decode (vs_xdec), the delay lines of the multiply-add (with its target), of the compare, of the 1-cycle path
// and of LDPX's 2-cycle path, the landings that ready the accumulators, "a scheduled result is written this cycle",
// and the scoreboard clear of a scheduled result one cycle before its write.
//   Protocols. x_*: the micro-op in X (registers, vsc_issue). x2_*: the X2 controls, registers. cdl_*: the compare
//   one cycle after X2 (strobe). acc1_land / acc2_land with acc_land_w: a chain step lands (strobes, combinational
//   from the delay line's last stage). ec_*: the scheduled scoreboard clear, strobe + {warp, register}, registers.
//   sched_w: a scheduled result is written this cycle (strobe, combinational from this part's registers; vsc_bufw
//   gives that cycle to no buffered result).
`default_nettype none
module vsc_x2 import vsc_pkg::*; #(
    parameter int EXP_W = 7,
    parameter int MAN_W = 16,
    parameter int NWARP = 4, WW = 2,            // warps; a warp index
    parameter int NPARAM = 256,
    parameter int MADD_LAT = 6
)(
    input  wire clk, rst,
    input  wire        x_valid,
    input  wire [WW-1:0] x_w,
    input  wire [63:0] x_ins,
    input  wire [1:0]  x_rc, x_wc,
    input  wire [2:0]  x_mk,
    output wire        x2_valid,
    output wire [WW-1:0] x2_w,
    output wire [1:0]  x2_wc,
    output wire [4:0]  x2_rd,
    output wire        x2_qr, x2_sfu, x2_sc, x2_cvt, x2_imul, x2_idiv,
    output reg         cdl_v, cdl_setp,
    output reg  [WW-1:0] cdl_w,
    output wire        acc1_land, acc2_land,    // a chain step lands in an accumulator
    output wire [WW-1:0] acc_land_w,
    output reg         ec_v,                    // scoreboard clears: a scheduled result one cycle before its write
    output reg  [WW-1:0] ec_w,
    output reg  [6:0]  ec_a,
    output wire        sched_w
);
    (* keep = "true" *) reg rst_d = 1'b1;                              // this part's own reset register
    always @(posedge clk) rst_d <= rst;
    // the micro-op in X2: the frame's copy of the controls it reads itself (vs_xdec u_xd)
    wire x2_madd, x2_cmp, x2_setp, x2_one, x2_ldpx;
    wire [1:0] x2_tgt;
    // ================================================================ X: pre-decode
    // (the register file's, the attributes' and the uniforms' addresses are formed in the lane modules, from their own
    // copies of the micro-op in X: copy 2 reads rs2 (MAD, SEL) — or rs1 for ADD / SUB, whose addend then arrives on the
    // c operand without a mux)
    wire [6:0] x_op = f_op(x_ins);
    // the frame's copy of the X2 controls (what its delay lines and queues read; the lane modules have their own)
    vs_xdec #(.EXP_W(EXP_W), .MAN_W(MAN_W), .NWARP(NWARP), .NPARAM(NPARAM)) u_xd (
        .clk, .rst(rst_d), .x_valid, .x_w, .x_ins, .x_rc, .x_wc, .x_mk,
        .x2_valid, .x2_w, .x2_wc, .x2_rd, .x2_mk(), .x2_madd, .x2_cmp, .x2_setp, .x2_one, .x2_sto(), .x2_int(), .x2_sel(), .x2_ldp(),
        .x2_ldv(), .x2_movi(), .x2_sub(), .x2_ldpx, .x2_pidx(), .x2_qr, .x2_sfu, .x2_sc, .x2_cvt, .x2_imul, .x2_idiv,
        .x2_cmpop(), .x2_m0(), .x2_m1(), .x2_m2(), .x2_sc_c(), .x2_madm(), .x2_sfuop(), .x2_divmode(), .x2_tgt, .x2_intop(),
        .x2_cvtop(), .x2_cos(), .x2_imm(), .x2_cc(), .x2_slot());
    // ================================================================ X2 .. W: the frame's part (the operands, the lanes' units and the write port itself: the lane modules)
    // The frame follows every result to its write for the scoreboard, the predicate and the accumulators' readiness:
    // its copy of the delay lines carries who writes which register when; the lanes of a write, its value and the
    // register file's write port are in the lane modules, driven from their own copies.
    // the 2-cycle path (LDPX): its scoreboard bit is cleared in X3 (one cycle before the write)
    reg x3_v; reg xdl_v;
    always @(posedge clk) begin
        if (rst_d) begin x3_v <= 1'b0; xdl_v <= 1'b0; end
        else begin x3_v <= x2_valid & x2_ldpx; xdl_v <= x3_v; end
    end
    // delay lines X2 -> W: madd (MADD_LAT, with the target: register / acc1 / acc2), cmp (1), the 1-cycle path (1)
    reg [MADD_LAT-1:0] mdl_v; reg [WW-1:0] mdl_w [0:MADD_LAT-1]; reg [6:0] mdl_a [0:MADD_LAT-1];
    reg [1:0] mdl_t [0:MADD_LAT-1];
    reg sdl_v;
    always @(posedge clk) begin
        if (rst_d) begin mdl_v <= '0; cdl_v <= 1'b0; sdl_v <= 1'b0; end
        else begin
            mdl_v <= {mdl_v[MADD_LAT-2:0], x2_valid & x2_madd};
            cdl_v <= x2_valid & (x2_cmp | x2_setp);
            sdl_v <= x2_valid & x2_one;
        end
        for (int i = MADD_LAT-1; i > 0; i--) begin mdl_w[i] <= mdl_w[i-1]; mdl_a[i] <= mdl_a[i-1]; mdl_t[i] <= mdl_t[i-1]; end
        mdl_w[0] <= x2_w; mdl_a[0] <= {x2_rd, x2_wc}; mdl_t[0] <= x2_tgt;
        cdl_w <= x2_w; cdl_setp <= x2_setp;
    end
    // accumulator landings (chain steps): every lane, no write port
    wire mdl_last = mdl_v[MADD_LAT-1];
    assign acc1_land = mdl_last & (mdl_t[MADD_LAT-1] == 2'd1);
    assign acc2_land = mdl_last & (mdl_t[MADD_LAT-1] == 2'd2);
    assign acc_land_w = mdl_w[MADD_LAT-1];
    // ================================================================ W: the scheduled result of this cycle (they never collide: the write slots were reserved at S)
    // a madd result for a register (not an accumulator) / SET (SETP goes to the predicate): REGISTERS set a stage ahead.
    // madd_gw = mdl_last & (mdl_t == 0) of this cycle; cmp_gw = the compare unit's out_valid & ~cdl_setp.
    // The lane modules make the same decisions from their own copies and write the register file; the frame's copy
    // clears the scoreboard and counts the classes in flight.
    reg madd_gw, cmp_gw;
    always @(posedge clk) begin
        if (rst_d) begin madd_gw <= 1'b0; cmp_gw <= 1'b0; end
        else begin madd_gw <= mdl_v[MADD_LAT-2] & (mdl_t[MADD_LAT-2] == 2'd0); cmp_gw <= x2_valid & x2_cmp; end
    end
    assign sched_w = madd_gw | cmp_gw | sdl_v | xdl_v;
    // scheduled results clear the scoreboard one cycle before the write: REGISTERS decoded a stage ahead (timing at
    // 120 MHz: the madd delay line's target compare -> the 128 pending bits of 4 warps) — the madd at stage MADD_LAT-3
    // (= MADD_LAT-2 next cycle), the compare / 1-cycle op in X (= X2 next cycle),
    // LDPX in X2 (= X3 next cycle); the three never meet (checked below)
    always @(posedge clk) begin
        if (rst_d) begin ec_v <= 1'b0; ec_w <= '0; ec_a <= '0; end
        else if (mdl_v[MADD_LAT-3] & (mdl_t[MADD_LAT-3] == 2'd0)) begin ec_v <= 1'b1; ec_w <= mdl_w[MADD_LAT-3]; ec_a <= mdl_a[MADD_LAT-3]; end
        else if (x_valid & (is_cmp(x_op) | is_one(x_op))) begin ec_v <= 1'b1; ec_w <= x_w; ec_a <= {f_rd(x_ins), x_wc}; end
        else if (x2_valid & x2_ldpx) begin ec_v <= 1'b1; ec_w <= x2_w; ec_a <= {x2_rd, x2_wc}; end
        else begin ec_v <= 1'b0; ec_w <= '0; ec_a <= '0; end
    end
    // synthesis translate_off
    always @(posedge clk) if (!rst_d && (3'(madd_gw) + 3'(cmp_gw) + 3'(sdl_v) + 3'(xdl_v) > 3'd1))
        $fatal(1, "shader_core_vs2: two scheduled results in one write cycle");
    always @(posedge clk) if (!rst_d && (3'(mdl_v[MADD_LAT-2] & (mdl_t[MADD_LAT-2] == 2'd0)) + 3'(x2_valid & (x2_cmp | x2_one)) + 3'(x3_v) > 3'd1))
        $fatal(1, "shader_core_vs2: two scoreboard clears in one cycle");
    // synthesis translate_on
endmodule
`default_nettype wire
