// shu_sfu — one special-function unit of a shader core's quarter-rate path (an attachable part: a core has as many as
// its parameters ask for). One lane per cycle: RCP / RSQRT / LOG2 / EXP2 of x (float_sfu), in feed order.
//   XSFU: the unit's result times an operand (SQRT rd, x = RSQRT, MUL, SEL; RCPM / RSQM rd, x, y = y * RCP(x) /
//   y * RSQRT(x)). The operand and the two flags (x2, fm, sq) are given in the feed register's cycle and travel beside
//   the unit (md: SL stages to the unit's registered result — its latency with SPLIT1B and SPLIT6, less the early
//   feed's cycle; checked below); a multiplier takes both; beside it the unit's result, the operand and the flags wait
//   until its product, and the stage hands on the unit's result (a plain RCP / RSQRT / LOG2 / EXP2), the operand
//   itself (SQRT of a zero: SEL's rule, FTZ) or the product — with MUL's rule that a zero product is +0 (float_madd
//   adds +0 to it). Every result of the unit passes the stage, so the stream keeps its order: one valid per feed
//   cycle as without the stage, 3 cycles later (QR_SHORT: 2 — the multiplier's operand stage takes the unit's result
//   unpacked, in the cycle the unit packs it).
//   QR_SHORT: in_valid / op / x come one cycle ahead of the feed register's cycle (the core's early feed); feed marks
//   the feed register's cycles themselves (x2, fm, sq are valid there).
//   EXT_TAB: the unit's function tables are a port of a set two units share (sfu_tab2): tab_a its addresses, tab_q the
//   words a cycle later (float_sfu's ports); else the unit has its own.
`default_nettype none
module shu_sfu #(
    parameter int EXP_W = 7,
    parameter int MAN_W = 16,
    parameter bit XSFU = 1'b1,
    parameter bit QR_SHORT = 1'b0,
    parameter bit SPLIT6 = 1'b1,                // float_sfu's round add in its own stage
    parameter bit SPLIT1B = 1'b1,               // float_sfu's S1 outputs registered once more (the seed RAM -> squaring DSPs path)
    parameter bit EXT_TAB = 1'b0,               // the function tables are outside (sfu_tab2)
    parameter int K = (EXP_W >= 7) ? 12 : 8, KLOG = (EXP_W >= 7) ? 11 : 8,   // the tables' index widths
    parameter     RCP_MEM = "tools/gen/fp24_rcp_seed.mem", RSQRT_MEM = "tools/gen/fp24_rsqrt_seed.mem",
                  LOG2_MEM = "tools/gen/fp24_log2_lut.mem", EXP2_MEM = "tools/gen/fp24_exp2_lut.mem"
)(
    input  wire                 clk, rst,
    input  wire                 in_valid,
    input  wire [1:0]           op,             // 0 RCP 1 RSQRT 2 LOG2 3 EXP2
    input  wire [EXP_W+MAN_W:0] x,
    input  wire                 feed,           // a lane of an SFU micro-op is in the feed register's cycle
    input  wire [EXP_W+MAN_W:0] x2,             // XSFU: the operand the result is multiplied by
    input  wire                 fm, sq,         // XSFU: multiply / it is a SQRT
    output wire                 out_valid,
    output wire [EXP_W+MAN_W:0] y,
    output wire [3*KLOG-1+2*K-1:0]     tab_a,                  // EXT_TAB: float_sfu's table port
    input  wire [4*24+2*(MAN_W+2)-1:0] tab_q = '0
);
    localparam int W = 1 + EXP_W + MAN_W;
    reg rst_q = 1'b1;                                           // the unit's own reset register (rst = the core's reset input)
    always @(posedge clk) rst_q <= rst;
    wire su_ov; wire [W-1:0] su_y;                              // the unit's own result
    wire su_uv, su_us, su_uz, su_ui, su_un; wire [EXP_W-1:0] su_ue; wire [MAN_W-1:0] su_um;   // and its unpacked view, a cycle earlier
    float_sfu #(.EXP_W(EXP_W), .MAN_W(MAN_W), .K(K), .KLOG(KLOG), .SPLIT6(SPLIT6), .SPLIT1B(SPLIT1B), .EXT_TAB(EXT_TAB),
        .RCP_MEM(RCP_MEM), .RSQRT_MEM(RSQRT_MEM), .LOG2_MEM(LOG2_MEM), .EXP2_MEM(EXP2_MEM)) u_sfu (
        .clk, .rst(rst_q), .in_valid(in_valid), .op({1'b0, op}), .x(x),
        .out_valid(su_ov), .result(su_y), .tab_a, .tab_q,
        .u_valid(su_uv), .u_sign(su_us), .u_zero(su_uz), .u_inf(su_ui), .u_nan(su_un), .u_exp(su_ue), .u_man(su_um));
    generate if (XSFU) begin : XM
        localparam int UL = 12;                                 // float_sfu's latency
        localparam int SL = QR_SHORT ? UL - 1 : UL, ML = 3;
        localparam int BL = QR_SHORT ? ML - 1 : ML;             // the product after the unit's registered result
        reg [W+1:0] md [0:SL-1];                                // {SQRT, multiply, operand}
        always @(posedge clk) begin
            md[0] <= {sq, fm, x2};
            for (int i = 1; i < SL; i++) md[i] <= md[i-1];
        end
        wire [W-1:0] xm_m = md[SL-1][W-1:0];
        wire [W-1:0] xm_p; wire xm_pv;
        if (QR_SHORT) begin : PRE
            float_mul #(.EXP_W(EXP_W), .MAN_W(MAN_W), .B_PRE(1'b1)) u_xm (.clk, .rst(rst_q), .in_valid(su_uv), .a(md[SL-2][W-1:0]), .b({W{1'b0}}),
                .in_ready(), .out_valid(xm_pv), .result(xm_p),
                .pb_sign(su_us), .pb_zero(su_uz), .pb_inf(su_ui), .pb_nan(su_un), .pb_exp(su_ue), .pb_man(su_um));
        end else begin : REG
            float_mul #(EXP_W, MAN_W) u_xm (.clk, .rst(rst_q), .in_valid(su_ov), .a(xm_m), .b(su_y), .in_ready(), .out_valid(xm_pv), .result(xm_p));
        end
        reg [2*W+1:0] bd [0:BL-1];                              // {SQRT, multiply, operand, the unit's result}
        always @(posedge clk) begin
            bd[0] <= {md[SL-1][W+1:W], xm_m, su_y};
            for (int i = 1; i < BL; i++) bd[i] <= bd[i-1];
        end
        wire [W-1:0] xm_y = bd[BL-1][W-1:0], xm_md = bd[BL-1][2*W-1:W];
        wire xm_fm = bd[BL-1][2*W], xm_sq = bd[BL-1][2*W+1];
        assign y = !xm_fm ? xm_y : (xm_sq && xm_md[W-2:MAN_W] == '0) ? xm_md :
                   (xm_p[W-2:MAN_W] == '0) ? {W{1'b0}} : xm_p;
        assign out_valid = xm_pv;
        // synthesis translate_off
        // the latencies this stage counts on, checked once the pipelines hold nothing from before the reset: the
        // unit's (from its own feed), the operand line's (from the feed register's cycle) and the multiplier's
        reg [UL-1:0] vd; reg [SL-1:0] od; reg [BL-1:0] pd; reg [5:0] warm;
        always @(posedge clk) begin
            if (rst_q) begin vd <= '0; od <= '0; pd <= '0; warm <= 6'd0; end
            else begin
                vd <= {vd[UL-2:0], in_valid};
                od <= {od[SL-2:0], feed};
                pd <= {pd[BL-2:0], su_ov};
                if (warm != 6'd40) warm <= warm + 6'd1;
                if (warm == 6'd40 && (vd[UL-1] !== su_ov)) $fatal(1, "shu_sfu: float_sfu's latency is not %0d", UL);
                if (warm == 6'd40 && (od[SL-1] !== su_ov)) $fatal(1, "shu_sfu: XSFU's operand line (%0d) does not meet the unit's result", SL);
                if (warm == 6'd40 && (pd[BL-1] !== xm_pv)) $fatal(1, "shu_sfu: float_mul's product is not %0d after the unit's result (XSFU)", BL);
            end
        end
        // synthesis translate_on
    end else begin : NXM
        assign y = su_y; assign out_valid = su_ov;
        wire _unused = &{1'b0, feed, x2, fm, sq, su_uv, su_us, su_uz, su_ui, su_un, su_ue, su_um};
    end endgenerate
endmodule
`default_nettype wire
