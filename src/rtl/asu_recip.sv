// asu_recip — the integer -> float converter and the reciprocal of a_setup (board A's triangle setup), and the two
// jobs that share them.
//   The four deltas fdx1 fdy1 fdx2 fdy2 are converted for the FRONT's primitive, from the cycle its third window
//   position lands (sx_last: dx1 / dy1 exist then, dx2 / dy2 a cycle later), so they are in fd when the back starts
//   and its depth planes begin at once. The converter's results come back in issue order; cvq holds what each is:
//   0..3 = fd[k], 4 = the area, 5 = the key >>> s. The deltas are converted only while the back no longer reads fd
//   (fd_free: its four products are issued) and the chain is not issuing; the hand-off waits for the four issues
//   (fc4), the back for the last result (fd_ok).
//   The reciprocal chain — R = rcp(i2f(key >>> s)) first (it gates the depth bound and header row 1), then
//   rcp(a2 / 16) for the slopes — is started once the front's primitive is accepted (acc3; ch_st: it has started): at
//   the hand-off when the back is idle, and otherwise while the front waits for the back, as soon as the back has
//   used its own r_a2 / r_R (rr_free), so the next back finds them landed or well on the way (ch_R: R is in,
//   ch_done: both). Its two inputs are the front's area and key (they stand for the two issue cycles after a
//   hand-off: the next primitive's first vertex is taken later than that).
//   Both units are used through their out_valid, so their stage counts are free.
//   asu_front   sx_last (strobe), chk2 (level: the verdict is being registered — the chain of this primitive has not
//               started), acc3 (level), fc4 / ch_st / ch_run (levels)
//   asu_chk     dx1 dy1 dx2 dy2, a2, f_a2s (levels)
//   asu_back    fd_free / rr_free (levels), fd_f + fd_ok, r_R + ch_R, r_a2 + ch_done (data + valid levels)
`default_nettype none
module asu_recip #(
    parameter int EXP_W = 7, MAN_W = 16
)(
    input  wire        clk, rst,
    input  wire        rst_ok,                  // 63 cycles after the reset (checked results only)
    // the front and its checks
    input  wire        sx_last, chk2, acc3,
    input  wire        hand,                    // the hand-off (checked only)
    input  wire signed [16:0] dx1, dy1, dx2, dy2,
    input  wire signed [33:0] a2, f_a2s,
    output wire        fc4,                     // the four deltas are issued
    output reg         ch_st, ch_run,
    // the back
    input  wire        fd_free, rr_free,
    output reg         fd_ok,
    output wire [4*(EXP_W+MAN_W+1)-1:0] fd_f,   // fdx1 fdy1 fdx2 fdy2, delta k at [k*W +: W]
    output reg         ch_R, ch_done,
    output reg  [EXP_W+MAN_W:0] r_R, r_a2
);
    localparam int W = 1 + EXP_W + MAN_W;
    // the part's own reset register: one cycle behind the input
    reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;
    reg rc_in; reg [W-1:0] rc_x; wire rc_v; wire [W-1:0] rc_r;
    float_sfu #(.EXP_W(EXP_W), .MAN_W(MAN_W), .K(12), .KLOG(11), .SPLIT1B(1'b1), .SPLIT6(1'b1),
        .RCP_MEM("tools/gen/fp24_rcp_seed.mem"), .RSQRT_MEM("tools/gen/fp24_rsqrt_seed.mem"),
        .LOG2_MEM("tools/gen/fp24_log2_lut.mem"), .EXP2_MEM("tools/gen/fp24_exp2_lut.mem"))
      u_rc (.clk, .rst(rst_q), .in_valid(rc_in), .op(3'd0), .x(rc_x), .out_valid(rc_v), .result(rc_r));
    reg cv_in; reg signed [33:0] cv_i; wire cv_v; wire [W-1:0] cv_r;
    float_cvt_i2f #(.IW(34), .EXP_W(EXP_W), .MAN_W(MAN_W), .SPLIT(1'b1)) u_cv (.clk, .rst(rst_q), .in_valid(cv_in), .ival(cv_i), .out_valid(cv_v), .result(cv_r));
    reg [W-1:0] fd [0:3];
    assign fd_f = {fd[3], fd[2], fd[1], fd[0]};
    reg [1:0] ch_i;
    reg [2:0] fc_i;
    reg [2:0] cv_kind; reg [2:0] cvq [0:3]; reg [1:0] cvq_wp, cvq_rp; reg [2:0] cvq_n;
    assign fc4 = (fc_i == 3'd4);
    wire ch_go  = acc3 && !ch_st && !ch_run && rr_free;      // the accepted primitive's chain starts
    wire fc_can = fd_free && !(ch_run && ch_i < 2'd2);
    always @(posedge clk) begin
        if (rst_q) begin
            rc_in <= 1'b0; cv_in <= 1'b0;
            ch_run <= 1'b0; ch_done <= 1'b0; ch_R <= 1'b0; ch_st <= 1'b0;
            fc_i <= 3'd4; fd_ok <= 1'b0; cv_kind <= 3'd0; cvq_wp <= 2'd0; cvq_rp <= 2'd0; cvq_n <= 3'd0;
        end else begin
            rc_in <= 1'b0; cv_in <= 1'b0;
            // ---- the converter: the front's four deltas (from sx_last: dx1 in that very cycle when it can, then dy1, dx2,
            //      dy2), the chain (the area, then the key >>> s); its results by kind (cvq, in issue order)
            if (sx_last) fd_ok <= 1'b0;
            if (sx_last && fc_can) begin cv_in <= 1'b1; cv_kind <= 3'd0; cv_i <= 34'(dx1); fc_i <= 3'd1; end
            else if (sx_last) fc_i <= 3'd0;
            else if (fc_i < 3'd4 && fc_can) begin
                cv_in <= 1'b1; cv_kind <= {1'b0, fc_i[1:0]}; fc_i <= fc_i + 3'd1;
                cv_i <= (fc_i[1:0] == 2'd0) ? 34'(dx1) : (fc_i[1:0] == 2'd1) ? 34'(dy1) : (fc_i[1:0] == 2'd2) ? 34'(dx2) : 34'(dy2);
            end
            if (ch_go) begin ch_run <= 1'b1; ch_st <= 1'b1; ch_done <= 1'b0; ch_R <= 1'b0; ch_i <= 2'd0; end
            if (ch_run && ch_i < 2'd2) begin                             // (the front's values; never in a cycle the deltas convert: fc_can)
                cv_in <= 1'b1; cv_kind <= ch_i[0] ? 3'd4 : 3'd5; cv_i <= ch_i[0] ? a2 : f_a2s; ch_i <= ch_i + 2'd1;
            end
            if (cv_in) begin cvq[cvq_wp] <= cv_kind; cvq_wp <= cvq_wp + 2'd1; cvq_n <= cvq_n + 3'd1 - 3'(cv_v && cvq_n != 3'd0); end
            else if (cv_v && cvq_n != 3'd0) cvq_n <= cvq_n - 3'd1;
            if (cv_v && cvq_n != 3'd0) begin                             // (a result is owed: a valid after a reset with none owed is not one)
                cvq_rp <= cvq_rp + 2'd1;
                case (cvq[cvq_rp])
                    3'd4: begin rc_in <= 1'b1; rc_x <= {cv_r[W-1], cv_r[W-2:MAN_W] - 7'd4, cv_r[MAN_W-1:0]}; end   // the area / 16: exponent - 4 (the area is not 0 here)
                    3'd5: begin rc_in <= 1'b1; rc_x <= cv_r; end        // R = rcp(i2f(key >>> s)) (a line's squared length, a point's size)
                    default: begin fd[cvq[cvq_rp][1:0]] <= cv_r; if (cvq[cvq_rp][1:0] == 2'd3 && !sx_last) fd_ok <= 1'b1; end
                endcase
            end
            if (ch_run && rc_v) begin                                    // the two reciprocals, in issue order
                if (!ch_R) begin r_R <= rc_r; ch_R <= 1'b1; end          // (header row 1 and the depth bound wait for ch_R, the slopes for ch_done)
                else begin r_a2 <= rc_r; ch_done <= 1'b1; ch_run <= 1'b0; end
            end
            if (chk2) ch_st <= 1'b0;                                     // (the chain of the primitive whose verdict is registered has not started)
        end
    end
    // synthesis translate_off
    always @(posedge clk) if (!rst && !rst_q && rst_ok) begin
        if (cv_v && cvq_n == 3'd0) $fatal(1, "a_setup: a converter result that no issue owns");
        if (hand && !(ch_st || ch_go)) $fatal(1, "a_setup: a hand-off without the primitive's reciprocal chain");
    end
`ifdef A_SETUP_DBG
    int dbg_c = 0;
    always @(posedge clk) begin
        dbg_c <= dbg_c + 1;
        if (!rst && (dbg_c % 20000 == 19999))
            $display("a_setup dbg recip: fc_i %0d fd_ok %b fd_free %b | ch run %b st %b R %b done %b i %0d | cvq %0d/%0d",
                     fc_i, fd_ok, fd_free, ch_run, ch_st, ch_R, ch_done, ch_i, cvq_wp, cvq_rp);
    end
`endif
    // synthesis translate_on
endmodule
`default_nettype wire
