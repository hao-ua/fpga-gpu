// tmu_filter — the texture unit's filter (a part of a back half, tmu_back): FL2 the products of the job's taps and
// channels, FL3 the sum over the taps and the accumulation over a pixel's levels (and slices), CV the conversion of a
// pixel's sums to floats (P / ((2^n - 1) 2^24), round to nearest even) and the quad's result: res_valid with the four
// pixels' texels. Only the stages' valid bits are reset; the data registers advance every cycle, except those that hold
// a value over several jobs (the level sums, the quad's result being collected).
`default_nettype none
module tmu_filter #(
    parameter int EXP_W = 7,
    parameter int MAN_W = 16,
    parameter bit RES_Z = 1'b0                // res_texels reads zero outside the result's cycle (several back halves'
                                              // results are ORed onto one bus); 0 = it keeps the last result
)(
    input  wire        clk, rst,
    // FL1 (the burst part): the job's texels (tap k's channels at [k*32 +: 32]) and weights (25 bits each)
    input  wire        fl1_v,
    input  wire [4*32-1:0] fl1_cs,
    input  wire [4*25-1:0] fl1_ws,
    input  wire [1:0]  fl1_p, fl1_fmt,
    input  wire        fl1_first, fl1_last, fl1_lastpix, fl1_inc,
    output reg         res_valid,
    output reg  [16*(1+EXP_W+MAN_W)-1:0] res_texels, // pixel p, component c (R G B A) at [(p*4+c)*W +: W]
    output wire        busy                              // a job is in FL2-FL3 or a pixel in CV
);
    localparam int W = 1 + EXP_W + MAN_W, M = MAN_W, E = EXP_W;
    // the part's own reset register: one cycle behind the input (kept: not merged with the other parts')
    (* keep = "true", max_fanout = 64 *) reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;
    localparam int BIAS = (1 << (E-1)) - 1;
    function automatic [5:0] msb64(input [63:0] v);           // index of the leading one (0 for v == 0)
        msb64 = 0; for (int i = 0; i < 64; i++) if (v[i]) msb64 = 6'(i);
    endfunction
    wire [31:0] fl1_c [0:3]; wire [24:0] fl1_w [0:3];
    genvar gp;
    generate for (gp = 0; gp < 4; gp++) begin : FI
        assign fl1_c[gp] = fl1_cs[gp*32 +: 32]; assign fl1_w[gp] = fl1_ws[gp*25 +: 25];
    end endgenerate

    // ================================================================ FL2 - FL3: products, sums, levels
    reg fl2_v; reg [32:0] fl2_pr [0:3][0:3]; reg [1:0] fl2_p, fl2_fmt; reg fl2_first, fl2_last, fl2_lastpix, fl2_inc;
    reg [31:0] acc [0:3];
    reg cv0_v; reg [31:0] cv0_P [0:3]; reg [1:0] cv0_p, cv0_fmt; reg cv0_lastpix, cv0_inc;
    // FL3's sum of a channel: three taps' products, then the fourth and the levels before it — two three-operand
    // adders in the fabric (48-bit adders of DSP blocks would put two blocks in series into the cycle)
    (* use_dsp = "no" *) wire [31:0] fl3_t [0:3];
    (* use_dsp = "no" *) wire [31:0] fl3_s [0:3];
    genvar gc;
    generate for (gc = 0; gc < 4; gc++) begin : FS
        assign fl3_t[gc] = 32'(fl2_pr[0][gc]) + 32'(fl2_pr[1][gc]) + 32'(fl2_pr[2][gc]);
        assign fl3_s[gc] = fl3_t[gc] + 32'(fl2_pr[3][gc]) + (fl2_first ? 32'd0 : acc[gc]);
    end endgenerate
    always @(posedge clk) begin
        if (rst_q) begin fl2_v <= 0; cv0_v <= 0; end
        else begin fl2_v <= fl1_v; cv0_v <= fl2_v & fl2_last; end
    end
    always @(posedge clk) begin
        // FL2: products (tap x channel); a job of an incomplete texture adds nothing: its products are zero
        for (int k = 0; k < 4; k++) for (int ch = 0; ch < 4; ch++)
            fl2_pr[k][ch] <= fl1_inc ? 33'd0 : fl1_c[k][ch*8 +: 8] * fl1_w[k];
        fl2_p <= fl1_p; fl2_fmt <= fl1_fmt; fl2_first <= fl1_first; fl2_last <= fl1_last; fl2_lastpix <= fl1_lastpix; fl2_inc <= fl1_inc;
        // FL3: sum the taps, accumulate the levels (acc holds between a pixel's jobs); the pixel's last level ->
        // conversion (cv0_P has acc's enable: the two are one register)
        if (fl2_v) for (int ch = 0; ch < 4; ch++) begin acc[ch] <= fl3_s[ch]; cv0_P[ch] <= fl3_s[ch]; end
        cv0_p <= fl2_p; cv0_fmt <= fl2_fmt; cv0_lastpix <= fl2_lastpix; cv0_inc <= fl2_inc;
    end

    // ================================================================ CV: P / ((2^n - 1) 2^24) -> float (4 channels)
    // n per format and channel; KD = ceil(2^(32+s) / (2^n - 1)) (s = n, 0 for n = 1): Q = Pn * KD over-estimates by
    // < 2^32, less than a non-exact quotient's distance to any rounding boundary, so RNE of Q is correctly rounded; an
    // exact quotient (2^n - 1 divides P) has zero bits [31+s:32], and its error term, in bits [31:0], is dropped (ties to
    // even). A quotient that is not exact has a one in [31+s:32]. So the sticky bit is the OR of Q's bits from 32 up in
    // both cases, and bits [31:0] are never looked at.
    // Pn has its leading one at bit 31 and KD at bit 32, so Q's is at bit 64 or 63. The result's exponent before rounding
    // is e = msb(P) - s + BIAS - 24 with Q's leading one at 63, one more with it at 64. It is carried beside Q, and
    // cv4 adds the rounding bit to {e, the mantissa's fraction}: a carry out of the fraction leaves it zero and the
    // exponent one higher, which is the mantissa's overflow. The other results come out of the same sum: a zero P has
    // Q = 0, and with e = 0 the sum is 0; the constant 1.0 (alpha of an incomplete texture and of RGB565: P is zero for
    // both) is e = BIAS.
    // With BIAS 63 the least e of a non-zero P is 0 - 8 + 63 - 24 = 31: no result underflows. A narrower exponent
    // (UFL) can: e <= 0 after rounding gives zero.
    localparam bit UFL = (BIAS - 24 - 8 <= 0);
    function automatic [3:0] chn(input [1:0] fmt, input [1:0] ch);
        case (fmt)
            2'd0: chn = 4'd8;
            2'd1: chn = 4'd4;
            2'd2: chn = (ch == 2'd3) ? 4'd1 : 4'd5;
            default: chn = (ch == 2'd1) ? 4'd6 : (ch == 2'd3) ? 4'd0 : 4'd5;   // RGB565: alpha constant 1.0
        endcase
    endfunction
    function automatic [32:0] kd(input [3:0] n);
        case (n)
            4'd8: kd = 33'd4311810306; 4'd4: kd = 33'd4581298450; 4'd5: kd = 33'd4433514629; 4'd6: kd = 33'd4363141381;
            default: kd = 33'd4294967296;
        endcase
    endfunction
    reg cv1_v; reg [31:0] cv1_Pn [0:3]; reg [4:0] cv1_msb [0:3]; reg [3:0] cv1_n [0:3]; reg [3:0] cv1_z;
    reg [32:0] cv1_k [0:3];                                   // KD of the channel's n: the multiplier's operands are both registers
    reg [1:0] cv1_p; reg cv1_lastpix, cv1_inc;
    reg cv2_v; reg [64:0] cv2_Q [0:3]; reg signed [E:0] cv2_e [0:3]; reg [1:0] cv2_p; reg cv2_lastpix;
    // cv3: leading bit, the mantissa's fraction + guard + sticky; cv4: round to nearest even, pack
    reg cv3_v; reg [M-1:0] cv3_mant [0:3]; reg [3:0] cv3_g, cv3_st; reg signed [E:0] cv3_e [0:3]; reg [1:0] cv3_p; reg cv3_lastpix;
    reg [16*W-1:0] obuf = '0;                                 // cleared with each result (not by the reset: an unsampled pixel's
                                                              // value is never used; the initial value keeps X out of a bench)
    // cv4's result: the pixel's four channels
    wire [4*W-1:0] px;
    generate for (gc = 0; gc < 4; gc++) begin : RN
        wire [E+M:0] r = {cv3_e[gc], cv3_mant[gc]} + (E+M+1)'(cv3_g[gc] & (cv3_st[gc] | cv3_mant[gc][0]));
        assign px[gc*W +: W] = (UFL && $signed(r[E+M:M]) <= 0) ? '0 : {1'b0, r[E+M-1:0]};
    end endgenerate
    always @(posedge clk) begin
        if (rst_q) begin cv1_v <= 0; cv2_v <= 0; cv3_v <= 0; res_valid <= 0; end
        else begin cv1_v <= cv0_v; cv2_v <= cv1_v; cv3_v <= cv2_v; res_valid <= cv3_v & cv3_lastpix; end
    end
    always @(posedge clk) begin
        // ---- cv1 ----
        for (int ch = 0; ch < 4; ch++) begin : c1
            reg [4:0] mb; mb = 5'(msb64(64'(cv0_P[ch])));
            cv1_msb[ch] <= mb; cv1_Pn[ch] <= cv0_P[ch] << ~mb;   // (31 - mb)
            cv1_n[ch] <= chn(cv0_fmt, 2'(ch)); cv1_k[ch] <= kd(chn(cv0_fmt, 2'(ch)));
            cv1_z[ch] <= (cv0_P[ch] == 0);
        end
        cv1_p <= cv0_p; cv1_lastpix <= cv0_lastpix; cv1_inc <= cv0_inc;
        // ---- cv2 ----
        for (int ch = 0; ch < 4; ch++) begin : c2
            reg [3:0] s; s = (cv1_n[ch] == 4'd1) ? 4'd0 : cv1_n[ch];
            cv2_Q[ch] <= 65'(cv1_Pn[ch]) * 65'(cv1_k[ch]);
            if ((ch == 3) && (cv1_inc || cv1_n[ch] == 4'd0)) cv2_e[ch] <= (E+1)'(BIAS);
            else if (cv1_z[ch])                              cv2_e[ch] <= '0;
            else                                             cv2_e[ch] <= (E+1)'(int'(cv1_msb[ch]) - int'(s) + BIAS - 24);
        end
        cv2_p <= cv1_p; cv2_lastpix <= cv1_lastpix;
        // ---- cv3 ----
        for (int ch = 0; ch < 4; ch++) begin : c3
            reg [64:0] q; reg hi;
            q = cv2_Q[ch]; hi = q[64];                        // leading bit at 64 (else 63)
            cv3_e[ch]    <= cv2_e[ch] + (E+1)'(hi);
            cv3_mant[ch] <= hi ? q[63 -: M] : q[62 -: M];
            cv3_g[ch]    <= hi ? q[63 - M] : q[62 - M];
            cv3_st[ch]   <= hi ? |q[62-M:32] : |q[61-M:32];
        end
        cv3_p <= cv2_p; cv3_lastpix <= cv2_lastpix;
        // ---- cv4 ----
        if (cv3_v) begin
            obuf[cv3_p*4*W +: 4*W] <= px;
            if (cv3_lastpix) obuf <= '0;                      // a pixel the next quad does not sample returns zeros
        end
        if (RES_Z) res_texels <= '0;                          // (the result's cycle overrides it below)
        if (cv3_v & cv3_lastpix) begin
            res_texels <= obuf;
            res_texels[cv3_p*4*W +: 4*W] <= px;
        end
    end
    // synthesis translate_off
    // the constant 1.0 goes through the sum with Q = 0, and a non-zero P has its leading one where the exponent assumes it
    always @(posedge clk) if (!rst_q && cv1_v) for (int ch = 0; ch < 4; ch++) begin
        if ((cv1_inc || cv1_n[ch] == 4'd0) && !cv1_z[ch]) $fatal(1, "tmu_filter: channel %0d of a constant texel has the sum %h", ch, cv1_Pn[ch]);
        if (!cv1_z[ch] && !cv1_Pn[ch][31]) $fatal(1, "tmu_filter: channel %0d is not normalised (%h)", ch, cv1_Pn[ch]);
    end
    // synthesis translate_on
    assign busy = fl2_v | cv0_v | cv1_v | cv2_v | cv3_v;
endmodule
`default_nettype wire
