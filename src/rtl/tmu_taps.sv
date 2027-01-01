// tmu_taps — the texture unit's taps (a part of tmu24): T0-T4 turn one job (a pixel, a level, a slice) into the
// four taps' word addresses and the job's weight fractions. The stages advance together when t_en (the burst part's
// T4 -> A FIFO has room). The level offsets live here, in a block RAM the front part (tmu_front) writes while it
// computes a sampler's level table; T2c reads it, T3 adds it.
`default_nettype none
module tmu_taps #(
    parameter bit VOL3D = 1'b0                // 3D textures: 0 = no job has a slice (k = 0, no r LINEAR), so the r axis'
                                              // taps, the row offset k M and the slice weight are not built
)(
    input  wire        clk, rst,
    input  wire        t_en,
    // the level table's offsets, written by the front part: entry {sampler, level}
    input  wire        lt_we,
    input  wire [8:0]  lt_wa,
    input  wire [25:0] lt_wd,
    // the job offered by the level-of-detail part (taken when t_en)
    input  wire        j_v,
    input  wire signed [43:0] j_s, j_t, j_r,
    input  wire [11:0] j_w, j_h,
    input  wire [7:0]  j_d,
    input  wire [1:0]  j_ws, j_wt, j_wr,
    input  wire [3:0]  j_lvl,
    input  wire        j_lin,
    input  wire [8:0]  j_lw,
    input  wire        j_first, j_last,
    input  wire [1:0]  j_p,
    input  wire        j_plast, j_cl, j_inc,
    input  wire [4:0]  j_samp,
    input  wire [28:0] j_base,
    input  wire [25:0] j_chain,
    input  wire [2:0]  j_face,
    input  wire [1:0]  j_fmt,
    input  wire        j_zl, j_z,
    // T4: the job's four word addresses (tap k at [k*29 +: 29]), the halves of 16-bit texels, the weight fractions
    output reg         t4_v,
    output wire [4*29-1:0] t4_words,
    output reg  [3:0]  t4_half,
    output reg  [41:0] t4_fr,
    output reg  [1:0]  t4_p, t4_fmt,
    output reg         t4_first, t4_last, t4_lastpix, t4_inc, t4_cl,
    output wire        busy                              // a job is in T0-T4
);
    localparam int CW = 44;
    // the part's own reset register: one cycle behind the input (kept: not merged with the other parts')
    (* keep = "true", max_fanout = 64 *) reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;
    // the level offsets: lt_off[{bank, samp, level}] = word offset of the level in one face; a RAMB18 with a registered
    // read: T2c presents {sampler, level}, T3 uses the offset
    (* ram_style="block" *) reg [25:0] lt_off [0:511];
    reg [25:0] lt_rd;
    always @(posedge clk) if (lt_we) lt_off[lt_wa] <= lt_wd;

    // ================================================================ T0-T4: taps of one pixel and level (and slice)
    reg t0_v, t1_v, t2_v, tb_v, tc_v, t3_v;
    // T1: N, M; s' after the wrap mode; u = s' * N
    function automatic [24:0] wrap_sp(input signed [CW-1:0] sf, input [1:0] wr);
        reg [24:0] mm;
        case (wr)
            2'd1: wrap_sp = (sf < 0) ? 25'd0 : (sf > (CW'(1) << 24)) ? (25'd1 << 24) : 25'(sf);
            2'd2: begin mm = 25'(sf); wrap_sp = mm[24] ? ((26'd1 << 25) - 26'(mm)) : mm; end
            default: wrap_sp = {1'b0, sf[23:0]};
        endcase
    endfunction
    // T0: s', t' after the wrap modes; N, M
    reg [24:0] t0_sp, t0_tp; reg [11:0] t0_n, t0_m; reg [1:0] t0_ws, t0_wt; reg t0_lin;
    reg [1:0] t0_p; reg t0_first, t0_last, t0_lastpix, t0_inc, t0_cl; reg [8:0] t0_lw; reg [3:0] t0_lvl; reg [4:0] t0_samp;
    reg [28:0] t0_base; reg [25:0] t0_chain; reg [2:0] t0_face; reg [1:0] t0_fmt;
    reg [24:0] t0_rp; reg [7:0] t0_d; reg [1:0] t0_wr; reg t0_rl, t0_z;   // r', the level's depth, r LINEAR, the slice index
    // T1: u = s' * N, v = t' * M; the clamp bound N*2^24 - 2^23 (CLAMP_TO_EDGE / MIRRORED_REPEAT)
    reg [36:0] t1_u, t1_v2, t1_hu, t1_hv; reg [11:0] t1_n, t1_m; reg [1:0] t1_ws, t1_wt; reg t1_lin;
    reg [1:0] t1_p; reg t1_first, t1_last, t1_lastpix, t1_inc, t1_cl; reg [8:0] t1_lw; reg [3:0] t1_lvl; reg [4:0] t1_samp;
    reg [28:0] t1_base; reg [25:0] t1_chain; reg [2:0] t1_face; reg [1:0] t1_fmt;
    reg [36:0] t1_w, t1_hw; reg [7:0] t1_d; reg [1:0] t1_wr; reg t1_rl, t1_z;
    // T2: clamped u, v -> integer part + top 8 fraction bits
    reg [12:0] t2_ui, t2_vi; reg [7:0] t2_uf, t2_vf; reg [11:0] t2_n, t2_m; reg [1:0] t2_ws, t2_wt;
    reg [1:0] t2_p; reg t2_first, t2_last, t2_lastpix, t2_inc, t2_lin, t2_cl; reg [8:0] t2_lw; reg [3:0] t2_lvl; reg [4:0] t2_samp;
    reg [28:0] t2_base; reg [25:0] t2_chain; reg [2:0] t2_face; reg [1:0] t2_fmt;
    reg [12:0] t2_ri; reg [7:0] t2_rf, t2_d; reg [1:0] t2_wr; reg t2_rl, t2_z;
    // T2b: tap indices + fractions: LINEAR i0 = floor(u - 1/2) = int(u) - !u[23], alpha = {~u[23], u[22:16]}
    reg [11:0] tb_i0, tb_i1, tb_j0, tb_j1; reg [7:0] tb_a, tb_b; reg [11:0] tb_n;
    reg [1:0] tb_p; reg tb_first, tb_last, tb_lastpix, tb_inc, tb_lin, tb_cl; reg [8:0] tb_lw;
    reg [28:0] tb_base; reg [25:0] tb_chain; reg [2:0] tb_face; reg [1:0] tb_fmt;
    reg [7:0] tb_k0, tb_k1, tb_c; reg [8:0] tb_m; reg tb_z; reg [3:0] tb_lvl; reg [4:0] tb_samp;   // tb_m: M of a 3D level (<= 256)
    // T2c: the row counted across the slices, J = k M + j (k = 0 unless 3D); the job's part of the level weight
    reg [15:0] tc_j0, tc_j1; reg [11:0] tc_i0, tc_i1, tc_n; reg [7:0] tc_a, tc_b;
    reg [1:0] tc_p; reg tc_first, tc_last, tc_lastpix, tc_inc, tc_lin, tc_cl;
    (* shreg_extract = "no" *) reg [8:0] tc_lw;               // kept a flop: as an SRL it costs the 3D weight product behind it 0.8 ns (synthesis)
    reg [28:0] tc_base; reg [25:0] tc_chain; reg [2:0] tc_face; reg [1:0] tc_fmt;
    // T3: row bases, the level's base word; the bilinear fractions travel as such, with their product a b (the 4
    // weights and their level-weight products are formed when the job leaves the job FIFO: it holds the fractions,
    // not 4 x 25-bit weights; with a b beside them each weight is an add there, not a multiply)
    reg [24:0] t3_r0, t3_r1; reg [11:0] t3_i0, t3_i1; reg [7:0] t3_a, t3_b; reg t3_lin; reg [28:0] t3_fb;
    (* use_dsp = "yes" *) reg [15:0] t3_ab;
    reg [1:0] t3_p; reg t3_first, t3_last, t3_lastpix, t3_inc, t3_cl; (* shreg_extract = "no" *) reg [8:0] t3_lw; reg [1:0] t3_fmt;
    // T4: word addresses; {a b, lw, lin, b, a} = the job's weight fractions (42 bits)
    reg [28:0] t4_word [0:3];
    genvar gk;
    generate for (gk = 0; gk < 4; gk++) begin : TW assign t4_words[gk*29 +: 29] = t4_word[gk]; end endgenerate
    function automatic [11:0] ldim(input [11:0] d, input [3:0] l);
        ldim = ((d >> l) == 0) ? 12'd1 : (d >> l);
    endfunction
    function automatic [20:0] clampu(input [36:0] u_in, input [36:0] hi, input [1:0] wr);   // {int part, 8 fraction bits}
        reg [36:0] u; u = u_in;
        if (wr == 2'd1 || wr == 2'd2) begin if (u < (37'd1 << 23)) u = 37'd1 << 23; if (u > hi) u = hi; end
        clampu = {u[36:24], u[23:16]};
    endfunction
    // (i0, i1, alpha) from the integer part and the fraction (tools/tmu_ref.py axis_taps)
    function automatic [31:0] axtap(input [12:0] ui, input [7:0] uf, input [11:0] n, input [1:0] wr, input lin);
        reg signed [13:0] i0; reg [11:0] i1; reg [7:0] a;
        if (!lin) begin i0 = 14'(ui); i1 = 12'(ui); a = 0; end
        else begin
            i0 = $signed({1'b0, ui}) - (uf[7] ? 14'sd0 : 14'sd1); a = {~uf[7], uf[6:0]};
            if (wr == 2'd1 || wr == 2'd2) i1 = (12'(i0) + 12'd1 > n - 12'd1) ? (n - 12'd1) : 12'(i0) + 12'd1;
            else begin
                if (i0 < 0) i0 = 14'(n) - 14'sd1;
                i1 = (12'(i0) + 12'd1 == n) ? 12'd0 : 12'(i0) + 12'd1;
            end
        end
        axtap = {12'(i0), i1, a};
    endfunction
    // T4 -> A: a 4-deep FIFO in the burst part; the tap pipeline advances on its registered count (t_en: no
    // combinational stall path)
    always @(posedge clk) if (t_en) lt_rd <= lt_off[{tb_samp, tb_lvl}];   // level offset: read with T2c, used in T3
    always @(posedge clk) begin
        if (rst_q) begin t0_v <= 0; t1_v <= 0; t2_v <= 0; tb_v <= 0; tc_v <= 0; t3_v <= 0; t4_v <= 0; end
        else if (t_en) begin t0_v <= j_v; t1_v <= t0_v; t2_v <= t1_v; tb_v <= t2_v; tc_v <= tb_v; t3_v <= tc_v; t4_v <= t3_v; end
    end
    always @(posedge clk) begin                               // the stages' data: t_en alone, no reset
        if (t_en) begin
            // ---- T0 ----
            begin : t0b
                reg [11:0] n, m;
                n = ldim(j_w, j_lvl); m = ldim(j_h, j_lvl);
                t0_sp <= wrap_sp(j_s, j_ws); t0_tp <= wrap_sp(j_t, j_wt); t0_n <= n; t0_m <= m;
                t0_rp <= wrap_sp(j_r, j_wr); t0_d <= 8'(ldim(12'(j_d), j_lvl));
            end
            t0_ws <= j_ws; t0_wt <= j_wt; t0_lin <= j_lin; t0_p <= j_p; t0_first <= j_first; t0_last <= j_last;
            t0_lastpix <= j_plast; t0_cl <= j_cl; t0_inc <= j_inc; t0_lw <= j_lw; t0_lvl <= j_lvl; t0_samp <= j_samp;
            t0_base <= j_base; t0_chain <= j_chain; t0_face <= j_face; t0_fmt <= j_fmt;
            t0_wr <= j_wr; t0_rl <= j_zl; t0_z <= j_z;
            // ---- T1 ----
            t1_u <= t0_sp * t0_n; t1_v2 <= t0_tp * t0_m; t1_n <= t0_n; t1_m <= t0_m;
            t1_hu <= ({25'd0, t0_n} << 24) - (37'd1 << 23); t1_hv <= ({25'd0, t0_m} << 24) - (37'd1 << 23);
            t1_ws <= t0_ws; t1_wt <= t0_wt; t1_lin <= t0_lin; t1_p <= t0_p; t1_first <= t0_first; t1_last <= t0_last;
            t1_lastpix <= t0_lastpix; t1_cl <= t0_cl; t1_inc <= t0_inc; t1_lw <= t0_lw; t1_lvl <= t0_lvl; t1_samp <= t0_samp;
            t1_base <= t0_base; t1_chain <= t0_chain; t1_face <= t0_face; t1_fmt <= t0_fmt;
            t1_w <= t0_rp * t0_d; t1_hw <= ({29'd0, t0_d} << 24) - (37'd1 << 23); t1_d <= t0_d; t1_wr <= t0_wr; t1_rl <= t0_rl; t1_z <= t0_z;
            // ---- T2 ----
            {t2_ui, t2_uf} <= clampu(t1_u, t1_hu, t1_ws); {t2_vi, t2_vf} <= clampu(t1_v2, t1_hv, t1_wt);
            t2_n <= t1_n; t2_m <= t1_m; t2_ws <= t1_ws; t2_wt <= t1_wt;
            t2_lin <= t1_lin; t2_p <= t1_p; t2_first <= t1_first; t2_last <= t1_last; t2_lastpix <= t1_lastpix; t2_cl <= t1_cl;
            t2_inc <= t1_inc; t2_lw <= t1_lw; t2_lvl <= t1_lvl; t2_samp <= t1_samp; t2_base <= t1_base; t2_chain <= t1_chain;
            t2_face <= t1_face; t2_fmt <= t1_fmt;
            {t2_ri, t2_rf} <= clampu(t1_w, t1_hw, t1_wr); t2_d <= t1_d; t2_wr <= t1_wr; t2_rl <= t1_rl; t2_z <= t1_z;
            // ---- T2b ----
            begin : t2bb
                reg [31:0] xs, ys, zs;
                xs = axtap(t2_ui, t2_uf, t2_n, t2_ws, t2_lin); ys = axtap(t2_vi, t2_vf, t2_m, t2_wt, t2_lin);
                zs = VOL3D ? axtap(t2_ri, t2_rf, 12'(t2_d), t2_wr, t2_rl) : 32'd0;   // not 3D: depth 1, so k0 = k1 = 0 and, nearest, c = 0
                tb_i0 <= xs[31:20]; tb_i1 <= xs[19:8]; tb_a <= xs[7:0];
                tb_j0 <= ys[31:20]; tb_j1 <= ys[19:8]; tb_b <= ys[7:0];
                tb_k0 <= zs[27:20]; tb_k1 <= zs[15:8]; tb_c <= zs[7:0];
            end
            tb_n <= t2_n; tb_lin <= t2_lin; tb_p <= t2_p; tb_first <= t2_first; tb_last <= t2_last; tb_lastpix <= t2_lastpix; tb_cl <= t2_cl;
            tb_inc <= t2_inc; tb_lw <= t2_lw; tb_base <= t2_base; tb_chain <= t2_chain;
            tb_face <= t2_face; tb_fmt <= t2_fmt; tb_m <= t2_m[8:0]; tb_z <= t2_z; tb_lvl <= t2_lvl; tb_samp <= t2_samp;
            // ---- T2c ----
            begin : t2cb
                reg [16:0] km; reg [8:0] m;
                km = VOL3D ? 17'(tb_z ? tb_k1 : tb_k0) * 17'(tb_m) : 17'd0;
                m = VOL3D ? 9'((18'(tb_lw) * (18'd256 - 18'(tb_c)) + 18'd128) >> 8) : tb_lw;   // (c = 0: the whole level weight)
                tc_j0 <= 16'(km) + 16'(tb_j0); tc_j1 <= 16'(km) + 16'(tb_j1);
                tc_lw <= (VOL3D && tb_z) ? tb_lw - m : m;
            end
            tc_i0 <= tb_i0; tc_i1 <= tb_i1; tc_n <= tb_n; tc_a <= tb_a; tc_b <= tb_b; tc_lin <= tb_lin;
            tc_p <= tb_p; tc_first <= tb_first; tc_last <= tb_last; tc_lastpix <= tb_lastpix; tc_cl <= tb_cl; tc_inc <= tb_inc;
            tc_base <= tb_base; tc_chain <= tb_chain; tc_face <= tb_face; tc_fmt <= tb_fmt;
            // ---- T3 ----
            t3_r0 <= tc_j0 * tc_n; t3_r1 <= tc_j1 * tc_n; t3_i0 <= tc_i0; t3_i1 <= tc_i1;
            t3_a <= tc_a; t3_b <= tc_b; t3_ab <= tc_a * tc_b; t3_lin <= tc_lin;
            t3_fb <= tc_base + 29'(lt_rd) + (tc_face[0] ? 29'(tc_chain) : 29'd0) + (tc_face[1] ? 29'(tc_chain) << 1 : 29'd0)
                                         + (tc_face[2] ? 29'(tc_chain) << 2 : 29'd0);
            t3_p <= tc_p; t3_first <= tc_first; t3_last <= tc_last; t3_lastpix <= tc_lastpix; t3_cl <= tc_cl; t3_inc <= tc_inc; t3_lw <= tc_lw;
            t3_fmt <= tc_fmt;
            // ---- T4 ----
            for (int k = 0; k < 4; k++) begin : t4b
                reg [24:0] T;
                T = 25'((k >= 2) ? t3_r1 : t3_r0) + 25'(k[0] ? t3_i1 : t3_i0);
                t4_word[k] <= t3_fb + ((t3_fmt == 2'd0) ? 29'(T) : 29'(T >> 1));
                t4_half[k] <= T[0];
            end
            t4_fr <= {t3_ab, t3_lw, t3_lin, t3_b, t3_a};
            t4_p <= t3_p; t4_first <= t3_first; t4_last <= t3_last; t4_lastpix <= t3_lastpix; t4_cl <= t3_cl; t4_inc <= t3_inc; t4_fmt <= t3_fmt;
        end
    end
    assign busy = t0_v | t1_v | t2_v | tb_v | tc_v | t3_v | t4_v;
endmodule
`default_nettype wire
