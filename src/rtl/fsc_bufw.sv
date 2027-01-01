// fsc_bufw — the fragment core's buffered writes (a part of shader_core_fs2's frame): what waits for a free write
// cycle — the shared result queue's meta (the quarter-rate classes' results, in the order their collectors were
// taken), the divider's pending result, the complete TEX entries (fsc_tex) — and the decision which of them takes the
// next cycle's write slot, with the scoreboard clear of the buffered write of this cycle.
//   Protocols. rq_push with rq_sel, qc_m_f: the queue's write port (fsc_qcol). wb_busy[1]: next cycle's write slot is
//   reserved (level). v_div: the units return a divider lane (strobe). tc_done, rs_rp, tm_w, tm_rd, tex_wc, tm_l:
//   the TEX drain's head (levels). bw_q / bw_sfu .. bw_imul / bw_idiv / bw_tex: the decision, strobes, combinational
//   from wb_busy, the queue count and the heads. bn_v with bn_a, bn_l: the buffered write decided now (the lane
//   modules register it; they take the same decision from their own copies). bw_v with bw_w, bw_a: its scoreboard
//   clear, a cycle later (registers). chk_*: the lane modules' own decisions, simulation checks only.
`default_nettype none
module fsc_bufw import fsc_pkg::*; #(
    parameter int NL = 16,
    parameter int NWARP = 4, WW = 2,            // warps; a warp index
    parameter int NQ = 4,                       // lane modules
    parameter int MW = 25,                      // result meta {warp, scalar address, lanes}
    parameter int QR_INF = 8,                   // micro-ops in flight per quarter-rate class
    parameter int TEXQ = 8, TQW = 3,            // TEX entries; an entry pointer
    parameter int FIW = 2,                      // a feed cycle's index
    parameter int R_INT = 1                     // lane modules per integer unit
)(
    input  wire clk, rst,
    input  wire        rq_push,
    input  wire [1:0]  rq_sel,
    input  wire [4*MW-1:0] qc_m_f,
    input  wire [WBW-1:0] wb_busy,
    input  wire        x2_valid, x2_idiv,
    input  wire [MW-1:0] x2_meta,
    input  wire        v_div,
    input  wire [TEXQ-1:0] tc_done,
    input  wire [TQW-1:0] rs_rp,
    input  wire [WW-1:0] tm_w,
    input  wire [4:0]  tm_rd,
    input  wire [1:0]  tex_wc,
    input  wire [NL-1:0] tm_l,
    output wire        bw_q, bw_sfu, bw_sc, bw_cvt, bw_imul, bw_idiv, bw_tex,
    output reg         bn_v,                    // the buffered write decided now
    output reg  [WW+6:0] bn_a,
    output reg  [NL-1:0] bn_l,
    output reg         bw_v,                    // a buffered result at its write
    output reg  [WW-1:0] bw_w,
    output reg  [6:0]  bw_a,
    input  wire [NQ-1:0] chk_rq_push, chk_bw_q, chk_bw_idiv, chk_bw_tex,
    input  wire [NQ*2-1:0] chk_rq_sel
);
    localparam int GAW = WW + 7;                                    // {warp, reg[4:0], comp[1:0]}
    localparam int RQD = 4*QR_INF, RQW = $clog2(RQD);   // the result queue: every class's QR_INF results
    (* keep = "true" *) reg rst_u = 1'b1;                              // this part's own reset register
    always @(posedge clk) rst_u <= rst;
    wire [MW-1:0] qc_m [0:3];
    genvar gc;
    generate for (gc = 0; gc < 4; gc = gc + 1) begin : QM assign qc_m[gc] = qc_m_f[gc*MW +: MW]; end endgenerate
    (* ram_style="distributed" *) reg [MW+2-1:0] rq [0:RQD-1];      // {class, meta}: QR_INF results of each of the 4 classes (the results themselves: the lane modules, at their own pointers)
    reg [RQW-1:0] rq_wp, rq_rp; reg [RQW:0] rq_cnt;
    wire [MW+2-1:0] rq_h = rq[rq_rp];
    wire [1:0] bw_qcls = rq_h[MW +: 2];
    always @(posedge clk) begin
        if (rst_u) begin rq_wp <= '0; rq_rp <= '0; rq_cnt <= '0; end
        else begin
            if (rq_push) rq_wp <= rq_wp + RQW'(1);
            if (bw_q) rq_rp <= rq_rp + RQW'(1);
            rq_cnt <= rq_cnt + (RQW+1)'(rq_push) - (RQW+1)'(bw_q);
        end
        if (rq_push) rq[rq_wp] <= {rq_sel, qc_m[rq_sel]};
    end
    // synthesis translate_off
    always @(posedge clk) if (!rst_u && rq_push && rq_cnt == (RQW+1)'(RQD) && !bw_q) $fatal(1, "shader_core_fs2: result queue overflow");
    initial if (QR_INF != 2 && QR_INF != 4 && QR_INF != 8) $fatal(1, "shader_core_fs2: QR_INF is 2, 4 or 8");
    // synthesis translate_on
    // divider result (one in flight): the units return a warp's lanes in the feed's order, one lane each per cycle
    // (4 cycles with a unit per lane module: lanes 4k + i in cycle i), assembled in the lane modules (each counts the
    // lanes itself); the next IDIV waits for this write (inf_idiv) and for the units (idiv_ready)
    reg idiv_pend; reg [MW-1:0] idiv_m; reg [FIW-1:0] idv_i;
    always @(posedge clk) begin
        if (rst_u) begin idiv_pend <= 1'b0; idv_i <= '0; end
        else begin
            if (v_div) begin
                idv_i <= idv_i + FIW'(1);
                if (idv_i == FIW'(4*R_INT - 1)) begin idiv_pend <= 1'b1; if (4*R_INT != (1 << FIW)) idv_i <= '0; end
            end else if (bw_idiv) idiv_pend <= 1'b0;
        end
        if (x2_valid & x2_idiv) idiv_m <= x2_meta;
    end
    // ================================================================ W: the write port's decisions
    // Scheduled results first (they never collide: the write slots were reserved at S), then one buffered result.
    // The buffered classes decide one cycle AHEAD of their write (otherwise the result queue's head pointer -> its
    // LUTRAM -> the write bus into 48 register-file block RAMs and the 128 x 8 pending clears, and the TEX staging's
    // component select on the same bus, are too long for one cycle at 120 MHz): a decision takes NEXT cycle's
    // write slot — free when wb_busy[1] is clear (an issue now reserves slots two or more cycles out) — and the
    // scoreboard clear comes from the w2_* registers that cycle. The queue pop, the divider's clear and the TEX
    // staging's bookkeeping stay at the decision; a buffered result lands one cycle after its decision.
    // The lane modules make the same decision from their own copies (a scheduled write next cycle shows in their
    // delay lines as it does in wb_busy[1]) and pick the value; the frame hands over whose write it is (bn_a, bn_l).
    wire bw_free   = ~wb_busy[1];
    assign bw_q    = bw_free & (rq_cnt != '0);
    assign bw_sfu  = bw_q & (bw_qcls == 2'd0);
    assign bw_sc   = bw_q & (bw_qcls == 2'd1);
    assign bw_cvt  = bw_q & (bw_qcls == 2'd2);
    assign bw_imul = bw_q & (bw_qcls == 2'd3);
    assign bw_idiv = bw_free & ~bw_q & idiv_pend;
    assign bw_tex  = bw_free & ~bw_q & ~idiv_pend & tc_done[rs_rp];
    reg  [GAW-1:0] w2_a;                                            // the write register's address this cycle
    reg  w2_b;                                                      // ... a buffered result is written this cycle
    always @* begin
        bn_v = 1'b0; bn_a = '0; bn_l = '0;
        if (bw_q)         begin bn_v = 1'b1; {bn_a, bn_l} = rq_h[MW-1:0]; end
        else if (bw_idiv) begin bn_v = 1'b1; {bn_a, bn_l} = idiv_m; end
        else if (bw_tex)  begin bn_v = 1'b1; bn_a = {tm_w, tm_rd, tex_wc}; bn_l = tm_l; end
    end
    // WR_LATE: a late one-cycle result takes the lane modules' write register in the cycle before its reserved write
    // cycle (no buffered result decides then: wb_busy[1] is set); it is a scheduled write — its scoreboard clear came
    // from the delay line a cycle ahead, so it is not a buffered clear (w2_b).
    always @(posedge clk) begin
        if (rst_u) w2_b <= 1'b0; else w2_b <= bn_v;
        w2_a <= bn_a;
    end
    always @* begin
        bw_v = w2_b; {bw_w, bw_a} = w2_a;
    end
    // synthesis translate_off
    always @(posedge clk) if (!rst_u && v_div && idiv_pend && !bw_idiv) $fatal(1, "shader_core_fs2: divider result overrun");
    genvar gm;
    generate for (gm = 0; gm < NQ; gm = gm + 1) begin : CK
        wire m_rq_push = chk_rq_push[gm], m_bw_q = chk_bw_q[gm], m_bw_idiv = chk_bw_idiv[gm], m_bw_tex = chk_bw_tex[gm];
        wire [1:0] m_rq_sel = chk_rq_sel[gm*2 +: 2];
        // the module's own copies of the frame's decisions: what the result queue takes, the buffered write
        always @(posedge clk) if (!rst_u) begin
            if (m_rq_push !== rq_push || (rq_push && m_rq_sel !== rq_sel))
                $fatal(1, "shader_core_fs2: lane module %0d takes a collector the frame does not", gm);
            if (m_bw_q !== bw_q || m_bw_idiv !== bw_idiv || m_bw_tex !== bw_tex)
                $fatal(1, "shader_core_fs2: lane module %0d decides another buffered write than the frame", gm);
        end
    end endgenerate
    // synthesis translate_on
endmodule
`default_nettype wire
