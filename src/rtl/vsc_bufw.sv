// vsc_bufw — the vertex core's buffered writes (a part of shader_core_vs2's frame): what waits for a free write
// cycle — the shared result queue's entries (the quarter-rate classes' results, whose register each writes, in the
// order their collectors were taken) and the divider's pending result — and the decision which of them takes this
// cycle's write, with its scoreboard clear.
//   Protocols. rq_push with rq_sel, qc_m_f: the queue's write port (vsc_qcol). sched_w: a scheduled result is
//   written this cycle (strobe, vsc_x2). x2_valid & x2_idiv with x2_reg: a divide starts its feed (strobe). v_div:
//   the units return a divider lane (strobe). bw_sfu .. bw_imul / bw_idiv: the decision, strobes, combinational from
//   sched_w, the queue count and the heads. bw_v with bw_w, bw_a: the buffered write of this cycle = its scoreboard
//   clear, combinational (the lane modules take the same decision from their own copies and write the register
//   file). chk_*: the lane modules' own decisions, simulation checks only.
`default_nettype none
module vsc_bufw #(
    parameter int NWARP = 4, WW = 2,            // warps; a warp index
    parameter int NQ = 4,                       // lane modules
    parameter int GAW = 9,                      // a result's register {warp, reg[4:0], comp[1:0]}
    parameter int FIW = 2,                      // a feed cycle's index
    parameter int R_INT = 1                     // lane modules per integer unit
)(
    input  wire clk, rst,
    input  wire        rq_push,
    input  wire [1:0]  rq_sel,
    input  wire [4*GAW-1:0] qc_m_f,
    input  wire        sched_w,
    input  wire        x2_valid, x2_idiv,
    input  wire [GAW-1:0] x2_reg,               // the register the micro-op in X2 writes
    input  wire        v_div,
    output wire        bw_sfu, bw_sc, bw_cvt, bw_imul, bw_idiv,   // a buffered class writes this cycle
    output reg         bw_v,                    // a buffered result at its write
    output reg  [WW-1:0] bw_w,
    output reg  [6:0]  bw_a,
    input  wire [NQ-1:0] chk_rq_push, chk_bw_q, chk_bw_idiv,
    input  wire [NQ*2-1:0] chk_rq_sel,
    input  wire [NQ*GAW-1:0] chk_gpr_wa
);
    (* keep = "true" *) reg rst_u = 1'b1;                              // this part's own reset register
    always @(posedge clk) rst_u <= rst;
    wire [GAW-1:0] qc_m [0:3];
    genvar gc;
    generate for (gc = 0; gc < 4; gc = gc + 1) begin : QM assign qc_m[gc] = qc_m_f[gc*GAW +: GAW]; end endgenerate
    (* ram_style="distributed" *) reg [GAW+2-1:0] rq [0:7];         // {class, register} (the results and their lanes: the lane modules, at their own pointers)
    reg [2:0] rq_wp, rq_rp; reg [3:0] rq_cnt;
    wire bw_q;                                                      // W takes the queue head
    wire [GAW+2-1:0] rq_h = rq[rq_rp];
    wire [1:0] bw_qcls = rq_h[GAW +: 2];
    always @(posedge clk) begin
        if (rst_u) begin rq_wp <= 3'd0; rq_rp <= 3'd0; rq_cnt <= 4'd0; end
        else begin
            if (rq_push) rq_wp <= rq_wp + 3'd1;
            if (bw_q) rq_rp <= rq_rp + 3'd1;
            rq_cnt <= rq_cnt + 4'(rq_push) - 4'(bw_q);
        end
        if (rq_push) rq[rq_wp] <= {rq_sel, qc_m[rq_sel]};
    end
    // synthesis translate_off
    always @(posedge clk) if (!rst_u && rq_push && rq_cnt == 4'd8 && !bw_q) $fatal(1, "shader_core_vs2: result queue overflow");
    // synthesis translate_on
    // divider result (one in flight): the units return a warp's lanes in the feed's order, one lane each per cycle
    // (4 cycles with a unit per lane module: lanes 4k + i in cycle i), assembled in the lane modules (each counts the
    // lanes itself); the next IDIV waits for this write (inf_idiv) and for the units (idiv_ready)
    reg idiv_pend; reg [GAW-1:0] idiv_m; reg [FIW-1:0] idv_i;
    always @(posedge clk) begin
        if (rst_u) begin idiv_pend <= 1'b0; idv_i <= '0; end
        else begin
            if (v_div) begin
                idv_i <= idv_i + FIW'(1);
                if (idv_i == FIW'(4*R_INT - 1)) begin idiv_pend <= 1'b1; if (4*R_INT != (1 << FIW)) idv_i <= '0; end
            end else if (bw_idiv) idiv_pend <= 1'b0;
        end
        if (x2_valid & x2_idiv) idiv_m <= x2_reg;
    end
    // ================================================================ W: the buffered write of this cycle
    // scheduled results first (they never collide: the write slots were reserved at S), then one buffered result: the
    // result queue's head, else the divider's pending result
    assign bw_q    = ~sched_w & (rq_cnt != 4'd0);
    assign bw_sfu  = bw_q & (bw_qcls == 2'd0);
    assign bw_sc   = bw_q & (bw_qcls == 2'd1);
    assign bw_cvt  = bw_q & (bw_qcls == 2'd2);
    assign bw_imul = bw_q & (bw_qcls == 2'd3);
    assign bw_idiv = ~sched_w & ~bw_q & idiv_pend;
    // a buffered result at its write: its register
    always @* begin
        bw_v = bw_q | bw_idiv;
        {bw_w, bw_a} = bw_q ? rq_h[GAW-1:0] : bw_idiv ? idiv_m : GAW'(0);
    end
    // synthesis translate_off
    always @(posedge clk) if (!rst_u && v_div && idiv_pend && !bw_idiv) $fatal(1, "shader_core_vs2: divider result overrun");
    genvar gm;
    generate for (gm = 0; gm < NQ; gm = gm + 1) begin : CK
        wire m_rq_push = chk_rq_push[gm], m_bw_q = chk_bw_q[gm], m_bw_idiv = chk_bw_idiv[gm];
        wire [1:0] m_rq_sel = chk_rq_sel[gm*2 +: 2];
        wire [GAW-1:0] m_gpr_wa = chk_gpr_wa[gm*GAW +: GAW];
        // the module's own copies of the frame's decisions: what the result queue takes, the buffered write and its register
        always @(posedge clk) if (!rst_u) begin
            if (m_rq_push !== rq_push || (rq_push && m_rq_sel !== rq_sel))
                $fatal(1, "shader_core_vs2: lane module %0d takes a collector the frame does not", gm);
            if (m_bw_q !== bw_q || m_bw_idiv !== bw_idiv)
                $fatal(1, "shader_core_vs2: lane module %0d decides another buffered write than the frame", gm);
            if (bw_v && m_gpr_wa !== {bw_w, bw_a})
                $fatal(1, "shader_core_vs2: lane module %0d writes a buffered result to another register than the frame clears", gm);
        end
    end endgenerate
    // synthesis translate_on
endmodule
`default_nettype wire
