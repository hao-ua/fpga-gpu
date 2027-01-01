// vsc_qcol — the vertex core's collector control (a part of shader_core_vs2's frame): for each of the four
// quarter-rate classes (SFU, SIN / COS, convert, IMUL) the count of the results coming back from the units, "the
// collector is full", the register each micro-op fed writes, in order, and the decision which full collector the
// shared result queue takes this cycle. The results themselves are collected in the lane modules, each with its own
// copy of this control.
//   Protocols. x2_valid & x2_qr with the class bits and x2_reg: a quarter-rate micro-op starts its feed (strobe).
//   qc_ov: a class's units deliver a result (strobes). rq_push with rq_sel and qc_m_f: the queue takes class rq_sel's
//   collector, its register = entry rq_sel of qc_m_f (strobe + data, combinational from the collectors' registers).
`default_nettype none
module vsc_qcol #(
    parameter int GAW = 9,                      // a result's register {warp, reg[4:0], comp[1:0]}
    parameter int FIW = 2,                      // a feed cycle's index
    parameter bit QR_UNI = 1'b1,                // every kind's feed is equally long
    parameter int R_SFU = 1, R_SC = 1, R_CVT = 1, R_INT = 1        // lane modules per unit, by kind
)(
    input  wire clk, rst,
    input  wire [3:0]  qc_ov,
    input  wire        x2_valid, x2_qr, x2_sfu, x2_sc, x2_cvt, x2_imul,
    input  wire [GAW-1:0] x2_reg,               // the register the micro-op in X2 writes
    output reg         rq_push,
    output reg  [1:0]  rq_sel,
    output wire [4*GAW-1:0] qc_m_f
);
    wire qr_start = x2_valid & x2_qr;
    // collectors: the 4 results of cycle i land in lanes 4k+i; a collector is full after the 4th cycle and is taken,
    // with the micro-op's meta (queued at the feed start), into ONE shared 8-entry result queue (LUTRAM): one class
    // per cycle, the longest-waiting class first (see shader_core_fs2 for the timing argument; asserted below). A kind
    // with a longer feed fills its collector group by group; with feeds of different lengths every micro-op has
    // reserved its collector's take cycle (tk) and no collector waits.
    // The frame's copy of this control follows whose result is written (the scoreboard's clear, the classes' in-flight
    // counts); the slots, the shadows and the queue's results are in the lane modules, each with its own copy of the
    // same control and of the meta, counted from its units' valids.
    wire [3:0] qc_start = qr_start ? {x2_imul, x2_cvt, x2_sc, x2_sfu} : 4'd0;
    wire [3:0] qc_full, qc_wait; reg [3:0] qc_take;                 // collector full / full since the previous cycle / taken
    wire [GAW-1:0] qc_m [0:3];
    function automatic int k_r(input int c); k_r = (c == 0) ? R_SFU : (c == 1) ? R_SC : (c == 2) ? R_CVT : R_INT; endfunction   // a class's lane modules per unit
    genvar gc;
    generate for (gc = 0; gc < 4; gc = gc + 1) begin : QC
        localparam int FLC = 4 * k_r(gc);                           // the class's feed length = its results per micro-op
        (* keep = "true" *) reg rst_c = 1'b1;                       // the collector control's own reset register
        always @(posedge clk) rst_c <= rst;
        reg [FIW-1:0] cnt; reg full, waitq;
        reg [GAW-1:0] mq [0:1]; reg mq_wp, mq_rp;                   // the registers the ops fed write, in order
        always @(posedge clk) begin
            if (rst_c) begin cnt <= '0; full <= 1'b0; waitq <= 1'b0; mq_wp <= 1'b0; mq_rp <= 1'b0; end
            else begin
                if (qc_start[gc]) mq_wp <= ~mq_wp;
                if (qc_ov[gc]) begin
                    cnt <= cnt + FIW'(1);
                    if (cnt == FIW'(FLC - 1)) begin full <= 1'b1; if (FLC != (1 << FIW)) cnt <= '0; end
                end
                waitq <= full & ~qc_take[gc];
                if (qc_take[gc]) begin full <= 1'b0; mq_rp <= ~mq_rp; end
            end
            if (qc_start[gc]) mq[mq_wp] <= x2_reg;
        end
        assign qc_full[gc] = full; assign qc_wait[gc] = waitq; assign qc_m[gc] = mq[mq_rp];
        // synthesis translate_off
        always @(posedge clk) if (!rst_c && full && waitq && !qc_take[gc]) $fatal(1, "shader_core_vs2: collector %0d waited 2 cycles", gc);
        // feeds of different lengths: the take cycle was reserved, so a full collector is taken at once
        always @(posedge clk) if (!rst_c && !QR_UNI && waitq) $fatal(1, "shader_core_vs2: collector %0d was not taken in its reserved cycle", gc);
        // synthesis translate_on
    end endgenerate
    always @* begin
        rq_push = |qc_full; rq_sel = 2'd0; qc_take = 4'd0;
        for (int c = 3; c >= 0; c--) if (qc_full[c]) rq_sel = 2'(c);
        for (int c = 3; c >= 0; c--) if (qc_full[c] && qc_wait[c]) rq_sel = 2'(c);
        qc_take[rq_sel] = rq_push;
    end
    assign qc_m_f = {qc_m[3], qc_m[2], qc_m[1], qc_m[0]};
endmodule
`default_nettype wire
