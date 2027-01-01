// fsc_qcol — the fragment core's collector control (a part of shader_core_fs2's frame): for each of the four
// quarter-rate classes (SFU, SIN / COS, convert, IMUL) the count of the results coming back from the units, "the
// collector is full", the meta (whose write it is) of the micro-ops fed, in order, and the decision which full
// collector the shared result queue takes this cycle. The results themselves are collected in the lane modules, each
// with its own copy of this control.
//   Protocols. x2_valid & x2_qr with the class bits and x2_meta: a quarter-rate micro-op starts its feed (strobe).
//   qc_ov: a class's units deliver a result (strobes). rq_push with rq_sel and qc_m_f: the queue takes class rq_sel's
//   collector, its meta = entry rq_sel of qc_m_f (strobe + data, combinational from the collectors' registers).
`default_nettype none
module fsc_qcol #(
    parameter int MW = 25,                      // result meta {warp, scalar address, lanes}
    parameter int QR_INF = 8,                   // micro-ops in flight per quarter-rate class
    parameter int FIW = 2,                      // a feed cycle's index
    parameter bit QR_UNI = 1'b1,                // every kind's feed is equally long
    parameter int R_SFU = 1, R_SC = 1, R_CVT = 1, R_INT = 1,       // lane modules per unit, by kind
    parameter [3:0] QSH = 4'b1111,              // the classes whose collector has the shadow
    parameter [7:0] QORD = {2'd3, 2'd2, 2'd1, 2'd0}   // the order collectors that filled together are taken in
)(
    input  wire clk, rst,
    input  wire [3:0]  qc_ov,
    input  wire        x2_valid, x2_qr, x2_sfu, x2_sc, x2_cvt, x2_imul,
    input  wire [MW-1:0] x2_meta,
    output reg         rq_push,
    output reg  [1:0]  rq_sel,
    output wire [4*MW-1:0] qc_m_f
);
    wire qr_start = x2_valid & x2_qr;
    // collectors: the 4 results of cycle i land in lanes 4k+i; a collector is full after the 4th cycle and is taken,
    // with the micro-op's meta (queued at the feed start), into ONE shared result queue (LUTRAM): one class
    // per cycle, a waiting class first, then in the order QORD. Quarter-rate micro-ops issue at most every 4th cycle,
    // so a class's next results begin the cycle after its collector fills at the earliest and then overwrite a slot
    // per cycle: a collector that may still wait then keeps slot 0 in a shadow (a slot overwritten without one is
    // asserted). A collector fills a fixed number of cycles after its micro-op's start (the unit's latency), so two
    // classes fill together only where their latencies differ by 4 or more: with SFU 15, SIN / COS 12, convert 2,
    // IMUL 3 at most two collectors fill within two cycles and none waits more than one cycle. QR_SHORT's SFU 13 and
    // SIN / COS 9 let those two and one of the other two (which are one cycle apart, never together) fill in the same
    // cycle, and the last of the three in the order waits two cycles. Taken in the order SFU, convert, IMUL, SIN / COS
    // that is always SIN / COS, whose next micro-op cannot have started 4 cycles behind it then (the third class's
    // start is in the way): it loses a slot only on a wait of one, like convert and IMUL, and the SFU never waits.
    // (Every pattern of starts was searched for the slots each order needs.)
    // The queue head drains through the write port on a free cycle; up to QR_INF results per class
    // exist (inf_*), so the queue (4 x QR_INF entries) never overflows, nor a collector's meta queue (QR_INF).
    // A kind with a longer feed (N units for more lane modules) fills its collector group by group in the feed's order;
    // with every kind's feed equally long (QR_UNI) the argument above holds as it stands — the micro-ops are a feed
    // apart, the latencies differ as before, and the slots a waiting collector could lose first are still slot 0 and 1
    // of the first group's lane modules. With feeds of different lengths it does not; then every micro-op has reserved
    // its collector's take cycle at its issue (tk) and no collector waits at all (asserted).
    // The frame's copy of this control queues the results' META (whose write a result is); the slots, the shadows and
    // the results' part of the queue are in the lane modules, each with its own copy of the same control, counted
    // from its units' valids.
    wire [3:0] qc_start = qr_start ? {x2_imul, x2_cvt, x2_sc, x2_sfu} : 4'd0;
    wire [3:0] qc_full, qc_wait; reg [3:0] qc_take;                 // collector full / full since the previous cycle / taken
    wire [MW-1:0] qc_m [0:3];
    function automatic int k_r(input int c); k_r = (c == 0) ? R_SFU : (c == 1) ? R_SC : (c == 2) ? R_CVT : R_INT; endfunction   // a class's lane modules per unit
    localparam int MQW = $clog2(QR_INF);            // a collector's meta queue: QR_INF entries
    genvar gc;
    generate for (gc = 0; gc < 4; gc = gc + 1) begin : QC
        localparam int FLC = 4 * k_r(gc);                           // the class's feed length = its results per micro-op
        (* keep = "true" *) reg rst_c = 1'b1;                       // the collector control's own reset register
        always @(posedge clk) rst_c <= rst;
        reg [FIW-1:0] cnt; reg full, waitq;
        reg [MW-1:0] mq [0:QR_INF-1]; reg [MQW-1:0] mq_wp, mq_rp;   // meta of the ops fed, in order (QR_INF in flight)
        wire sh_w = QSH[gc] & qc_ov[gc] & (cnt == '0) & full & ~qc_take[gc];   // the next stream overwrites slot 0 before the take (the lane modules save it)
        always @(posedge clk) begin
            if (rst_c) begin cnt <= '0; full <= 1'b0; waitq <= 1'b0; mq_wp <= '0; mq_rp <= '0; end
            else begin
                if (qc_start[gc]) mq_wp <= mq_wp + MQW'(1);
                if (qc_ov[gc]) begin
                    cnt <= cnt + FIW'(1);
                    if (cnt == FIW'(FLC - 1)) begin full <= 1'b1; if (FLC != (1 << FIW)) cnt <= '0; end
                end
                waitq <= full & ~qc_take[gc];
                if (qc_take[gc]) begin full <= 1'b0; mq_rp <= mq_rp + MQW'(1); end
            end
            if (qc_start[gc]) mq[mq_wp] <= x2_meta;
        end
        assign qc_full[gc] = full; assign qc_wait[gc] = waitq; assign qc_m[gc] = mq[mq_rp];
        // synthesis translate_off
        // a slot of a collector that is still full overwritten without a shadow: slot 0 of a class that has none, or slot 1
        always @(posedge clk) if (!rst_c && qc_ov[gc] && full && !qc_take[gc] && (cnt != '0 || !QSH[gc]))
            $fatal(1, "shader_core_fs2: collector %0d lost slot %0d", gc, cnt);
        // feeds of different lengths: the take cycle was reserved, so a full collector is taken at once
        always @(posedge clk) if (!rst_c && !QR_UNI && waitq)
            $fatal(1, "shader_core_fs2: collector %0d was not taken in its reserved cycle", gc);
        wire _unused_c = sh_w;
        // synthesis translate_on
    end endgenerate
    always @* begin
        rq_push = |qc_full; rq_sel = 2'd0; qc_take = 4'd0;
        for (int k = 3; k >= 0; k--) if (qc_full[QORD[2*k +: 2]]) rq_sel = QORD[2*k +: 2];
        for (int k = 3; k >= 0; k--) if (qc_full[QORD[2*k +: 2]] && qc_wait[QORD[2*k +: 2]]) rq_sel = QORD[2*k +: 2];
        qc_take[rq_sel] = rq_push;
    end
    assign qc_m_f = {qc_m[3], qc_m[2], qc_m[1], qc_m[0]};
endmodule
`default_nettype wire
