// ag_sprof — where the setup's time goes on board A (a part of a_geom): cumulative counters, read as shares of the
// geometry-busy cycles like the geometry side's profile.
//        0-14 a_setup's taps (its port comment lists them: cycles 0-12, events 13-14); 0 counts only while the
//             geometry side is busy (an idle front with no draw anywhere is not waiting)
//       15 a bin line of the binner's not taken by the write queue (outside the frame's bin clear)
//       16 the geometry side busy with no draw, vertex, setup, push or binner activity (the state queue holding a draw that
//          has not started, a program load, the bin clear)
//       17 a formed triangle's window positions wait for the setup's grant   18 the same for a draw's first triangle (the
//          grant waits for an idle front: a draw boundary)
//       19-21 the front has no vertex (taps 0, 1) while the vertex stage's feed alone is busy / its core computes with no
//          warp finished / a finished warp is being copied out
//       22 the front has no vertex between primitives and no draw is in the vertex stage (the back, the binner, a
//          program load or the bin clear keep the side busy)
//      Each condition is registered once before its counter.
// Ports: every input is a level or a strobe sampled at the clock edge, nothing is answered:
//   a_setup       su_t (its taps, registered there), s_busy, push_valid, pa_grant;
//   a_vertex      dr_busy, prof_vx, vo_valid, pa_req, pa_req_first;
//   ag_ctl        g_busy (combinational there), clearing;
//   tri_binner2   b_busy, its line job bw_valid;   ag_wq   the job's ready bw_ready;
//   STATUS        prof_su (levels, the counters: NSU words of 32 bits, counter 0 in the low word).
`default_nettype none
module ag_sprof #(
    parameter int NSU = 23
)(
    input  wire        clk, rst,
    input  wire [14:0] su_t,
    input  wire        g_busy,
    input  wire        dr_busy,
    input  wire [2:0]  prof_vx,
    input  wire        clearing,
    input  wire        bw_valid, bw_ready,
    input  wire        s_busy, b_busy,
    input  wire        vo_valid, push_valid,
    input  wire        pa_req, pa_req_first, pa_grant,
    output wire [NSU*32-1:0] prof_su
);
    // the part's own reset register: one cycle behind the input
    reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;

    reg [NSU-1:0] su_c; reg [31:0] sc [0:NSU-1];
    reg gb_q, drb_q; reg [2:0] vx_q;
    wire su_nov = su_t[0] | su_t[1];
    always @(posedge clk) begin
        gb_q <= g_busy; drb_q <= dr_busy; vx_q <= prof_vx;
        su_c[0]    <= su_t[0] & gb_q;
        su_c[14:1] <= su_t[14:1];
        su_c[15] <= !clearing && bw_valid && !bw_ready;
        su_c[16] <= g_busy && !(dr_busy | s_busy | b_busy | vo_valid | push_valid);
        su_c[17] <= pa_req && !pa_grant;
        su_c[18] <= pa_req && pa_req_first && !pa_grant;
        su_c[19] <= su_nov & vx_q[0];
        su_c[20] <= su_nov & vx_q[1];
        su_c[21] <= su_nov & vx_q[2];
        su_c[22] <= su_t[0] & gb_q & ~drb_q;
        if (rst_q) for (int i = 0; i < NSU; i++) sc[i] <= 32'd0;
        else for (int i = 0; i < NSU; i++) if (su_c[i]) sc[i] <= sc[i] + 1;
    end
    generate for (genvar si = 0; si < NSU; si++) begin : g_su
        assign prof_su[si*32 +: 32] = sc[si];
    end endgenerate
endmodule
`default_nettype wire
