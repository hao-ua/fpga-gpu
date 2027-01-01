// bac_status — board A's STATUS vector: STATUS_WORDS words of 32 bits, sent in STATUS datagrams and readable over
// JTAG (tools/a_status_jtag.tcl). Combinational: every word is a counter, a flag set or a field of another block, put
// in its place (fb_pkg lists the layouts).
`default_nettype none
module bac_status
    import fb_pkg::*;
#(
    parameter [31:0] BUILD_ID   = 32'd0,
    parameter int    RING_LOG2  = 21,           // the ingress ring: 2**RING_LOG2 bursts
    parameter int    VS_NSC     = -1,           // the vertex core's SIN / COS units (0: none)
    parameter int    VS_NINT    = -1,           // its integer units (0: none)
    parameter bit    VS_INT_DIV = 1'b1          // its integer divider
) (
    input  wire [31:0]  uptime_ms,
    // Ethernet, PHY, address
    input  wire         ip_leased, ip_valid,
    input  wire [3:0]   dhcp_state,
    input  wire [4:0]   phyad, idelay_tap,
    input  wire         adv1000, rxdly, link_ok, host_valid, mdio_init_done, duplex, link_up, calib_done,
    input  wire [1:0]   speed,
    input  wire [15:0]  bmsr, physr,
    input  wire [32*14-1:0] cnt,
    input  wire [31:0]  mdio_polls, snap_age, ip_addr,
    // protocol engine, ingress queue, dispatcher, reply writer
    input  wire [31:0]  exp_seq, c_acc, c_dup, c_gap, c_full, c_bad, c_ack,
    input  wire [RING_LOG2:0] q_used,
    input  wire [31:0]  c_cmds, c_errs, last_err, last_err_seq, mt_last, c_fwd, c_hdr_wait, c_gwait,
    input  wire [31:0]  c_sent, c_dropped,
    // board B's STATUS words and the board link
    input  wire [B_LSTAT_WORDS*32-1:0] b_stat,
    input  wire         b_alive,
    input  wire [7:0]   l_eye, l_phase, l_train_cnt,
    input  wire         l_guard_fail, l_tx_enabled, l_training, l_far_up, l_trained, l_lock,
    input  wire [31:0]  c_bev, c_bstat, l_crc, l_par, l_disc, l_retx, linkctl, l_parmap, l_drops, l_frm, l_xoff, l_rx_words,
    input  wire [8*32-1:0] l_diag,
    input  wire [31:0]  cr_sent, cr_consumed, c_credit_wait, c_cur_sent, c_sync,
    // geometry stage and render stream
    input  wire         g_rbusy, g_busy, g_bin_ovf, g_rec_ovf, g_err_stack,
    input  wire [19:0]  g_tri_count,
    input  wire [31:0]  g_c_quads, cr_rs_sent, cr_rs_consumed, c_rs_pkts, c_rs_wait, g_c_vis, g_c_bskip,
    input  wire [13*32-1:0] g_prof,
    input  wire [6*32-1:0]  g_c_cz,
    input  wire [23*32-1:0] g_prof_su,
    // the core's own cycle counters
    input  wire [31:0]  pa_geom, pa_render, pa_rsfull, m_cwait, m_wwait, m_rwsw,
    output wire [STATUS_WORDS*32-1:0] status_vec
);
    localparam int RING = 1 << RING_LOG2;
    wire [RING_LOG2:0] q_free = RING - q_used;
    // bits 31 / 30: the vertex core lacks SIN / COS / the integer divider (the libraries' compilers then replace those ops):
    // set when no unit of the kind is attached (VS_NSC 0 / VS_NINT 0 or VS_INT_DIV 0), 0 on the boards
    wire        fl_nosc = (VS_NSC == 0), fl_nodiv = (VS_NINT == 0) || !VS_INT_DIV;
    wire [31:0] flags = {fl_nosc, fl_nodiv, 3'h0, ip_leased, ip_valid, dhcp_state, phyad, 1'b0, adv1000, rxdly, idelay_tap, link_ok,
                         host_valid, mdio_init_done, duplex, speed, link_up, calib_done};
    wire [31:0] sw [0:STATUS_WORDS-1];
    assign sw[0]  = STATUS_LAYOUT;
    assign sw[1]  = BUILD_ID;
    assign sw[2]  = uptime_ms;
    assign sw[3]  = flags;
    assign sw[4]  = {bmsr, physr};
    genvar gi;
    generate for (gi = 0; gi < 14; gi = gi + 1) begin : g_cnt
        assign sw[5 + gi] = cnt[32*gi +: 32];
    end endgenerate
    assign sw[19] = exp_seq;
    assign sw[20] = c_acc;
    assign sw[21] = c_dup;
    assign sw[22] = c_gap;
    assign sw[23] = c_full;
    assign sw[24] = c_bad;
    assign sw[25] = c_ack;
    assign sw[26] = 32'(q_used);
    assign sw[27] = calib_done ? 32'({q_free, 5'b00000}) : 32'h0;
    assign sw[28] = c_cmds;
    assign sw[29] = c_errs;
    assign sw[30] = last_err;
    assign sw[31] = last_err_seq;
    assign sw[32] = mt_last;
    assign sw[33] = mdio_polls;
    assign sw[34] = snap_age;
    assign sw[35] = c_sent;
    assign sw[36] = c_dropped;
    // board B (from its STATUS packets, see board_b_core) and the board link
    assign sw[37] = b_stat[0*32 +: 32];              // B flags
    assign sw[38] = b_stat[1*32 +: 32];              // B frames
    assign sw[39] = b_stat[3*32 +: 32];              // B measured pixel clock, kHz
    assign sw[40] = {b_stat[2*32 +: 16], b_stat[5*32 +: 16]};   // {B underruns, B mode errors}
    assign sw[41] = b_stat[7*32 +: 32];              // B command processor {errors, commands}
    assign sw[42] = {l_eye, l_phase, 8'h0, 1'b0, l_guard_fail, l_tx_enabled, l_training, l_far_up, l_trained,
                     l_lock, b_alive};
    assign sw[43] = c_fwd;                           // commands forwarded to B
    assign sw[44] = c_bev;                           // B events relayed to the host
    assign sw[45] = c_bstat;                         // B status packets
    assign sw[46] = {l_crc[15:0], l_par[15:0]};      // A receiver: CRC / parity events
    assign sw[47] = {l_disc[15:0], l_retx[15:0]};    // A: packets discarded by our receiver, our TX rewinds
    // layout 3: link diagnostics (link_rx_diag on A's receiver), B's receiver and transfer counters
    assign sw[48] = linkctl;                         // REG_LINKCTL (b0 = fill words on A's transmit lane)
    assign sw[49] = l_parmap;                        // A receiver parity errors per half {.., high, low}
    genvar gd;
    generate for (gd = 0; gd < 8; gd = gd + 1) begin : g_diag
        assign sw[50 + gd] = l_diag[gd*32 +: 32];    // bursts, after long gap, histogram, last error, last word,
    end endgenerate                                  // fill words, fill parity errors, parity errors (real words)
    assign sw[58] = l_drops;                         // A receiver lock losses
    assign sw[59] = {l_frm[15:0], 8'h0, l_train_cnt}; // A receiver frame errors, trainings
    assign sw[60] = b_stat[8*32 +: 32];              // B receiver {CRC, parity}
    assign sw[61] = b_stat[9*32 +: 32];              // B {trainings, fill on, parity errors (real words)}
    assign sw[62] = b_stat[10*32 +: 32];             // B images created
    assign sw[63] = b_stat[11*32 +: 32];             // B pixels written (WRITE_IMAGE)
    // layout 4: B's receive diagnostics, XOFF / ARQ / word counters of both boards (B's from its STATUS words 12-19)
    assign sw[64] = b_stat[12*32 +: 32];             // B receiver histogram {pos 0, pos 1-3, pos 4+, after long gap}
    assign sw[65] = b_stat[13*32 +: 32];             // B receiver last error {gap, pos, 3'b0, last, parity flags}
    assign sw[66] = b_stat[14*32 +: 32];             // B receiver parity errors per half {hi PAR1, hi PAR0, lo PAR1, lo PAR0}
    assign sw[67] = b_stat[15*32 +: 32];             // B RX FIFO XOFF events (forward lane paused A)
    assign sw[68] = b_stat[16*32 +: 32];             // B transmitter {timeouts, rewinds}
    assign sw[69] = b_stat[17*32 +: 32];             // B receiver {NAKs requested, packets discarded}
    assign sw[70] = b_stat[18*32 +: 32];             // B CMD packets received (compare with sw[43])
    assign sw[71] = b_stat[19*32 +: 32];             // B words received (forward lane, real words)
    assign sw[72] = l_xoff;                          // A RX FIFO XOFF events (backward lane paused B)
    assign sw[73] = {l_disc[31:16], l_retx[31:16]};  // A receiver NAKs requested, A transmitter timeouts
    assign sw[74] = l_rx_words;                      // A words received (backward lane, real words)
    assign sw[75] = ip_valid ? ip_addr : 32'h0;      // layout 11: the IPv4 address in use (0 = none yet)
    // layout 5: credit flow control, cursor fast path, palette and READ / FILL / COPY counters
    assign sw[76] = cr_sent;                         // A CMD words sent to B
    assign sw[77] = cr_consumed;                     // CMD words B reported as taken (CREDIT packets)
    assign sw[78] = c_credit_wait;                   // A cycles a CMD packet waited for credit
    assign sw[79] = {c_cur_sent[15:0], c_sync[15:0]};     // {cursor fast-path packets sent, credit SYNC packets sent}
    assign sw[80] = b_stat[20*32 +: 32];             // B CMD words taken from its command buffer
    assign sw[81] = b_stat[21*32 +: 32];             // B {cursor fast-path packets received, palette publishes}
    assign sw[82] = b_stat[22*32 +: 32];             // B {cursor commands, READ / FILL / COPY operations}
    assign sw[83] = b_stat[23*32 +: 32];             // B READ / FILL / COPY pixels
    // layout 6: A's geometry stage
    assign sw[84] = {10'd0, g_rbusy, g_busy, g_tri_count};    // {render side busy, geometry busy, triangle records since FRAME_BEGIN}
    assign sw[85] = {29'd0, g_bin_ovf, g_rec_ovf, g_err_stack};   // sticky flags: bin pool / band count overflow, record region overflow (per frame), the vertex core's stack violation
    assign sw[86] = g_c_quads;                       // quads of the last frame's render stream
    assign sw[87] = {16'(cr_rs_sent - cr_rs_consumed), c_rs_pkts[15:0]};   // {render beats in flight to B, RSTREAM packets}
    // layout 7: B's render engine cycle counters of its last frame (its STATUS words 24-31:
    // frame, flush, band change, draw change, FS busy, band set-up, stream empty, ROP stall), then A's cumulative cycle
    // counters (the host takes deltas): geometry side busy, render side (band walk) busy, render beats waiting for B's
    // credit, a_render stalled by the full render FIFO
    genvar gp;
    generate for (gp = 0; gp < 8; gp = gp + 1) begin : g_bperf
        assign sw[88 + gp] = b_stat[(24 + gp)*32 +: 32];
    end endgenerate
    assign sw[96] = pa_geom;
    assign sw[97] = pa_render;
    assign sw[98] = c_rs_wait;
    assign sw[99] = pa_rsfull;
    assign sw[100] = g_c_vis;                        // layout 9: primitive-band visits of A's walk, cumulative (layout 8: culled quads)
    // layout 10: the geometry side's profile — 13 cumulative counters from a_geom (its comment lists them: loader,
    // shadow copy, feed, feed's refused reads, vertex core, assembler, vertex waiting for setup, setup, push waiting for the
    // binner, binner, bin clear, {loads, draws}, primitives into setup), then the dispatcher's idle cycles (no command queued)
    // and its cycles spent waiting in D_GWAIT for a geometry command
    generate for (gi = 0; gi < 13; gi = gi + 1) begin : g_aprof
        assign sw[101 + gi] = g_prof[gi*32 +: 32];
    end endgenerate
    assign sw[114] = c_hdr_wait;
    assign sw[115] = c_gwait;
    // layout 12: the render side's coarse depth and TRI items, cumulative (a_render): quads culled, quads sent, TRI items sent,
    // TRI items held back and dropped (no quad followed), TRI items sent for a visit that then sent no quad, blocks lowered
    generate for (gi = 0; gi < 6; gi = gi + 1) begin : g_cz
        assign sw[116 + gi] = g_c_cz[gi*32 +: 32];
    end endgenerate
    assign sw[122] = g_c_bskip;                      // layout 13: bands the walk left out (nothing binned, no clear), cumulative
    // layout 14: where the setup's time goes, cumulative (a_geom lists words 123-145), then the DDR controller's side of
    // every port: commands it refused (app_en without app_rdy), write data it refused, and the switches between reads and
    // writes among the commands it took (each costs the DDR bus a turnaround)
    generate for (gi = 0; gi < 23; gi = gi + 1) begin : g_su
        assign sw[123 + gi] = g_prof_su[gi*32 +: 32];
    end endgenerate
    assign sw[146] = m_cwait;
    assign sw[147] = m_wwait;
    assign sw[148] = m_rwsw;
    generate for (gi = 0; gi < STATUS_WORDS; gi = gi + 1) begin : g_vec
        assign status_vec[gi*32 +: 32] = sw[gi];
    end endgenerate
endmodule
`default_nettype wire
