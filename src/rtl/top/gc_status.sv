// gc_status — the one-chip core's STATUS vector: STATUS_WORDS words of 32 bits, sent in STATUS datagrams.
// Combinational: every word is a counter, a flag set or a field of another block, put in its place.
// The words keep the places the two-board design gives them (fb_pkg lists the layouts), so the host's tools and
// libraries read both designs. This design has no board link: the words that describe one read 0. The two
// indications the host waits for before it uses the pixel side are constants (flags bit 7, word 42), and the words
// of the link's flow control hold the core's own queues:
//   3   flags; bit 29 = one address space (the geometry side's buffers and the pixel side's images share one memory)
//   71 / 72  the host's heap in that space, bytes: first address / the address after its last
//   37  the pixel side's flags (the two-board design's board B flags)
//   42  the pixel side is up (constant)  44  pixel-side events sent to the host   45  the uptime (a count that runs)
//   70  commands the command processor took (compare with 43, the commands queued for it)
//   73 / 74  the render engine's draw changes in its last frame: cycles of the wait for the bank / draw states loaded
//   76 / 77 / 80  command words queued / taken / taken    78  cycles a command word waited for the queue
//   79  {cursor moves on the fast path, wipes}            87  {beats in the render stream queue, 0}
`default_nettype none
module gc_status
    import fb_pkg::*;
#(
    parameter [31:0] BUILD_ID   = 32'd0,
    parameter int    RING_LOG2  = 21,           // the ingress ring: 2**RING_LOG2 bursts
    parameter [31:0] HEAP_LO    = 32'h0,        // the host's heap, bytes: [HEAP_LO, HEAP_HI)
    parameter [31:0] HEAP_HI    = 32'h0,
    parameter int    VS_NSC     = -1,           // the vertex core's SIN / COS units (0: none)
    parameter int    VS_NINT    = -1,           // its integer units (0: none)
    parameter bit    VS_INT_DIV = 1'b1,         // its integer divider
    parameter int    FS_NSC     = -1,           // the same of the fragment core
    parameter int    FS_NINT    = -1,
    parameter bit    FS_INT_DIV = 1'b1,
    parameter bit    FS_XCLAMP  = 1'b0,         // the fragment core has CLAMP
    parameter bit    FS_XSFU    = 1'b1          // it has SQRT / RCPM / RSQM
) (
    input  wire [31:0]  uptime_ms,
    // Ethernet, PHY, address
    input  wire         ip_leased, ip_valid,
    input  wire [3:0]   dhcp_state,
    input  wire [4:0]   phyad, idelay_tap,
    input  wire         adv1000, rxdly, host_valid, mdio_init_done, duplex, link_up, calib_done,
    input  wire [1:0]   speed,
    input  wire [15:0]  bmsr, physr,
    input  wire [32*14-1:0] cnt,
    input  wire [31:0]  mdio_polls, snap_age, ip_addr,
    // protocol engine, ingress queue, dispatcher, reply writer
    input  wire [31:0]  exp_seq, c_acc, c_dup, c_gap, c_full, c_bad, c_ack,
    input  wire [RING_LOG2:0] q_used,
    input  wire [31:0]  c_cmds, c_errs, last_err, last_err_seq, mt_last, c_fwd, c_hdr_wait, c_gwait,
    input  wire [31:0]  c_sent, c_dropped,
    // the queues between the two sides
    input  wire [31:0]  cq_in, cq_out, cq_cmds, cq_wait, c_pev, c_wipes,
    input  wire [15:0]  rs_level,
    // display, command processor, engines
    input  wire [31:0]  c_pres,
    input  wire         lock_fail, cur_valid, mode_busy, video_on, mmcm_locked,
    input  wire [2:0]   cur_mode,
    input  wire [31:0]  cur_tag,
    input  wire [31:0]  st_frames, st_underruns, st_pix_khz, st_mode_ok, st_mode_err,
    input  wire [31:0]  st_pal_pub, st_cur_cmds, st_fast_moves,
    input  wire         cp_busy, x_busy,
    input  wire [15:0]  cp_cmds, cp_errs,
    input  wire [31:0]  cp_images, iw_pixels, xf_ops, xf_pixels,
    // render engine
    input  wire         rd_err_stack, rd_busy,
    input  wire [255:0] rd_perf,
    input  wire [63:0]  rd_perf_dc,
    // geometry stage and render stream
    input  wire         g_rbusy, g_busy, g_bin_ovf, g_rec_ovf, g_err_stack,
    input  wire [19:0]  g_tri_count,
    input  wire [31:0]  g_c_quads, g_c_vis, g_c_bskip,
    input  wire [13*32-1:0] g_prof,
    input  wire [6*32-1:0]  g_c_cz,
    input  wire [23*32-1:0] g_prof_su,
    // the core's own cycle counters
    input  wire [31:0]  pa_geom, pa_render, pa_rsfull, m_cwait, m_wwait, m_rwsw,
    output wire [STATUS_WORDS*32-1:0] status_vec
);
    localparam int RING = 1 << RING_LOG2;
    wire [RING_LOG2:0] q_free = RING - q_used;
    // bits 31 / 30: the vertex core lacks SIN / COS / the integer divider (the libraries' compilers then replace those
    // ops); bit 29: one address space; bit 7 (the pixel side is present): always set
    wire        fl_nosc = (VS_NSC == 0), fl_nodiv = (VS_NINT == 0) || !VS_INT_DIV;
    wire [31:0] flags = {fl_nosc, fl_nodiv, 1'b1, 2'h0, ip_leased, ip_valid, dhcp_state, phyad, 1'b0, adv1000, rxdly, idelay_tap, 1'b1,
                         host_valid, mdio_init_done, duplex, speed, link_up, calib_done};
    // the pixel side's flags: [25:16] the image on screen (the presented handle's index), [26] the render engine busy,
    // [27] a fragment-program stack violation since reset, [28] the fragment core has SQRT / RCPM / RSQM, [29] CLAMP,
    // [30] / [31] it lacks the integer divider / SIN / COS; [13] the band preload follows the next band a BAND item
    // names, [14] COPY_IMAGE takes flags 3..6 and runs one job while the next waits
    wire        pf_nosc = (FS_NSC == 0), pf_nodiv = (FS_NINT == 0) || !FS_INT_DIV;
    wire [31:0] pflags = {pf_nosc, pf_nodiv, FS_XCLAMP, FS_XSFU, rd_err_stack, rd_busy, cur_tag[9:0], 1'b0, 1'b1, 1'b1, cp_busy,
                          lock_fail, 1'b0, x_busy, 1'b0, cur_valid, cur_mode, mode_busy, video_on, mmcm_locked, calib_done};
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
    // the pixel side
    assign sw[37] = pflags;
    assign sw[38] = st_frames;
    assign sw[39] = st_pix_khz;                      // measured pixel clock, kHz
    assign sw[40] = {st_underruns[15:0], st_mode_err[15:0]};
    assign sw[41] = {cp_errs, cp_cmds};              // command processor {errors, commands}
    assign sw[42] = 32'h0000_002F;                   // the pixel side is up: the bits the host waits for, constant
    assign sw[43] = c_fwd;                           // commands queued for the command processor
    assign sw[44] = c_pev;                           // pixel-side events sent to the host
    assign sw[45] = uptime_ms;
    generate for (gi = 46; gi < 62; gi = gi + 1) begin : g_nolink
        assign sw[gi] = 32'h0;
    end endgenerate
    assign sw[62] = cp_images;                       // images created
    assign sw[63] = iw_pixels;                       // pixels written (WRITE_IMAGE)
    generate for (gi = 64; gi < 70; gi = gi + 1) begin : g_nolink2
        assign sw[gi] = 32'h0;
    end endgenerate
    assign sw[70] = cq_cmds;                         // commands the command processor took (compare with sw[43])
    assign sw[71] = HEAP_LO;                         // the host's heap: its first byte address
    assign sw[72] = HEAP_HI;                         // and the address after its last
    assign sw[73] = rd_perf_dc[31:0];                // of word 91: cycles the last frame's draw changes waited for their bank
    assign sw[74] = rd_perf_dc[63:32];               // draw states it loaded
    assign sw[75] = ip_valid ? ip_addr : 32'h0;      // the IPv4 address in use (0 = none yet)
    assign sw[76] = cq_in;                           // command words queued
    assign sw[77] = cq_out;                          // command words taken
    assign sw[78] = cq_wait;                         // cycles a command word waited for the queue
    assign sw[79] = {st_fast_moves[15:0], c_wipes[15:0]};
    assign sw[80] = cq_out;
    assign sw[81] = {st_fast_moves[15:0], st_pal_pub[15:0]};   // {cursor moves on the fast path, palette publishes}
    assign sw[82] = {st_cur_cmds[15:0], xf_ops[15:0]};         // {cursor commands, READ / FILL / COPY operations}
    assign sw[83] = xf_pixels;                       // READ / FILL / COPY pixels
    // the geometry stage
    assign sw[84] = {10'd0, g_rbusy, g_busy, g_tri_count};    // {render side busy, geometry busy, triangle records since FRAME_BEGIN}
    assign sw[85] = {29'd0, g_bin_ovf, g_rec_ovf, g_err_stack};   // sticky flags: bin pool / band count overflow, record region overflow (per frame), the vertex core's stack violation
    assign sw[86] = g_c_quads;                       // quads of the last frame's render stream
    assign sw[87] = {rs_level, 16'h0};               // beats in the render stream queue
    // the render engine's cycle counters of its last frame (frame, flush, band change, draw change, FS busy, band
    // set-up, stream empty, ROP stall), then the cumulative cycle counters (the host takes deltas): geometry side busy,
    // render side (band walk) busy, 0, the band walk stalled by the full render stream queue
    generate for (gi = 0; gi < 8; gi = gi + 1) begin : g_bperf
        assign sw[88 + gi] = rd_perf[gi*32 +: 32];
    end endgenerate
    assign sw[96] = pa_geom;
    assign sw[97] = pa_render;
    assign sw[98] = 32'h0;
    assign sw[99] = pa_rsfull;
    assign sw[100] = g_c_vis;                        // primitive-band visits of the walk, cumulative
    // the geometry side's profile — 13 cumulative counters from a_geom (its comment lists them), then the dispatcher's
    // idle cycles (no command queued) and its cycles spent waiting for a geometry command
    generate for (gi = 0; gi < 13; gi = gi + 1) begin : g_aprof
        assign sw[101 + gi] = g_prof[gi*32 +: 32];
    end endgenerate
    assign sw[114] = c_hdr_wait;
    assign sw[115] = c_gwait;
    // the render side's coarse depth and TRI items, cumulative (a_render)
    generate for (gi = 0; gi < 6; gi = gi + 1) begin : g_cz
        assign sw[116 + gi] = g_c_cz[gi*32 +: 32];
    end endgenerate
    assign sw[122] = g_c_bskip;                      // bands the walk left out (nothing binned, no clear), cumulative
    // where the setup's time goes, cumulative (a_geom lists words 123-145), then the DDR controller's side of every
    // port: commands it refused, write data it refused, and the switches between reads and writes among the commands
    // it took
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
