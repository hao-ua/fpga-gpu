// bbc_status — board B's status: status_vec, B_STATUS_WORDS words of 32 bits read over JTAG USER1 (tools/b_jtag.tcl),
// and lstat, the words of the link STATUS packet to board A (fb_pkg B_LSTAT_WORDS). Combinational: every word is a
// counter, a flag set or a field of another block, put in its place.
`default_nettype none
module bbc_status
    import fb_pkg::*;
#(
    parameter [31:0] BUILD_ID       = 32'd0,
    parameter bit    BRINGUP        = 1'b0,     // the bring-up harness is built: words 13-21 show its counters
    parameter int    B_STATUS_WORDS = 24,
    parameter int    B3D_NSC        = -1,       // the fragment core's SIN / COS units (0: none)
    parameter int    B3D_NINT       = -1,       // its integer units (0: none)
    parameter bit    B3D_INT_DIV    = 1'b1,     // its integer divider
    parameter bit    B3D_XCLAMP     = 1'b0,     // it has CLAMP
    parameter bit    B3D_XSFU       = 1'b1      // it has SQRT / RCPM / RSQM
) (
    input  wire [31:0]  uptime_ms, c_pres,
    input  wire         lock_fail, calib_done,
    // display
    input  wire         cur_valid, mode_busy, video_on, mmcm_locked,
    input  wire [2:0]   cur_mode,
    input  wire [31:0]  cur_tag, pres_dropped,
    input  wire [31:0]  st_frames, st_underruns, st_pix_khz, st_frame_cyc, st_mode_ok, st_mode_err,
    input  wire [31:0]  st_pal_pub, st_cur_cmds,
    // command processor, engines
    input  wire         cp_busy, x_busy,
    input  wire [15:0]  cp_cmds, cp_errs,
    input  wire [31:0]  cp_images, iw_pixels, xf_ops, xf_pixels,
    // render engine
    input  wire         rd_err_stack, rd_busy,
    input  wire [31:0]  rd_quads, rd_tris, rd_ezrej, rd_ezrej1, rd_frames,
    input  wire [31:0]  rd_tjobs, rd_tast, rd_thit, rd_tmiss,
    input  wire [255:0] rd_perf,
    // bring-up harness
    input  wire         fill_done, key_down,
    input  wire [31:0]  h_cmds, h_errs, h_fills, h_mt_runs, h_mt_errors, h_keys,
    input  wire [29:0]  h_mt_bad,
    input  wire [63:0]  h_last,
    // board link
    input  wire [7:0]   l_eye, l_phase, l_train_cnt,
    input  wire         l_guard_fail, l_tx_enabled, l_training, l_far_up, l_trained, l_lock,
    input  wire [31:0]  l_xoff, l_rx_words, l_par, l_crc, l_parmap, l_retx, l_disc,
    input  wire [8*32-1:0] l_diag,
    input  wire [31:0]  linkctl, c_cmd_pkts, c_cur_pkts, cb_consumed,
    output wire [B_STATUS_WORDS*32-1:0] status_vec,
    output wire [B_LSTAT_WORDS*32-1:0]  lstat
);
    localparam [31:0] B_STATUS_LAYOUT = 32'hB000_0004;   // 4: the JTAG frame carries 24 more words, 24-47 = b_render's hwprof (the link STATUS and status_vec are unchanged)
                                                         // (layout 3: words 18-21 = the texture unit's counters when BRINGUP is off
    // [25:16] = image table entry on screen (presented tag: harness = index, command processor = handle); [26] 3D render
    // engine busy, [27] a fragment-program stack violation since reset (3D); [28] the fragment core has SQRT / RCPM / RSQM,
    // [29] it has CLAMP (constants of the build; 0 on a board B built without them — a program with those opcodes
    // there issues them as no-ops); [30] / [31] the fragment core lacks the integer divider / SIN / COS (the libraries'
    // compilers then replace those ops): set when no unit of the kind is attached (B3D_NINT 0 or B3D_INT_DIV 0 /
    // B3D_NSC 0), 0 on the boards; [13] the band preload follows the next band a BAND item
    // names (board A may then leave bands out: the libraries set FLUSH flags bit 10 only with it); [14] COPY_IMAGE takes
    // flags 3..6 (alpha = 255, swizzle, tile, list) and runs one job while the next waits
    wire        fl_nosc = (B3D_NSC == 0), fl_nodiv = (B3D_NINT == 0) || !B3D_INT_DIV;
    wire [31:0] flags = {fl_nosc, fl_nodiv, B3D_XCLAMP, B3D_XSFU, rd_err_stack, rd_busy, cur_tag[9:0], 1'b0, 1'b1, 1'b1, cp_busy, lock_fail, key_down, x_busy, fill_done, cur_valid, cur_mode,
                         mode_busy, video_on, mmcm_locked, calib_done};
    wire [31:0] lflags = {l_eye, l_phase, 8'h0, 1'b0, l_guard_fail, l_tx_enabled, l_training, l_far_up, l_trained,
                          l_lock, 1'b0};
    wire [31:0] sw [0:B_STATUS_WORDS-1];
    assign sw[0]  = B_STATUS_LAYOUT;
    assign sw[1]  = BUILD_ID;
    assign sw[2]  = uptime_ms;
    assign sw[3]  = flags;
    assign sw[4]  = st_frames;
    assign sw[5]  = st_underruns;
    assign sw[6]  = st_pix_khz;
    assign sw[7]  = st_frame_cyc;
    assign sw[8]  = st_mode_ok;
    assign sw[9]  = st_mode_err;
    assign sw[10] = c_pres;
    assign sw[11] = pres_dropped;
    assign sw[12] = cur_tag;
    // words 13..17 without the harness (readable by JTAG during a game, no UDP): the
    // render engine's cumulative quads launched, rejected late (after quad_setup) and early (ahead of it), triangles, frames
    assign sw[13] = BRINGUP ? h_cmds : rd_quads;
    assign sw[14] = BRINGUP ? h_last[63:32] : rd_ezrej;
    assign sw[15] = BRINGUP ? h_last[31:0] : rd_ezrej1;
    assign sw[16] = BRINGUP ? h_errs : rd_tris;
    assign sw[17] = BRINGUP ? h_mt_runs : rd_frames;
    // 18-21 (layout 3): the texture unit's tap jobs, A-stage stall cycles, cache hits, cache misses —
    // cumulative, so a watch differences successive samples; the bring-up harness shows its memtest / fill / key words instead
    assign sw[18] = BRINGUP ? h_mt_errors : rd_tjobs;
    assign sw[19] = BRINGUP ? {2'b00, h_mt_bad} : rd_tast;
    assign sw[20] = BRINGUP ? h_fills : rd_thit;
    assign sw[21] = BRINGUP ? h_keys : rd_tmiss;
    assign sw[22] = lflags;                          // board link flags (bit 0 unused on B)
    assign sw[23] = {c_cmd_pkts[15:0], cp_errs};     // {CMD packets received, command errors}
    genvar gi;
    generate for (gi = 0; gi < B_STATUS_WORDS; gi = gi + 1) begin : g_vec
        assign status_vec[gi*32 +: 32] = sw[gi];
    end endgenerate
    // link STATUS packet to A (fb_pkg B_LSTAT_WORDS = 32): A shows words 0, 1, 3, packs 2 / 5 and shows 7..31.
    // Words 12-19 (STATUS layout 4): our receiver's diagnostics (link_rx_diag histogram, last error, parity map),
    // our RX FIFO's XOFF events, our transmitter's {timeouts, rewinds}, our receiver's {NAKs, discards}, CMD
    // packets received, words received. Words 20-23 (layout 5): CMD words taken from the command
    // buffer (credit), {cursor fast-path packets, palette publishes}, {cursor commands, READ / FILL / COPY ops},
    // READ / FILL / COPY pixels. Words 24-31 (layout 7): the render engine's cycle counters of the
    // last frame (b_render perf 0..7: frame, flush, band change, draw change, FS busy, band set-up, stream empty, ROP stall).
    assign lstat = {rd_perf,
                    xf_pixels, {st_cur_cmds[15:0], xf_ops[15:0]}, {c_cur_pkts[15:0], st_pal_pub[15:0]}, cb_consumed,
                    l_rx_words, c_cmd_pkts, l_disc, l_retx, l_xoff, l_parmap, l_diag[3*32 +: 32], l_diag[2*32 +: 32],
                    iw_pixels, cp_images, {l_train_cnt, 7'h0, linkctl[0], l_diag[7*32 +: 16]}, {l_crc[15:0], l_par[15:0]},
                    {cp_errs, cp_cmds}, c_pres, st_mode_err, st_mode_ok, st_pix_khz, st_underruns, st_frames, flags};
endmodule
`default_nettype wire
