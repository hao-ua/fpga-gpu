// fb_cmd_b — board B command processor, clk_sys. Executes the host
// commands board A forwards over the link strictly in order; a command starts after the previous one has
// finished (its DDR writes accepted by the arbiter, its READ_DATA handed to the link) — except that COPY_IMAGE and
// FILL_IMAGE end once their job is handed to the copy engine (img_xfer: one job running, one waiting in the xf_*
// registers). While the engine has a job, DRAW_STATE, CURSOR, CURSOR_POS, SET_PALETTE, CREATE_IMAGE, CREATE_BUFFER,
// DESTROY and further COPY / FILL_IMAGEs go on; every other command waits until it has finished (a job carries the
// addresses it resolved, so a later table change does not reach it).
// Input: word stream from link_b_port (w0 = {0, type, body bytes} with c_first, w1 = seq, body words, c_last).
// Bodies (little-endian words):
//   SET_MODE     mode                                 -> disp_b; EV_MODE {mode} / ERR_RANGE / ERR_MODE
//   PRESENT      {flags, handle}, frame id             flags b0 at once, b1 hold until shown -> EV_PRESENT
//   FENCE        id                                   -> EV_FENCE {id}
//   CREATE_IMAGE {usage, handle}, base, {flags, format, pitch}, {height, width}, {0, vol, layers, levels}
//                flags: b0 origin, b2:1 layout, b4:3 log2(samples); vol: a 3D texture of layers = depth, one sample,
//                width, height <= 256, pitch = width * bpp, levels up to 1 + log2(max(width, height, depth))
//   DESTROY      {0, handle}
//   WRITE_IMAGE  {layer, level, handle}, {0, flags, format}, {y, x}, {h, w}, first pixel, 0, pixels...
//   READ_IMAGE   {layer, level, handle}, {0, flags, format}, {y, x}, {h, w}, first pixel, count (0 = rest), tag
//   FILL_IMAGE   {layer, level, handle}, {0, mask, format}, {y, x}, {h, w}, value
//   COPY_IMAGE   {slayer, slevel, src}, {dlayer, dlevel, dst}, {sy, sx}, {sh, sw}, {dy, dx}, {dh, dw}, flags
//                (b0 mirror x, b1 mirror y, b2 source colour key, b3 alpha = 255 (RGBA8 destinations), b4 swizzle:
//                destination channel c (R G B A) <- source channel b[9 + 2c : 8 + 2c] on the RGBA8 values, b5 tile:
//                the source rectangle repeats over the destination rectangle from phase {py, px} = key low (px < sw,
//                py < sh; not with a mirror, a key or a list), b6 list: 1:1, then pairs {dy, dx}, {dh, dw} after the key
//                words, each copied from (dx, dy) + (sx - dx0, sy - dy0) of the first rectangle (not with a mirror or
//                a tile)), key low, key high [, list pairs]; b3 / b4 not with RGBA4444 / RGBA5551 / P8
//   SET_PALETTE  {count, first}, count x 0x00RRGGBB
//   CURSOR       {.., op}: op 1 SHAPE {0, first}, pixels...; op 2 SHOW {0, flags, mode, 2}, {0, hot_y, hot_x},
//                {y, x} (flags b0 take the new shape, b1 set the position); op 3 HIDE; op 4 MOVE {y, x}
//   CURSOR_POS   {y, x} (sequenced move; the fast path bypasses this processor)
//   MEM_WRITE    {0, board}, addr, data...            MEM_READ {0, board}, addr, len, tag
//   MEMTEST      {0, board}, addr, len, seed, flags   (addr, len 32-byte aligned) -> EV_MEMTEST
//   CREATE_BUFFER {usage, handle}, base, size   DESTROY {0, handle}   WRITE_BUFFER {0, handle}, offset, data...
//   READ_BUFFER  {0, handle}, offset, len, tag  — B buffers (handle bit 15 = 1, bit 14 = 0): fragment programs
//   DRAW_STATE   {0, draw id}, 23 words, n uniforms x 4 words: the draw's bucket in the
//                GPU-internal DDR region (DS_BYTE + id * 2048) for b_render: words 0..10 as given, the program's word
//                address (buffer + byte offset, inside the buffer), {n, length}, the constant alpha word (h14), 0, 0,
//                then the 8 samplers (h15..h22) resolved from the image table (base, size, format, levels, cube = 6
//                layers, 3D = vol with its depth and wrap r) and the uniforms
//   FLUSH        {flags, colour image}, clear colour {G, R}, {A, B} (channel units), {stencil, depth}, {y0, x0},
//                {y1, x1}, {stencil clear mask[23:16], depth-stencil image handle[15:0] (0: none)}: renders one frame
//                of the render stream (b_render) into the image (RGBA8 / RGBA4444 / RGBA5551 / RGB565, one sample,
//                width <= MAXW, pitch a multiple of 32 bytes; the depth-stencil image D24S8 of the same size, pitch a
//                multiple of 32 bytes covering the colour pitch's pixels); flags b0 clear colour, b1 clear scissor,
//                b5:2 clear colour mask, b6 dither, b7 clear depth, b8 clear stencil, b9 depth attachment of 16 bits
//   other        -> ERR_TYPE
// Image handles: bit 15 = 1 (board B), bit 14 = 1 (image), bits 13:10 = 0, bits 9:0 = table index.
// CREATE_IMAGE checks: storage format RGBA8 / RGB565 / P8 / RGBA4444 / RGBA5551 (the last two, like P8,
// transfer RAW only: texture storage for the TMU) / D24S8 (RAW only: the depth-stencil image of a FLUSH);
// width, height 1..2048 (MAX_TEXTURE_SIZE 2048); levels 1..12 and
// at most 1 + log2(max(width, height)); layers 1..255; samples 1, or 4 with one level; layout 0 (linear);
// pitch >= width * bpp and a multiple of bpp, = width * bpp when levels > 1 (ERR_RANGE); base 32-byte
// aligned and [base, base + layers * layer size * samples) inside the heap [HEAP_LO, HEAP_HI) (ERR_HEAP).
// Image transfers (WRITE / READ / FILL / COPY): a valid single-sample image (ERR_HANDLE); level < levels,
// layer < layers, transfer format known (P8: RAW only; COPY: P8 with P8 only), w, h >= 1 and the rectangle inside
// the level, pixel ranges inside the rectangle (ERR_RANGE); WRITE payload a multiple of the pixel size (ERR_LEN).
// Successful CREATE / DESTROY / WRITE / FILL / COPY_IMAGE, SET_PALETTE, CURSOR and MEM_WRITE send no event (FENCE
// reports completion); MEM_READ and READ_IMAGE answer with READ_DATA packets of up to RD_CHUNK bytes
// {seq, tag, offset, bytes, data} (READ_IMAGE: offset counts bytes from pixel 0 of the rectangle).
// Sharing with the bring-up harness (b_bringup): this processor starts a command only while the harness is not
// active (h_active), and the harness starts nothing while this processor is busy, so xfer_lin, the image table
// write port and the display controls have one user at a time. Presents from the harness carry tag bit 31 = 0,
// this processor's {1, handle}, which attributes pres_done.
// Structure: this module is a FRAME — part instances and the wires between them, no logic of its own. The parts:
//   cb_seq         the sequencer: the state machine that takes a command and decides every step; it gives each part a
//                  strobe in the cycle it decides that part's step and reads the parts' levels
//   cb_intake      the command in hand: header, fields, the registered field checks
//   cb_status      the command's event until the sender takes it; the counters
//   cb_disp        SET_MODE, PRESENT, the palette's publish, the cursor commands
//   cb_xcmd        xfer_lin's command and its ownership
//   cb_buf         B buffers: the buffer table's ports, a looked-up entry and its range checks
//   cb_img         images: the image table's ports, CREATE_IMAGE's checks, the descriptor subroutine's image
//   cb_xjob        img_write's command and img_xfer's jobs, their checks and counts
//   cb_flush       FLUSH: b_render's frame parameters and start
//   cmd_b_event    the event sender (the EVENT register, the outstanding present and its present-done report)
//   cmd_b_rdata    the READ_DATA chunker
//   cmd_b_payload  the payload streamer (payload words to their sink)
//   cmd_b_dstate   the DRAW_STATE builder
//   cmd_b_div      the divider
//   buf_table, img_geom   the buffer table, the level geometry
// Every part with reset state has its own reset register. A part's job starts with a strobe in the cycle the sequencer decides it, and
// the sequencer goes on in the cycle the part reports the job done.
`default_nettype none
module fb_cmd_b
    import img_pkg::*;
#(
    parameter bit    SIM_MODE4    = 1'b0,          // accept mode ids 5, 6 (simulation test modes; 4 = 1024 x 768)
    parameter int    HOLD_TIMEOUT = 50_000_000,    // 500 ms: a held PRESENT gives up waiting (e.g. replaced by KEY1)
    parameter [31:0] HEAP_LO      = 32'h1000_0000, // 256 MB
    parameter [31:0] HEAP_HI      = 32'h4000_0000, // 1 GB (exclusive)
    parameter [29:0] DS_BYTE      = 30'h0800_0000, // draw buckets (b_render DS_BASE * 4)
    parameter int    MAXW         = 2048,          // b_rop band width
    parameter bit    VOL3D        = 1'b0           // 3D images accepted (tmu24 VOL3D); 0: a volume CREATE_IMAGE is ERR_RANGE, which is
                                                   // what the host's g2r_has_3d probe expects of a B without hardware 3D
)(
    input  wire         clk, rst,
    // commands
    input  wire         c_valid,
    input  wire [31:0]  c_data,
    input  wire         c_first, c_last,
    output wire         c_ready,
    input  wire         c_old,                   // the head word arrived before the last wiping SYNC (link_b_port)
    input  wire         sync_wipe,               // one cycle: that SYNC (the render buffer has been emptied)
    // events
    output wire         e_valid,
    output wire [159:0] e_data,
    input  wire         e_ready,
    // READ_DATA packets
    output wire         r_req,
    output wire [15:0]  r_words,
    output wire         r_valid,
    output wire [31:0]  r_data,
    input  wire         r_ready,
    // image table: read port, write port
    output wire [9:0]   it_ridx,
    input  wire         it_rvalid,
    input  img_desc_t   it_rdesc,
    output wire         it_we,
    output wire [9:0]   it_widx,
    output wire         it_wvalid,
    output img_desc_t   it_wdesc,
    // xfer_lin (memory debug / test); x_own = this processor drives it
    input  wire         h_active,
    output wire         x_own,
    output wire         x_cmd_valid,
    output wire [1:0]   x_op,
    output wire [29:0]  x_addr, x_len,
    output wire [31:0]  x_seed,
    output wire [1:0]   x_flags,
    input  wire         x_cmd_ready, x_busy,
    output wire         x_wd_valid,
    output wire [31:0]  x_wd_data,
    input  wire         x_wd_ready,
    input  wire         x_rd_valid,
    input  wire [31:0]  x_rd_data,
    output wire         x_rd_ready,
    input  wire         x_mt_done,
    input  wire [31:0]  x_mt_errors,
    input  wire [29:0]  x_mt_first_bad,
    // image write engine (img_write)
    output wire         iw_cmd_valid,
    input  wire         iw_cmd_ready,
    output wire [29:0]  iw_row,
    output wire [15:0]  iw_pitch,
    output wire [12:0]  iw_x, iw_w, iw_i0,
    output wire [23:0]  iw_npix,
    output wire [7:0]   iw_tfmt,
    output wire [1:0]   iw_sf,
    output wire         iw_d_valid,
    output wire [31:0]  iw_d_data,
    input  wire         iw_d_ready,
    input  wire         iw_busy,
    // READ / FILL / COPY engine (img_xfer)
    output wire         xf_cmd_valid,
    input  wire         xf_cmd_ready,
    output wire [1:0]   xf_op, xf_s_fmt, xf_d_fmt,
    output wire [29:0]  xf_s_row0, xf_d_row0,
    output wire [15:0]  xf_s_pitch, xf_d_pitch,
    output wire [12:0]  xf_s_x, xf_s_y, xf_s_w, xf_s_h, xf_d_x, xf_d_y, xf_d_w, xf_d_h,
    output wire [12:0]  xf_hq, xf_hu0, xf_vq, xf_vu0,
    output wire [13:0]  xf_hr2, xf_ha0, xf_vr2, xf_va0,
    output wire         xf_mir_x, xf_mir_y, xf_bottom_up, xf_key, xf_rmw,
    output wire [31:0]  xf_key_lo, xf_key_hi, xf_value,
    output wire [3:0]   xf_mask,
    output wire [7:0]   xf_tfmt,
    output wire [12:0]  xf_j0, xf_i0,
    output wire [23:0]  xf_npix,
    output wire         xf_alpha1, xf_swz, xf_wrap,
    output wire [7:0]   xf_swz_sel,
    output wire [12:0]  xf_px, xf_py,
    input  wire         xf_busy,
    input  wire         xo_valid,
    input  wire [31:0]  xo_data,
    output wire         xo_ready,
    // display
    output wire         set_mode,
    output wire [2:0]   set_mode_id,
    input  wire         mode_busy, mode_done, mode_ok,
    input  wire         video_on,
    input  wire [31:0]  frames,
    output wire         pres_valid,
    output wire [29:0]  pres_base,
    output wire [15:0]  pres_pitch,
    output wire [12:0]  pres_w, pres_h,
    output wire [1:0]   pres_fmt,
    output wire         pres_origin, pres_now,
    output wire [31:0]  pres_tag,
    input  wire         pres_done,
    input  wire [31:0]  cur_tag,
    // palette (disp_ctl_b)
    output wire         pm_we,
    output wire [7:0]   pm_idx,
    output wire [23:0]  pm_data,
    output wire         pal_pub,
    input  wire         pal_busy,
    // cursor (disp_ctl_b)
    output wire         cur_cmd,
    output wire [2:0]   cur_op,
    output wire [1:0]   cur_mode,
    output wire         cur_take, cur_setpos,
    output wire [5:0]   cur_hx, cur_hy,
    output wire [15:0]  cur_x, cur_y,
    output wire         cs_wr,
    output wire [11:0]  cs_idx,
    output wire [31:0]  cs_data,
    input  wire         cs_ready,
    // 3D: one frame on b_render (FLUSH)
    output wire         rd_go,
    output wire         rd_discard,              // with rd_go: the FLUSH was rejected — consume its frame, render nothing
    output wire [28:0]  rd_rt_base,
    output wire [10:0]  rd_rt_bpl, rd_rt_width,
    output wire [11:0]  rd_rt_height,               // the FLUSH image's height (b_render: the band preload's limit)
    output wire [51:0]  rd_clear_c16,
    output wire         rd_clear_dither, rd_clear_en, rd_clear_sc,
    output wire [3:0]   rd_clear_cmask,
    output wire [12:0]  rd_clear_x0, rd_clear_y0, rd_clear_x1, rd_clear_y1,
    output wire [23:0]  rd_clear_depth,
    output wire [7:0]   rd_clear_stencil,
    output wire [1:0]   rd_rt_fmt,                  // 0 RGBA8, 1 RGBA4444, 2 RGBA5551, 3 RGB565 (tmu24 codes)
    output wire         rd_depth16,                 // DEPTH_COMPONENT16 attachment
    output wire         rd_ds_en,                   // a D24S8 depth-stencil image is attached
    output wire [28:0]  rd_ds_base,
    output wire [10:0]  rd_ds_bpl,
    output wire         rd_clear_depth_en, rd_clear_stencil_en,
    output wire [7:0]   rd_clear_smask,
    input  wire         rd_done,
    input  wire         rd_frame_err,               // with rd_done: a fragment-program stack violation killed quads of the frame
    // statistics
    output wire [15:0]  c_cmds, c_errs,
    output wire [31:0]  c_images,                   // CREATE_IMAGE accepted
    output wire [31:0]  c_draws,                    // DRAW_STATE stored
    output wire         busy
);
    // the wiping SYNC's strobe in a register of this module. A command older than the SYNC is either in hand when the
    // strobe arrives here (in_cmd: marked old then), or still in the buffer (c_old marks its head word), or its FLUSH
    // was decided before the strobe arrived — then the render engine, whose own copy of the strobe is no earlier than
    // this one, ends that frame. A command newer than the SYNC reaches this module later than the strobe does.
    reg          sync_wipe_q = 1'b0;
    always @(posedge clk) sync_wipe_q <= sync_wipe;
    // ---------------- the command in hand (cb_intake) ----------------
    wire [7:0]   mtype, msub;
    wire [15:0]  blen;
    wire [31:0]  mseq;
    wire [287:0] f_v;                               // the fields: field i at [32 i +: 32]
    wire         got_last, cm_old, f_more, f_end, nf_z;
    wire         xc_len_bad, xc_sm_bad, xc_hp_bad, xc_dsl_bad, xc_dsr_bad, xc_brd_bad, xc_mt_bad, xc_rd0;
    wire         xc_pal_rng, xc_pal_len, xc_cs_len, xc_cs_rng, xc_cur_bad;
    // ---------------- the sequencer's strobes and levels (cb_seq) ----------------
    wire         in_cmd, w0_take, w1_take, f_take, dr_last, f_clr;
    wire         ev_ld, ev_clr, cmd_inc, err_inc, img_inc, draw_inc;
    wire [7:0]   ev_code_d;
    wire [31:0]  ev_a0_d, ev_a1_d, ev_a2_d;
    wire         ev_go, pres_new;
    wire         sm_ld, sm_go, pres_ld, hold_clr, hold_inc, pal_go, cur_show, cur_hide, cur_move, cur_pos;
    wire         x_ld_ds, x_ld_mem, x_ld_wb, x_ld_rb, x_go, x_rel, dw_clr;
    wire         bt_new, bt_del, bt_rd, buf1, buf2;
    wire         it_rd_h, it_rd_f6, it_del, dc_ld, ds2, ds2_g, ci0, ci0a, ci_g, ci2;
    wire [31:0]  dc_w;
    wire         wi3, wi4, wi5, wi6, wi7, ri3, ri4, ri5, fi4, cp2, cp3_fast, cp3_div, cp4, cp5, cp6, cp7, cp9;
    wire         fl_new, fl2_ld, fl_ds0, fl4_ld, fl_fail, fl_disc, fl_go;
    wire [7:0]   fl_code_d;
    wire [31:0]  fl_det_d;
    wire         pl_ld, pl_clr_k, dpad_clr, sk_x, sk_iw, sk_pal, sk_cs, sk_cp;
    wire [15:0]  pl_n;
    wire         ds_ld, ds_go;
    wire [6:0]   ds_ld_n;
    wire         rc_ld, rc_ld_ri, rc_go;
    // ---------------- the command's event (cb_status), the event sender ----------------
    wire         ev_pend;
    wire [159:0] ev_word;
    wire         op_v, pd_v;                        // a present waits to become current / a present-done report waits
    // ---------------- the display (cb_disp), xfer_lin's command (cb_xcmd) ----------------
    wire         hold_to;
    wire         dw_mode;
    // ---------------- B buffers (cb_buf, buf_table) ----------------
    wire         bt_we, bt_wv;
    wire [9:0]   bt_widx, bt_ridx;
    wire [3:0]   bt_wu, bt_ru;
    wire [29:0]  bt_wb, bt_ws, bt_rb, bt_rs;
    wire         bt_rv;
    wire         bq_v, wb_rng, rb_rng;
    wire [29:0]  bq_b;
    wire [15:0]  bl8;
    // ---------------- images (cb_img), the level geometry (img_geom) ----------------
    wire         g_start, g_done, g_vol;
    wire [12:0]  g_w, g_h, g_wl, g_hl;
    wire [15:0]  g_pitch, g_pitchl;
    wire [3:0]   g_levels, g_level;
    wire [7:0]   g_layers, g_layer, g_dl;
    wire [1:0]   g_slog, g_bl;
    wire [31:0]  g_off;
    wire [39:0]  g_total;
    wire         pres_ok, ds2_bad_h, ds2_bad_r, ds3_bad, ci_bad_rng, ci_bad_heap, ci_heap_ovf;
    wire [127:0] d_v;                               // the checked image's descriptor
    wire [31:0]  ds_det;
    // ---------------- the image engines' jobs (cb_xjob), the divider ----------------
    wire         dv_start, dv_done;
    wire [31:0]  dv_a, dv_q;
    wire [15:0]  dv_b, dv_r;
    wire [29:0]  rc_len;
    wire [31:0]  rc_tag, rc_base;
    wire         t_bad, wi4_rem, wi4_none, wi4_rng, ri4_rng;
    wire         cp_fmt_bad, cp_bad_f, cp_bad_len, cp_bad_s, cp_bad_d, cp_fast, dvi_last, cl_bad, xq_busy;
    wire [31:0]  cl_xy;
    wire [15:0]  pbytes;
    // ---------------- FLUSH (cb_flush) ----------------
    wire         fl2_bad_h, fl2_bad_r, fl4_bad_h, fl4_bad_r, fl_err;
    wire [7:0]   fl_ecode;
    wire [31:0]  fl_edet;
    // ---------------- the payload streamer, the DRAW_STATE builder, the READ_DATA chunker ----------------
    wire         dleft_z, dpad, d_take, d_pad;
    wire         dw_pass, dw_emit, h_take, ds_hold, ds_dpad_set;
    wire         ds_fin, ds_err, ds_pl_ld, ds_bt_ld, ds_it_ld;
    wire [7:0]   ds_ecode;
    wire [31:0]  ds_edet, ds_data;
    wire [15:0]  ds_pl_n;
    wire [9:0]   ds_bt_idx, ds_it_idx;
    wire         rc_done;

    cb_seq u_seq (.clk(clk), .rst(rst),
        .c_valid(c_valid), .c_first(c_first), .c_last(c_last), .c_ready(c_ready), .sync_wipe(sync_wipe_q),
        .h_active(h_active), .busy(busy),
        .mtype(mtype), .blen(blen), .f_v(f_v), .got_last(got_last), .cm_old(cm_old), .f_more(f_more), .f_end(f_end),
        .nf_z(nf_z), .xc_len_bad(xc_len_bad), .xc_sm_bad(xc_sm_bad), .xc_hp_bad(xc_hp_bad), .xc_dsl_bad(xc_dsl_bad),
        .xc_dsr_bad(xc_dsr_bad), .xc_brd_bad(xc_brd_bad), .xc_mt_bad(xc_mt_bad), .xc_rd0(xc_rd0),
        .xc_pal_rng(xc_pal_rng), .xc_pal_len(xc_pal_len), .xc_cs_len(xc_cs_len), .xc_cs_rng(xc_cs_rng),
        .xc_cur_bad(xc_cur_bad),
        .w0_take(w0_take), .w1_take(w1_take), .f_take(f_take), .dr_last(dr_last), .f_clr(f_clr), .in_cmd(in_cmd),
        .ev_pend(ev_pend), .ev_ld(ev_ld), .ev_code_d(ev_code_d), .ev_a0_d(ev_a0_d), .ev_a1_d(ev_a1_d),
        .ev_a2_d(ev_a2_d), .ev_clr(ev_clr), .cmd_inc(cmd_inc), .err_inc(err_inc), .img_inc(img_inc),
        .draw_inc(draw_inc),
        .e_valid(e_valid), .pd_v(pd_v), .op_v(op_v), .pres_done(pres_done), .ev_go(ev_go), .pres_new(pres_new),
        .mode_busy(mode_busy), .mode_done(mode_done), .mode_ok(mode_ok), .video_on(video_on), .pal_busy(pal_busy),
        .set_mode_id(set_mode_id), .hold_to(hold_to), .pal_pub(pal_pub),
        .sm_ld(sm_ld), .sm_go(sm_go), .pres_ld(pres_ld), .hold_clr(hold_clr), .hold_inc(hold_inc), .pal_go(pal_go),
        .cur_show(cur_show), .cur_hide(cur_hide), .cur_move(cur_move), .cur_pos(cur_pos),
        .x_cmd_ready(x_cmd_ready), .x_busy(x_busy), .x_mt_done(x_mt_done), .x_mt_errors(x_mt_errors),
        .x_mt_first_bad(x_mt_first_bad), .x_cmd_valid(x_cmd_valid), .x_op(x_op), .x_len(x_len), .dw_mode(dw_mode),
        .x_ld_ds(x_ld_ds), .x_ld_mem(x_ld_mem), .x_ld_wb(x_ld_wb), .x_ld_rb(x_ld_rb), .x_go(x_go), .x_rel(x_rel),
        .dw_clr(dw_clr),
        .bq_v(bq_v), .wb_rng(wb_rng), .rb_rng(rb_rng), .bl8(bl8),
        .bt_new(bt_new), .bt_del(bt_del), .bt_rd(bt_rd), .buf1(buf1), .buf2(buf2),
        .pres_ok(pres_ok), .ds2_bad_h(ds2_bad_h), .ds2_bad_r(ds2_bad_r), .ds3_bad(ds3_bad), .ci_bad_rng(ci_bad_rng),
        .ci_bad_heap(ci_bad_heap), .ci_heap_ovf(ci_heap_ovf), .dfmt(d_v[77:72]), .ds_det(ds_det),
        .g_done(g_done), .dv_done(dv_done),
        .it_rd_h(it_rd_h), .it_rd_f6(it_rd_f6), .it_del(it_del), .dc_ld(dc_ld), .dc_w(dc_w),
        .ds2(ds2), .ds2_g(ds2_g), .ci0(ci0), .ci0a(ci0a), .ci_g(ci_g), .ci2(ci2),
        .iw_cmd_ready(iw_cmd_ready), .iw_busy(iw_busy), .iw_cmd_valid(iw_cmd_valid),
        .xf_cmd_ready(xf_cmd_ready), .xf_busy(xf_busy), .xf_cmd_valid(xf_cmd_valid), .xq_busy(xq_busy),
        .t_bad(t_bad), .wi4_rem(wi4_rem), .wi4_none(wi4_none), .wi4_rng(wi4_rng), .ri4_rng(ri4_rng),
        .cp_fmt_bad(cp_fmt_bad), .cp_bad_f(cp_bad_f), .cp_bad_len(cp_bad_len), .cp_bad_s(cp_bad_s),
        .cp_bad_d(cp_bad_d), .cp_fast(cp_fast), .dvi_last(dvi_last), .cl_bad(cl_bad), .cl_xy(cl_xy), .pbytes(pbytes),
        .wi3(wi3), .wi4(wi4), .wi5(wi5), .wi6(wi6), .wi7(wi7), .ri3(ri3), .ri4(ri4), .ri5(ri5), .fi4(fi4),
        .cp2(cp2), .cp3_fast(cp3_fast), .cp3_div(cp3_div), .cp4(cp4), .cp5(cp5), .cp6(cp6), .cp7(cp7), .cp9(cp9),
        .fl2_bad_h(fl2_bad_h), .fl2_bad_r(fl2_bad_r), .fl4_bad_h(fl4_bad_h), .fl4_bad_r(fl4_bad_r),
        .fl_err(fl_err), .fl_ecode(fl_ecode), .fl_edet(fl_edet), .rd_done(rd_done), .rd_frame_err(rd_frame_err),
        .fl_new(fl_new), .fl2_ld(fl2_ld), .fl_ds0(fl_ds0), .fl4_ld(fl4_ld), .fl_fail(fl_fail), .fl_disc(fl_disc),
        .fl_go(fl_go), .fl_code_d(fl_code_d), .fl_det_d(fl_det_d),
        .dleft_z(dleft_z), .dpad(dpad), .d_take(d_take), .d_pad(d_pad),
        .pl_ld(pl_ld), .pl_n(pl_n), .pl_clr_k(pl_clr_k), .dpad_clr(dpad_clr),
        .sk_x(sk_x), .sk_iw(sk_iw), .sk_pal(sk_pal), .sk_cs(sk_cs), .sk_cp(sk_cp),
        .h_take(h_take), .dw_pass(dw_pass), .ds_fin(ds_fin), .ds_err(ds_err), .ds_ecode(ds_ecode),
        .ds_edet(ds_edet), .ds_pl_ld(ds_pl_ld), .ds_pl_n(ds_pl_n), .ds_ld(ds_ld), .ds_ld_n(ds_ld_n), .ds_go(ds_go),
        .rc_done(rc_done), .rc_ld(rc_ld), .rc_ld_ri(rc_ld_ri), .rc_go(rc_go));

    cb_intake #(.SIM_MODE4(SIM_MODE4), .HEAP_LO(HEAP_LO), .HEAP_HI(HEAP_HI)) u_in (.clk(clk), .rst(rst),
        .c_valid(c_valid), .c_data(c_data), .c_last(c_last), .c_old(c_old), .sync_wipe(sync_wipe_q),
        .w0_take(w0_take), .w1_take(w1_take), .f_take(f_take), .dr_last(dr_last), .f_clr(f_clr), .in_cmd(in_cmd),
        .d_take(d_take), .h_take(h_take),
        .mtype(mtype), .blen(blen), .msub(msub), .mseq(mseq), .f_v(f_v), .got_last(got_last), .cm_old(cm_old),
        .f_more(f_more), .f_end(f_end), .nf_z(nf_z), .xc_len_bad(xc_len_bad), .xc_sm_bad(xc_sm_bad),
        .xc_hp_bad(xc_hp_bad), .xc_dsl_bad(xc_dsl_bad), .xc_dsr_bad(xc_dsr_bad), .xc_brd_bad(xc_brd_bad),
        .xc_mt_bad(xc_mt_bad), .xc_rd0(xc_rd0), .xc_pal_rng(xc_pal_rng), .xc_pal_len(xc_pal_len),
        .xc_cs_len(xc_cs_len), .xc_cs_rng(xc_cs_rng), .xc_cur_bad(xc_cur_bad));

    cb_status u_st (.clk(clk), .rst(rst), .ev_ld(ev_ld), .ev_code_d(ev_code_d), .ev_a0_d(ev_a0_d), .ev_a1_d(ev_a1_d),
        .ev_a2_d(ev_a2_d), .mseq(mseq), .msub(msub), .ev_clr(ev_clr), .cmd_inc(cmd_inc), .err_inc(err_inc),
        .img_inc(img_inc), .draw_inc(draw_inc), .ev_pend(ev_pend), .ev_word(ev_word),
        .c_cmds(c_cmds), .c_errs(c_errs), .c_images(c_images), .c_draws(c_draws));

    cb_disp #(.HOLD_TIMEOUT(HOLD_TIMEOUT)) u_dp (.clk(clk), .sm_ld(sm_ld), .sm_go(sm_go), .pres_ld(pres_ld),
        .hold_clr(hold_clr), .hold_inc(hold_inc), .pal_go(pal_go), .cur_show(cur_show), .cur_hide(cur_hide),
        .cur_move(cur_move), .cur_pos(cur_pos), .f0(f_v[31:0]), .f1(f_v[63:32]), .f2(f_v[95:64]),
        .it_rdesc_v(it_rdesc),
        .set_mode(set_mode), .set_mode_id(set_mode_id), .pres_valid(pres_valid), .pres_base(pres_base),
        .pres_pitch(pres_pitch), .pres_w(pres_w), .pres_h(pres_h), .pres_fmt(pres_fmt), .pres_origin(pres_origin),
        .pres_now(pres_now), .pres_tag(pres_tag), .hold_to(hold_to), .pal_pub(pal_pub),
        .cur_cmd(cur_cmd), .cur_op(cur_op), .cur_mode(cur_mode), .cur_take(cur_take), .cur_setpos(cur_setpos),
        .cur_hx(cur_hx), .cur_hy(cur_hy), .cur_x(cur_x), .cur_y(cur_y));

    cb_xcmd #(.DS_BYTE(DS_BYTE)) u_xc (.clk(clk), .rst(rst), .x_ld_ds(x_ld_ds), .x_ld_mem(x_ld_mem),
        .x_ld_wb(x_ld_wb), .x_ld_rb(x_ld_rb), .x_go(x_go), .x_rel(x_rel), .dw_clr(dw_clr),
        .mtype(mtype), .blen(blen), .f0(f_v[31:0]), .f1(f_v[63:32]), .f2(f_v[95:64]), .f3(f_v[127:96]),
        .f4(f_v[159:128]), .bq_b(bq_b), .bl8(bl8),
        .x_own(x_own), .x_cmd_valid(x_cmd_valid), .x_op(x_op), .x_addr(x_addr), .x_len(x_len), .x_seed(x_seed),
        .x_flags(x_flags), .dw_mode(dw_mode));

    cb_buf u_buf (.clk(clk), .bt_new(bt_new), .bt_del(bt_del), .bt_rd(bt_rd), .buf1(buf1), .buf2(buf2),
        .ds_bt_ld(ds_bt_ld), .ds_bt_idx(ds_bt_idx), .blen(blen), .f0(f_v[31:0]), .f1(f_v[63:32]), .f2(f_v[95:64]),
        .bt_we(bt_we), .bt_wv(bt_wv), .bt_widx(bt_widx), .bt_ridx(bt_ridx), .bt_wu(bt_wu), .bt_wb(bt_wb),
        .bt_ws(bt_ws), .bt_rv(bt_rv), .bt_rb(bt_rb), .bt_rs(bt_rs),
        .bq_v(bq_v), .bq_b(bq_b), .bl8(bl8), .wb_rng(wb_rng), .rb_rng(rb_rng));
    buf_table u_bt (.clk(clk), .rst(rst), .we(bt_we), .widx(bt_widx), .wvalid(bt_wv), .wusage(bt_wu),
        .wbase(bt_wb), .wsize(bt_ws), .ridx(bt_ridx), .rvalid(bt_rv), .rusage(bt_ru), .rbase(bt_rb), .rsize(bt_rs));

    cb_img #(.HEAP_LO(HEAP_LO), .HEAP_HI(HEAP_HI), .VOL3D(VOL3D)) u_img (.clk(clk),
        .it_rd_h(it_rd_h), .it_rd_f6(it_rd_f6), .it_del(it_del), .dc_ld(dc_ld), .dc_w(dc_w),
        .ds2(ds2), .ds2_g(ds2_g), .ci0(ci0), .ci0a(ci0a), .ci_g(ci_g), .ci2(ci2),
        .ds_it_ld(ds_it_ld), .ds_it_idx(ds_it_idx), .f_v(f_v),
        .it_ridx(it_ridx), .it_rvalid(it_rvalid), .it_rdesc_v(it_rdesc),
        .it_we(it_we), .it_widx(it_widx), .it_wvalid(it_wvalid), .it_wdesc_v(it_wdesc),
        .g_start(g_start), .g_w(g_w), .g_h(g_h), .g_pitch(g_pitch), .g_levels(g_levels), .g_level(g_level),
        .g_layers(g_layers), .g_layer(g_layer), .g_vol(g_vol), .g_slog(g_slog), .g_bl(g_bl),
        .g_dl(g_dl), .g_total(g_total),
        .pres_ok(pres_ok), .ds2_bad_h(ds2_bad_h), .ds2_bad_r(ds2_bad_r), .ds3_bad(ds3_bad),
        .ci_bad_rng(ci_bad_rng), .ci_bad_heap(ci_bad_heap), .ci_heap_ovf(ci_heap_ovf), .d_v(d_v), .ds_det(ds_det));
    img_geom u_geom (.clk(clk), .rst(rst), .start(g_start), .width(g_w), .height(g_h), .pitch(g_pitch),
        .levels(g_levels), .layers(g_layers), .vol(g_vol), .samples_log2(g_slog), .bpp_log2(g_bl), .level(g_level),
        .layer(g_layer), .done(g_done), .wl(g_wl), .hl(g_hl), .dl(g_dl), .pitchl(g_pitchl), .off(g_off), .total(g_total));

    cb_xjob u_xj (.clk(clk), .rst(rst),
        .wi3(wi3), .wi4(wi4), .wi5(wi5), .wi6(wi6), .wi7(wi7), .ri3(ri3), .ri4(ri4), .ri5(ri5), .fi4(fi4),
        .cp2(cp2), .cp3_fast(cp3_fast), .cp3_div(cp3_div), .cp4(cp4), .cp5(cp5), .cp6(cp6), .cp7(cp7), .cp9(cp9),
        .rc_ld_ri(rc_ld_ri), .blen(blen), .f_v(f_v), .c_data(c_data), .d_v(d_v),
        .g_wl(g_wl), .g_hl(g_hl), .g_pitchl(g_pitchl), .g_off(g_off),
        .dv_start(dv_start), .dv_a(dv_a), .dv_b(dv_b), .dv_q(dv_q), .dv_r(dv_r),
        .iw_cmd_valid(iw_cmd_valid), .iw_row(iw_row), .iw_pitch(iw_pitch), .iw_x(iw_x), .iw_w(iw_w), .iw_i0(iw_i0),
        .iw_npix(iw_npix), .iw_tfmt(iw_tfmt), .iw_sf(iw_sf),
        .xf_cmd_valid(xf_cmd_valid), .xf_cmd_ready(xf_cmd_ready), .xf_op(xf_op), .xf_s_fmt(xf_s_fmt),
        .xf_d_fmt(xf_d_fmt), .xf_s_row0(xf_s_row0), .xf_d_row0(xf_d_row0), .xf_s_pitch(xf_s_pitch),
        .xf_d_pitch(xf_d_pitch), .xf_s_x(xf_s_x), .xf_s_y(xf_s_y), .xf_s_w(xf_s_w), .xf_s_h(xf_s_h),
        .xf_d_x(xf_d_x), .xf_d_y(xf_d_y), .xf_d_w(xf_d_w), .xf_d_h(xf_d_h),
        .xf_hq(xf_hq), .xf_hu0(xf_hu0), .xf_vq(xf_vq), .xf_vu0(xf_vu0),
        .xf_hr2(xf_hr2), .xf_ha0(xf_ha0), .xf_vr2(xf_vr2), .xf_va0(xf_va0),
        .xf_mir_x(xf_mir_x), .xf_mir_y(xf_mir_y), .xf_bottom_up(xf_bottom_up), .xf_key(xf_key), .xf_rmw(xf_rmw),
        .xf_key_lo(xf_key_lo), .xf_key_hi(xf_key_hi), .xf_value(xf_value), .xf_mask(xf_mask), .xf_tfmt(xf_tfmt),
        .xf_j0(xf_j0), .xf_i0(xf_i0), .xf_npix(xf_npix), .xf_alpha1(xf_alpha1), .xf_swz(xf_swz), .xf_wrap(xf_wrap),
        .xf_swz_sel(xf_swz_sel), .xf_px(xf_px), .xf_py(xf_py), .xf_busy(xf_busy),
        .rc_len(rc_len), .rc_tag(rc_tag), .rc_base(rc_base),
        .t_bad(t_bad), .wi4_rem(wi4_rem), .wi4_none(wi4_none), .wi4_rng(wi4_rng), .ri4_rng(ri4_rng),
        .cp_fmt_bad(cp_fmt_bad), .cp_bad_f(cp_bad_f), .cp_bad_len(cp_bad_len), .cp_bad_s(cp_bad_s),
        .cp_bad_d(cp_bad_d), .cp_fast(cp_fast), .dvi_last(dvi_last), .cl_bad(cl_bad), .cl_xy(cl_xy),
        .pbytes(pbytes), .xq_busy(xq_busy));
    cmd_b_div u_div (.clk(clk), .rst(rst), .start(dv_start), .a(dv_a), .b(dv_b), .done(dv_done), .q(dv_q), .r(dv_r));

    cb_flush #(.MAXW(MAXW)) u_fl (.clk(clk), .fl_new(fl_new), .fl2_ld(fl2_ld), .fl_ds0(fl_ds0), .fl4_ld(fl4_ld),
        .fl_fail(fl_fail), .fl_disc(fl_disc), .fl_go(fl_go), .fl_code_d(fl_code_d), .fl_det_d(fl_det_d),
        .f_v(f_v), .it_rvalid(it_rvalid), .it_rdesc_v(it_rdesc),
        .fl2_bad_h(fl2_bad_h), .fl2_bad_r(fl2_bad_r), .fl4_bad_h(fl4_bad_h), .fl4_bad_r(fl4_bad_r),
        .fl_err(fl_err), .fl_ecode(fl_ecode), .fl_edet(fl_edet),
        .rd_go(rd_go), .rd_discard(rd_discard), .rd_rt_base(rd_rt_base), .rd_rt_bpl(rd_rt_bpl),
        .rd_rt_width(rd_rt_width), .rd_rt_height(rd_rt_height), .rd_clear_c16(rd_clear_c16),
        .rd_clear_dither(rd_clear_dither), .rd_clear_en(rd_clear_en), .rd_clear_sc(rd_clear_sc),
        .rd_clear_cmask(rd_clear_cmask), .rd_clear_x0(rd_clear_x0), .rd_clear_y0(rd_clear_y0),
        .rd_clear_x1(rd_clear_x1), .rd_clear_y1(rd_clear_y1), .rd_clear_depth(rd_clear_depth),
        .rd_clear_stencil(rd_clear_stencil), .rd_rt_fmt(rd_rt_fmt), .rd_depth16(rd_depth16), .rd_ds_en(rd_ds_en),
        .rd_ds_base(rd_ds_base), .rd_ds_bpl(rd_ds_bpl), .rd_clear_depth_en(rd_clear_depth_en),
        .rd_clear_stencil_en(rd_clear_stencil_en), .rd_clear_smask(rd_clear_smask));

    cmd_b_event u_ev (.clk(clk), .rst(rst), .ev_go(ev_go), .ev_word(ev_word),
        .pres_new(pres_new), .pres_seq(mseq), .pres_fid(f_v[63:32]), .pres_sub(msub), .pres_hold(f_v[17]),
        .frames(frames), .pres_done(pres_done), .cur_mine(cur_tag[31]),
        .e_valid(e_valid), .e_data(e_data), .e_ready(e_ready), .op_v(op_v), .pd_v(pd_v));
    cmd_b_rdata u_rd (.clk(clk), .rst(rst), .ld(rc_ld),
        .ld_len(rc_len), .ld_tag(rc_tag),
        .ld_base(rc_base), .ld_src(rc_ld_ri),
        .go(rc_go), .done(rc_done), .seq(mseq),
        .r_req(r_req), .r_words(r_words), .r_valid(r_valid), .r_data(r_data), .r_ready(r_ready),
        .x_rd_valid(x_rd_valid), .x_rd_data(x_rd_data), .x_rd_ready(x_rd_ready),
        .xo_valid(xo_valid), .xo_data(xo_data), .xo_ready(xo_ready));
    cmd_b_payload u_pl (.clk(clk), .rst(rst), .ld(pl_ld), .ld_n(pl_n), .clr_k(pl_clr_k), .dleft_z(dleft_z),
        .dpad(dpad), .dpad_clr(dpad_clr), .dpad_set(ds_dpad_set),
        .c_valid(c_valid), .c_data(c_data), .got_last(got_last), .d_take(d_take), .d_pad(d_pad),
        .sk_x(sk_x), .sk_iw(sk_iw), .sk_pal(sk_pal), .sk_cs(sk_cs),
        .sk_cp(sk_cp), .emit(dw_emit), .emit_data(ds_data),
        .pal_first(f_v[7:0]), .cs_first(f_v[47:32]),
        .x_wd_valid(x_wd_valid), .x_wd_data(x_wd_data), .x_wd_ready(x_wd_ready),
        .iw_d_valid(iw_d_valid), .iw_d_data(iw_d_data), .iw_d_ready(iw_d_ready),
        .cs_wr(cs_wr), .cs_idx(cs_idx), .cs_data(cs_data), .cs_ready(cs_ready),
        .pm_we(pm_we), .pm_idx(pm_idx), .pm_data(pm_data));
    cmd_b_dstate u_ds (.clk(clk), .rst(rst), .ld(ds_ld), .ld_n(ds_ld_n),
        .go(ds_go), .fin(ds_fin), .err(ds_err), .ecode(ds_ecode), .edet(ds_edet),
        .c_valid(c_valid), .c_data(c_data), .got_last(got_last), .dleft_z(dleft_z), .d_take(d_take), .d_pad(d_pad),
        .pass(dw_pass), .hold(ds_hold), .emit(dw_emit), .emit_data(ds_data), .h_take(h_take), .dpad_set(ds_dpad_set),
        .pl_ld(ds_pl_ld), .pl_n(ds_pl_n),
        .x_wd_ready(x_wd_ready), .x_busy(x_busy), .x_cmd_valid(x_cmd_valid),
        .bt_ld(ds_bt_ld), .bt_idx(ds_bt_idx), .bt_rv(bt_rv), .bt_rb(bt_rb), .bt_rs(bt_rs),
        .it_ld(ds_it_ld), .it_idx(ds_it_idx), .it_rvalid(it_rvalid), .it_rdesc(it_rdesc));

    wire _unused = &{1'b0, ds_hold, bt_ru};
endmodule
`default_nettype wire
