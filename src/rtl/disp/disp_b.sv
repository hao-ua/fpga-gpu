// disp_b — board B display subsystem:
//   video_mmcm (one MMCM, DRP per mode) -> pixel / serial clocks
//   scan_reader (DDR, mem_arb read port) -> display_line_buffer -> disp_out_b (video_timing, palette lookup,
//   hardware cursor, TMDS, OSERDES); disp_ctl_b = the clk_sys side of the palette and the cursor
// plus the mode controller and status counters.
// Mode change: stop the reader and hold the pixel domain in reset (the screen goes dark), wait until
// no read is outstanding, reprogram the MMCM, wait for LOCKED, load the mode's timing, restart. After reset
// (= DDR calibration) the default mode is set the same way. The presented image survives a mode change.
// All timing inputs of the pixel domain change only while it is held in reset.
// A frame of parts: dsb_mode (mode controller), dsb_pxgate (gates of the pixel-domain reset), dsb_sync (pixel ->
// clk crossings), dsb_pcnt / dsb_pmeas (pixel clock counter and its measurement), dsb_fstat (frame statistics).
`default_nettype none
module disp_b #(
    parameter int DEFAULT_MODE = 1,                 // 800x600
    parameter bit SIM_MODE4    = 1'b0,              // accept mode ids 5, 6 (64x48 / 80x40 simulation test modes)
    parameter int LOCK_TIMEOUT = 2_000_000,         // clk cycles
    parameter int MS_CYCLES    = 100_000            // clk cycles per ms (pixel clock measurement)
)(
    input  wire         clk, rst,                   // clk_sys; rst = DDR-side reset (held until calibration)
    input  wire         clkin200,                   // 200 MHz for the video MMCM
    // mode control
    input  wire         set_mode,                   // pulse; accepted when !mode_busy
    input  wire [2:0]   set_mode_id,
    output wire         mode_busy,
    output wire         mode_done,                  // pulse: a requested change finished, mode_ok = result
    output wire         mode_ok,
    output wire [2:0]   cur_mode,
    output wire         video_on,                   // pixel domain running
    output wire         mmcm_locked,
    // present
    input  wire         pres_valid,
    input  wire [29:0]  pres_base,
    input  wire [15:0]  pres_pitch,
    input  wire [12:0]  pres_w, pres_h,
    input  wire [1:0]   pres_fmt,                   // 0 RGBA8, 1 RGB565, 2 P8
    input  wire         pres_origin, pres_now,
    input  wire [31:0]  pres_tag,
    output wire         pres_done, cur_valid,
    output wire [31:0]  cur_tag, pres_dropped,
    // palette (SET_PALETTE) and hardware cursor (CURSOR, fast path), see disp_ctl_b
    input  wire         pm_we,
    input  wire [7:0]   pm_idx,
    input  wire [23:0]  pm_data,
    input  wire         pal_pub,
    output wire         pal_busy,
    input  wire         cr_cmd,                     // cursor command (disp_ctl_b cur_*)
    input  wire [2:0]   cr_op,
    input  wire [1:0]   cr_mode,
    input  wire         cr_take, cr_setpos,
    input  wire [5:0]   cr_hx, cr_hy,
    input  wire [15:0]  cr_x, cr_y,
    input  wire         cs_wr,
    input  wire [11:0]  cs_idx,
    input  wire [31:0]  cs_data,
    output wire         cs_ready,
    input  wire         fp_valid,
    input  wire [15:0]  fp_x, fp_y,
    output wire [31:0]  st_pal_pub, st_fast_moves, st_cur_cmds,
    // DDR read port (mem_arb, MUST_RUN)
    output wire         r_en,
    output wire [28:0]  r_addr,
    input  wire         r_rdy, r_valid,
    input  wire [255:0] rd_data,
    // HDMI (TMDS_33)
    output wire         hdmi_clk_p, hdmi_clk_n,
    output wire [2:0]   hdmi_data_p, hdmi_data_n,
    // status
    output wire [31:0]  st_frames,                  // vsyncs while running
    output wire [31:0]  st_underruns,               // display lines consumed without the next line ready
    output wire [31:0]  st_pix_khz,                 // measured pixel clock, kHz (1 ms gate)
    output wire [31:0]  st_frame_cyc,               // clk cycles between the last two vsyncs
    output wire [31:0]  st_mode_ok,                 // completed mode changes (incl. the boot one)
    output wire [31:0]  st_mode_err                 // rejected id, request while busy, MMCM not locked
);
    // ---------------- video MMCM ----------------
    wire pix_clk, ser_clk, vm_busy, vm_done, vm_ok, vm_locked_raw;
    wire vm_req;
    wire [2:0] tgt;
    video_mmcm #(.LOCK_TIMEOUT(LOCK_TIMEOUT)) u_vm (
        .clk(clk), .rst(rst), .clkin(clkin200), .req(vm_req), .req_mode(tgt), .busy(vm_busy), .done(vm_done),
        .ok(vm_ok), .locked(mmcm_locked), .locked_raw(vm_locked_raw), .pix_clk(pix_clk), .ser_clk(ser_clk));

    // ---------------- mode controller ----------------
    wire        run;
    wire [97:0] tim;                                // vm_timing() of the running mode
    wire        scan_idle;
    dsb_mode #(.DEFAULT_MODE(DEFAULT_MODE), .SIM_MODE4(SIM_MODE4)) u_mode (
        .clk(clk), .rst(rst), .set_mode(set_mode), .set_mode_id(set_mode_id), .mode_busy(mode_busy),
        .mode_done(mode_done), .mode_ok(mode_ok), .cur_mode(cur_mode), .video_on(video_on), .run(run), .tim(tim),
        .scan_idle(scan_idle), .vm_req(vm_req), .tgt(tgt), .vm_busy(vm_busy), .vm_done(vm_done), .vm_ok(vm_ok),
        .st_mode_ok(st_mode_ok), .st_mode_err(st_mode_err));
    wire [11:0] t_ha = tim[97:86], t_hf = tim[85:74], t_hs = tim[73:62], t_hb = tim[61:50];
    wire [11:0] t_va = tim[49:38], t_vf = tim[37:26], t_vs = tim[25:14], t_vb = tim[13:2];
    wire        t_hp = tim[1], t_vp = tim[0];

    // ---------------- pixel-domain reset: asynchronous assert, release synchronous to pix_clk ----------------
    wire px_arst, px_rst, px_rst_n;
    dsb_pxgate u_pxg (.run(run), .vm_locked_raw(vm_locked_raw), .px_arst(px_arst), .px_rst(px_rst), .px_rst_n(px_rst_n));
    rst_sync #(.STAGES(4)) u_pxrst (.clk(pix_clk), .arst(px_arst), .rst(px_rst));

    // ---------------- pixel -> clk crossings ----------------
    wire fs_tog, ur_tog;
    wire frame_sync, underrun;
    dsb_sync u_sync (.clk(clk), .run(run), .fs_tog(fs_tog), .ur_tog(ur_tog), .frame_sync(frame_sync), .underrun(underrun));

    // ---------------- palette / cursor control (clk_sys) ----------------
    wire        sc_fstart, pal_req, pal_we, cs_we, mb_req, mb_ack; wire [8:0] pal_wa; wire [23:0] pal_wd;
    wire [12:0] cs_wa; wire [31:0] cs_wd; wire [47:0] mb_state;
    disp_ctl_b u_ctl (
        .clk(clk), .rst(rst), .video_on(run), .frame_start(sc_fstart),
        .pm_we(pm_we), .pm_idx(pm_idx), .pm_data(pm_data), .pal_pub(pal_pub), .pal_busy(pal_busy), .pal_req(pal_req),
        .pal_we(pal_we), .pal_wa(pal_wa), .pal_wd(pal_wd),
        .cur_cmd(cr_cmd), .cur_op(cr_op), .cur_mode(cr_mode), .cur_take(cr_take), .cur_setpos(cr_setpos),
        .cur_hx(cr_hx), .cur_hy(cr_hy), .cur_x(cr_x), .cur_y(cr_y), .cs_wr(cs_wr), .cs_idx(cs_idx), .cs_data(cs_data),
        .cs_ready(cs_ready), .fp_valid(fp_valid), .fp_x(fp_x), .fp_y(fp_y),
        .cs_we(cs_we), .cs_wa(cs_wa), .cs_wd(cs_wd), .mb_req(mb_req), .mb_state(mb_state), .mb_ack(mb_ack),
        .c_pal_pub(st_pal_pub), .c_fast_moves(st_fast_moves), .c_cur_cmds(st_cur_cmds));

    // ---------------- scan reader ----------------
    wire        lb_en, lb_done, lb_fs, lb_avail; wire [7:0] lb_idx; wire [255:0] lb_data;
    scan_reader u_scan (
        .clk(clk), .rst(rst), .run(run), .idle(scan_idle), .frame_sync(frame_sync),
        .mode_w(t_ha[10:0]), .mode_h(t_va[10:0]),
        .pres_valid(pres_valid), .pres_base(pres_base), .pres_pitch(pres_pitch), .pres_w(pres_w), .pres_h(pres_h),
        .pres_fmt(pres_fmt), .pres_origin(pres_origin), .pres_now(pres_now), .pres_tag(pres_tag),
        .pal_bank(pal_req), .frame_start(sc_fstart),
        .pres_done(pres_done), .cur_valid(cur_valid), .cur_tag(cur_tag), .c_dropped(pres_dropped),
        .r_en(r_en), .r_addr(r_addr), .r_rdy(r_rdy), .r_valid(r_valid), .rd_data(rd_data),
        .lb_en(lb_en), .lb_idx(lb_idx), .lb_data(lb_data), .lb_line_done(lb_done), .lb_frame_start(lb_fs),
        .lb_avail(lb_avail));

    // ---------------- line buffer (6 lines x 1280 px: 960 bursts, so the memory is 1 024 rows deep — 36-bit block RAM
    //                  columns. Six lines last over 100 us in every mode; a line is refilled in under 7 us) ----------------
    wire        rd_en, rd_line_done, rd_frame_sync, rd_avail; wire [10:0] rd_idx; wire [31:0] rd_px;
    display_line_buffer #(.N_LINES(6), .MAX_BURSTS_PER_LINE(160), .MAX_PIXELS_PER_LINE(1280)) u_lb (
        .wr_clk(clk), .wr_rst(rst), .wr_burst_en(lb_en), .wr_burst_idx(lb_idx), .wr_burst_data(lb_data),
        .wr_line_done(lb_done), .wr_frame_sync(lb_fs), .wr_buf_avail(lb_avail),
        .rd_clk(pix_clk), .rd_rst(px_rst), .rd_pixel_en(rd_en), .rd_pixel_idx(rd_idx), .rd_pixel(rd_px),
        .rd_line_done(rd_line_done), .rd_frame_sync(rd_frame_sync), .rd_buf_avail(rd_avail));

    // ---------------- timing + palette + cursor + TMDS ----------------
    disp_out_b u_dout (
        .pixel_clk(pix_clk), .serial_clk_5x(ser_clk), .rst_n(px_rst_n),
        .vt_h_active(t_ha), .vt_h_fp(t_hf), .vt_h_sync_w(t_hs), .vt_h_bp(t_hb),
        .vt_v_active(t_va), .vt_v_fp(t_vf), .vt_v_sync_w(t_vs), .vt_v_bp(t_vb),
        .vt_hsync_pol(t_hp), .vt_vsync_pol(t_vp),
        .lb_rd_pixel_en(rd_en), .lb_rd_pixel_idx(rd_idx), .lb_rd_pixel(rd_px),
        .lb_rd_line_done(rd_line_done), .lb_rd_frame_sync(rd_frame_sync), .lb_rd_buf_avail(rd_avail),
        .frame_sync_toggle(fs_tog),
        .wclk(clk), .pal_we(pal_we), .pal_wa(pal_wa), .pal_wd(pal_wd), .cs_we(cs_we), .cs_wa(cs_wa), .cs_wd(cs_wd),
        .mb_req(mb_req), .mb_state(mb_state), .mb_ack(mb_ack),
        .hdmi_clk_p(hdmi_clk_p), .hdmi_clk_n(hdmi_clk_n), .hdmi_data_p(hdmi_data_p), .hdmi_data_n(hdmi_data_n),
        .dbg_lb_underrun_toggle(ur_tog));

    // ---------------- status ----------------
    // pixel clock: free-running gray counter in pix_clk, sampled every ms
    wire [19:0] pc_gray;
    dsb_pcnt u_pcnt (.pix_clk(pix_clk), .pc_gray(pc_gray));
    dsb_pmeas #(.MS_CYCLES(MS_CYCLES)) u_pmeas (.clk(clk), .rst(rst), .pc_gray(pc_gray), .st_pix_khz(st_pix_khz));
    dsb_fstat u_fstat (.clk(clk), .rst(rst), .frame_sync(frame_sync), .underrun(underrun),
        .st_frames(st_frames), .st_underruns(st_underruns), .st_frame_cyc(st_frame_cyc));
endmodule
`default_nettype wire
