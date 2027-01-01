// disp_out_b — board B's display output: video timing, line-buffer read, frame-lock and underrun signals, TMDS
// encoders and serializers, with disp_post (palette lookup for P8 words, hardware cursor) inserted between the
// line-buffer read and the encoders; the sync qualifiers are delayed with the pixels (5 cycles after video_timing).
// A frame of parts: dso_preroll (the reset gate), dso_lread (line-buffer read side), dso_flock (frame lock),
// dso_stage (sync polarity around the post stage); the timing, the post stage, the encoders and the serializers
// are wired here.
`timescale 1ns/1ps
module disp_out_b #(
    parameter int PREROLL_NONEMPTY_CYCLES = 1024
) (
    input  wire        pixel_clk,
    input  wire        serial_clk_5x,
    input  wire        rst_n,                  // pixel-domain reset, active-low
    input  wire [11:0] vt_h_active, vt_h_fp, vt_h_sync_w, vt_h_bp,
    input  wire [11:0] vt_v_active, vt_v_fp, vt_v_sync_w, vt_v_bp,
    input  wire        vt_hsync_pol, vt_vsync_pol,
    // line buffer read interface (rd_clk = pixel_clk)
    output wire        lb_rd_pixel_en,
    output wire [10:0] lb_rd_pixel_idx,
    input  wire [31:0] lb_rd_pixel,
    output wire        lb_rd_line_done,
    output wire        lb_rd_frame_sync,
    input  wire        lb_rd_buf_avail,
    output wire        frame_sync_toggle,
    // palette / cursor write side and cursor mailbox (wclk = clk_sys), see disp_post
    input  wire        wclk,
    input  wire        pal_we,
    input  wire [8:0]  pal_wa,
    input  wire [23:0] pal_wd,
    input  wire        cs_we,
    input  wire [12:0] cs_wa,
    input  wire [31:0] cs_wd,
    input  wire        mb_req,
    input  wire [47:0] mb_state,
    output wire        mb_ack,
    // HDMI
    output wire        hdmi_clk_p, hdmi_clk_n,
    output wire [2:0]  hdmi_data_p, hdmi_data_n,
    output wire        dbg_lb_underrun_toggle
);
    // ---------------- preroll: wait for at least one filled buffer ----------------
    wire vt_rst_n, vt_rst;
    dso_preroll #(.PREROLL_NONEMPTY_CYCLES(PREROLL_NONEMPTY_CYCLES)) u_pre (
        .pixel_clk(pixel_clk), .rst_n(rst_n), .lb_rd_buf_avail(lb_rd_buf_avail), .vt_rst_n(vt_rst_n), .vt_rst(vt_rst));

    // ---------------- video timing ----------------
    wire        hsync, vsync, de;
    wire [11:0] x, y, h_count, v_count;
    video_timing u_vt (.pixel_clk(pixel_clk), .rst_n(vt_rst_n), .h_active(vt_h_active), .h_fp(vt_h_fp),
        .h_sync_w(vt_h_sync_w), .h_bp(vt_h_bp), .v_active(vt_v_active), .v_fp(vt_v_fp), .v_sync_w(vt_v_sync_w),
        .v_bp(vt_v_bp), .hsync_pol(vt_hsync_pol), .vsync_pol(vt_vsync_pol), .h_count(h_count), .v_count(v_count),
        .hsync(hsync), .vsync(vsync), .de(de), .x(x), .y(y));

    // ---------------- line buffer read (as display_out, no replication) ----------------
    dso_lread u_lrd (
        .pixel_clk(pixel_clk), .vt_rst_n(vt_rst_n), .de(de), .x(x), .y(y), .lb_rd_buf_avail(lb_rd_buf_avail),
        .lb_rd_pixel_en(lb_rd_pixel_en), .lb_rd_pixel_idx(lb_rd_pixel_idx), .lb_rd_line_done(lb_rd_line_done),
        .dbg_lb_underrun_toggle(dbg_lb_underrun_toggle));

    // ---------------- frame-lock pulse (vsync rising) ----------------
    dso_flock u_fl (
        .pixel_clk(pixel_clk), .vt_rst_n(vt_rst_n), .vsync(vsync), .vt_vsync_pol(vt_vsync_pol),
        .lb_rd_frame_sync(lb_rd_frame_sync), .frame_sync_toggle(frame_sync_toggle));

    // ---------------- palette + cursor (5 cycles) ----------------
    wire        in_hs, in_vs;
    wire        p_de, p_hs, p_vs; wire [23:0] p_rgb;
    disp_post u_post (.wclk(wclk), .pal_we(pal_we), .pal_wa(pal_wa), .pal_wd(pal_wd), .cs_we(cs_we), .cs_wa(cs_wa),
        .cs_wd(cs_wd), .mb_req(mb_req), .mb_state(mb_state), .mb_ack(mb_ack),
        .pclk(pixel_clk), .prst(vt_rst), .vsync_start(lb_rd_frame_sync),
        .in_de(de), .in_hs(in_hs), .in_vs(in_vs), .in_x(x), .in_y(y),
        .in_px(lb_rd_pixel), .out_de(p_de), .out_hs(p_hs), .out_vs(p_vs), .out_rgb(p_rgb));
    wire        de_d, hsync_d, vsync_d;
    wire [23:0] rgb_d;
    dso_stage u_stg (
        .pixel_clk(pixel_clk), .vt_rst_n(vt_rst_n), .vt_hsync_pol(vt_hsync_pol), .vt_vsync_pol(vt_vsync_pol),
        .hsync(hsync), .vsync(vsync), .in_hs(in_hs), .in_vs(in_vs),
        .p_de(p_de), .p_hs(p_hs), .p_vs(p_vs), .p_rgb(p_rgb),
        .de_d(de_d), .hsync_d(hsync_d), .vsync_d(vsync_d), .rgb_d(rgb_d));

    // ---------------- TMDS encoders / serializers ----------------
    wire [9:0] tmds_b, tmds_g, tmds_r;
    tmds_encoder u_enc_b (.clk(pixel_clk), .rst_n(vt_rst_n), .de(de_d), .ctrl({vsync_d, hsync_d}), .data(rgb_d[7:0]),   .tmds(tmds_b));
    tmds_encoder u_enc_g (.clk(pixel_clk), .rst_n(vt_rst_n), .de(de_d), .ctrl(2'b00),              .data(rgb_d[15:8]),  .tmds(tmds_g));
    tmds_encoder u_enc_r (.clk(pixel_clk), .rst_n(vt_rst_n), .de(de_d), .ctrl(2'b00),              .data(rgb_d[23:16]), .tmds(tmds_r));
    tmds_serializer u_ser_b (.pixel_clk(pixel_clk), .serial_clk_5x(serial_clk_5x), .rst_n(vt_rst_n), .data(tmds_b),
        .tmds_p(hdmi_data_p[0]), .tmds_n(hdmi_data_n[0]));
    tmds_serializer u_ser_g (.pixel_clk(pixel_clk), .serial_clk_5x(serial_clk_5x), .rst_n(vt_rst_n), .data(tmds_g),
        .tmds_p(hdmi_data_p[1]), .tmds_n(hdmi_data_n[1]));
    tmds_serializer u_ser_r (.pixel_clk(pixel_clk), .serial_clk_5x(serial_clk_5x), .rst_n(vt_rst_n), .data(tmds_r),
        .tmds_p(hdmi_data_p[2]), .tmds_n(hdmi_data_n[2]));
    tmds_serializer u_ser_clk (.pixel_clk(pixel_clk), .serial_clk_5x(serial_clk_5x), .rst_n(vt_rst_n),
        .data(10'b0000011111), .tmds_p(hdmi_clk_p), .tmds_n(hdmi_clk_n));
endmodule
