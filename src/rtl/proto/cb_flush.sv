// cb_flush — board B command processor: FLUSH, one frame of the render stream into an image. Holds the frame's
// parameters for b_render (the colour image, the clear, the depth-stencil image), its start, and the error of a FLUSH
// that failed its checks until the frame it owns has been consumed.
// Ports:
//   from the sequencer, strobes: fl_new (a FLUSH starts: no error kept, no discard), fl2_ld (the colour image passed:
//     its parameters and the clear), fl_ds0 (no depth-stencil image), fl4_ld (the depth-stencil image passed),
//     fl_fail + fl_code_d / fl_det_d (a check failed: keep the error), fl_disc (its frame is consumed and dropped),
//     fl_go (b_render starts)
//   f_v: the command's fields (level); it_rvalid, it_rdesc_v: the image table's entry (level, valid in the sequencer's
//     check states)
//   out: b_render's frame port (rd_go is a one-cycle pulse beside the registered parameters); levels for the
//     sequencer: fl2_bad_h / fl2_bad_r (the colour image is no render target / too wide or its pitch unusable),
//     fl4_bad_h / fl4_bad_r (the depth-stencil image is none / does not match the colour image), the kept error
// No reset state.
`default_nettype none
module cb_flush
    import img_pkg::*;
    import cb_pkg::*;
#(
    parameter int MAXW = 2048                       // b_rop band width
)(
    input  wire         clk,
    input  wire         fl_new, fl2_ld, fl_ds0, fl4_ld, fl_fail, fl_disc, fl_go,
    input  wire [7:0]   fl_code_d,
    input  wire [31:0]  fl_det_d,
    input  wire [287:0] f_v,
    input  wire         it_rvalid,
    input  wire [127:0] it_rdesc_v,
    output wire         fl2_bad_h, fl2_bad_r, fl4_bad_h, fl4_bad_r,
    output reg          fl_err,
    output reg  [7:0]   fl_ecode,
    output reg  [31:0]  fl_edet,
    output reg          rd_go,
    output reg          rd_discard,              // with rd_go: the FLUSH was rejected — consume its frame, render nothing
    output reg  [28:0]  rd_rt_base,
    output reg  [10:0]  rd_rt_bpl, rd_rt_width,
    output reg  [11:0]  rd_rt_height,               // the FLUSH image's height (b_render: the band preload's limit)
    output reg  [51:0]  rd_clear_c16,
    output reg          rd_clear_dither, rd_clear_en, rd_clear_sc,
    output reg  [3:0]   rd_clear_cmask,
    output reg  [12:0]  rd_clear_x0, rd_clear_y0, rd_clear_x1, rd_clear_y1,
    output reg  [23:0]  rd_clear_depth,
    output reg  [7:0]   rd_clear_stencil,
    output reg  [1:0]   rd_rt_fmt,                  // 0 RGBA8, 1 RGBA4444, 2 RGBA5551, 3 RGB565 (tmu24 codes)
    output reg          rd_depth16,                 // DEPTH_COMPONENT16 attachment
    output reg          rd_ds_en,                   // a D24S8 depth-stencil image is attached
    output reg  [28:0]  rd_ds_base,
    output reg  [10:0]  rd_ds_bpl,
    output reg          rd_clear_depth_en, rd_clear_stencil_en,
    output reg  [7:0]   rd_clear_smask
);
    wire [31:0] f [0:8];
    genvar gi;
    generate for (gi = 0; gi < 9; gi = gi + 1) begin : FV
        assign f[gi] = f_v[32*gi +: 32];
    end endgenerate
    img_desc_t  it_rdesc;
    assign it_rdesc = img_desc_t'(it_rdesc_v);
    // the colour image's size, for the depth-stencil image's checks
    reg  [12:0] fl_w, fl_h; reg fl_bpp16;

    // the colour image
    assign fl2_bad_h = !it_rvalid || it_rdesc.samples != 2'd0 || !rt_fmt_ok(it_rdesc.format);
    assign fl2_bad_r = {3'h0, it_rdesc.width} > 16'(MAXW) || it_rdesc.pitch[4:0] != 5'd0 || it_rdesc.pitch[15:5] == 11'd0;
    // the depth-stencil image: D24S8, the colour image's size
    assign fl4_bad_h = !it_rvalid || it_rdesc.samples != 2'd0 || it_rdesc.format != FMT_D24S8;
    assign fl4_bad_r = it_rdesc.width != fl_w || it_rdesc.height != fl_h || it_rdesc.pitch[4:0] != 5'd0 ||
                       {1'b0, it_rdesc.pitch[15:5]} < ({1'b0, rd_rt_bpl} << fl_bpp16);

    always @(posedge clk) begin
        rd_go <= 1'b0;
        if (fl_new) begin fl_err <= 1'b0; rd_discard <= 1'b0; end
        if (fl2_ld) begin
            rd_rt_base <= 29'(it_rdesc.base >> 2); rd_rt_bpl <= it_rdesc.pitch[15:5];
            rd_rt_width <= it_rdesc.width[10:0]; rd_rt_fmt <= tmu_fmt(it_rdesc.format);
            rd_rt_height <= it_rdesc.height[11:0];
            fl_w <= it_rdesc.width; fl_h <= it_rdesc.height; fl_bpp16 <= (it_rdesc.format != FMT_RGBA8);
            rd_clear_c16 <= {f[1][12:0], f[1][25:13], f[2][12:0], f[2][25:13]};   // {R, G, B, A}
            rd_clear_en <= f[0][16]; rd_clear_sc <= f[0][17]; rd_clear_cmask <= f[0][21:18];
            rd_clear_dither <= f[0][22]; rd_clear_depth <= f[3][23:0]; rd_clear_stencil <= f[3][31:24];
            rd_clear_depth_en <= f[0][23]; rd_clear_stencil_en <= f[0][24]; rd_depth16 <= f[0][25];
            rd_clear_smask <= f[6][23:16];
            rd_clear_x0 <= f[4][12:0]; rd_clear_y0 <= f[4][28:16]; rd_clear_x1 <= f[5][12:0];
            rd_clear_y1 <= f[5][28:16];
        end
        if (fl_ds0) rd_ds_en <= 1'b0;
        if (fl4_ld) begin
            rd_ds_en <= 1'b1; rd_ds_base <= 29'(it_rdesc.base >> 2); rd_ds_bpl <= it_rdesc.pitch[15:5];
        end
        // a FLUSH that fails its checks still owns one frame of the render stream (board A streams it regardless):
        // b_render consumes that frame and drops it, then the error goes out (no stale beats in front of the next frame)
        if (fl_fail) begin fl_err <= 1'b1; fl_ecode <= fl_code_d; fl_edet <= fl_det_d; end
        if (fl_disc) rd_discard <= 1'b1;
        if (fl_go) rd_go <= 1'b1;
    end
    wire _unused = &{1'b0, it_rdesc.rsvd, it_rdesc.vol, it_rdesc.usage, it_rdesc.origin, it_rdesc.layout, it_rdesc.layers,
                     it_rdesc.levels, f[7], f[8]};
endmodule
`default_nettype wire
