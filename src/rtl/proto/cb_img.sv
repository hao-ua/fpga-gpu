// cb_img — board B command processor: images. Drives the image table (read index; the write port for CREATE_IMAGE and
// DESTROY), holds CREATE_IMAGE's registered checks and the descriptor subroutine's state: the image a transfer names,
// its descriptor, the level and layer, and the level geometry's request (img_geom).
// Ports:
//   from the sequencer, strobes: it_rd_h (read the image the command's handle names), it_rd_f6 (FLUSH: read the
//     depth-stencil image), it_del (DESTROY of an image), dc_ld + dc_w (the subroutine starts on the word {layer,
//     level, handle}), ds2 (the table's descriptor is out: keep it), ds2_g (it passed: request its level's geometry),
//     ci0 / ci0a (CREATE_IMAGE's checks, in two steps), ci_g (they passed: request the whole image's geometry), ci2
//     (write the descriptor)
//   ds_it_ld + ds_it_idx: the DRAW_STATE builder's look-up (strobe + data)
//   f_v: the command's fields (level)
//   the image table: read index, the entry (it_rvalid, it_rdesc_v: two cycles after the index), the write port (it_we
//     pulse + data)
//   img_geom: g_start (pulse) with the image's shape, the level and the layer; g_dl, g_total (its results, levels)
//   out (levels): pres_ok (the entry may be presented), ds2_bad_h / ds2_bad_r / ds3_bad (the subroutine's verdicts on
//     the entry, on level / layer, on a volume's layer), ci_bad_rng / ci_bad_heap / ci_heap_ovf (CREATE_IMAGE's
//     verdicts), d_v (the checked image's descriptor), ds_det (the word the subroutine was started on)
// No reset state.
`default_nettype none
module cb_img
    import img_pkg::*;
    import cb_pkg::*;
#(
    parameter [31:0] HEAP_LO = 32'h1000_0000,
    parameter [31:0] HEAP_HI = 32'h4000_0000,
    parameter bit    VOL3D   = 1'b0                 // 3D images accepted; 0: a volume CREATE_IMAGE is out of range
)(
    input  wire         clk,
    input  wire         it_rd_h, it_rd_f6, it_del, dc_ld,
    input  wire [31:0]  dc_w,
    input  wire         ds2, ds2_g, ci0, ci0a, ci_g, ci2,
    input  wire         ds_it_ld,
    input  wire [9:0]   ds_it_idx,
    input  wire [287:0] f_v,
    output reg  [9:0]   it_ridx,
    input  wire         it_rvalid,
    input  wire [127:0] it_rdesc_v,
    output reg          it_we,
    output reg  [9:0]   it_widx,
    output reg          it_wvalid,
    output wire [127:0] it_wdesc_v,
    output reg          g_start,
    output reg  [12:0]  g_w, g_h,
    output reg  [15:0]  g_pitch,
    output reg  [3:0]   g_levels, g_level,
    output reg  [7:0]   g_layers, g_layer,
    output reg          g_vol,
    output reg  [1:0]   g_slog, g_bl,
    input  wire [7:0]   g_dl,
    input  wire [39:0]  g_total,
    output wire         pres_ok,
    output wire         ds2_bad_h, ds2_bad_r, ds3_bad,
    output reg          ci_bad_rng, ci_bad_heap,
    output wire         ci_heap_ovf,
    output wire [127:0] d_v,
    output reg  [31:0]  ds_det                      // error detail (the handle's word)
);
    wire [31:0] f [0:8];
    genvar gi;
    generate for (gi = 0; gi < 9; gi = gi + 1) begin : FV
        assign f[gi] = f_v[32*gi +: 32];
    end endgenerate
    img_desc_t  it_rdesc, it_wdesc;
    assign it_rdesc   = img_desc_t'(it_rdesc_v);
    assign it_wdesc_v = it_wdesc;

    // ---------------- field views ----------------
    wire [15:0] hnd     = f[0][15:0];
    wire [9:0]  h_idx   = hnd[9:0];
    // CREATE_IMAGE
    wire [3:0]  ci_use  = f[0][19:16];
    wire [31:0] ci_base = f[1];
    wire [15:0] ci_pitch = f[2][15:0];
    wire [7:0]  ci_fmt  = f[2][23:16];
    wire        ci_org  = f[2][24];
    wire [1:0]  ci_lay  = f[2][26:25];
    wire [1:0]  ci_slog = f[2][28:27];
    wire [15:0] ci_w    = f[3][15:0], ci_h = f[3][31:16];
    wire [7:0]  ci_lev  = f[4][7:0], ci_nl = f[4][15:8];
    wire        ci_vol  = f[4][16];
    wire        ci_fok  = (ci_fmt == {2'b00, FMT_RGBA8}) || (ci_fmt == {2'b00, FMT_RGB565}) || (ci_fmt == {2'b00, FMT_P8}) ||
                          (ci_fmt == {2'b00, FMT_RGBA4444}) || (ci_fmt == {2'b00, FMT_RGBA5551}) || (ci_fmt == {2'b00, FMT_D24S8});
    wire [1:0]  ci_bl   = bl_of(ci_fmt[5:0]);
    wire [12:0] ci_wh   = (ci_w[12:0] > ci_h[12:0]) ? ci_w[12:0] : ci_h[12:0];
    wire [12:0] ci_wm   = (ci_vol && {5'h0, ci_nl} > ci_wh) ? {5'h0, ci_nl} : ci_wh;
    wire [16:0] ci_rowb = {4'h0, ci_w[12:0]} << ci_bl;
    wire        ci_pmis = (ci_bl == 2'd2) ? |ci_pitch[1:0] : (ci_bl == 2'd1) ? ci_pitch[0] : 1'b0;
    reg  [12:0] ci_wm_r; reg [16:0] ci_rowb_r; reg ci_pmis_r, ci_fok_r;   // the first step's registered terms (the check in two steps, for timing)
    // descriptor subroutine: level / layer of the image it checks
    reg  [7:0]  ds_lev, ds_lay;
    img_desc_t  d;                                  // descriptor of the (last checked) target
    assign d_v = d;

    // a PRESENT's image: a scanout image the display can show
    assign pres_ok     = it_rvalid && it_rdesc.usage[USE_SCANOUT] && it_rdesc.layout == 2'd0 &&
                         (it_rdesc.format == FMT_RGBA8 || it_rdesc.format == FMT_RGB565 || it_rdesc.format == FMT_P8);
    assign ds2_bad_h   = !it_rvalid || it_rdesc.samples != 2'd0;
    assign ds2_bad_r   = ds_lev >= {4'h0, it_rdesc.levels} || ds_lay >= it_rdesc.layers;
    assign ds3_bad     = d.vol && ds_lay >= g_dl;                // the depth halves with the level
    assign ci_heap_ovf = {8'h0, ci_base} + g_total > {8'h0, HEAP_HI};

    always @(posedge clk) begin
        it_we <= 1'b0;
        g_start <= 1'b0;
        // the DRAW_STATE builder's table read
        if (ds_it_ld) it_ridx <= ds_it_idx;
        if (it_rd_h) it_ridx <= h_idx;
        if (it_del) begin it_we <= 1'b1; it_widx <= h_idx; it_wvalid <= 1'b0; it_wdesc <= '0; end
        if (dc_ld) begin
            it_ridx <= dc_w[9:0]; ds_lev <= dc_w[23:16]; ds_lay <= dc_w[31:24]; ds_det <= dc_w;
        end
        // ---------------- CREATE_IMAGE ----------------
        if (ci0) begin                              // descriptor checks, registered in two steps (timing; the
            ci_wm_r <= ci_wm; ci_rowb_r <= ci_rowb;  // largest side -> its log2 -> the level compare is 15 levels)
            ci_pmis_r <= ci_pmis; ci_fok_r <= ci_fok;
            ci_bad_heap <= ci_base[4:0] != 5'd0 || ci_base < HEAP_LO || ci_base >= HEAP_HI;
        end
        if (ci0a)
            ci_bad_rng <= !ci_fok_r || ci_w == 0 || ci_w > 16'd2048 ||
                          ci_h == 0 || ci_h > 16'd2048 || ci_lev == 0 || ci_lev > 8'd12 ||
                          ci_lev > {4'h0, flog2(ci_wm_r)} + 8'd1 || ci_nl == 0 ||
                          !(ci_slog == 2'd0 || (ci_slog == 2'd2 && ci_lev == 8'd1)) || ci_lay != 2'd0 ||
                          {1'b0, ci_pitch} < ci_rowb_r || ci_pmis_r ||
                          ((ci_lev > 8'd1 || ci_vol) && {1'b0, ci_pitch} != ci_rowb_r) || f[2][31:29] != 3'd0 ||
                          (ci_vol && (ci_w > 16'd256 || ci_h > 16'd256 || ci_slog != 2'd0)) || (!VOL3D && ci_vol);
        if (ci_g) begin
            g_w <= ci_w[12:0]; g_h <= ci_h[12:0]; g_pitch <= ci_pitch; g_levels <= ci_lev[3:0];
            g_layers <= ci_nl; g_vol <= ci_vol; g_slog <= ci_slog; g_bl <= ci_bl; g_level <= 0; g_layer <= 0;
            g_start <= 1'b1;
        end
        if (ci2) begin
            it_we <= 1'b1; it_widx <= h_idx; it_wvalid <= 1'b1;
            it_wdesc <= '0;
            it_wdesc.base <= ci_base[29:0]; it_wdesc.pitch <= ci_pitch; it_wdesc.width <= ci_w[12:0];
            it_wdesc.height <= ci_h[12:0]; it_wdesc.format <= ci_fmt[5:0]; it_wdesc.levels <= ci_lev[3:0];
            it_wdesc.layers <= ci_nl; it_wdesc.samples <= ci_slog; it_wdesc.layout <= ci_lay;
            it_wdesc.origin <= ci_org; it_wdesc.usage <= ci_use; it_wdesc.vol <= ci_vol;
        end
        // ---------------- descriptor subroutine: valid single-sample image, level / layer, geometry --------
        if (ds2) d <= it_rdesc;
        if (ds2_g) begin
            g_w <= it_rdesc.width; g_h <= it_rdesc.height; g_pitch <= it_rdesc.pitch;
            g_levels <= it_rdesc.levels; g_layers <= it_rdesc.layers; g_vol <= it_rdesc.vol; g_slog <= it_rdesc.samples;
            g_bl <= bl_of(it_rdesc.format); g_level <= ds_lev[3:0]; g_layer <= ds_lay;
            g_start <= 1'b1;
        end
        if (it_rd_f6) it_ridx <= f[6][9:0];
    end
    wire _unused = &{1'b0, it_rdesc.rsvd, hnd[15:10], f[5], f[7], f[8]};
endmodule
`default_nettype wire
