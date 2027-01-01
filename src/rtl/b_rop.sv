// b_rop — board B's band buffer + ES 2.0 output merger.
// Per fragment, in spec order: scissor -> stencil -> depth -> blend -> dither -> colour mask
// -> write, RMW-free against DDR (the band lives on chip, flushed to the render-target image once per band).
// ES 2.0 exactness:
//   * colour arrives per channel as round(clamp(f, 0, 1) * ONE), ONE = 16 (2^n - 1) for a channel of n bits (8.4
//     fixed point of the channel's step; c16 = 4080 units for RGBA8); blending is exact on those fixed-point values
//     (pixel_blend_b: round((s fs +- 16 d fd) / ONE)); the blend constant is in the same units;
//   * dithering after blending (§4.1.7) or truncation;
//   * clears are dithered when the clear's dither flag is set (§4.2.3: Clear applies scissor and dithering): the
//     clear colour is in channel units and every cleared pixel gets dither(clear, x, y) — on the lazy-clear
//     substitution in the RMW read, the flush and the tile-load overlay; the clear's colour mask is its own input;
//   * depth is unorm24 throughout (one depth domain): fragment z, clear depth and gl_FragDepth arrive as u24 (a
//     DEPTH_COMPONENT16 target's values are 16-bit, right-aligned: the comparisons do not care).
// Render-target formats (fmt as tmu24: 0 RGBA8, 1 RGBA4444, 2 RGBA5551, 3 RGB565): the band cell keeps a 32-bit
// colour field {R, G, B, A} of n-bit values right-aligned in bytes; the band load unpacks and the flush packs the
// 16-bit pixels (16 per burst: pixel k at [16k +: 16], as the TMU and the scanout read them). A group = the pixels of
// one colour burst (8 or 16).
// Depth / stencil persistence: an optional D24S8 image (ds_en; {stencil[31:24], depth[23:0]} per pixel, 32 bpp,
// 1 or 2 bursts per group) is read by the band load / preload and written by the flush, so depth and stencil keep
// their values across FLUSHes; separate clear flags for depth and stencil (the stencil clear masked by clear_smask),
// all clears inside the clear scissor. Without the image depth and stencil start from the clear values.
// Band buffer: three banks (render / flush / preload), lazy epoch clear (only when colour, depth and stencil are all
// cleared without scissor and masks); each bank is an inferred RAM or bb_bank (BBUF_BLOCKS). The flush
// reads one cell (a pixel pair) per cycle, packs into two alternating group accumulators while the
// writer issues the finished group's bursts, and writes an untouched fast-cleared band as its constant clear pattern
// (two groups read per line, the writer repeats the first). RMW pipeline: accept (port A read) -> v0 (destination on rd_a,
// blend starts) -> v1 (stencil / depth decision) -> v2..v5 -> v6 (port A write of the merged cell, blend result
// ready; pixel_blend_b has 6 stages). Accept waits while v6 writes and while the cell is
// in flight in v0..v5.
// MSAA (SAMPLES = 4): per-sample depth / stencil / blend lanes, box resolve at the flush.
// Timing: the band load and the preload issue their DDR bursts from row products kept in
// registers (y x bursts per line, + bpl per line) — no multiply in the issue cycle; the bank selects are one-hot copies.
// PIXEL PAIRS: a band-buffer cell holds the two horizontally adjacent pixels (2k, y) and
// (2k + 1, y) of a line — {pixel 1, pixel 0}, one epoch per cell —, so every port operation moves two pixels: fragments
// arrive as a quad row (frag_x even, frag_pv = the pixels present), the RMW pipe merges both pixels of the cell in one
// pass (2 x SAMPLES lanes), the early-depth peek returns both depths, the flush reads one cell = one pair per cycle on
// port A alone, the band load / preload write one cell per cycle. Cells per line cw = ceil(width / 2); a quad's two
// cells are its own, so the hazard check keeps its meaning. Port A takes 2 cycles per PAIR (read +
// write), 4 per full quad.
//
// This module is a frame: the parts below and the wires between them, nothing else. Every part with control state
// keeps its own reset register (one cycle behind rst).
//   rop_banks    the three banks: port A per role (render: RMW read / write and set-up write; flush: read; preload:
//                write), port B the peek's read
//   rop_band     the render band's sequencer: the banks' roles, epochs and preload records; fast clear, wipe, band
//                load; hands the band to the flush (fl_go)
//   rop_rmw      the fragment pipe: accept -> v0 .. v6, with the blend lanes
//   rop_flush    the flush bank's packer and DDR writer
//   rop_preload  the next band's load into the preload bank
//   rop_peek     the early-depth peek's result
// (rop_band and rop_preload form a loaded cell with rop_ldcell; shared types and functions: rop_pkg.)
`default_nettype none
module b_rop #(
    parameter int CW     = 13,
    parameter int MAXW   = 1280,
    parameter int NLINES = 4,                     // band rows at the widest target: the banks hold MAXW/2 x NLINES cells
    parameter int NLMAX  = 8,                     // band rows a narrower target may use in the same cells (nl)
    // the cells (pixel pairs) a bank holds: at least MAXW/2 x NLINES; the board's 4 096 = 512 x 8 is the depth
    // of the 4 K x 9 blocks the banks are built from anyway (the same RAMB36 as 2 560 cells), so targets up to 1024 wide get
    // 8-line bands
    parameter int CELLS  = ((MAXW + 1) / 2) * NLINES,
    parameter int SAMPLES = 1,
    parameter bit BBUF_BLOCKS = 1'b0              // 1: band-buffer banks as explicit 1k x 36 RAMB36 blocks (bb_bank: 30 instead
                                                  // of 54 RAMB36 at MAXW 1280, but ≈ 1 k LUT more of block-select
                                                  // muxes); 0: Vivado's inferred mapping
)(
    input  wire        clk, rst,
    input  wire [10:0] width, band_y0,
    input  wire [3:0]  nl,                        // this frame's band rows (NLINES or NLMAX; b_render's rule from the width: nl x cells per line <= the bank)
    input  wire [1:0]  fmt,                       // render-target format (tmu24 codes)
    input  wire [28:0] color_base,                // render target, 32-bit word address (bytes / 4)
    input  wire [10:0] bursts_per_line,           // pitch / 32 bytes
    input  wire        ds_en,                     // a depth-stencil image is attached
    input  wire [28:0] ds_base,                   // its word address
    input  wire [10:0] ds_bpl,                    // its pitch / 32 bytes (>= bursts_per_line x bursts per group)
    input  wire        band_start, band_flush_req,
    output wire        band_flush_done,
    output wire        band_busy,
    output wire        band_run,                  // the band is set up (cleared / loaded): fragments and peeks are valid
    output wire        flush_busy,
    output wire        rmw_idle,
    output wire        pipe_empty,                // no fragment pair in the RMW pipe
    // the band after this one: the preload loads it (next_ok: it is announced), peeks may target it (pk_next);
    // pl_rdy / pl_rdy_y0 = the preload bank holds band pl_rdy_y0 complete
    input  wire        next_ok,
    // pf_clear (b_render's go): a frame starts — no band preloaded before it is used. With the preload started
    // in advance (b_render: the band below the rendering one) a frame that ends early (an abort) can leave one behind; a
    // preload still running is completed and dropped (pl_void)
    input  wire        pf_clear,
    input  wire [10:0] next_y0,
    output wire        pl_rdy,
    output wire [10:0] pl_rdy_y0,
    // scissor
    input  wire        scissor_en,
    input  wire signed [CW-1:0] sc_x0, sc_y0, sc_x1, sc_y1,
    // stencil (unsuffixed = front face, *_back = back face)
    input  wire        stencil_en,
    input  wire [2:0]  stencil_func,      stencil_func_back,
    input  wire [7:0]  stencil_ref,       stencil_ref_back,
    input  wire [7:0]  stencil_vmask,     stencil_vmask_back,
    input  wire [7:0]  stencil_wmask,     stencil_wmask_back,
    input  wire [2:0]  op_sfail,  op_dpfail,  op_dppass,
    input  wire [2:0]  op_sfail_back, op_dpfail_back, op_dppass_back,
    // depth
    input  wire        depth_test_en, depth_mask,
    input  wire [2:0]  depth_func,
    // blend / colour mask / dither
    input  wire        blend_en,
    input  wire [3:0]  blend_src_factor, blend_dst_factor, blend_src_factor_a, blend_dst_factor_a,
    input  wire [2:0]  blend_op, blend_op_a,
    input  wire [51:0] blend_c16,                 // constant colour {R, G, B, A} in channel units
    input  wire [25:0] blend_ca,                  // constant alpha in G's units [25:13], in R / B's units [12:0]
    input  wire [3:0]  color_mask,
    input  wire        dither_en,
    // clear (per render pass)
    input  wire [51:0] clear_c16,                 // clear colour in channel units
    input  wire        clear_dither,
    input  wire [3:0]  clear_cmask,
    input  wire [23:0] clear_depth,
    input  wire [7:0]  clear_stencil,
    input  wire        clear_color_en, clear_scissor_en,
    input  wire        clear_depth_en, clear_stencil_en,
    input  wire [7:0]  clear_smask,
    input  wire signed [CW-1:0] clear_sc_x0, clear_sc_y0, clear_sc_x1, clear_sc_y1,
    // band LOAD read master (colour and depth-stencil bursts)
    output wire        lr_en, output wire [28:0] lr_addr,
    input  wire        lr_rdy, lr_rd_valid, input wire [255:0] lr_rd_data,
    // fragment in
    // fragments as pixel PAIRS (a quad row): frag_x = the even x, frag_pv[p] = pixel x + p present; pixel p's fields at
    // index p (frag_c16[p*52 +: 52], frag_sa[p*26 +: 26], frag_z[(p*SAMPLES + s)*24 +: 24], frag_scov[p*SAMPLES + s])
    input  wire        frag_valid,
    input  wire [1:0]  frag_pv,
    input  wire signed [CW-1:0] frag_x, frag_y,
    input  wire [2*52-1:0] frag_c16,              // {R, G, B, A} in channel units, per pixel
    input  wire [2*26-1:0] frag_sa,               // source alpha in G's units [25:13], in R / B's units [12:0], per pixel
    input  wire [2*SAMPLES*24-1:0] frag_z,        // per-sample unorm24 depth, per pixel
    input  wire [2*SAMPLES-1:0]    frag_scov,
    input  wire        frag_front,
    output wire        frag_ready,
    // flush -> DDR
    output wire        w_en, output wire [28:0] w_addr,
    output wire [255:0] w_data, output wire [31:0] w_mask, output wire w_wren, w_wend,
    input  wire        w_rdy, w_wdf_rdy,
    // early-depth peek (sample 0) of the PAIR (pk_x, pk_y), (pk_x + 1, pk_y) — pk_x even —, pk_z = {depth of x + 1, depth
    // of x} TWO cycles after pk_en; valid only while band_run (during a tile load a cell not yet reloaded holds an older
    // band's depth under the current epoch). pk_next: the peek is for the NEXT band: under the lazy fast clear
    // its initial depth is the clear depth (nothing read); else the preload bank's cell, valid once pl_ok for that band
    input  wire        pk_en, pk_next, input wire [CW-1:0] pk_x, pk_y,
    output wire [47:0] pk_z,
    // the cell addresses of the fragment pair and of the peek, formed by b_render a stage ahead (timing: row_base[y -
    // band_y0] + x / 2 stays off the paths into the bank addresses and the hazard compares)
    input  wire [$clog2(CELLS)-1:0] frag_addr, pk_addr,
    // the cell address b_render presents NEXT cycle (its next fragment's when this one leaves, else this one's again): the
    // hazard check runs a cycle ahead on it (timing: frag_addr -> six address compares -> accept -> ready -> the quad
    // hand-over's ~300 registers in b_render does not fit one cycle)
    input  wire [$clog2(CELLS)-1:0] frag_addr_n,
    output wire [3:0]  dbg_st,
    output wire [2:0]  dbg_fst,
    output wire [1:0]  dbg_pst
);
    localparam int MAXC  = (MAXW + 1) / 2;          // cells (pixel pairs) per line at most
    if (CELLS < MAXC * NLINES) $error("b_rop: CELLS below MAXW/2 x NLINES");
    if ((NLINES & (NLINES-1)) != 0) $error("b_rop: NLINES must be a power of 2");
    localparam int AW    = $clog2(CELLS);
    localparam int BW    = 2*SAMPLES*rop_pkg::CELLW + rop_pkg::EPOCHW;   // a bank's word: the cell and its epoch

    // rop_band -> the others: the banks' roles, the render / the preload bank's epoch, the pass and the band's state
    wire [2:0]  rbk1, fbk1, pbk1;
    wire [rop_pkg::EPOCHW-1:0] ep_r, ep_p;
    wire        fast, ld_active, band_fast, touched;
    // port A of the render bank: the set-up's write (rop_band), the pipe's read and write (rop_rmw)
    wire          su_we;
    wire [AW-1:0] su_addr;
    wire [BW-1:0] su_wdata;
    wire          accept, v6;
    wire [AW-1:0] s6_addr;
    wire [BW-1:0] pipe_wr_word, rd_a;
    // port A of the flush bank (rop_flush) and of the preload bank (rop_preload)
    wire [AW-1:0] fl_addr;
    wire [BW-1:0] fl_rd;
    wire          pl_we;
    wire [AW-1:0] pl_addr;
    wire [BW-1:0] pl_wdata;
    // port B: the peeked cells
    wire [BW-1:0] rd_b, rd_bn;
    // rop_flush <-> rop_band
    wire        pk_busy, fl_go;
    // rop_preload <-> rop_band
    wire        pst_idle, pl_done, pl_done_ok;
    wire [10:0] pl_done_y0;
    wire        pl_lren;
    wire [28:0] pl_lraddr;

    // the frame's parameters (the target, the depth-stencil image, the band rows, the clear of the pass) are levels,
    // set before the frame's first band starts and held until its last flush: the parts work from this module's
    // registers of them
    (* keep = "true" *) reg [10:0] p_width, p_bpl, p_ds_bpl;
    (* keep = "true" *) reg [3:0]  p_nl;
    (* keep = "true" *) reg [1:0]  p_fmt;
    (* keep = "true" *) reg [28:0] p_color_base, p_ds_base;
    (* keep = "true" *) reg        p_ds_en;
    (* keep = "true" *) reg [51:0] p_clear_c16;
    (* keep = "true" *) reg        p_clear_dither, p_clear_color_en, p_clear_scissor_en, p_clear_depth_en, p_clear_stencil_en;
    (* keep = "true" *) reg [3:0]  p_clear_cmask;
    (* keep = "true" *) reg [23:0] p_clear_depth;
    (* keep = "true" *) reg [7:0]  p_clear_stencil, p_clear_smask;
    (* keep = "true" *) reg signed [CW-1:0] p_clear_sc_x0, p_clear_sc_y0, p_clear_sc_x1, p_clear_sc_y1;
    always @(posedge clk) begin
        p_width <= width; p_bpl <= bursts_per_line; p_ds_bpl <= ds_bpl; p_nl <= nl; p_fmt <= fmt;
        p_color_base <= color_base; p_ds_base <= ds_base; p_ds_en <= ds_en;
        p_clear_c16 <= clear_c16; p_clear_dither <= clear_dither; p_clear_color_en <= clear_color_en;
        p_clear_scissor_en <= clear_scissor_en; p_clear_depth_en <= clear_depth_en; p_clear_stencil_en <= clear_stencil_en;
        p_clear_cmask <= clear_cmask; p_clear_depth <= clear_depth; p_clear_stencil <= clear_stencil; p_clear_smask <= clear_smask;
        p_clear_sc_x0 <= clear_sc_x0; p_clear_sc_y0 <= clear_sc_y0; p_clear_sc_x1 <= clear_sc_x1; p_clear_sc_y1 <= clear_sc_y1;
    end
    // synthesis translate_off
    // while a band is set up, runs or is flushed, the registers hold what the inputs give
    always @(posedge clk) if ((band_busy || band_run || flush_busy) &&
        {p_width, p_bpl, p_ds_bpl, p_nl, p_fmt, p_color_base, p_ds_base, p_ds_en, p_clear_c16, p_clear_dither, p_clear_color_en,
         p_clear_scissor_en, p_clear_depth_en, p_clear_stencil_en, p_clear_cmask, p_clear_depth, p_clear_stencil, p_clear_smask,
         p_clear_sc_x0, p_clear_sc_y0, p_clear_sc_x1, p_clear_sc_y1} !==
        {width, bursts_per_line, ds_bpl, nl, fmt, color_base, ds_base, ds_en, clear_c16, clear_dither, clear_color_en,
         clear_scissor_en, clear_depth_en, clear_stencil_en, clear_cmask, clear_depth, clear_stencil, clear_smask,
         clear_sc_x0, clear_sc_y0, clear_sc_x1, clear_sc_y1})
        $error("b_rop: a frame parameter changed while a band is in work");
    // synthesis translate_on

    rop_banks #(.CELLS(CELLS), .SAMPLES(SAMPLES), .BBUF_BLOCKS(BBUF_BLOCKS)) u_banks (
        .clk, .rbk1, .fbk1, .pbk1,
        .rmw_rd(accept), .rmw_raddr(frag_addr), .rmw_we(v6), .rmw_waddr(s6_addr), .rmw_wdata(pipe_wr_word),
        .su_we, .su_addr, .su_wdata, .rd_a,
        .fl_addr, .fl_rd,
        .pl_we, .pl_addr, .pl_wdata,
        .pk_en, .pk_addr, .rd_b, .rd_bn);

    rop_band #(.CW(CW), .CELLS(CELLS), .SAMPLES(SAMPLES)) u_band (
        .clk, .rst, .width(p_width), .band_y0, .nl(p_nl), .fmt(p_fmt), .color_base(p_color_base), .bursts_per_line(p_bpl),
        .ds_en(p_ds_en), .ds_base(p_ds_base), .ds_bpl(p_ds_bpl),
        .band_start, .band_flush_req, .band_flush_done, .band_busy, .band_run,
        .pf_clear, .pl_rdy, .pl_rdy_y0,
        .clear_c16(p_clear_c16), .clear_dither(p_clear_dither), .clear_cmask(p_clear_cmask), .clear_depth(p_clear_depth),
        .clear_stencil(p_clear_stencil), .clear_color_en(p_clear_color_en), .clear_scissor_en(p_clear_scissor_en),
        .clear_depth_en(p_clear_depth_en), .clear_stencil_en(p_clear_stencil_en), .clear_smask(p_clear_smask),
        .clear_sc_x0(p_clear_sc_x0), .clear_sc_y0(p_clear_sc_y0), .clear_sc_x1(p_clear_sc_x1), .clear_sc_y1(p_clear_sc_y1),
        .lr_en, .lr_addr, .lr_rdy, .lr_rd_valid, .lr_rd_data, .pl_lren, .pl_lraddr,
        .rbk1, .fbk1, .pbk1, .ep_r, .ep_p, .fast, .ld_active, .band_fast, .touched,
        .su_we, .su_addr, .su_wdata,
        .accept, .pipe_empty,
        .pk_busy, .fl_go,
        .pst_idle, .pl_done, .pl_done_ok, .pl_done_y0,
        .dbg_st);

    rop_rmw #(.CW(CW), .CELLS(CELLS), .SAMPLES(SAMPLES)) u_rmw (
        .clk, .rst, .fmt(p_fmt),
        .scissor_en, .sc_x0, .sc_y0, .sc_x1, .sc_y1,
        .stencil_en, .stencil_func, .stencil_func_back, .stencil_ref, .stencil_ref_back,
        .stencil_vmask, .stencil_vmask_back, .stencil_wmask, .stencil_wmask_back,
        .op_sfail, .op_dpfail, .op_dppass, .op_sfail_back, .op_dpfail_back, .op_dppass_back,
        .depth_test_en, .depth_mask, .depth_func,
        .blend_en, .blend_src_factor, .blend_dst_factor, .blend_src_factor_a, .blend_dst_factor_a,
        .blend_op, .blend_op_a, .blend_c16, .blend_ca, .color_mask, .dither_en,
        .clear_c16(p_clear_c16), .clear_dither(p_clear_dither), .clear_depth(p_clear_depth), .clear_stencil(p_clear_stencil),
        .run(band_run), .su_we, .ep_r, .band_y0, .nl(p_nl),
        .frag_valid, .frag_pv, .frag_x, .frag_y, .frag_c16, .frag_sa, .frag_z, .frag_scov, .frag_front, .frag_ready,
        .frag_addr, .frag_addr_n,
        .accept, .rd_a, .v6_o(v6), .s6_addr_o(s6_addr), .pipe_wr_word,
        .pipe_empty, .rmw_idle);

    rop_flush #(.CW(CW), .CELLS(CELLS), .SAMPLES(SAMPLES)) u_flush (
        .clk, .rst, .width(p_width), .band_y0, .nl(p_nl), .fmt(p_fmt), .color_base(p_color_base), .bursts_per_line(p_bpl),
        .ds_en(p_ds_en), .ds_base(p_ds_base), .ds_bpl(p_ds_bpl),
        .clear_c16(p_clear_c16), .clear_dither(p_clear_dither), .clear_depth(p_clear_depth), .clear_stencil(p_clear_stencil),
        .fl_go, .band_fast, .touched, .ep_r,
        .fl_addr, .fl_rd,
        .pk_busy, .flush_busy,
        .w_en, .w_addr, .w_data, .w_mask, .w_wren, .w_wend, .w_rdy, .w_wdf_rdy,
        .dbg_fst);

    rop_preload #(.CW(CW), .CELLS(CELLS), .SAMPLES(SAMPLES)) u_preload (
        .clk, .rst, .width(p_width), .nl(p_nl), .fmt(p_fmt), .color_base(p_color_base), .bursts_per_line(p_bpl),
        .ds_en(p_ds_en), .ds_base(p_ds_base), .ds_bpl(p_ds_bpl),
        .next_ok, .next_y0, .pf_clear,
        .clear_c16(p_clear_c16), .clear_dither(p_clear_dither), .clear_cmask(p_clear_cmask), .clear_depth(p_clear_depth),
        .clear_stencil(p_clear_stencil), .clear_color_en(p_clear_color_en), .clear_scissor_en(p_clear_scissor_en),
        .clear_depth_en(p_clear_depth_en), .clear_stencil_en(p_clear_stencil_en), .clear_smask(p_clear_smask),
        .clear_sc_x0(p_clear_sc_x0), .clear_sc_y0(p_clear_sc_y0), .clear_sc_x1(p_clear_sc_x1), .clear_sc_y1(p_clear_sc_y1),
        .fast, .run(band_run), .band_flush_req, .pl_rdy, .ld_active, .ep_p,
        .pl_lren, .pl_lraddr, .lr_rdy, .lr_rd_valid, .lr_rd_data,
        .pl_we, .pl_addr, .pl_wdata,
        .pst_idle, .pl_done, .pl_done_ok, .pl_done_y0,
        .dbg_pst);

    rop_peek #(.CW(CW), .SAMPLES(SAMPLES)) u_peek (
        .clk, .rst, .pk_en, .pk_next, .pk_x, .pk_y, .pk_z,
        .rd_b, .rd_bn,
        .fast, .ep_r, .ep_p, .pl_rdy, .pl_rdy_y0, .clear_depth(p_clear_depth), .band_y0, .nl(p_nl));
endmodule

// bb_bank — one band-buffer bank: W bits x DEPTH cells as ceil(W/36) slices of 1k x 36 RAMB36 blocks (DEPTH <= 8k).
// True dual port: port A reads every cycle (the old cell when it writes the same address) and writes; port B reads when
// enabled. Read data is registered in the RAM (one cycle after the address), as in rop_banks' inferred arrays; the
// block select is registered alongside, so a bank costs ceil(DEPTH / 1024) x ceil(W / 36) RAMB36 and a small output mux.
module bb_bank #(parameter int W = 72, parameter int AW = 13, parameter int DEPTH = 5120) (
    input  wire          clk,
    input  wire [AW-1:0] a_addr, input wire a_we, input wire [W-1:0] a_wdata, output wire [W-1:0] a_rdata,
    input  wire          b_en, input wire [AW-1:0] b_addr, output wire [W-1:0] b_rdata
);
    localparam int NBLK = (DEPTH + 1023) / 1024;
    localparam int NSL  = (W + 35) / 36;
    localparam int SW   = NSL * 36;
    localparam int BB   = (NBLK > 1) ? $clog2(NBLK) : 1;
    wire [SW-1:0]  a_wd  = SW'(a_wdata);
    wire [AW+10:0] a_ext = {11'd0, a_addr}, b_ext = {11'd0, b_addr};     // so that >> 10 / [9:0] exist for any AW
    wire [BB-1:0]  a_blk = BB'(a_ext >> 10), b_blk = BB'(b_ext >> 10);
    wire [9:0]     a_lo  = a_ext[9:0], b_lo = b_ext[9:0];
    reg  [BB-1:0]  a_blk_q, b_blk_q;
    always @(posedge clk) begin a_blk_q <= a_blk; if (b_en) b_blk_q <= b_blk; end
    wire [SW-1:0] ra [0:NBLK-1], rb [0:NBLK-1];
    genvar k, s;
    generate for (k = 0; k < NBLK; k = k + 1) begin : BLK
        for (s = 0; s < NSL; s = s + 1) begin : SL
            (* ram_style = "block" *) reg [35:0] m [0:1023];
            reg [35:0] qa, qb;
            always @(posedge clk) begin
                if (a_we && a_blk == BB'(k)) m[a_lo] <= a_wd[s*36 +: 36];
                qa <= m[a_lo];
            end
            always @(posedge clk) if (b_en) qb <= m[b_lo];
            assign ra[k][s*36 +: 36] = qa;
            assign rb[k][s*36 +: 36] = qb;
        end
    end endgenerate
    assign a_rdata = W'(ra[a_blk_q]);
    assign b_rdata = W'(rb[b_blk_q]);
endmodule
`default_nettype wire
