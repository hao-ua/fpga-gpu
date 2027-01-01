// tmu24 — pipelined ES 2.0 texture unit. One request = a 2x2 quad; returns 4 RGBA
// texels as floats of the shader format (EXP_W / MAN_W: FP24 on board B, FP16 on the single-board path).
// Bit-exact model: tools/tmu_ref.py (it also checks every result against the exact ES 2.0 value: <= 0.5 ULP).
//   * 2D (s, t) and cube maps (x, y, z; major axis per ES 2.0 table 3.11, faces +X -X +Y -Y +Z -Z stored one after
//     the other, each a full mip chain); LOD = log2(rho) (+ bias = coord.w, req_mode 1) or explicit (coord.w, mode
//     2); rho = max(|du/dx|, |du/dy|, |dv/dx|, |dv/dy|) from the quad; cube differences in pixel 0's face.
//   * magnification c rule, NEAREST / LINEAR within a level, *_MIPMAP_NEAREST d = ceil(lambda + 1/2) - 1,
//     *_MIPMAP_LINEAR blending two levels (trilinear); REPEAT / CLAMP_TO_EDGE / MIRRORED_REPEAT for any size and any
//     sign of the coordinate; RGBA8, RGBA4444, RGBA5551, RGB565 with components c / (2^n - 1) exactly; filtered sums
//     exact integers, converted once (no 8-bit truncation); incomplete texture (descriptor flag) -> (0, 0, 0, 1).
//   * beyond ES 2.0, 3D textures (OES_texture_3D, s, t, r = x, y, z; desc_vol, depth 1..255, w, h <= 256, the depth halves
//     with the level, slices one after the other in each level): rho also takes |dw/dx|, |dw/dy|; LINEAR = two 4-tap jobs
//     per level, one per slice, in the accumulation trilinear uses, slice k0 taking (lw (256 - c) + 128) >> 8 of the level
//     weight lw and k1 the rest (exact with one level; 3D LINEAR_MIPMAP_LINEAR rounds the product to 1/256, so
//     the filter and the conversion keep their widths). A 3D LINEAR quad = 8 jobs, with two levels 16.
//   Pipeline (several quads in flight; in-order results):
//     request queue (16) -> F1 descriptor + per-{bank, sampler} level table (offsets of the 12 levels of a texture
//     <= 2048, computed once per descriptor change) -> F2 coordinates (2D: fixed point Q.24; cube: face + ops into ONE
//     pipelined reciprocal (cube_rcp), 4 + projections per quad, results stored per wait-FIFO slot) -> wait FIFO -> F3 LOD
//     (4 differences, log2) -> F4 per-pixel lambda + level select, one JOB per pixel and level -> T1-T4 taps
//     (wrap, indices, weights, word addresses) -> A burst buffer (BB_E entries per back half:
//     reuse, else allocate + one cache lookup per cycle) -> job FIFO -> FL filter (burst-buffer read, 4 taps x 4 channels, integer
//     weighted sums, two levels accumulate) -> CV float conversion (P / ((2^n - 1) 2^24), RNE) -> output.
//   Throughput (cache hits): one job per cycle and back half -> a bilinear quad every ~4 cycles, a trilinear one
//   every ~8; with two back halves (NB 2) twice that, as long as the quads' writer classes alternate.
//   Sample mask (req_mask): F4 emits jobs for the mask's pixels only; the
//   others return zeros (the output buffer is cleared with each result). F2 / F3 still take all the quad's coordinates,
//   so the level of detail — and with it every sampled texel — is what it is with all four sampled. A quad's last job
//   leaves the job FIFO at least 4 cycles after the previous one of the same req_cls (the consumer's result writer).
//   Structure: parts with a reset register each, joined at the pipeline's stage registers and at the wait FIFO's and
//   the level table's memories. One of each: tmu_front (request queue, level table, F1, F2, the wait FIFO's slots,
//   the cube divider), tmu_lod (F3), tmu_cache (the texture cache, the DDR port). NB back halves (tmu_back: tmu_jobs
//   F4, tmu_taps T0-T4 and the level offsets, tmu_burst the A stage, the job FIFO, the burst buffer and FL0-FL1,
//   tmu_filter FL2-FL3, CV and the result), each at one job per cycle. With NB 2 a quad goes to the back half of its
//   req_cls — the consumer's two result writers each get a pipeline of their own — the back halves share the cache
//   through a lookup port each, and tmu_order lets the results leave in request order. This module wires the parts
//   and keeps the unit's counters.
// Descriptor: desc_* is read combinationally for desc_idx (the request F1 takes); filt = {mag, mip[1:0], min}
// (mip 0 none, 1 nearest, 2 linear); wrap 0 REPEAT, 1 CLAMP_TO_EDGE, 2 MIRRORED_REPEAT; fmt 0 RGBA8, 1 RGBA4444,
// 2 RGBA5551, 3 RGB565; base and offsets in 32-bit words; 16-bit texels two per word (low half first). desc_w and desc_h
// are at least 1 unless desc_incomplete is set (the descriptors' owner sees to it); with it no other field matters.
`default_nettype none
module tmu24 #(
    parameter int EXP_W = 7,
    parameter int MAN_W = 16,
    parameter bit F2_DUAL = 1'b1,             // F2 converts two pixels per cycle (≈ +0.6 k LUT); 0 = one
    parameter bit VOL3D   = 1'b0,             // 3D textures (OES_texture_3D) in hardware: 0 = the volume path is constant-folded away
                                              // (desc_vol / desc_depth read as 0 / 1, every sampler is 2D or cube; ≈ 0.5 k LUT and
                                              // 2 DSP less); the host's g2r_has_3d probe then fails its volume CREATE_IMAGE and takes
                                              // the program paths
    parameter int TC_SETS = 512,              // the texture cache: sets of 4 x 32-byte lines (512 = 64 KB;
    parameter bit TC_HASH = 1'b0,             // 256 = 32 KB), XOR-hashed set index (tex_cache HASH), next-burst
    parameter bit TC_PF   = 1'b1,             // prefetch with merging onto in-flight fills
    parameter int NB      = 1,                // back halves: 1, or 2 = one per result writer of the consumer (req_cls):
                                              // two tap jobs per cycle. F2 then converts two pixels per cycle whatever
                                              // F2_DUAL says, and F3 keeps five quads in flight instead of three
    parameter bit BB_LUT  = (NB > 1),         // the burst buffers of the back halves after the first in LUT RAM (≈ 0.7 k
                                              // LUT each) instead of 16 RAMB36 each; the first one's is in block RAM
    parameter int BB_E    = 16,               // burst entries per back half: 16, or 8 (about 1 k LUT less per back half;
                                              // fewer bursts are found again, so more cache lookups)
    parameter bit TC_DM   = (NB > 1),         // the cache merges a lookup onto the same burst's fetch in flight (two
                                              // back halves ask for the same bursts a few cycles apart)
    parameter int TC_DMN  = 8,                // ... noting that many fetches at a time (16 = every fetch in flight)
    parameter bit TC_B2B  = 1'b0,             // the cache's DDR read commands back to back (0: a cycle between two)
    parameter bit TC_MIX  = 1'b1,             // the cache's set index mixed with tag bits: equal textures a multiple
                                              // of 256 KB apart do not share their sets
    parameter int TC_RUN  = (NB > 1) ? 8 : 1, // two back halves both asking the cache: one goes first for up to that
    parameter bit TC_ROW  = (NB > 1)          // many lookups in a row (1 = they alternate) — with TC_ROW the one whose
                                              // lookup stays in the open row of its DDR bank: the reads of a row go
                                              // out together, where alternating would reopen a row for every read
)(
    input  wire        clk, rst,
    input  wire        cache_inval,          // pulse: texture data changed (render-to-texture / upload) — when idle
    input  wire        req_valid,
    output wire        req_ready,
    input  wire [4:0]  req_sampler,         // descriptor index (board B: {draw-state bank, sampler[3:0]})
    input  wire [1:0]  req_mode,             // 0 implicit LOD, 1 bias = .w, 2 explicit LOD = .w
    input  wire [8*(1+EXP_W+MAN_W)-1:0] req_uv,   // pixel p: x at [p*2W +: W], y at [p*2W+W +: W]
    input  wire [8*(1+EXP_W+MAN_W)-1:0] req_zw,   // pixel p: z at [p*2W +: W], w at [p*2W+W +: W]
    // the pixels of the quad to SAMPLE: a pixel outside the mask gets no tap
    // job and returns zeros; the level of detail still comes from all the quad's coordinates, so the sampled pixels'
    // texels do not depend on the mask. 0 reads as pixel 0 alone. All ones = every pixel.
    input  wire [3:0]  req_mask = 4'hF,
    // the consumer's result writer for this quad (shader_core_fs2 TEXW2: two writers, a result takes 4 cycles of its
    // writer): results of the same class leave at least 4 cycles apart, results of different classes as they come
    input  wire        req_cls = 1'b0,
    output wire [4:0]  desc_idx,
    input  wire [28:0] desc_base,
    input  wire [11:0] desc_w, desc_h,
    input  wire [1:0]  desc_fmt,
    input  wire [3:0]  desc_levels,
    input  wire [3:0]  desc_filt,
    input  wire [1:0]  desc_wrap_s, desc_wrap_t,
    input  wire        desc_cube, desc_incomplete,
    input  wire        desc_vol,                 // 3D texture
    input  wire [7:0]  desc_depth,               // its depth; 0 reads as 1 (an unused sampler), 1 unless desc_vol
    input  wire [1:0]  desc_wrap_r,
    output wire        res_valid,
    output wire [16*(1+EXP_W+MAN_W)-1:0] res_texels, // pixel p, component c (R G B A) at [(p*4+c)*W +: W]
    output wire        tmu_en,
    output wire [28:0] tmu_addr,
    input  wire        tmu_rdy,
    input  wire        tmu_rd_valid,
    input  wire [255:0] tmu_rd_data,
    // cumulative counters for the STATUS words: tap jobs, cycles the A stage's head
    // job could not go on (bursts missing / the job FIFO full), the cache's hits and misses; reset with rst only
    output wire [31:0] st_jobs, st_astall,
    output wire [31:0] st_hits, st_misses,
    // profile events: {the filter's head job waits for its bursts' data, the unit holds work}
    output wire [1:0]  st_ev
);
    // ================================================================ the parts (every part has its own reset register)
    localparam int W = 1 + EXP_W + MAN_W;
    // front <-> level of detail: the wait FIFO's head and the two slots the F3 stages read
    wire        f3_in, f3_pop, f4_free; wire [3:0] wr, e_slot, f_slot;
    wire [4*44-1:0] hd_ls, hd_lt; wire [3*44-1:0] hd_r; wire [11:0] hd_w, hd_h; wire hd_cube; wire [7:0] hd_d; wire hd_vol;
    wire [4*15-1:0] e_q8; wire [1:0] e_m;
    // stage f's quad: its record (the front part, read at stage f's slot), its lambdas (the level of detail)
    wire [4*44-1:0] f_s, f_t, f_r; wire [4*3-1:0] f_face; wire [4:0] f_samp; wire [3:0] f_lv, f_filt;
    wire [1:0] f_fmt, f_ws, f_wt; wire [28:0] f_base; wire [11:0] f_w, f_h; wire [25:0] f_chain; wire [7:0] f_d;
    wire [1:0] f_wr; wire f_vol, f_cube, f_inc; wire [4:0] f_mk;
    wire        f_v; wire [4*15-1:0] f_lam;
    // front -> the back halves' tap parts: the level offsets
    wire        lt_we; wire [8:0] lt_wa; wire [25:0] lt_wd;
    // the back halves: stage f's quad goes to the one of its writer class (f_mk[4]), when that one's F4 takes a quad;
    // each has its lookup port of the cache part, its turn and its result bus
    wire        f_cls = (NB > 1) & f_mk[4];
    wire [NB-1:0] bf_rdy, lu_valid, lu_more, lu_ready, lu_done, res_go, res_pop, rv, t_take, a_stall, fl_wait;
    wire [NB*26-1:0] lu_burst; wire [NB*18-1:0] lu_next; wire [255:0] lu_data; wire [16*W-1:0] rt [0:NB-1]; wire [4*NB-1:0] busy_b;
    wire        f_take = bf_rdy[f_cls];
    wire        busy_f, busy_l;

    tmu_front #(.EXP_W(EXP_W), .MAN_W(MAN_W), .F2_DUAL(F2_DUAL | (NB > 1)), .VOL3D(VOL3D)) U_FRONT (
        .clk, .rst, .req_valid, .req_ready, .req_sampler, .req_mode, .req_uv, .req_zw, .req_mask, .req_cls,
        .desc_idx, .desc_base, .desc_w, .desc_h, .desc_fmt, .desc_levels, .desc_filt, .desc_wrap_s, .desc_wrap_t,
        .desc_cube, .desc_incomplete, .desc_vol, .desc_depth, .desc_wrap_r,
        .lt_we, .lt_wa, .lt_wd,
        .f3_in, .wr, .f3_pop, .f4_free, .e_slot, .f_slot,
        .hd_ls, .hd_lt, .hd_r, .hd_w, .hd_h, .hd_cube, .hd_d, .hd_vol, .e_q8, .e_m,
        .f_s, .f_t, .f_r, .f_face, .f_samp, .f_lv, .f_filt, .f_fmt, .f_ws, .f_wt, .f_base, .f_w, .f_h, .f_chain, .f_d,
        .f_wr, .f_vol, .f_cube, .f_inc, .f_mk, .busy(busy_f));
    tmu_lod #(.EXP_W(EXP_W), .MAN_W(MAN_W), .TOK((NB > 1) ? 5 : 3)) U_LOD (
        .clk, .rst, .f3_in, .wr, .f3_pop, .f4_free, .e_slot, .f_slot,
        .hd_ls, .hd_lt, .hd_r, .hd_w, .hd_h, .hd_cube, .hd_d, .hd_vol, .e_q8, .e_m,
        .f_v, .f_lam, .f_take, .busy(busy_l));
    genvar gb;
    generate for (gb = 0; gb < NB; gb++) begin : BH
        tmu_back #(.EXP_W(EXP_W), .MAN_W(MAN_W), .BM_LUT(BB_LUT && gb != 0), .BE(BB_E), .RES_Z(NB > 1), .VOL3D(VOL3D)) u_bh (
            .clk, .rst, .cache_inval,
            .f_v(f_v & (f_cls == 1'(gb))), .f_rdy(bf_rdy[gb]), .f_lam,
            .f_s, .f_t, .f_r, .f_face, .f_samp, .f_lv, .f_filt, .f_fmt, .f_ws, .f_wt, .f_base, .f_w, .f_h, .f_chain,
            .f_d, .f_wr, .f_vol, .f_cube, .f_inc, .f_mk,
            .lt_we, .lt_wa, .lt_wd,
            .lu_valid(lu_valid[gb]), .lu_burst(lu_burst[gb*26 +: 26]), .lu_next(lu_next[gb*18 +: 18]), .lu_more(lu_more[gb]),
            .lu_ready(lu_ready[gb]),
            .lu_done(lu_done[gb]), .lu_data,
            .res_go(res_go[gb]), .res_pop(res_pop[gb]), .res_valid(rv[gb]), .res_texels(rt[gb]),
            .t_take(t_take[gb]), .a_stall(a_stall[gb]), .fl_wait(fl_wait[gb]), .busy(busy_b[gb*4 +: 4]));
    end endgenerate
    tmu_cache #(.NB(NB), .TC_SETS(TC_SETS), .TC_HASH(TC_HASH), .TC_PF(TC_PF), .TC_DM(TC_DM), .TC_MIX(TC_MIX), .TC_DMN(TC_DMN),
                .TC_B2B(TC_B2B), .RUN(TC_RUN), .ROW(TC_ROW)) U_CACHE (
        .clk, .rst, .cache_inval, .lu_valid, .lu_burst, .lu_next, .lu_more, .lu_ready, .lu_done, .lu_data,
        .tmu_en, .tmu_addr, .tmu_rdy, .tmu_rd_valid, .tmu_rd_data, .st_hits, .st_misses);
    // the results: the one back half's, or both back halves' in request order (a bus reads zero outside its result's
    // cycle, and no two results share a cycle)
    generate if (NB > 1) begin : ORD
        tmu_order #(.NB(NB)) U_ORDER (.clk, .rst, .push(f4_free), .cls(f_cls), .pop(res_pop), .go(res_go));
        assign res_texels = rt[0] | rt[1];
    end else begin : ONE
        assign res_go = 1'b1;
        assign res_texels = rt[0];
    end endgenerate
    assign res_valid = |rv;

    // counters, profile events
    tmu_stat #(.NB(NB), .NP(4*NB + 2)) U_STAT (
        .clk, .rst, .t_take, .a_stall, .fl_wait, .busy({busy_b, busy_l, busy_f}),
        .st_jobs, .st_astall, .st_ev);
    // synthesis translate_off
    initial if (NB != 1 && NB != 2) $fatal(1, "tmu24: one or two back halves");
    // synthesis translate_on
endmodule
`default_nettype wire
