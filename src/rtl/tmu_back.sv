// tmu_back — a back half of the texture unit (a part of tmu24): everything a quad passes behind the level of detail,
// at one tap job per cycle. Four parts, each with its own reset register, joined at the pipeline's stage registers:
// tmu_jobs (F4: the level select per pixel and the tap jobs), tmu_taps (T0-T4: the taps' word addresses and weights,
// the level offsets), tmu_burst (the A stage, the job FIFO, the burst buffer, FL0-FL1) and tmu_filter (FL2-FL3, CV,
// the quad's result). The unit has one back half per result writer of its consumer. A back half takes its quads from
// the level-of-detail part's stage f, gets the level table's writes, looks its bursts up through its own port of the
// cache part, and returns its results on its own bus; with several back halves a result leaves only at its turn
// (res_go / res_pop, tmu_order). This module wires the four parts.
`default_nettype none
module tmu_back #(
    parameter int EXP_W = 7,
    parameter int MAN_W = 16,
    parameter bit BM_LUT = 1'b0,              // the burst buffer in LUT RAM (tmu_burst)
    parameter int BE     = 16,                // burst entries (tmu_burst): 16 or 8
    parameter bit RES_Z  = 1'b0,              // res_texels reads zero outside the result's cycle (tmu_filter)
    parameter bit VOL3D  = 1'b0               // 3D textures (tmu_taps: the r axis)
)(
    input  wire        clk, rst,
    input  wire        cache_inval,
    // stage f's quad: f_v = a quad for this back half waits there, f_rdy = it is taken this cycle; its lambdas (the
    // level-of-detail part) and its record (the front part, read at stage f's slot)
    input  wire        f_v,
    output wire        f_rdy,
    input  wire [4*15-1:0] f_lam,
    input  wire [4*44-1:0] f_s, f_t, f_r,
    input  wire [4*3-1:0]  f_face,
    input  wire [4:0]  f_samp,
    input  wire [3:0]  f_lv, f_filt,
    input  wire [1:0]  f_fmt, f_ws, f_wt,
    input  wire [28:0] f_base,
    input  wire [11:0] f_w, f_h,
    input  wire [25:0] f_chain,
    input  wire [7:0]  f_d,
    input  wire [1:0]  f_wr,
    input  wire        f_vol, f_cube, f_inc,
    input  wire [4:0]  f_mk,
    // the level table's offsets, written by the front part: entry {sampler, level}
    input  wire        lt_we,
    input  wire [8:0]  lt_wa,
    input  wire [25:0] lt_wd,
    // the cache part: a lookup per missing burst (valid / ready), the data back in lookup order (lu_done, a strobe)
    output wire        lu_valid,
    output wire [25:0] lu_burst,
    output wire [17:0] lu_next,              // the DDR bank and row (burst[24:7]) of the lookup queued behind that one,
    output wire        lu_more,              // and whether there is one
    input  wire        lu_ready, lu_done,
    input  wire [255:0] lu_data,
    // results in request order across back halves (tmu_order): res_go a level, res_pop a strobe
    input  wire        res_go,
    output wire        res_pop,
    output wire        res_valid,
    output wire [16*(1+EXP_W+MAN_W)-1:0] res_texels, // pixel p, component c (R G B A) at [(p*4+c)*W +: W]
    // counters and profile events: a tap job is taken; the A stage's head job cannot go on; the filter's head job
    // waits for its bursts' data; a part holds work {filter, burst, taps, jobs}
    output wire        t_take, a_stall, fl_wait,
    output wire [3:0]  busy
);
    // jobs -> taps: the job offered; burst -> taps / jobs: the T4 -> A FIFO has room
    wire        t_en;
    wire        j_v; wire signed [43:0] j_s, j_t, j_r; wire [11:0] j_w, j_h; wire [7:0] j_d; wire [1:0] j_ws, j_wt, j_wr;
    wire [3:0]  j_lvl; wire j_lin; wire [8:0] j_lw; wire j_first, j_last; wire [1:0] j_p; wire j_plast, j_cl, j_inc;
    wire [4:0]  j_samp; wire [28:0] j_base; wire [25:0] j_chain; wire [2:0] j_face; wire [1:0] j_fmt; wire j_zl, j_z;
    // taps -> burst: T4's job
    wire        t4_v; wire [4*29-1:0] t4_words; wire [3:0] t4_half; wire [41:0] t4_fr; wire [1:0] t4_p, t4_fmt;
    wire        t4_first, t4_last, t4_lastpix, t4_inc, t4_cl;
    // burst -> filter: FL1's texels and weights
    wire        fl1_v; wire [4*32-1:0] fl1_cs; wire [4*25-1:0] fl1_ws; wire [1:0] fl1_p, fl1_fmt;
    wire        fl1_first, fl1_last, fl1_lastpix, fl1_inc;
    wire        busy_j, busy_t, busy_b, busy_c;

    tmu_jobs U_JOBS (
        .clk, .rst, .f_v, .f_rdy, .f_lam,
        .f_s, .f_t, .f_r, .f_face, .f_samp, .f_lv, .f_filt, .f_fmt, .f_ws, .f_wt, .f_base, .f_w, .f_h, .f_chain, .f_d,
        .f_wr, .f_vol, .f_cube, .f_inc, .f_mk,
        .t_en, .t_take,
        .j_v, .j_s, .j_t, .j_r, .j_w, .j_h, .j_d, .j_ws, .j_wt, .j_wr, .j_lvl, .j_lin, .j_lw, .j_first, .j_last, .j_p,
        .j_plast, .j_cl, .j_inc, .j_samp, .j_base, .j_chain, .j_face, .j_fmt, .j_zl, .j_z, .busy(busy_j));
    tmu_taps #(.VOL3D(VOL3D)) U_TAPS (
        .clk, .rst, .t_en, .lt_we, .lt_wa, .lt_wd,
        .j_v, .j_s, .j_t, .j_r, .j_w, .j_h, .j_d, .j_ws, .j_wt, .j_wr, .j_lvl, .j_lin, .j_lw, .j_first, .j_last, .j_p,
        .j_plast, .j_cl, .j_inc, .j_samp, .j_base, .j_chain, .j_face, .j_fmt, .j_zl, .j_z,
        .t4_v, .t4_words, .t4_half, .t4_fr, .t4_p, .t4_fmt, .t4_first, .t4_last, .t4_lastpix, .t4_inc, .t4_cl, .busy(busy_t));
    tmu_burst #(.BM_LUT(BM_LUT), .BE(BE)) U_BURST (
        .clk, .rst, .cache_inval, .t_en,
        .t4_v, .t4_words, .t4_half, .t4_fr, .t4_p, .t4_fmt, .t4_first, .t4_last, .t4_lastpix, .t4_inc, .t4_cl,
        .lu_valid, .lu_burst, .lu_next, .lu_more, .lu_ready, .lu_done, .lu_data, .res_go, .res_pop,
        .fl1_v, .fl1_cs, .fl1_ws, .fl1_p, .fl1_fmt, .fl1_first, .fl1_last, .fl1_lastpix, .fl1_inc,
        .a_stall, .fl_wait, .busy(busy_b));
    tmu_filter #(.EXP_W(EXP_W), .MAN_W(MAN_W), .RES_Z(RES_Z)) U_FILT (
        .clk, .rst, .fl1_v, .fl1_cs, .fl1_ws, .fl1_p, .fl1_fmt, .fl1_first, .fl1_last, .fl1_lastpix, .fl1_inc,
        .res_valid, .res_texels, .busy(busy_c));
    assign busy = {busy_c, busy_b, busy_t, busy_j};
endmodule
`default_nettype wire
