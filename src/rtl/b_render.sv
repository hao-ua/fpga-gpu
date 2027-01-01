// b_render — board B's render engine: after `go` (FLUSH) it consumes one frame of the render
// stream and draws it into the render-target image: quad_setup -> early depth -> fragment shader (the scalar
// core shader_core_fs2: warps of FS_NL / 4 quads, FP24, LDV interpolation) <-> tmu24 -> b_rop, in stream
// order; `done` once the frame's FRAME_END is written.
// This module is a frame: it only wires its parts, each a block of its own with its ports, its reset register and
// its own state:
//   br_seq      the item sequencer: parses the render stream's items (QUAD, TRI, TRISEL, BAND, FRAME_END; their
//               formats are in its header), loads a draw's uniforms and program, makes triangles current
//   br_fetch    the DDR burst fetch engine of the buckets, uniforms and programs
//   br_dstate   the two draw-state banks, the sampler table, early-depth eligibility per bank
//   br_tscan    the program scan that allows uncovered pixels to go unsampled (TEX_SKIP)
//   br_band     the band queue and band manager, the bands' cell-address tables, the band preloaded in advance
//   br_live     the in-flight accounting per bank, band slot, triangle slot, quad_setup slot
//   br_early    QUAD items -> edge values -> the early queue (conservative depth rejection) -> the pixel issuer
//   quad_setup  the per-pixel set-up: depth, 1 / w, the weights, gl_FragCoord
//   br_collect  4 pixel results -> one quad FIFO entry
//   br_peek     the ROP's depth-peek port, shared by the launch and the early queue
//   br_launch   the quad FIFO, the exact early-depth test, the forming and start of the core's warps
//   shader_core_fs2 / tmu24   the fragment core and the texture unit
//   br_backend  finished warps -> fragments (channel units, depth, scissor) at the ROP's input, in launch order
//   b_rop       the band buffer: depth / stencil / blend, band load and flush
//   br_perf     the cycle counters
// Quad path: a QUAD is collected (counted in flight at once, so its triangle's slots are not reused under it), waits
// in the early queue for its depth bounds and a peek, its 4 pixels go through quad_setup when the quad FIFO behind it
// has room, the collector joins each quad's 4 results, the launch runs the exact early depth test (only where a stale
// stored depth can only make the test pass more) and adds the quad to the warp being formed; finished warps leave in
// launch order through the core's output latch; the back end reads each quad's colour and depth rows from the core's
// output store and each covered, kept pixel goes to b_rop.
// The frame's render target (FLUSH): format rt_fmt, depth attachment of 24 or 16 bits (depth16), an optional D24S8
// depth-stencil image (ds_*) that the bands load and flush; the clear flags per buffer.
`default_nettype none
module b_render import br_pkg::*; #(
    parameter int NLINES  = 4,                     // band rows at the widest target (the band buffer's depth: MAXW/2 x NLINES cells)
    parameter int NLMAX   = 8,                     // band rows for targets up to BAND8_MAXW wide (the same cells)
    parameter int BAND8_MAXW = 1024,
    parameter int CELLS   = 4096,                  // the band buffer's cells per bank (b_rop): >= MAXW/2 x NLINES and NLMAX x BAND8_MAXW/2
    parameter int MAXW    = 2048,
    parameter int NTS     = 16,                    // fragment-core triangle slots: the triangle visits with quads alive between the
                                                   // early queue and the ROP (with 8 the sequencer often waits for a
                                                   // slot; the store's block RAM is the same)
    parameter int FS_NL    = 16,                   // the fragment core's lanes per warp (shader_core_fs2 NL: 4, 8, 16 or 32 = that
                                                   // many four-lane modules x 4; a warp is FS_NL / 4 quads)
    parameter int FS_NSFU  = -1,                   // the fragment core's quarter-rate units per kind (shader_core_fs2 NSFU, NSC,
    parameter int FS_NSC   = -1,                   // NCVT, NINT: -1 = one per lane module, 0 = none where the compiler lowers
    parameter int FS_NCVT  = -1,                   // the kind's operations)
    parameter int FS_NINT  = -1,
    parameter bit FS_INT_DIV = 1'b1,               // the fragment core's integer divider (shader_core_fs2 INT_DIV)
    parameter int FS_NWARP = 4,                    // shader_core_fs2 warps in flight
    parameter int FS_TEXQ  = 8,                    // TEX instructions live at once (with tmu24's 16-deep request queue four warps
                                                   // x two samples live; with 2 the 4-sample full-screen pass is TEX-latency-bound:
                                                   // 46 cycles per quad against an issue ideal of 25)
    parameter [28:0] DS_BASE  = 29'h0200_0000,
    parameter bit    VOL3D    = 1'b0,              // tmu24's 3D texture path (see there); off = constant-folded away
    parameter bit    F2_DUAL  = 1'b1,              // tmu24's F2 at two pixels per cycle (0 = the −0.6 k LUT fallback)
    parameter bit    TC_PF    = 1'b1,              // tmu24's texture-cache prefetch (0 = the 64 KB cache alone)
    parameter int    TMU_NB   = 1,                 // tmu24's back halves (NB): 2 = one per texture-result writer of the fragment
                                                   // core (needs TEX_W2), two tap jobs per cycle
    parameter bit    TEX_SKIP = 1'b1,              // uncovered pixels of a quad are not sampled when the program cannot tell
                                                   // (the program scan below, tmu24's req_mask);
                                                   // 0 = every pixel of every quad sampled
    parameter bit    TEX_W2   = 1'b1,              // the fragment core's two texture-result writers (with TEX_SKIP: quads of fewer
                                                   // than 4 samples return faster than the one writer's 4 cycles); 0 = one
    parameter bit    FS_STO2  = 1'b1,              // the fragment core's colour store in 2 micro-ops (x y, z w) instead of 4
                                                   // (the back end's two row reads are the store's even / odd halves)
    // the next three stay 0 on the boards (FS_LDV 2's second multiplier and adder cost ≈ 4.4 k LUT; the profile counters
    // are for measuring builds and cost timing). Each one is bit-identical in what it computes.
    parameter bit    PROF     = 1'b0,              // the cumulative profile counters (hwprof): where the frame's cycles go;
                                                   // 0 = the 24 words read 0 (the JTAG frame keeps its 48 words)
    parameter bit    FS_ADD_DSP = 1'b0,            // the fragment core's lane adders align on a DSP48 each (≈ 0.5 k LUT
                                                   // less for 32 DSP with FS_LDV 2, and a shorter adder path)
    parameter int    FS_LDV   = 0,                 // the fragment core's varying load (shader_core_fs2 LDV_MODE): 0 two issued
                                                   // micro-ops per component, 1 one + the second step by
                                                   // itself in the same lanes, 2 one + a second multiplier and adder per lane
    // FS_TEX2, L_FAST and BE_NOZ below are off (≈ 1.1 k LUT together for little speed);
    // the core's TEX write ordering (hzr) does not depend on them
    parameter int    FS_QRINF = 8,                 // the fragment core's quarter-rate micro-ops in flight per class (shader_core_fs2
                                                   // QR_INF; 8: a SIN / COS-heavy loop is limited by the shared feeder, not its class)
    parameter bit    FS_ADD3  = 1'b1,              // the fragment core's lane adders in 3 stages (shader_core_fs2 ADD3: the
                                                   // multiply-add 6 instead of 8; a DSP48 per lane)
    parameter bit    FS_QRSHORT = 1'b0,            // 1: the fragment core's SFU path 13 and SIN / COS 9 stages from the feed
                                                   // instead of 15 and 12 (shader_core_fs2 QR_SHORT; off on the boards)
    parameter int    FS_WRLATE = 1,                // the fragment core's one-cycle results take the multiply-add's write cycle
                                                   // when their own is reserved (shader_core_fs2 WR_LATE: 0 off, 1 the 1-cycle
                                                   // path, 2 the compares too)
    parameter bit    FS_XSFU  = 1'b1,             // the fragment core's SQRT / RCPM / RSQM: the SFU's result times an operand, one
                                                   // micro-op (shader_core_fs2 XSFU)
    parameter bit    FS_XCLAMP = 1'b0,             // the fragment core's CLAMP: MIN(MAX(x, lo), hi) in one micro-op (XCLAMP); off
                                                   // on the boards (+1 664 LUT for one micro-op per clamp)
    parameter bit    FS_TEX2  = 1'b0,              // the fragment core's TEX coordinates two per micro-op (a 2D lookup: 1 instead of 2)
    parameter bit    L_FAST   = 1'b0,              // launch: a full warp starts with its last quad's last row and the next warp's
                                                   // first row follows after ONE idle cycle; 0 = L_GO + two idle cycles
    parameter bit    BE_NOZ   = 1'b0,              // back end: a warp whose program writes no gl_FragDepth is read in 2 cycles per
                                                   // quad (no depth row) instead of 3
    parameter bit    FS_PRE   = 1'b0,              // the fragment core fetches a warp's program from its first quad on.
                                                   // OFF: it costs 5 idle issue cycles per warp on
                                                   // programs with one-cycle operations beside multiply-add chains and gains
                                                   // little elsewhere. With 0, fs_pre is constant and the core's
                                                   // fetch-ahead logic (pf) is removed by synthesis.
    parameter bit    RD_OWN   = 1'b0               // rd_data carries one copy of the read data per read master (mem_arb
                                                   // RD_OWN): [0] the band load's, [1] the texture unit's, [2] the fetch's
)(
    input  wire        clk, rst,
    // render stream (render buffer of link_b_port): the head beat and the one after it (TRI items are parsed
    // two beats per cycle); rs_ready takes the head, rs_take2 both
    input  wire        rs_valid, rs_valid2,
    input  wire [63:0] rs_data, rs_data2,
    output wire        rs_ready, rs_take2,
    // frame (command processor, FLUSH): render target and clear of the pass
    input  wire        go,
    input  wire        discard,                  // with go: the FLUSH was rejected — consume its frame to FRAME_END, render nothing
    input  wire        abort,                    // A gave the frame up (credit SYNC): leave the frame as if FRAME_END came
    input  wire [28:0] rt_base,                  // word address
    input  wire [10:0] rt_bpl,                   // pitch / 32 bytes
    input  wire [10:0] rt_width,
    input  wire [11:0] rt_height,                // the target's height (the FLUSH's image): where the band preload stops
    input  wire [1:0]  rt_fmt,                   // 0 RGBA8, 1 RGBA4444, 2 RGBA5551, 3 RGB565 (tmu24 codes)
    input  wire        depth16,                  // DEPTH_COMPONENT16 attachment (else 24 bits)
    input  wire        ds_en,                    // depth-stencil image attached (D24S8: persistence across FLUSHes)
    input  wire [28:0] ds_base,
    input  wire [10:0] ds_bpl,
    input  wire [51:0] clear_c16,                // clear colour in the target's channel units
    input  wire        clear_dither, clear_color_en, clear_sc_en,
    input  wire [3:0]  clear_cmask,
    input  wire [12:0] clear_x0, clear_y0, clear_x1, clear_y1,
    input  wire [23:0] clear_depth,              // in the depth attachment's units
    input  wire [7:0]  clear_stencil,
    input  wire        clear_depth_en, clear_stencil_en,
    input  wire [7:0]  clear_smask,
    output wire        done,
    output wire        busy,
    // DDR read master: buckets, uniforms, programs (rd_data is the arbiter's read data: the shared one, or with
    // RD_OWN the three masters' own copies)
    output wire        r_en, output wire [28:0] r_addr, input wire r_rdy, r_valid,
    input  wire [(RD_OWN ? 3 : 1)*256-1:0] rd_data,
    // DDR read masters: textures, band load
    output wire        t_en, output wire [28:0] t_addr, input wire t_rdy, t_valid,
    output wire        l_en, output wire [28:0] l_addr, input wire l_rdy, l_valid,
    // DDR write master: band flush
    output wire        fw_req, output wire fw_en, output wire [28:0] fw_addr, output wire [255:0] fw_data,
    output wire [31:0] fw_mask, output wire fw_wren, fw_wend, input wire fw_rdy, fw_wdf_rdy,
    // status
    output wire [31:0] c_quads, c_tris, c_ezrej, c_frames, c_errs,
    output wire [31:0] c_ezrej1,                 // quads the early queue rejected (dropped ahead of quad_setup)
    output wire        err_stack,                // a fragment-program stack violation since reset (sticky, the core's)
    output wire [255:0] perf,                    // the last frame's cycle counters (latched with done)
    output wire [63:0]  perf_dc,                 // ... of its draw changes: {draw states loaded, cycles of the wait for the bank}
    output wire [31:0]  st_tjobs, st_tast, st_thit, st_tmiss,   // the texture unit's cumulative counters
    // 24 cumulative 32-bit counters since reset (word k at [k*32 +: 32]), counted while a frame is in progress (PROF):
    //  0 cycles          1 flush busy       2 band change       3 draw change       4 FS busy      5 band set-up
    //  6 stream empty    7 ROP stall        (0..7 as perf, summed over the frames)
    //  8 cycles with an issue               9 sum of warps waiting with a texture lookup outstanding
    // 10 sum of warps whose head micro-op is not loaded (program fetch)       11 sum of warps waiting otherwise
    // 12 sum of busy warps                 13 sum of live TEXes                14 warps launched
    // 15 pixel-issuer cycles (4 per quad through quad_setup)                   16 a QUAD waits for room in the early queue
    // 17 a quad that passed waits for a warp slot                              18 the texture unit holds work
    // 19 the texture filter's head waits for data                              20 texture requests (quads)
    // 21 sum of quads inside the texture unit (request .. result; / word 20 = the round trip)
    // 22 texture DDR reads                 23 sum of texture DDR reads outstanding (/ word 22 = cycles per read)
    output wire [24*32-1:0] hwprof,
    output wire        frame_err                 // the last frame hit a stack violation (its quads were killed; with done)
);
    localparam int TSW = $clog2(NTS);
    localparam int FQ = FS_NL / 4, LQB = (FQ > 1) ? $clog2(FQ) : 1;   // quads a fragment warp; a quad index's width
    localparam int QSW = (FS_NL > 16) ? 3 : 2;                      // ... at the fragment core's ports
    localparam int RB_AW = $clog2(CELLS);
    localparam int MQW = 2 + 1 + 96 + TSW + 4 + 12 + 12, MWW = $clog2(FS_NWARP + 1);
    // QFD 16: quad_setup + the quad FIFO may hold 16 quads, so its 45-cycle latency does not cap the quad path at
    // about 6 cycles per quad; EQD: the early queue's depth
    localparam int QFD = 16, EQD = 16;

    // ---------------------------------------------------------------- reset: every br_* part and the ROP's parts register
    // it themselves; quad_setup, the core and the texture unit get it through one relay stage (they add their own)
    wire        rst_q;
    rst_relay u_rst (.clk, .rst, .rst_q);

    // ---------------------------------------------------------------- the frame's parameters
    // Levels of the command processor, set at least two cycles before `go` and held until the frame is done. The parts
    // here work from this module's registers of them; the ROP keeps registers of its own.
    (* keep = "true" *) reg [10:0] f_width;
    (* keep = "true" *) reg [11:0] f_height;
    (* keep = "true" *) reg [1:0]  f_fmt;
    (* keep = "true" *) reg        f_depth16, f_ds_en, f_clear_color_en, f_clear_sc_en, f_clear_depth_en, f_clear_stencil_en;
    (* keep = "true" *) reg [3:0]  f_clear_cmask;
    (* keep = "true" *) reg [7:0]  f_clear_smask;
    always @(posedge clk) begin
        f_width <= rt_width; f_height <= rt_height; f_fmt <= rt_fmt; f_depth16 <= depth16; f_ds_en <= ds_en;
        f_clear_color_en <= clear_color_en; f_clear_sc_en <= clear_sc_en; f_clear_depth_en <= clear_depth_en;
        f_clear_stencil_en <= clear_stencil_en; f_clear_cmask <= clear_cmask; f_clear_smask <= clear_smask;
    end
    // synthesis translate_off
    always @(posedge clk) if (busy && {f_width, f_height, f_fmt, f_depth16, f_ds_en, f_clear_color_en, f_clear_sc_en, f_clear_depth_en,
                                        f_clear_stencil_en, f_clear_cmask, f_clear_smask} !==
                                       {rt_width, rt_height, rt_fmt, depth16, ds_en, clear_color_en, clear_sc_en, clear_depth_en,
                                        clear_stencil_en, clear_cmask, clear_smask})
        $error("b_render: a frame parameter changed inside the frame");
    // synthesis translate_on

    // ---------------------------------------------------------------- the wires between the parts
    // fetch engine
    wire         fe_go; wire [28:0] fe_a; wire [9:0] fe_n; wire rf_pop, rf_nonempty, fe_done; wire [255:0] rf_head;
    // draw state
    wire         ds_ld; wire [2:0] ds_i; wire ld_bank, db; wire [DSW-1:0] ds0, ds1, dsr_v;
    dst_t        dsr; assign dsr = dsr_v;
    wire         po_en; wire [W-1:0] po_factor; wire [23:0] po_units;
    wire [1:0]   wfd, ubi, tsk, elig_b, bank_busy;
    wire [4:0]   dsel; wire [79:0] s_sel;
    // program / uniform load, the program scan
    wire         tk_start, tk_rdy, tk_badn, tk_bad;
    wire         ld_iram_we, ld_par_we; wire [11:0] ld_iram_addr; wire [63:0] ld_iram_data; wire [5:0] ld_par_idx; wire [TW-1:0] ld_par_data;
    // triangles
    wire         fs_tri_we, fs_tri_ready; wire [TSW-1:0] fs_tri_slot; wire [2:0] fs_tri_vidx; wire [3*TW-1:0] fs_tri_data;
    wire         qs_we; wire [1:0] qs_slot; wire [8*W-1:0] t_sc_f; wire [W-1:0] t_R; wire [6*32-1:0] t_st_f;
    wire [TSW-1:0] cur_ts; wire [1:0] cur_qs; wire cur_front; wire [6*32-1:0] cur_st_f; wire [3*32-1:0] cur_er_f; wire [127:0] cur_zq;
    // QUAD items, the early queue, the issuer
    wire         q_in; wire [3:0] q_cov; wire [11:0] q_qx, q_qy; wire eq_full, qp_busy, zl_busy; wire [3:0] qp_sn;
    wire         q_take, pi_run; wire [4:0] qs_infl, qf_cnt;
    wire         px_valid; wire [1:0] px_slot; wire signed [31:0] px_e0, px_e1, px_e2; wire [1:0] px_p; wire [12:0] px_x, px_y; wire [1:0] px_tag;
    wire [3:0]   qi_rp; wire [11:0] qi_qx_r, qi_qy_r; wire [3:0] qi_cov_r; wire [TSW-1:0] qi_ts_r; wire [1:0] qi_qs_r, qi_slot_r;
    wire         qi_front_r, qi_bank_r, qi_er_r;
    // quad_setup's results, the quad FIFO's write
    wire         o_valid; wire [1:0] o_tag; wire [W-1:0] o_fw, o_l1, o_l2, o_fcx, o_fcy, o_fcz, o_mu1, o_mu2; wire [23:0] o_d24;
    wire         qf_push; wire [95:0] qf_fc_w, qf_d24_w, qf_fz_w, qf_fw_w; wire [191:0] qf_pc_w, qf_lam_w;
    wire [11:0]  qf_qx_w, qf_qy_w; wire [3:0] qf_cov_w; wire [TSW-1:0] qf_ts_w; wire qf_front_w, qf_bank_w, qf_er_w; wire [1:0] qf_slot_w;
    // the peek port
    wire         l_req, l_next, l_p, e_req, e_next, e_p, e_gnt; wire [CW-1:0] l_x, l_y, e_x, e_y; wire [RB_AW-1:0] lp_addr, e_addr;
    wire [3:0]   l_s, e_s;
    wire         pk_en, pk_next; wire [CW-1:0] pk_x, pk_y; wire [RB_AW-1:0] pk_addr; wire [47:0] pk_z;     // the peek of a pair: {depth x + 1, depth x}
    wire         pd3_v, pd3_e, pd3_p; wire [3:0] pd3_s;
    // in flight
    wire         ev_col, ev_col_bk, ev_qso, ev_fin, ev_fin_bk, ev_drop, ev_drop_bk, ev_edrop, ev_edrop_bk;
    wire [TSW-1:0] ev_col_ts, ev_fin_ts, ev_drop_ts, ev_edrop_ts;
    wire [1:0]   ev_col_qs, ev_col_sl, ev_qso_qs, ev_fin_sl, ev_drop_sl, ev_edrop_qs, ev_edrop_sl;
    wire [3:0]   qz_s, tail_s; wire [NTS-1:0] tsz; wire [4*6-1:0] qs_cnt_f; wire [1:0] tail_b;
    // bands
    wire         bq_push, nb_np, nb_nv, fend, bm_idle; wire [10:0] nb_y0, nb_ny0; wire [2:0] bands_q; wire [1:0] nq_slot, rs_slot, nx_slot;
    wire [3:0]   nl; wire [10:0] band_y0; wire band_on, band_start, band_flush_req, band_flush_done, band_busy, band_run, flush_busy, rmw_idle;
    wire         pl_nok, pl_rdy, nx_ok, nx_peek, pk_block, bm_go_flush; wire [10:0] pl_ny0, pl_rdy_y0;
    wire [4*11-1:0] bq_y0_f; wire [NLMAX*RB_AW-1:0] rb_tab_f;
    // the fragment core and the texture unit
    wire         fs_in_ready, fs_in_ready_nx, fs_out_valid, fs_idle, fs_out_depthw, fs_out_err; wire [1:0] fs_in_warp;
    wire         fs_start, fs_pre, fs_ack, fs_vw_we, cur_wbank; wire [1:0] fs_vw_row; wire [QSW-1:0] fs_vw_quad; wire [8*W-1:0] fs_vw_data;
    wire [FS_NL-1:0] fs_in_active, fs_in_tmask, fs_out_kill; wire [FQ-1:0] fs_in_front; wire [FQ*TSW-1:0] fs_in_tslot;
    wire [QSW+2:0] fs_out_sel, fs_out_sel2; wire [4*W-1:0] fs_out_row, fs_out_row2;
    wire         tx_req, tx_ready, tx_res_v, tx_cls, tex_inval; wire [4:0] tx_samp; wire [1:0] tx_mode; wire [3:0] tx_mask;
    wire [8*W-1:0] tx_uv, tx_zw; wire [VW-1:0] tx_res;
    wire [21:0]  fs_pev; wire [1:0] tm_pev;                  // profile events of the core and the texture unit
    // the launched quads' metadata, the fragments at the ROP's input
    wire         mw_we; wire [MWW-1:0] mw_wa_w; wire [MWW+LQB-1:0] mw_wa_q; wire [MQW-1:0] mw_wd_q; wire [LQB:0] mw_wd_w;
    wire         frag_valid, br_front, rop_ready, rop_bank, rop_pipe_empty; wire [1:0] br_pv; wire [CW-1:0] br_x, br_y;
    wire [103:0] br_c16; wire [51:0] br_sa; wire [47:0] br_z; wire [RB_AW-1:0] br_addr, br_addr_n;
    // what the parts are doing (the launch, the counters) and the simulation checks' signals
    wire         seq_wait, st_band, st_load, st_item, st_fdone, st_dsw, st_dsgo, quad_blk, lw_ctx, st_bandwait, st_ropstall;
    wire         chk_triqs, chk_ld_start, chk_ds_wr, chk_zl_in; wire [3:0] chk_qp_inp, chk_qp_take; wire [1:0] chk_qp_bank, chk_zl_slot;

    // ---------------------------------------------------------------- the sequencer and what it loads
    br_seq #(.NTS(NTS), .DS_BASE(DS_BASE)) u_seq (.clk, .rst,
        .rs_valid, .rs_valid2, .rs_data, .rs_data2, .rs_ready, .rs_take2, .go, .discard, .abort, .done, .busy,
        .fe_go, .fe_a, .fe_n, .rf_pop, .rf_nonempty, .rf_head, .fe_done,
        .ds_ld, .ds_i, .ld_bank, .db, .ds0, .ds1, .tk_start, .tk_rdy, .tk_badn, .tk_bad,
        .ld_iram_we, .ld_iram_addr, .ld_iram_data, .ld_par_we, .ld_par_idx, .ld_par_data,
        .fs_tri_we, .fs_tri_slot, .fs_tri_vidx, .fs_tri_data, .fs_tri_ready, .tex_inval, .wfd, .ubi, .tsk,
        .qs_we, .qs_slot, .t_sc_f, .t_R, .t_st_f,
        .q_in, .q_cov, .q_qx, .q_qy, .cur_ts, .cur_qs, .cur_front, .cur_st_f, .cur_er_f, .cur_zq, .eq_full, .qp_busy, .zl_busy,
        .tsz, .qs_cnt_f, .bank_busy, .bq_push, .nb_y0, .nb_ny0, .nb_np, .nb_nv, .fend, .bands_q, .bm_idle, .flush_busy,
        .c_tris, .c_frames, .c_errs, .seq_wait, .st_band, .st_load, .st_item, .st_fdone, .st_dsw, .st_dsgo, .quad_blk,
        .chk_triqs, .chk_ld_start, .chk_ds_wr);
    br_fetch u_fe (.clk, .rst, .fe_go, .fe_a, .fe_n, .rf_pop, .rf_nonempty, .rf_head, .fe_done,
        .r_en, .r_addr, .r_rdy, .r_valid, .rd_data(rd_data[(RD_OWN ? 2 : 0)*256 +: 256]));
    br_dstate u_ds (.clk, .rst, .ds_ld, .ds_i, .ld_bank, .rf_head, .ds0, .ds1, .db, .po_en, .po_factor, .po_units,
        .rop_bank, .dsr(dsr_v), .dsel, .s_sel, .wfd, .bank_busy, .elig_b);
    br_tscan u_tk (.clk, .rst, .tk_start, .iram_we(ld_iram_we), .iram_data(ld_iram_data), .tk_rdy, .tk_badn, .tk_bad);

    // ---------------------------------------------------------------- bands, in-flight accounting
    br_band #(.NLINES(NLINES), .NLMAX(NLMAX), .BAND8_MAXW(BAND8_MAXW), .CELLS(CELLS), .MAXW(MAXW)) u_bd (.clk, .rst,
        .rt_width(f_width), .rt_height(f_height), .ds_en(f_ds_en), .clear_color_en(f_clear_color_en), .clear_sc_en(f_clear_sc_en),
        .clear_depth_en(f_clear_depth_en), .clear_stencil_en(f_clear_stencil_en), .clear_cmask(f_clear_cmask), .clear_smask(f_clear_smask),
        .bq_push, .nb_y0, .nb_ny0, .nb_np, .nb_nv, .fend, .bands_q, .bm_idle, .nq_slot, .qz_s, .tail_s,
        .nl, .band_y0, .band_on, .band_start, .band_flush_req, .band_flush_done, .band_busy, .band_run,
        .pl_nok, .pl_ny0, .pl_rdy, .pl_rdy_y0, .rs_slot, .nx_slot, .nx_ok, .nx_peek, .pk_block, .bm_go_flush, .bq_y0_f, .rb_tab_f,
        .chk_zl_in, .chk_zl_slot);
    br_live #(.NTS(NTS)) u_lv (.clk, .rst,
        .ev_col, .ev_col_ts, .ev_col_qs, .ev_col_sl, .ev_col_bk, .ev_qso, .ev_qso_qs,
        .ev_fin, .ev_fin_ts, .ev_fin_bk, .ev_fin_sl, .ev_drop, .ev_drop_ts, .ev_drop_bk, .ev_drop_sl,
        .ev_edrop, .ev_edrop_ts, .ev_edrop_qs, .ev_edrop_sl, .ev_edrop_bk, .qp_sn, .tail_b, .rop_bank, .rmw_idle,
        .qz_s, .tsz, .qs_cnt_f, .bank_busy,
        .chk_ds_wr, .chk_ld_start, .ld_bank, .pipe_empty(rop_pipe_empty), .bm_go_flush, .rs_slot, .chk_qp_inp, .chk_qp_take, .chk_qp_bank);

    // ---------------------------------------------------------------- the quad path up to the quad FIFO
    br_early #(.NTS(NTS), .NLMAX(NLMAX), .CELLS(CELLS), .EQD(EQD), .QFD(QFD)) u_eq (.clk, .rst,
        .q_in, .q_cov, .q_qx, .q_qy, .q_ts(cur_ts), .q_qs(cur_qs), .q_front(cur_front), .q_bank(db), .q_slot(nq_slot),
        .cur_st_f, .cur_er_f, .cur_zq, .depth16(f_depth16), .eq_full, .qp_busy, .zl_busy, .qp_sn,
        .ds0, .ds1, .elig_b, .rs_slot, .nx_slot, .nx_peek, .band_run, .pk_block, .bq_y0_f, .rb_tab_f,
        .e_req, .e_next, .e_x, .e_y, .e_addr, .e_s, .e_p, .e_gnt, .pd3_v, .pd3_e, .pd3_s, .pd3_p, .pk_z,
        .qs_infl, .qf_cnt, .q_take, .pi_run, .px_valid, .px_slot, .px_e0, .px_e1, .px_e2, .px_p, .px_x, .px_y, .px_tag,
        .qi_rp, .qi_qx_r, .qi_qy_r, .qi_cov_r, .qi_ts_r, .qi_qs_r, .qi_front_r, .qi_bank_r, .qi_slot_r, .qi_er_r,
        .ev_col, .ev_col_ts, .ev_col_qs, .ev_col_sl, .ev_col_bk, .ev_edrop, .ev_edrop_ts, .ev_edrop_qs, .ev_edrop_sl, .ev_edrop_bk,
        .c_ezrej1, .chk_triqs, .chk_qp_inp, .chk_qp_take, .chk_qp_bank, .chk_zl_in, .chk_zl_slot);
    quad_setup #(.EXP_W(7), .MAN_W(16), .TAGW(2), .NT(4)) u_qs (.clk, .rst(rst_q),
        .tri_we(qs_we), .tri_slot(qs_slot), .tri_z0(t_sc_f[0*W +: W]), .tri_dz1(t_sc_f[1*W +: W]), .tri_dz2(t_sc_f[2*W +: W]), .tri_q0(t_sc_f[3*W +: W]),
        .tri_q1(t_sc_f[4*W +: W]), .tri_q2(t_sc_f[5*W +: W]), .tri_dzdx(t_sc_f[6*W +: W]), .tri_dzdy(t_sc_f[7*W +: W]), .tri_R(t_R),
        .tri_A0(t_st_f[0*32 +: 32]), .tri_B0(t_st_f[1*32 +: 32]), .tri_A1(t_st_f[2*32 +: 32]), .tri_B1(t_st_f[3*32 +: 32]), .tri_A2(t_st_f[4*32 +: 32]), .tri_B2(t_st_f[5*32 +: 32]),
        .po_en, .po_factor, .po_units, .depth16(f_depth16),   // the active draw's, per slot at the TRI's write
        .px_valid, .px_slot, .px_e0, .px_e1, .px_e2, .px_p, .px_x, .px_y, .px_tag,
        .o_valid, .o_tag, .o_z(), .o_fw, .o_l1, .o_l2, .o_d24, .o_fcx, .o_fcy, .o_fcz, .o_mu1, .o_mu2);
    br_collect #(.NTS(NTS)) u_cl (.clk, .rst,
        .o_valid, .o_tag, .o_fw, .o_l1, .o_l2, .o_fcx, .o_fcy, .o_fcz, .o_mu1, .o_mu2, .o_d24,
        .q_take, .qi_rp, .qi_qx_r, .qi_qy_r, .qi_cov_r, .qi_ts_r, .qi_qs_r, .qi_front_r, .qi_bank_r, .qi_slot_r, .qi_er_r, .qs_infl,
        .qf_push, .qf_fc_w, .qf_qx_w, .qf_qy_w, .qf_cov_w, .qf_ts_w, .qf_front_w, .qf_bank_w, .qf_slot_w, .qf_er_w,
        .qf_pc_w, .qf_d24_w, .qf_fz_w, .qf_fw_w, .qf_lam_w, .ev_qso, .ev_qso_qs);

    // ---------------------------------------------------------------- the peek port, the launch
    br_peek #(.CELLS(CELLS)) u_pk (.clk, .rst,
        .l_req, .l_next, .l_x, .l_y, .l_addr(lp_addr), .l_s, .l_p, .e_req, .e_next, .e_x, .e_y, .e_addr, .e_s, .e_p, .e_gnt,
        .pk_en, .pk_next, .pk_x, .pk_y, .pk_addr, .pd3_v, .pd3_e, .pd3_s, .pd3_p);
    br_launch #(.NTS(NTS), .FS_NL(FS_NL), .FS_NWARP(FS_NWARP), .NLMAX(NLMAX), .CELLS(CELLS), .QFD(QFD),
                .TEX_SKIP(TEX_SKIP), .L_FAST(L_FAST), .FS_PRE(FS_PRE)) u_ln (.clk, .rst,
        .qf_push, .qf_fc_w, .qf_qx_w, .qf_qy_w, .qf_cov_w, .qf_ts_w, .qf_front_w, .qf_bank_w, .qf_slot_w, .qf_er_w,
        .qf_pc_w, .qf_d24_w, .qf_fz_w, .qf_fw_w, .qf_lam_w, .qf_cnt,
        .ds0, .ds1, .elig_b, .ubi, .tsk, .rs_slot, .nx_slot, .nx_peek, .band_run, .pk_block, .bq_y0_f, .rb_tab_f,
        .l_req, .l_next, .l_x, .l_y, .l_addr(lp_addr), .l_s, .l_p, .pd3_v, .pd3_e, .pd3_s, .pd3_p, .pk_z,
        .pi_run, .qs_infl, .seq_wait, .fs_in_ready, .fs_in_ready_nx, .fs_start, .fs_pre,
        .fs_vw_we, .fs_vw_row, .fs_vw_quad, .fs_vw_data, .fs_in_active, .fs_in_front, .fs_in_tslot, .fs_in_tmask, .cur_wbank,
        .mw_we, .mw_wa_w, .mw_wa_q, .mw_wd_q, .mw_wd_w, .ev_drop, .ev_drop_ts, .ev_drop_bk, .ev_drop_sl, .c_quads, .c_ezrej, .lw_ctx);

    // ---------------------------------------------------------------- fragment shader (scalar warps of FS_NL / 4 quads) + TMU
    shader_core_fs2 #(.PROF(PROF), .EXP_W(7), .MAN_W(16), .NL(FS_NL), .NSFU(FS_NSFU), .NSC(FS_NSC), .NCVT(FS_NCVT), .NINT(FS_NINT), .INT_DIV(FS_INT_DIV), .NWARP(FS_NWARP), .NPARAM(64), .NTS(NTS), .TEXQ(FS_TEXQ), .TEXW2(TEX_W2), .STO2(FS_STO2), .TEX2(FS_TEX2), .LDV_MODE(FS_LDV), .ADD_DSP(FS_ADD_DSP), .XSFU(FS_XSFU), .XCLAMP(FS_XCLAMP), .QR_INF(FS_QRINF), .ADD3(FS_ADD3), .QR_SHORT(FS_QRSHORT), .WR_LATE(FS_WRLATE)) u_fs (.clk, .rst(rst_q),
        .iram_we(ld_iram_we), .iram_waddr({ld_bank, ld_iram_addr}), .iram_wdata(ld_iram_data),
        .param_we(ld_par_we), .param_idx({ld_bank, ld_par_idx}), .param_data(ld_par_data),
        .vw_we(fs_vw_we), .vw_row(fs_vw_row), .vw_quad(fs_vw_quad), .vw_data(fs_vw_data),
        .tri_we(fs_tri_we), .tri_ready(fs_tri_ready), .tri_slot(fs_tri_slot), .tri_vidx(fs_tri_vidx), .tri_data(fs_tri_data),
        .in_ready(fs_in_ready), .in_ready_nx(fs_in_ready_nx), .in_warp(fs_in_warp), .in_start(fs_start), .in_bank(cur_wbank), .in_active(fs_in_active),
        .in_front(fs_in_front), .in_tslot(fs_in_tslot), .in_tmask(fs_in_tmask), .pre_start(fs_pre), .pre_bank(cur_wbank),
        .tex_req_valid(tx_req), .tex_req_ready(tx_ready), .tex_req_sampler(tx_samp), .tex_req_mode(tx_mode), .tex_req_mask(tx_mask), .tex_req_cls(tx_cls),
        .tex_req_uv(tx_uv), .tex_req_zw(tx_zw), .tex_res_valid(tx_res_v), .tex_res_texels(tx_res),
        .out_valid(fs_out_valid), .out_ack(fs_ack), .out_sel(fs_out_sel), .out_row(fs_out_row), .out_sel2(fs_out_sel2), .out_row2(fs_out_row2),
        .out_depthw(fs_out_depthw), .out_kill(fs_out_kill), .out_err(fs_out_err), .err_stack(err_stack), .idle(fs_idle), .prof_ev(fs_pev));
    tmu24 #(.EXP_W(7), .MAN_W(16), .VOL3D(VOL3D), .F2_DUAL(F2_DUAL), .TC_PF(TC_PF), .NB(TMU_NB)) u_tmu (.clk, .rst(rst_q), .cache_inval(tex_inval),
        .req_valid(tx_req), .req_ready(tx_ready), .req_sampler(tx_samp), .req_mode(tx_mode), .req_uv(tx_uv), .req_zw(tx_zw),
        .req_mask(tx_mask), .req_cls(tx_cls), .desc_idx(dsel), .desc_base(s_sel[0 +: 29]), .desc_w(s_sel[29 +: 12]), .desc_h(s_sel[41 +: 12]),      // dsel = {bank, sampler}
        .desc_fmt(s_sel[53 +: 2]), .desc_levels(s_sel[55 +: 4]), .desc_filt(s_sel[59 +: 4]),
        .desc_wrap_s(s_sel[63 +: 2]), .desc_wrap_t(s_sel[65 +: 2]), .desc_cube(s_sel[68]),
        .desc_incomplete(s_sel[67]), .desc_vol(s_sel[79]), .desc_depth(s_sel[69 +: 8]), .desc_wrap_r(s_sel[77 +: 2]),
        .res_valid(tx_res_v), .res_texels(tx_res),
        .tmu_en(t_en), .tmu_addr(t_addr), .tmu_rdy(t_rdy), .tmu_rd_valid(t_valid), .tmu_rd_data(rd_data[(RD_OWN ? 1 : 0)*256 +: 256]),
        .st_jobs(st_tjobs), .st_astall(st_tast), .st_hits(st_thit), .st_misses(st_tmiss), .st_ev(tm_pev));

    // ---------------------------------------------------------------- the back end and the ROP
    br_backend #(.NTS(NTS), .FS_NL(FS_NL), .FS_NWARP(FS_NWARP), .NLMAX(NLMAX), .CELLS(CELLS), .BE_NOZ(BE_NOZ)) u_be (.clk, .rst,
        .rt_fmt(f_fmt), .depth16(f_depth16), .mw_we, .mw_wa_w, .mw_wa_q, .mw_wd_q, .mw_wd_w,
        .fs_out_valid, .fs_ack, .fs_out_sel, .fs_out_sel2, .fs_out_row, .fs_out_row2, .fs_out_depthw, .fs_out_kill,
        .ds0, .ds1, .rs_slot, .band_on, .bq_y0_f, .rb_tab_f,
        .frag_valid, .br_pv, .br_x, .br_y, .br_c16, .br_sa, .br_z, .br_front, .br_addr, .br_addr_n, .rop_ready, .rmw_idle, .rop_bank,
        .ev_fin, .ev_fin_ts, .ev_fin_bk, .ev_fin_sl, .tail_b, .tail_s, .st_bandwait, .st_ropstall);
    b_rop #(.CW(CW), .MAXW(MAXW), .NLINES(NLINES), .NLMAX(NLMAX), .CELLS(CELLS), .SAMPLES(1)) u_rop (.clk, .rst, .width(rt_width), .nl, .band_y0, .fmt(rt_fmt),
        .color_base(rt_base), .bursts_per_line(rt_bpl), .ds_en, .ds_base, .ds_bpl,
        .band_start, .band_flush_req, .band_flush_done, .band_busy,
        .band_run, .flush_busy, .rmw_idle, .pipe_empty(rop_pipe_empty), .next_ok(pl_nok), .next_y0(pl_ny0), .pl_rdy, .pl_rdy_y0, .pf_clear(go),
        .scissor_en(1'b0), .sc_x0(dsr.sx0), .sc_y0(dsr.sy0), .sc_x1(dsr.sx1), .sc_y1(dsr.sy1),   // the scissor is applied by the back end
        .stencil_en(dsr.stencil), .stencil_func(dsr.sfn[1]), .stencil_func_back(dsr.sfn[0]), .stencil_ref(dsr.sref[1]),
        .stencil_ref_back(dsr.sref[0]), .stencil_vmask(dsr.svm[1]), .stencil_vmask_back(dsr.svm[0]),
        .stencil_wmask(dsr.swm[1]), .stencil_wmask_back(dsr.swm[0]), .op_sfail(dsr.osf[1]), .op_dpfail(dsr.odf[1]),
        .op_dppass(dsr.odp[1]), .op_sfail_back(dsr.osf[0]), .op_dpfail_back(dsr.odf[0]), .op_dppass_back(dsr.odp[0]),
        .depth_test_en(dsr.depth_test), .depth_mask(dsr.depth_mask), .depth_func(dsr.depth_func),
        .blend_en(dsr.blend), .blend_src_factor(dsr.bsf), .blend_dst_factor(dsr.bdf), .blend_src_factor_a(dsr.bsfa),
        .blend_dst_factor_a(dsr.bdfa), .blend_op(dsr.bop), .blend_op_a(dsr.bopa), .blend_c16(dsr.bcc), .blend_ca(dsr.bca),
        .color_mask(dsr.cmask), .dither_en(dsr.dither), .clear_c16, .clear_dither, .clear_cmask, .clear_depth, .clear_stencil,
        .clear_color_en, .clear_scissor_en(clear_sc_en), .clear_depth_en, .clear_stencil_en, .clear_smask,
        .clear_sc_x0(clear_x0), .clear_sc_y0(clear_y0), .clear_sc_x1(clear_x1), .clear_sc_y1(clear_y1),
        .lr_en(l_en), .lr_addr(l_addr), .lr_rdy(l_rdy), .lr_rd_valid(l_valid), .lr_rd_data(rd_data[255:0]),
        .frag_valid, .frag_pv(br_pv), .frag_x(br_x), .frag_y(br_y), .frag_c16(br_c16), .frag_sa(br_sa), .frag_z(br_z), .frag_scov(2'b11),
        .frag_front(br_front), .frag_ready(rop_ready),
        .w_en(fw_en), .w_addr(fw_addr), .w_data(fw_data), .w_mask(fw_mask), .w_wren(fw_wren), .w_wend(fw_wend),
        .w_rdy(fw_rdy), .w_wdf_rdy(fw_wdf_rdy), .pk_en, .pk_next, .pk_x, .pk_y, .pk_z, .frag_addr(br_addr), .frag_addr_n(br_addr_n), .pk_addr,
        .dbg_st(), .dbg_fst(), .dbg_pst());
    assign fw_req = flush_busy;

    // ---------------------------------------------------------------- counters
    br_perf #(.PROF(PROF)) u_pf (.clk, .rst, .go, .run(busy), .st_band, .st_load, .st_item, .st_fdone, .st_dsw, .st_dsgo, .quad_blk,
        .sb_valid(rs_valid), .flush_busy, .band_busy, .fs_idle, .fs_out_valid, .fs_out_err, .fs_start,
        .st_bandwait, .st_ropstall, .pi_run, .lw_ctx, .fs_pev, .tm_pev, .tx_req, .tx_ready, .tx_res_v, .t_en, .t_rdy, .t_valid,
        .perf, .perf_dc, .frame_err, .hwprof);
    wire _unused = &{1'b0, fs_in_warp, nx_ok, FS_TEX2};
endmodule
`default_nettype wire
