// a_geom — board A's geometry stage behind the dispatcher's command port: a_vertex (the vertex
//   core + its warp-forming front end) -> a_setup (clip, setup, triangle records in A's DDR) -> tri_binner2 (bin lists),
//   plus the vertex-program loader (the core's 64-bit instructions read from an A buffer, 4 per burst). The dispatcher
//   (fb_dispatch_a) drives it in command order: a frame begin (bin clear + triangle ids -> 0), the program load, uniform
//   writes, the attribute descriptors, the per-draw setup state, a draw; it waits for g_busy to fall before any change
//   that a running draw would see; the frame's FLUSH (g_render) runs a_render: the band walk over the bins and the
//   render stream to B.
//   FRAME BANKING: the records and the bin lists exist in two banks. A frame begin takes
//   the other bank (g_bank toggles), so the geometry of frame N + 1 runs while a_render streams frame N from its bank;
//   g_busy covers the geometry side only, g_rbusy the render side, and g_fb_ok says the bank the next frame begin would
//   take is not the one being streamed (the dispatcher waits for it otherwise).
//   DDR: three mem_arb read ports (the feed, the loader, the render side), flattened as mem_arb's, and one write port:
//   the records' bursts and the bin lists' lines go through a queue (ag_wq), so the setup and the binner do not wait
//   for the arbiter. The bin lists reach the pool a line at a time; what is still on chip when the frame ends is
//   written while the dispatcher holds g_fin (a FLUSH or a FENCE waiting), and g_mem_ok says that the bank's records
//   and bin lists are all in the DDR.
//   The module is a frame: the stages (a_vertex, a_setup, tri_binner2, a_render), the parts ag_dstate (the per-draw
//   state and its queue), ag_loader (the program loader), ag_ctl (the banks, the bin clear in flight, the status lines),
//   ag_wq (the write queue), ag_prof and ag_sprof (the profile counters), and the wires between them.
`default_nettype none
module a_geom #(
    parameter int NVEC = 8, NSLOT = 16, NWARP = 4,
    parameter int NBANDS = 512, BANDW = 10, IDX_W = 20, DID_W = 12, PTR_W = 23, COUNT_W = 20,
    parameter [28:0] REC_BASE = 29'h1000000, BINLIST_BASE = 29'h5000000,   // bank 0: records at 64 MB, bin lists at 320 MB
    parameter [28:0] REC_BANK_W = 29'h2000000, POOL_W = 29'h800000,        // 128 MB of records (2^18), 32 MB of bin lists (2^22) per bank
    parameter int    NPROF = 13,                                            // profile counters (STATUS layout 10, words 101-113)
    parameter int    NSU = 23,                                              // the setup's profile counters (STATUS layout 14, words 123-145)
    parameter bit    ADD3 = 1'b1,                                           // the vertex core's and the setup's float adders in 3 stages
                                                                            // (a_vertex / a_setup ADD3: a DSP48 each)
    parameter int    VS_NL = 16,                                            // the vertex core's lanes per warp (a_vertex NL: 4, 8, 16, 32)
    parameter int    VS_NSFU = -1, VS_NSC = -1, VS_NCVT = -1, VS_NINT = -1, // its quarter-rate units per kind (a_vertex NSFU ..: -1 =
    parameter bit    VS_INT_DIV = 1'b1,                                     // one per four lanes, 0 = none) and its integer divider
    parameter bit    RD_OWN = 1'b0                                          // rd_data carries one copy of the read data per read
                                                                            // port (mem_arb RD_OWN): port i's at [i*256 +: 256]
)(
    input  wire        clk, rst,
    // command port
    input  wire        g_frame,                  // bin clear + triangle id reset, in the other bank
    output wire        g_frame_done,             // the clear is finished
    output wire        g_rbusy,                  // the render side is streaming a frame
    output wire        g_fb_ok,                  // the bank a frame begin would take is not being streamed
    output wire        g_draw_ok,                // a draw may start now (draws overlap)
    output wire        g_copy_busy,              // a uniform / descriptor shadow is being copied: no write meanwhile
    input  wire        g_ld_start,
    input  wire [28:0] g_ld_addr,                // word address of the program's first instruction
    input  wire [11:0] g_ld_len,                 // instructions
    output wire        g_ld_done,
    input  wire        g_param_we,
    input  wire [7:0]  g_param_idx,
    input  wire [95:0] g_param_data,
    input  wire        g_ad_we,
    input  wire [3:0]  g_ad_idx,
    input  wire        g_ad_en,
    input  wire [2:0]  g_ad_type,                // attr_conv type code (BYTE .. FP24)
    input  wire        g_ad_norm,
    input  wire [29:0] g_ad_base,                // bytes
    input  wire [2:0]  g_ad_size,
    input  wire [29:0] g_ad_stride, g_ad_off,    // bytes
    input  wire        g_ac_we,
    input  wire [3:0]  g_ac_idx,
    input  wire [95:0] g_ac_const,
    input  wire        g_st_we,
    input  wire [95:0] g_st_vp,                  // {syo, sys, sxo, sxs} FP24, 1/16 pixel
    input  wire [47:0] g_st_z,                   // {zo, zs} FP24: the depth range (window z = ndc_z * zs + zo)
    input  wire [95:0] g_st_gb,                  // {gyhi, gylo, gxhi, gxlo} FP24: the guard band's NDC bounds (the x / y clip planes)
    input  wire [47:0] g_st_sc,                  // {y1, x1, y0, x0}: the draw's rectangle in pixels (its scissor box in the target; fb_dispatch_a)
    input  wire [1:0]  g_st_cull,
    input  wire        g_st_cw,
    input  wire        g_st_z0 = 1'b0,           // the clip volume 0 <= z <= w (VS_STATE word 4 bit 24: a_setup zclip0_i)
    input  wire [3:0]  g_st_zc = 4'd0,           // the draw's coarse-depth flags {INV, STRICT, CULL, OCC} (VS_STATE word 4 [28:25])
    input  wire        g_st_lazy = 1'b0,         // VS_STATE word 4 bit 29: TRI items only in bands where a quad follows (the last
                                                 //   VS_STATE before a FLUSH decides for its frame)
    input  wire        g_cz_d16 = 1'b0,          // with g_render, from the FLUSH: the depth attachment has 16 bits
    input  wire [23:0] g_cz_init = 24'hFFFFFF,   //   the depth every pixel starts the frame with (the largest when unknown)
    input  wire        g_skip = 1'b0,            //   bands with nothing binned that the clear does not reach are not walked
    input  wire        g_cl_any = 1'b0,          //   the clear writes something B keeps in its DDR
    input  wire        g_cl_sc = 1'b0,           //   in the rows g_cl_y0 <= y < g_cl_y1 only
    input  wire [12:0] g_cl_y0 = 13'd0, g_cl_y1 = 13'd0,
    input  wire [6:0]  g_st_lw,                  // the line width (pixels)
    input  wire [7:0]  g_st_fsmask,
    input  wire [11:0] g_st_w, g_st_h,
    input  wire [12:0] g_st_did,
    input  wire        g_dr_start,
    input  wire [2:0]  g_dr_mode,
    input  wire        g_dr_indexed, g_dr_u8,
    input  wire [29:0] g_dr_idx_base,            // byte address of index 0
    input  wire [31:0] g_dr_first, g_dr_count,
    input  wire        g_render,                 // the frame's FLUSH: walk the bins, send the render stream
    input  wire        g_abort,                  // give the frame up (g_render_done follows)
    input  wire        g_abort_soft,             // end the frame in-band at the next item boundary (g_render_done follows)
    output wire        g_render_done,
    output wire        g_busy,
    input  wire        g_fin = 1'b0,             // level: the dispatcher waits for the frame's memory (a FLUSH, a FENCE)
    output wire        g_mem_ok,                 // level: no bin line is ahead of the pool and the write queue is empty
    output wire        err_stack,
    output wire        rec_ovf, bin_ovf,         // sticky per frame: records beyond the region / bin entries beyond the pool
    output wire [IDX_W-1:0] tri_count,
    output wire [31:0] c_quads,                  // the render side's statistics
    output wire [31:0] c_vis,                    //   primitive-band visits, cumulative (STATUS word 100)
    output wire [31:0] c_bskip,                  //   bands not walked, cumulative (STATUS word 122)
    output wire [6*32-1:0] c_cz,                 //   the coarse depth and the TRI items, cumulative (STATUS words 116-121, a_render):
                                                 //   {blocks lowered, TRIs sent with no quad, TRIs held back, TRIs sent, quads sent, quads culled}
    output wire [NPROF*32-1:0] prof,             // the geometry side's profile, cumulative cycle counters (STATUS words 101-113, see below)
    output wire [NSU*32-1:0] prof_su,            // where the setup's time goes, cumulative (STATUS words 123-145, see below)
    // DDR (mem_arb: read ports 0 = feed, 1 = loader, 2 = the render side; one write port: the write queue)
    output wire [2:0]  r_en,
    output wire [86:0] r_addr,
    input  wire [2:0]  r_rdy, r_valid,
    input  wire [(RD_OWN ? 3 : 1)*256-1:0] rd_data,
    output wire        w_req, w_en,
    output wire [28:0] w_addr,
    output wire [255:0] w_data,
    output wire [31:0] w_mask,
    output wire        w_wren, w_wend,
    input  wire        w_rdy, w_wdf_rdy,
    // the render stream to link_a_port (RSTREAM)
    output wire        rs_valid,
    output wire [63:0] rs_data,
    input  wire        rs_ready
);
    localparam int W = 24, TW = 96;
    localparam int SFW = 6*W + 2 + 1 + 7 + 8 + 12 + 12 + 13 + 96 + 48 + 1 + 4;   // the per-draw state entry (ag_dstate)
    // ================================================================ the parts and the stages
    // the per-draw state: the registers (a_vertex's varying mask, a_render's target size and lazy switch), the head entry
    // of the draws in flight for a_setup, the queue's fill for the status lines
    wire [7:0]  fsmask; wire [11:0] scr_w, scr_h; wire lazy;
    wire [SFW-1:0] sf_head; wire [2:0] sf_cnt; wire sf_full;
    // the loader -> a_vertex: the instruction write port; a load in progress
    wire        iram_we; wire [11:0] iram_waddr; wire [63:0] iram_wdata;
    wire        ld_run;
    // frame control: the bank a FLUSH streams, the bank of the frame being built, the bin clear in flight
    wire        gbank, gbank_c, clearing;
    // a_vertex <-> a_setup: the vertices, a triangle's positions ahead of its vertices; a_vertex's status and profile taps
    wire dr_busy, dr_ok, draw_done, vo_valid, vo_ready, vo_first, prof_feed, prof_core, prof_asm; wire [2:0] prof_vx; wire [TW-1:0] vo_pos; wire [NVEC*TW-1:0] vo_var; wire [W-1:0] vo_psize; wire [1:0] vo_prim;
    wire vo_la, pa_req, pa_req_first, pa_grant, pa_valid, pa_first; wire [TW-1:0] pa_pos;
    // a_setup -> tri_binner2: the triangle pushes; a_setup's status and profile taps (registered there)
    wire s_busy, push_valid, push_ready; wire [IDX_W-1:0] push_tri; wire [12:0] push_did; wire [BANDW-1:0] push_lo, push_hi; wire [3:0] push_nb;
    wire [14:0] su_t;
    // a_setup, tri_binner2 -> ag_wq: a record's burst (the record writer's command and data beat, one ready for both), a
    // bin line; the binner's sweep request and its lines-ahead level, the queue's busy level
    wire rec_valid, rec_cmd, rec_ready, bin_valid, bin_ready, b_flush, b_dirty, wq_busy;
    wire [28:0] rec_addr, bin_addr; wire [255:0] rec_data, bin_data; wire [3:0] bin_lanes;
    // tri_binner2 <-> a_render: the bin heads' query port; the binner's and the render side's status
    wire b_busy, b_clear_done;
    wire [BANDW-1:0] q_band; wire [PTR_W-1:0] q_head; wire [COUNT_W-1:0] q_count;
    wire q_bank;
    wire rn_busy;

    ag_dstate #(.W(W)) u_dstate (.clk, .rst,
        .g_st_we, .g_st_vp, .g_st_z, .g_st_gb, .g_st_sc, .g_st_cull, .g_st_cw, .g_st_z0, .g_st_zc, .g_st_lazy, .g_st_lw, .g_st_fsmask,
        .g_st_w, .g_st_h, .g_st_did, .g_dr_start, .draw_done,
        .fsmask, .scr_w, .scr_h, .lazy, .sf_head, .sf_cnt, .sf_full);
    ag_loader u_ld (.clk, .rst, .g_ld_start, .g_ld_addr, .g_ld_len, .g_ld_done,
        .r_en(r_en[1]), .r_addr(r_addr[57:29]), .r_rdy(r_rdy[1]), .r_valid(r_valid[1]), .rd_data(rd_data[(RD_OWN ? 1 : 0)*256 +: 256]),
        .iram_we, .iram_waddr, .iram_wdata, .ld_run);
    ag_ctl u_ctl (.clk, .rst, .g_frame, .g_render, .g_frame_done, .g_rbusy, .g_fb_ok, .g_draw_ok, .g_busy, .g_fin, .g_mem_ok,
        .gbank, .gbank_c, .clearing, .rn_busy, .b_clear_done, .b_busy, .b_flush, .b_dirty, .wq_busy, .dr_ok, .dr_busy, .vo_valid,
        .s_busy, .push_valid, .sf_full, .sf_cnt, .ld_run);
    // ---- the vertex stage (draws overlap; the dispatcher starts a draw when g_draw_ok, writes uniforms /
    //      descriptors when !g_copy_busy; the setup stage's per-draw state queues in ag_dstate, which the assembler's draw_done advances)
    a_vertex #(.NVEC(NVEC), .NSLOT(NSLOT), .NWARP(NWARP), .ADD3(ADD3), .NL(VS_NL), .NSFU(VS_NSFU), .NSC(VS_NSC), .NCVT(VS_NCVT),
               .NINT(VS_NINT), .INT_DIV(VS_INT_DIV)) u_vtx (.clk, .rst,
        .iram_we, .iram_waddr, .iram_wdata, .param_we(g_param_we), .param_idx(g_param_idx), .param_data(g_param_data),
        .ad_we(g_ad_we), .ad_idx(g_ad_idx), .ad_en(g_ad_en), .ad_type(g_ad_type), .ad_norm(g_ad_norm), .ad_base(g_ad_base), .ad_size(g_ad_size),
        .ad_stride(g_ad_stride), .ad_off(g_ad_off),
        .ac_we(g_ac_we), .ac_idx(g_ac_idx), .ac_const(g_ac_const),
        .dr_start(g_dr_start), .dr_mode(g_dr_mode), .dr_indexed(g_dr_indexed), .dr_u8(g_dr_u8), .dr_idx_base(g_dr_idx_base),
        .dr_first(g_dr_first), .dr_count(g_dr_count), .dr_varmask(fsmask), .dr_ok, .copy_busy(g_copy_busy), .draw_done, .dr_busy, .err_stack,
        .r_en(r_en[0]), .r_addr(r_addr[28:0]), .r_rdy(r_rdy[0]), .r_valid(r_valid[0]), .rd_data(rd_data[255:0]),
        .vo_valid, .vo_ready, .vo_pos, .vo_var, .vo_psize, .vo_prim, .vo_first,
        .vo_la, .pa_req, .pa_req_first, .pa_grant, .pa_valid, .pa_pos, .pa_first, .prof_feed, .prof_core, .prof_asm, .prof_vx);
    // ---- setup and records
    a_setup #(.NVEC(NVEC), .BANDW(BANDW), .IDX_W(IDX_W), .DID_W(13), .REC_BASE(REC_BASE), .REC_BANK_W(REC_BANK_W),
              .REC_ENTRIES(int'(REC_BANK_W >> 7)), .ADD3(ADD3)) u_set (.clk, .rst, .frame_start(g_frame), .bank(gbank_c),   // 128 words per record
        .vo_valid, .vo_ready, .vo_pos, .vo_var, .vo_psize, .vo_prim,
        .vo_la, .pa_req, .pa_req_first, .pa_grant, .pa_valid, .pa_pos, .pa_first,
        .sxs_i(sf_head[0 +: W]), .sxo_i(sf_head[W +: W]), .sys_i(sf_head[2*W +: W]), .syo_i(sf_head[3*W +: W]), .zs_i(sf_head[4*W +: W]), .zo_i(sf_head[5*W +: W]),
        .cull_mode_i(sf_head[6*W +: 2]), .front_cw_i(sf_head[6*W+2]), .zclip0_i(sf_head[6*W+199]), .zc_i(sf_head[6*W+200 +: 4]), .line_width_i(sf_head[6*W+3 +: 7]), .fsmask_i(sf_head[6*W+10 +: 8]),
        .scr_w_i(sf_head[6*W+18 +: 12]), .scr_h_i(sf_head[6*W+30 +: 12]), .draw_id_i(sf_head[6*W+42 +: 13]), .gb_i(sf_head[6*W+55 +: 96]), .sc_i(sf_head[6*W+151 +: 48]),
        .busy(s_busy), .tri_count, .rec_ovf,
        .w_req(), .w_en(rec_cmd), .w_addr(rec_addr), .w_data(rec_data), .w_mask(), .w_wren(rec_valid), .w_wend(),
        .w_rdy(rec_ready), .w_wdf_rdy(rec_ready),
        .push_valid, .push_ready, .push_tri_idx(push_tri), .push_draw_id(push_did), .push_band_lo(push_lo), .push_band_hi(push_hi),
        .push_tri_nb(push_nb), .prof_t(su_t));
    // ---- bins
    tri_binner2 #(.NBANDS(NBANDS), .IDX_W(IDX_W), .DID_W(DID_W), .TRI_W($clog2(int'(REC_BANK_W >> 7))), .PTR_W(PTR_W), .COUNT_W(COUNT_W), .BINLIST_BASE(BINLIST_BASE), .POOL_W(POOL_W),
                  .POOL_ENTRIES(int'(POOL_W >> 1))) u_bin (.clk, .rst,
        .clear(g_frame), .clear_done(b_clear_done), .busy(b_busy), .ovf(bin_ovf), .push_bank(gbank_c), .flush(b_flush), .dirty(b_dirty),
        .push_valid, .push_ready, .tri_idx(push_tri), .draw_id(push_did[DID_W-1:0]), .band_lo(push_lo), .band_hi(push_hi), .tri_nb(push_nb),
        .q_bank, .q_band, .q_head, .q_count, .q_valid_head(),
        .job_valid(bin_valid), .job_ready(bin_ready), .job_addr(bin_addr), .job_data(bin_data), .job_lanes(bin_lanes), .dbg_st());
    // ---- the write queue: the records' bursts and the bin lines to the one write port
    ag_wq u_wq (.clk, .rst, .rec_valid, .rec_cmd, .rec_addr, .rec_data, .rec_ready,
        .bin_valid, .bin_addr, .bin_data, .bin_lanes, .bin_ready, .busy(wq_busy),
        .w_req, .w_en, .w_addr, .w_data, .w_mask, .w_wren, .w_wend, .w_rdy, .w_wdf_rdy);
    // ---- the render side: band walk over the bins, the rasterizer, the render stream
    a_render #(.NL(4), .BANDW(BANDW), .IDX_W(IDX_W), .DID_W(DID_W), .PTR_W(PTR_W), .COUNT_W(COUNT_W), .REC_BASE(REC_BASE), .BINLIST_BASE(BINLIST_BASE),
               .REC_BANK_W(REC_BANK_W), .POOL_W(POOL_W))
      u_rn (.clk, .rst, .go(g_render), .go_bank(gbank), .abort(g_abort), .abort_soft(g_abort_soft), .done(g_render_done), .busy(rn_busy), .scr_w, .scr_h,
        .cz_d16(g_cz_d16), .cz_init(g_cz_init), .lazy,
        .skip(g_skip), .cl_any(g_cl_any), .cl_sc(g_cl_sc), .cl_y0(g_cl_y0), .cl_y1(g_cl_y1), .c_bskip,
        .c_vis, .c_cull(c_cz[0 +: 32]), .c_qsent(c_cz[32 +: 32]), .c_trisent(c_cz[64 +: 32]), .c_trihold(c_cz[96 +: 32]),
        .c_trinq(c_cz[128 +: 32]), .c_occ(c_cz[160 +: 32]),
        .q_bank, .q_band, .q_head, .q_count,
        .r_en(r_en[2]), .r_addr(r_addr[86:58]), .r_rdy(r_rdy[2]), .r_valid(r_valid[2]), .rd_data(rd_data[(RD_OWN ? 2 : 0)*256 +: 256]),
        .rs_valid, .rs_data, .rs_ready, .c_quads, .c_tris());
    // ---- the profiles: the geometry side's cycle counters, where the setup's time goes
    ag_prof #(.NPROF(NPROF)) u_prof (.clk, .rst, .ld_run, .copy_busy(g_copy_busy), .prof_feed, .prof_core, .prof_asm,
        .fr_en(r_en[0]), .fr_rdy(r_rdy[0]), .vo_valid, .vo_ready, .s_busy, .push_valid, .push_ready, .b_busy, .clearing,
        .g_ld_start, .g_dr_start, .prof);
    ag_sprof #(.NSU(NSU)) u_sprof (.clk, .rst, .su_t, .g_busy, .dr_busy, .prof_vx, .clearing,
        .bw_valid(bin_valid), .bw_ready(bin_ready),
        .s_busy, .b_busy, .vo_valid, .push_valid, .pa_req, .pa_req_first, .pa_grant, .prof_su);
endmodule
`default_nettype wire
