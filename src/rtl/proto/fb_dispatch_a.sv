// fb_dispatch_a — board A command dispatcher, clk_sys.
// Pops entries from the ingress queue (fb_pkg entry format), executes A-local commands in order on
// xfer_lin and the buffer table, and reports through reply channels EVENT (fb_reply 3) and
// READ_DATA (fb_reply 4). Commands for board B are forwarded unchanged, in queue order, as link CMD packets
// {w0 = {0, type, body bytes}, w1 = seq, body words} while link_ok (link trained both ways and B's STATUS seen):
// every command whose handle has the B bit (bit 15: CREATE / WRITE / READ_BUFFER, DESTROY), MEM_WRITE /
// MEM_READ / MEMTEST with board = 1, the image commands (CREATE_IMAGE, WRITE / READ / FILL / COPY_IMAGE,
// GEN_MIPMAP; images live on B only, so a handle without the B bit is ERR_HANDLE here), COPY_BUFFER and the
// display / render commands (SET_MODE, PRESENT, CURSOR, sequenced CURSOR_POS, SET_PALETTE, DRAW_STATE, FLUSH — a FLUSH
// then starts A's render side, which streams the frame's quads to B; the dispatcher
// does NOT wait for the stream's end: the next frame's FRAME_BEGIN and draws run meanwhile in the other record / bin
// bank (a FRAME_BEGIN waits only when its bank is the one being streamed; a FENCE waits for the stream too). A render
// monitor beside the command FSM gives a frame up after RENDER_TIMEOUT (ended in-band for B) or when a credit SYNC goes
// out (A's start, B restarted: B drops every FLUSH older than the SYNC, so a forwarded FLUSH not yet streamed is dropped
// too) and reports EV_ERROR ERR_RENDER with the FLUSH's seq at the next command boundary; a link drop alone gives
// nothing up (the link layer keeps the data across a retrain). B answers with its own EVENT / READ_DATA
// (link_a_port relays them) and reports what it does not implement as ERR_TYPE. Without link_ok they return
// EV_ERROR ERR_NO_B. FENCE waits for A's own work, then is forwarded to B (B's EVENT completes it) or, without
// B, answered here. Fields already read for the decision are re-emitted in front of the rest of the body.
// A command for B that finds the link down waits up to B_WAIT cycles for it (a retrain takes a few ms and the link
// layer holds the data across it); only then is B declared gone: that command and every further one fail at once
// with ERR_NO_B (FENCE: answered here) until the link is up again.
// Bodies (little-endian words after the 8-byte header):
//   MEM_WRITE    {pad, board}, addr, data...            MEM_READ   {pad, board}, addr, len, tag
//   MEMTEST      {pad, board}, addr, len, seed, flags   (addr, len 32-byte aligned; flags b0 write b1 verify)
//   CREATE_BUFFER {usage, handle}, base, size           DESTROY    {pad, handle}
//   WRITE_BUFFER {pad, handle}, offset, data...         READ_BUFFER {pad, handle}, offset, len, tag
//   FENCE        id
// Replies: EVENT words {hdr, seq, {sub-message index, code}, a0, a1, a2}; READ_DATA {hdr, seq, tag, offset, data...} in
// chunks of RD_CHUNK bytes.
// BATCH (fb_pkg T_BATCH): the entry's body is a sequence of sub-messages {u8 type, u8 flags,
// u16 body bytes, body padded to a word}. The sub-header phase reads a sub-header from the body stream and the per-type
// phases then run on the sub-body exactly as on a datagram of its own (`wleft` = the sub-body's words, `eleft` = the
// entry's words after it); at the end phase the sub-body's unread words are dropped and the next sub-header follows. The
// sub-message index (`sub_idx`, 0 outside a batch) goes into every EVENT's code word [15:8] and into the CMD header byte
// 3 of a command forwarded to B (B echoes it). An error found here (ERR_*, a malformed sub-header) ends the batch: the
// rest of the entry is dropped unexecuted; an error B finds in a forwarded sub-command is B's EVENT and does not stop
// the batch.
// Structure: a frame of parts, wires only. Each part's header names what crosses its ports.
//   u_entry (da_entry)  the entry reader: the queue's pop side, the command (type, seq, fields, batch position) and the
//                       body as a word stream
//   u_seq   (da_seq)    the command sequencer: the phases, the decision per command, the transfer engine's command, the
//                       buffer table's ports, the event to send, the forward's word index
//   u_bt    (buf_table) A's buffer table
//   u_fwd   (da_fwd)    the forward stream to board B (combinational)
//   u_rdata (da_rdata)  the READ_DATA sender
//   u_event (da_event)  the EVENT sender and the error statistics
//   u_gcmd  (da_gcmd)   the geometry stage's command port
//   u_rmon  (da_rmon)   the render monitor
`default_nettype none
module fb_dispatch_a #(
    parameter [31:0] HEAP_LO = 32'h1800_0000,       // 384 MB: below it the ingress ring (64 MB) and the GPU-internal records / bin lists (two banks)
    parameter [31:0] HEAP_HI = 32'h4000_0000,       // 1 GB (exclusive)
    parameter int    B_WAIT  = 10_000_000,          // 100 ms: how long a B command waits for the board link
    parameter int    RENDER_TIMEOUT = 300_000_000   // 3 s: a FLUSH's frame that B has not finished by then is aborted (ERR_RENDER)
)(
    input  wire          clk, rst,
    // ingress queue pop side
    input  wire          q_valid,
    input  wire [255:0]  q_data,
    output wire          q_ready,
    // transfer engine
    output wire          x_cmd_valid,
    output wire [1:0]    x_op,
    output wire [29:0]   x_addr, x_len,
    output wire [31:0]   x_seed,
    output wire [1:0]    x_flags,
    input  wire          x_cmd_ready, x_busy,
    output wire          x_wd_valid,
    output wire [31:0]   x_wd_data,
    input  wire          x_wd_ready,
    input  wire          x_rd_valid,
    input  wire [31:0]   x_rd_data,
    output wire          x_rd_ready,
    input  wire          x_mt_done,
    input  wire [31:0]   x_mt_errors,
    input  wire [29:0]   x_mt_first_bad,
    // reply channel: EVENT
    output wire          ev_req,
    output wire [15:0]   ev_len,
    output wire          ev_valid,
    output wire [31:0]   ev_data,
    input  wire          ev_ready, ev_done,
    // reply channel: READ_DATA
    output wire          rd_req,
    output wire [15:0]   rd_len,
    output wire          rd_valid,
    output wire [31:0]   rd_data,
    input  wire          rd_ready, rd_done,
    // board link: CMD word stream to link_a_port
    input  wire          link_ok,
    output wire          f_valid,
    output wire [31:0]   f_data,
    output wire [15:0]   f_len,
    output wire          f_last,
    input  wire          f_ready,
    // statistics
    output wire [31:0]   c_cmds, c_errs, last_err, last_err_seq, mt_last_errors,
    output wire [31:0]   c_fwd,
    output wire [31:0]   c_hdr_wait, c_gwait,    // profile (STATUS layout 10): cycles idle with no command queued, cycles a geometry command waited
    // the geometry stage's command port (a_geom). Every geometry command waits for g_busy low
    // (the geometry side); a FRAME_BEGIN also for g_fb_ok (its bank is not being streamed). A FLUSH, once forwarded to
    // B, waits for the geometry and the previous stream (g_rbusy), starts A's render side (g_render) and goes on;
    // the render monitor watches g_render_done. g_rbusy / g_render_done cover the frame's stream until its last beat is
    // on its way to B (the walk, then the tail the link port still queues); g_rwalk: the walk itself still runs.
    // Draws overlap: a DRAW waits for g_draw_ok only, VS_UNIFORMS / VERTEX_ATTR for !g_copy_busy
    // (they write shadows), VS_STATE for nothing (the DRAW snapshots it); VS_PROGRAM and FRAME_BEGIN still drain (g_busy).
    // g_fin (level): a FLUSH or a FENCE waits for the geometry's memory writes; g_mem_ok (level) says they are all in
    // the DDR.
    input  wire          g_busy, g_rbusy, g_rwalk, g_fb_ok, g_draw_ok, g_copy_busy, g_frame_done, g_ld_done, g_render_done,
    output wire          g_fin,
    input  wire          g_mem_ok = 1'b1,
    output wire          g_render,
    output wire          g_abort,                // one cycle: the render side and the link's render FIFO give the frame up
    output wire          g_abort_soft,           // one cycle (RENDER_TIMEOUT): the render side ends the frame IN-BAND at its next item
                                                 // boundary (FRAME_END with its abort bit): B pairs it with its FLUSH as any frame
    output wire          g_resync,               // one cycle (twice RENDER_TIMEOUT, the soft end did not get out): a credit re-sync,
                                                 // whose SYNC (sync_go) then kills the frame (g_abort) on both boards
    input  wire          sync_go,                // link_a_port sends a SYNC (A's start, B restarted)
    output wire          g_frame, g_ld_start, g_param_we, g_ad_we, g_ac_we, g_st_we, g_dr_start,
    output wire [28:0]   g_ld_addr,
    output wire [29:0]   g_ad_base, g_ad_stride, g_ad_off,   // bytes (VERTEX_ATTR: the buffer's base; stride, offset)
    output wire [29:0]   g_dr_idx_base,         // byte address of index 0 (DRAW)
    output wire [2:0]    g_ad_type,             // attr_conv type code
    output wire          g_ad_norm,
    output wire [11:0]   g_ld_len, g_st_w, g_st_h,
    output wire [7:0]    g_param_idx, g_st_fsmask,
    output wire [95:0]   g_param_data, g_ac_const, g_st_vp,
    output wire [95:0]   g_st_gb,                // {gyhi, gylo, gxhi, gxlo}: the guard band's NDC bounds (VS_STATE words 9..12)
    output wire [47:0]   g_st_z,                 // {zo, zs}: the depth range (VS_STATE words 7, 8)
    output wire [47:0]   g_st_sc,                // {y1, x1, y0, x0}, 12 bits each: the draw's rectangle [x0, x1) x [y0, y1) in pixels — its
                                                 // scissor box cut to the target (VS_STATE words 13, 14 when the command has them,
                                                 // else the whole target; x1 / y1 never beyond the target)
    output wire [3:0]    g_ad_idx, g_ac_idx,
    output wire          g_ad_en, g_st_cw, g_dr_indexed, g_dr_u8,
    output wire          g_st_z0,                // VS_STATE word 4 bit 24: the clip volume 0 <= z <= w (depth reversed by the library)
    output wire [3:0]    g_st_zc,                // VS_STATE word 4 [28:25]: the draw's coarse-depth flags {INV, STRICT, CULL, OCC} (a promise
                                                 //   about its depth state, a_render's coarse depth; 0 = A culls nothing of the draw)
    output wire          g_st_lazy,              // VS_STATE word 4 bit 29: TRI items only in bands where a quad follows
    output wire          g_cz_d16,               // with g_render, from the FLUSH: the depth attachment has 16 bits
    output wire [23:0]   g_cz_init,              //   the depth every pixel starts the frame with, the largest when unknown (loaded)
    output wire          g_skip,                 //   FLUSH flags bit 10: bands with nothing binned that the clear does not reach are not walked
    output wire          g_cl_any,               //   the clear writes something B keeps in its DDR: colour with a non-zero mask, or depth /
                                                 //   stencil (a non-zero mask) into a depth-stencil image
    output wire          g_cl_sc,                //   the clear is scissored: rows g_cl_y0 <= y < g_cl_y1 (the FLUSH's box, as B reads it)
    output wire [12:0]   g_cl_y0, g_cl_y1,
    output wire [2:0]    g_ad_size, g_dr_mode,
    output wire [31:0]   g_dr_first, g_dr_count,
    output wire [1:0]    g_st_cull,
    output wire [6:0]    g_st_lw,                // the line width (pixels, Q10)
    output wire [12:0]   g_st_did
);
    // ---------------- the sequencer's phases and what it hands the other parts ----------------
    wire         s_hdr, s_subhdr, s_fields, s_wdata, s_fwd, s_guni, s_end, s_gwait, s_grwait, s_event, s_rdata;
    wire         in_batch;
    wire         e_is_err;
    wire [7:0]   e_code;
    wire [31:0]  e_a0, e_a1, e_a2;
    wire         rd_start;
    wire [31:0]  r_tag;
    wire [2:0]   g_op;
    wire [29:0]  g_base;
    wire [15:0]  fw_i, fw_len;
    // ---------------- the entry reader: the word stream and the command ----------------
    wire [31:0]  wcur;
    wire         bvalid;
    wire [15:0]  wleft, bleft, eleft;
    wire         w_nz;
    wire         load_body;
    wire         take_field, take_wd, take_fwd, take_uni, take_sub, take_skip;
    wire [7:0]   mtype;
    wire [15:0]  blen;
    wire [31:0]  mseq;
    wire [3:0]   fi, nf;
    wire [479:0] fld;
    wire [7:0]   sub_idx;
    // ---------------- buffer table ----------------
    wire         bt_we;
    wire [9:0]   bt_widx;
    wire         bt_wv;
    wire [3:0]   bt_wu;
    wire [29:0]  bt_wb, bt_ws;
    wire [9:0]   bt_ridx;
    wire         bt_rv;
    wire [3:0]   bt_ru;
    wire [29:0]  bt_rb, bt_rs;
    // ---------------- the forward stream, the senders, the geometry port, the render monitor ----------------
    wire         fw_body, fw_end;
    wire         ev_pend;
    wire         r_pend, r_fin;
    wire         gw_ok;
    wire         rerr_pend, fl_dead;
    wire [31:0]  r_seq, rerr_rt;
    wire [7:0]   r_idx;

    da_entry u_entry (.clk(clk), .rst(rst),
        .q_valid(q_valid), .q_data(q_data), .q_ready(q_ready),
        .s_hdr(s_hdr), .s_subhdr(s_subhdr), .s_fields(s_fields), .s_wdata(s_wdata), .s_fwd(s_fwd), .s_guni(s_guni), .s_end(s_end),
        .in_batch(in_batch),
        .rerr_pend(rerr_pend), .r_seq(r_seq), .r_idx(r_idx),
        .x_wd_ready(x_wd_ready), .x_wd_valid(x_wd_valid), .x_wd_data(x_wd_data),
        .f_ready(f_ready), .fw_body(fw_body),
        .wcur(wcur), .bvalid(bvalid), .wleft(wleft), .bleft(bleft), .w_nz(w_nz), .load_body(load_body),
        .take_field(take_field), .take_wd(take_wd), .take_fwd(take_fwd), .take_uni(take_uni), .take_sub(take_sub), .take_skip(take_skip),
        .mtype(mtype), .blen(blen), .mseq(mseq), .fi(fi), .nf(nf), .fld(fld), .eleft(eleft), .sub_idx(sub_idx),
        .c_hdr_wait(c_hdr_wait));

    da_seq #(.HEAP_LO(HEAP_LO), .HEAP_HI(HEAP_HI), .B_WAIT(B_WAIT)) u_seq (.clk(clk), .rst(rst),
        .q_valid(q_valid), .q_data(q_data[31:0]),
        .wcur(wcur), .wleft(wleft), .bleft(bleft), .eleft(eleft), .w_nz(w_nz), .load_body(load_body),
        .take_field(take_field), .take_wd(take_wd), .take_uni(take_uni), .take_sub(take_sub), .take_skip(take_skip),
        .mtype(mtype), .blen(blen), .fi(fi), .nf(nf), .fld(fld),
        .s_hdr(s_hdr), .s_subhdr(s_subhdr), .s_fields(s_fields), .s_wdata(s_wdata), .s_fwd(s_fwd), .s_guni(s_guni), .s_end(s_end),
        .s_gwait(s_gwait), .s_grwait(s_grwait), .s_event(s_event), .s_rdata(s_rdata),
        .in_batch(in_batch),
        .e_is_err(e_is_err), .e_code(e_code), .e_a0(e_a0), .e_a1(e_a1), .e_a2(e_a2), .ev_pend(ev_pend), .ev_done(ev_done),
        .x_cmd_valid(x_cmd_valid), .x_op(x_op), .x_addr(x_addr), .x_len(x_len), .x_seed(x_seed), .x_flags(x_flags),
        .x_cmd_ready(x_cmd_ready), .x_busy(x_busy), .x_mt_done(x_mt_done), .x_mt_errors(x_mt_errors), .x_mt_first_bad(x_mt_first_bad),
        .rd_start(rd_start), .r_tag(r_tag), .r_pend(r_pend), .r_fin(r_fin),
        .bt_we(bt_we), .bt_widx(bt_widx), .bt_wv(bt_wv), .bt_wu(bt_wu), .bt_wb(bt_wb), .bt_ws(bt_ws), .bt_ridx(bt_ridx),
        .bt_rv(bt_rv), .bt_rb(bt_rb), .bt_rs(bt_rs),
        .g_op(g_op), .g_base(g_base), .gw_ok(gw_ok),
        .g_busy(g_busy), .g_rbusy(g_rbusy), .g_frame_done(g_frame_done), .g_ld_done(g_ld_done), .g_fin(g_fin), .g_mem_ok(g_mem_ok),
        .rerr_pend(rerr_pend), .rerr_rt(rerr_rt), .fl_dead(fl_dead), .sync_go(sync_go),
        .link_ok(link_ok), .fw_i(fw_i), .fw_len(fw_len), .f_valid(f_valid), .f_last(f_last), .f_ready(f_ready),
        .c_cmds(c_cmds), .c_fwd(c_fwd), .mt_last_errors(mt_last_errors));

    buf_table u_bt (.clk(clk), .rst(rst), .we(bt_we), .widx(bt_widx), .wvalid(bt_wv), .wusage(bt_wu),
        .wbase(bt_wb), .wsize(bt_ws), .ridx(bt_ridx), .rvalid(bt_rv), .rusage(bt_ru), .rbase(bt_rb), .rsize(bt_rs));

    da_fwd u_fwd (.s_fwd(s_fwd), .fw_i(fw_i), .fw_len(fw_len),
        .sub_idx(sub_idx), .mtype(mtype), .blen(blen), .mseq(mseq), .fi(fi), .fld(fld),
        .wcur(wcur), .bvalid(bvalid), .w_nz(w_nz), .fw_body(fw_body),
        .f_valid(f_valid), .f_data(f_data), .f_len(f_len), .f_last(f_last), .f_ready(f_ready), .fw_end(fw_end));

    da_rdata u_rdata (.clk(clk), .rst(rst),
        .s_rdata(s_rdata), .rd_start(rd_start), .x_len(x_len), .r_tag(r_tag), .mseq(mseq),
        .r_pend(r_pend), .r_fin(r_fin),
        .x_rd_valid(x_rd_valid), .x_rd_data(x_rd_data), .x_rd_ready(x_rd_ready),
        .rd_req(rd_req), .rd_len(rd_len), .rd_valid(rd_valid), .rd_data(rd_data), .rd_ready(rd_ready), .rd_done(rd_done));

    da_event u_event (.clk(clk), .rst(rst),
        .s_event(s_event), .e_is_err(e_is_err), .e_code(e_code), .e_a0(e_a0), .e_a1(e_a1), .e_a2(e_a2),
        .mseq(mseq), .sub_idx(sub_idx), .ev_pend(ev_pend),
        .ev_req(ev_req), .ev_len(ev_len), .ev_valid(ev_valid), .ev_data(ev_data), .ev_ready(ev_ready), .ev_done(ev_done),
        .c_errs(c_errs), .last_err(last_err), .last_err_seq(last_err_seq));

    da_gcmd u_gcmd (.clk(clk), .rst(rst),
        .s_gwait(s_gwait), .s_guni(s_guni), .s_grwait(s_grwait), .g_op(g_op), .g_base(g_base), .gw_ok(gw_ok),
        .nf(nf), .fld(fld), .wcur(wcur), .take_uni(take_uni),
        .fl_dead(fl_dead), .sync_go(sync_go),
        .x_busy(x_busy), .x_cmd_valid(x_cmd_valid),
        .g_busy(g_busy), .g_rbusy(g_rbusy), .g_fb_ok(g_fb_ok), .g_draw_ok(g_draw_ok), .g_copy_busy(g_copy_busy), .g_mem_ok(g_mem_ok),
        .g_render(g_render),
        .g_frame(g_frame), .g_ld_start(g_ld_start), .g_param_we(g_param_we), .g_ad_we(g_ad_we), .g_ac_we(g_ac_we),
        .g_st_we(g_st_we), .g_dr_start(g_dr_start),
        .g_ld_addr(g_ld_addr), .g_ad_base(g_ad_base), .g_ad_stride(g_ad_stride), .g_ad_off(g_ad_off),
        .g_dr_idx_base(g_dr_idx_base), .g_ad_type(g_ad_type), .g_ad_norm(g_ad_norm),
        .g_ld_len(g_ld_len), .g_st_w(g_st_w), .g_st_h(g_st_h), .g_param_idx(g_param_idx), .g_st_fsmask(g_st_fsmask),
        .g_param_data(g_param_data), .g_ac_const(g_ac_const), .g_st_vp(g_st_vp), .g_st_gb(g_st_gb), .g_st_z(g_st_z),
        .g_st_sc(g_st_sc), .g_ad_idx(g_ad_idx), .g_ac_idx(g_ac_idx),
        .g_ad_en(g_ad_en), .g_st_cw(g_st_cw), .g_dr_indexed(g_dr_indexed), .g_dr_u8(g_dr_u8),
        .g_st_z0(g_st_z0), .g_st_zc(g_st_zc), .g_st_lazy(g_st_lazy),
        .g_cz_d16(g_cz_d16), .g_cz_init(g_cz_init), .g_skip(g_skip), .g_cl_any(g_cl_any), .g_cl_sc(g_cl_sc),
        .g_cl_y0(g_cl_y0), .g_cl_y1(g_cl_y1),
        .g_ad_size(g_ad_size), .g_dr_mode(g_dr_mode), .g_dr_first(g_dr_first), .g_dr_count(g_dr_count),
        .g_st_cull(g_st_cull), .g_st_lw(g_st_lw), .g_st_did(g_st_did),
        .c_gwait(c_gwait));

    da_rmon #(.RENDER_TIMEOUT(RENDER_TIMEOUT)) u_rmon (.clk(clk), .rst(rst),
        .g_render(g_render), .mseq(mseq), .sub_idx(sub_idx),
        .g_render_done(g_render_done), .g_rwalk(g_rwalk), .sync_go(sync_go),
        .g_abort(g_abort), .g_abort_soft(g_abort_soft), .g_resync(g_resync),
        .s_hdr(s_hdr), .s_grwait(s_grwait), .fw_end(fw_end),
        .rerr_pend(rerr_pend), .r_seq(r_seq), .rerr_rt(rerr_rt), .r_idx(r_idx), .fl_dead(fl_dead));
endmodule
`default_nettype wire
