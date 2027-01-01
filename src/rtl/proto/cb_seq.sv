// cb_seq — board B command processor: the sequencer. Holds the state machine that takes a command's words and
// executes it, and decides every step: it reads levels (the command in hand, the other parts' verdicts and done
// reports, the engines' handshakes) and gives each part a strobe in the cycle it decides that part's step. It holds no
// data of the command: only the state, the descriptor subroutine's return state, the image-table read's wait toggle
// and the mark that the command may run beside the copy engine's job.
// Ports:
//   the command stream's handshake (c_valid, c_first, c_last; c_ready out), sync_wipe, h_active (the bring-up harness
//     has the shared engines)
//   levels in: the command in hand (cb_intake: type, length, fields, got_last, cm_old, the checks xc_*), ev_pend
//     (cb_status), the verdicts of cb_img / cb_buf / cb_xjob / cb_flush / cb_disp, the done reports and handshakes of
//     the divider, img_geom, the engines, the event sender, the payload streamer, the DRAW_STATE builder and the
//     READ_DATA chunker
//   strobes out, each one cycle, in the cycle of the decision: to cb_intake (w0_take, w1_take, f_take, dr_last,
//     f_clr), cb_status (ev_ld with the event's code and words, ev_clr, the counters' increments), cb_disp, cb_xcmd,
//     cb_buf, cb_img, cb_xjob, cb_flush (named in those parts' headers), and the jobs of the attached parts: the
//     payload streamer's count (pl_ld, pl_n, pl_clr_k, dpad_clr) and sink (sk_*: levels), the builder (ds_ld,
//     ds_ld_n, ds_go), the chunker (rc_ld, rc_ld_ri, rc_go), the event sender (ev_go, pres_new)
//   levels out: busy, in_cmd (a command is in hand)
// A command starts after the previous one has finished — except that COPY_IMAGE and FILL_IMAGE end once their job is
// handed to the copy engine. While the engine has a job, DRAW_STATE, CURSOR, CURSOR_POS, SET_PALETTE, CREATE_IMAGE,
// CREATE_BUFFER, DESTROY and further COPY / FILL_IMAGEs go on; every other command waits until it has finished.
`default_nettype none
module cb_seq
    import img_pkg::*;
    import fb_pkg::*;
    import cb_pkg::*;
(
    input  wire         clk, rst,
    // the command stream
    input  wire         c_valid, c_first, c_last,
    output wire         c_ready,
    input  wire         sync_wipe,
    input  wire         h_active,
    output wire         busy,
    // the command in hand (cb_intake)
    input  wire [7:0]   mtype,
    input  wire [15:0]  blen,
    input  wire [287:0] f_v,
    input  wire         got_last, cm_old, f_more, f_end, nf_z,
    input  wire         xc_len_bad,
    input  wire         xc_sm_bad, xc_hp_bad, xc_dsl_bad, xc_dsr_bad, xc_brd_bad, xc_mt_bad, xc_rd0,
    input  wire         xc_pal_rng, xc_pal_len, xc_cs_len, xc_cs_rng, xc_cur_bad,
    output reg          w0_take, w1_take, f_take, dr_last, f_clr,
    output wire         in_cmd,
    // the command's event, the counters (cb_status)
    input  wire         ev_pend,
    output reg          ev_ld,
    output reg  [7:0]   ev_code_d,
    output reg  [31:0]  ev_a0_d, ev_a1_d, ev_a2_d,
    output reg          ev_clr, cmd_inc, err_inc, img_inc, draw_inc,
    // the event sender
    input  wire         e_valid, pd_v, op_v, pres_done,
    output wire         ev_go, pres_new,
    // the display (cb_disp, disp_b / disp_ctl_b)
    input  wire         mode_busy, mode_done, mode_ok, video_on, pal_busy,
    input  wire [2:0]   set_mode_id,
    input  wire         hold_to, pal_pub,
    output reg          sm_ld, sm_go, pres_ld, hold_clr, hold_inc, pal_go,
    output reg          cur_show, cur_hide, cur_move, cur_pos,
    // the memory engine's command (cb_xcmd, xfer_lin)
    input  wire         x_cmd_ready, x_busy, x_mt_done,
    input  wire [31:0]  x_mt_errors,
    input  wire [29:0]  x_mt_first_bad,
    input  wire         x_cmd_valid,
    input  wire [1:0]   x_op,
    input  wire [29:0]  x_len,
    input  wire         dw_mode,
    output reg          x_ld_ds, x_ld_mem, x_ld_wb, x_ld_rb, x_go, x_rel, dw_clr,
    // B buffers (cb_buf)
    input  wire         bq_v, wb_rng, rb_rng,
    input  wire [15:0]  bl8,
    output reg          bt_new, bt_del, bt_rd, buf1, buf2,
    // images (cb_img), the level geometry, the divider
    input  wire         pres_ok, ds2_bad_h, ds2_bad_r, ds3_bad, ci_bad_rng, ci_bad_heap, ci_heap_ovf,
    input  wire [5:0]   dfmt,
    input  wire [31:0]  ds_det,
    input  wire         g_done, dv_done,
    output reg          it_rd_h, it_rd_f6, it_del, dc_ld,
    output reg  [31:0]  dc_w,
    output reg          ds2, ds2_g, ci0, ci0a, ci_g, ci2,
    // the image engines' jobs (cb_xjob, img_write, img_xfer)
    input  wire         iw_cmd_ready, iw_busy, iw_cmd_valid,
    input  wire         xf_cmd_ready, xf_busy, xf_cmd_valid, xq_busy,
    input  wire         t_bad, wi4_rem, wi4_none, wi4_rng, ri4_rng,
    input  wire         cp_fmt_bad, cp_bad_f, cp_bad_len, cp_bad_s, cp_bad_d, cp_fast, dvi_last, cl_bad,
    input  wire [31:0]  cl_xy,
    input  wire [15:0]  pbytes,
    output reg          wi3, wi4, wi5, wi6, wi7, ri3, ri4, ri5, fi4,
    output reg          cp2, cp3_fast, cp3_div, cp4, cp5, cp6, cp7, cp9,
    // FLUSH (cb_flush, b_render)
    input  wire         fl2_bad_h, fl2_bad_r, fl4_bad_h, fl4_bad_r,
    input  wire         fl_err,
    input  wire [7:0]   fl_ecode,
    input  wire [31:0]  fl_edet,
    input  wire         rd_done, rd_frame_err,
    output reg          fl_new, fl2_ld, fl_ds0, fl4_ld, fl_fail, fl_disc, fl_go,
    output wire [7:0]   fl_code_d,
    output wire [31:0]  fl_det_d,
    // the payload streamer
    input  wire         dleft_z, dpad, d_take, d_pad,
    output wire         pl_ld,
    output wire [15:0]  pl_n,
    output wire         pl_clr_k, dpad_clr,
    output wire         sk_x, sk_iw, sk_pal, sk_cs, sk_cp,
    // the DRAW_STATE builder
    input  wire         h_take, dw_pass, ds_fin, ds_err,
    input  wire [7:0]   ds_ecode,
    input  wire [31:0]  ds_edet,
    input  wire         ds_pl_ld,
    input  wire [15:0]  ds_pl_n,
    output wire         ds_ld,
    output wire [6:0]   ds_ld_n,
    output wire         ds_go,
    // the READ_DATA chunker
    input  wire         rc_done,
    output wire         rc_ld, rc_ld_ri, rc_go
);
    reg rst_q = 1'b1;                               // the part's own reset register
    always @(posedge clk) rst_q <= rst;

    typedef enum logic [6:0] {
        S_W0, S_W1, S_F, S_EXEC0, S_EXEC, S_DRAIN, S_EV,
        S_MODE, S_MODEW, S_PRES1, S_PRES2, S_PRES3, S_HOLD,
        S_CI0, S_CI0A, S_CI0B, S_CI1, S_CI2,
        S_X, S_MWD, S_XWAIT, S_MTW,
        S_DS1, S_DS2, S_DS3,                                       // descriptor check + level geometry (subroutine)
        S_WI3, S_WI4, S_WI5, S_WI6, S_WI7, S_WI8, S_WID, S_WIW,
        S_RI3, S_RI4, S_RI5,
        S_FI3, S_FI4,
        S_CP2, S_CP3, S_CP4, S_CP5, S_CP6, S_CP7, S_CP8, S_CP9,
        S_PALD, S_PALP, S_PALW,
        S_CSD,
        S_BUF1, S_BUF2, S_BUF3,                                    // B buffer lookup (WRITE / READ_BUFFER)
        S_RD,                                                      // READ_DATA packets (the chunker)
        S_DWW,                                                     // DRAW_STATE bucket (the builder)
        S_FL1, S_FL2, S_FL3, S_FL4, S_FLW                          // FLUSH
    } st_t;
    st_t        st, ret_st;
    st_t        st_n, ret_n;
    reg         it_w, it_w_n;                       // the image-table read's second wait cycle (img_table port 2 has the block
                                                    // RAM's output register: ridx, two cycles, the descriptor)
    // the command in hand may go on beside the copy engine's job (set in S_EXEC0)
    reg         xq_pass, xq_pass_n;

    wire [31:0] f [0:8];
    genvar gi;
    generate for (gi = 0; gi < 9; gi = gi + 1) begin : FV
        assign f[gi] = f_v[32*gi +: 32];
    end endgenerate

    assign busy   = (st != S_W0) || xf_cmd_valid || xf_busy;
    assign in_cmd = (st != S_W0);
    assign c_ready = (st == S_W0) || (st == S_W1 && !got_last) || (st == S_F && f_more && !got_last) ||
                     (st == S_DRAIN && !got_last) || d_take || h_take;

    // ---------------- field views ----------------
    wire [15:0] hnd     = f[0][15:0];
    wire        h_img   = hnd[15] && hnd[14] && hnd[13:10] == 4'h0;
    wire        h_buf   = f[0][15] && !f[0][14] && f[0][13:10] == 4'h0;
    wire [31:0] ci_base = f[1];
    wire [7:0]  t_tf    = f[1][7:0];
    wire        cp_list = f[6][6];
    // A FLUSH older than a wiping SYNC (its first word was in the command buffer then, or the command was in progress)
    // owns NO frame any more: the SYNC emptied the render buffer, and board A drops every frame whose FLUSH it forwarded
    // before the SYNC. It must not start b_render, which would take the next frame's stream (one frame behind) or wait
    // for ever (a deadlock). Board A reports ERR_RENDER for it; nothing here.
    wire        fl_orphan = cm_old || sync_wipe;

    // ---------------- the ways a step ends, as values the decision below assigns ----------------
    // an error event {1, code, detail}; an event {1, code, a0, a1, a2}; a failed FLUSH check {1, code, detail}
    function automatic [40:0] error(input [7:0] code, input [31:0] detail);
        error = {1'b1, code, detail};
    endfunction
    function automatic [104:0] event4(input [7:0] code, input [31:0] a0, input [31:0] a1, input [31:0] a2);
        event4 = {1'b1, code, a0, a1, a2};
    endfunction
    function automatic [40:0] flush_fail(input [7:0] code, input [31:0] detail);
        flush_fail = {1'b1, code, detail};
    endfunction
    reg  [40:0]  er;                                // the command ends with an error event
    reg  [104:0] ev4;                               // the command ends with an event
    reg          fin;                               // the command ends
    reg  [40:0]  ff;                                // a FLUSH check failed
    reg          fgo;                               // a FLUSH passed its checks
    reg          dc_req;                            // the descriptor subroutine is called on dc_wv, to return to dc_ret
    reg  [31:0]  dc_wv;
    st_t         dc_ret;
    assign fl_code_d = ff[39:32];
    assign fl_det_d  = ff[31:0];

    // ---------------- the decision of this cycle ----------------
    always_comb begin
        st_n = st; ret_n = ret_st; it_w_n = it_w; xq_pass_n = xq_pass;
        w0_take = 1'b0; w1_take = 1'b0; f_take = 1'b0; dr_last = 1'b0; f_clr = 1'b0;
        ev_ld = 1'b0; ev_code_d = 8'h0; ev_a0_d = 32'h0; ev_a1_d = 32'h0; ev_a2_d = 32'h0;
        ev_clr = 1'b0; cmd_inc = 1'b0; err_inc = 1'b0; img_inc = 1'b0; draw_inc = 1'b0;
        sm_ld = 1'b0; sm_go = 1'b0; pres_ld = 1'b0; hold_clr = 1'b0; hold_inc = 1'b0; pal_go = 1'b0;
        cur_show = 1'b0; cur_hide = 1'b0; cur_move = 1'b0; cur_pos = 1'b0;
        x_ld_ds = 1'b0; x_ld_mem = 1'b0; x_ld_wb = 1'b0; x_ld_rb = 1'b0; x_go = 1'b0; x_rel = 1'b0; dw_clr = 1'b0;
        bt_new = 1'b0; bt_del = 1'b0; bt_rd = 1'b0; buf1 = 1'b0; buf2 = 1'b0;
        it_rd_h = 1'b0; it_rd_f6 = 1'b0; it_del = 1'b0; dc_ld = 1'b0; dc_w = 32'h0;
        ds2 = 1'b0; ds2_g = 1'b0; ci0 = 1'b0; ci0a = 1'b0; ci_g = 1'b0; ci2 = 1'b0;
        wi3 = 1'b0; wi4 = 1'b0; wi5 = 1'b0; wi6 = 1'b0; wi7 = 1'b0; ri3 = 1'b0; ri4 = 1'b0; ri5 = 1'b0; fi4 = 1'b0;
        cp2 = 1'b0; cp3_fast = 1'b0; cp3_div = 1'b0; cp4 = 1'b0; cp5 = 1'b0; cp6 = 1'b0; cp7 = 1'b0; cp9 = 1'b0;
        fl_new = 1'b0; fl2_ld = 1'b0; fl_ds0 = 1'b0; fl4_ld = 1'b0; fl_fail = 1'b0; fl_disc = 1'b0; fl_go = 1'b0;
        er = '0; ev4 = '0; fin = 1'b0; ff = '0; fgo = 1'b0; dc_req = 1'b0; dc_wv = 32'h0; dc_ret = S_W0;
        if (!rst_q) begin
            case (st)
                // ---------------- intake ----------------
                S_W0: if (c_valid && c_first) begin
                    w0_take = 1'b1; it_w_n = 1'b0;
                    ev_clr = 1'b1; dw_clr = 1'b1;
                    st_n = S_W1;
                end
                S_W1: begin
                    if (got_last) st_n = S_EXEC0;
                    else if (c_valid) begin
                        w1_take = 1'b1;
                        st_n = (nf_z || c_last) ? S_EXEC0 : S_F;
                    end
                end
                S_F: begin
                    if (c_valid && f_more && !got_last) begin
                        f_take = 1'b1;
                        if (f_end || c_last) st_n = S_EXEC0;
                    end
                end
                S_EXEC0: begin                                         // the intake's xc_* checks settle
                    xq_pass_n = mtype == T_COPY_IMAGE || mtype == T_FILL_IMAGE || mtype == T_DRAW_STATE || mtype == T_CURSOR ||
                                mtype == T_CURSOR_POS || mtype == T_SET_PALETTE || mtype == T_CREATE_IMAGE ||
                                mtype == T_CREATE_BUFFER || mtype == T_DESTROY;
                    st_n = S_EXEC;
                end
                // a command that may not go on beside the copy engine's job waits until the engine has finished
                S_EXEC: if (!h_active && !(xq_busy && !xq_pass)) begin
                    cmd_inc = 1'b1;
                    if (xc_len_bad) er = error(ERR_LEN, {16'h0, blen});
                    else case (mtype)
                        T_SET_MODE: begin
                            if (xc_sm_bad) er = error(ERR_RANGE, f[0]);
                            else begin sm_ld = 1'b1; st_n = S_MODE; end
                        end
                        T_PRESENT: begin
                            if (!h_img) er = error(ERR_HANDLE, f[0]);
                            else begin it_rd_h = 1'b1; st_n = S_PRES1; end
                        end
                        T_FENCE: ev4 = event4(EV_FENCE, f[0], 32'h0, 32'h0);
                        T_DESTROY: begin
                            if (h_img) begin it_del = 1'b1; fin = 1'b1; end
                            else if (h_buf) begin bt_del = 1'b1; fin = 1'b1; end
                            else er = error(ERR_HANDLE, f[0]);
                        end
                        T_CREATE_BUFFER: begin
                            if (!h_buf) er = error(ERR_HANDLE, f[0]);
                            else if (xc_hp_bad) er = error(ERR_HEAP, f[1]);
                            else begin bt_new = 1'b1; fin = 1'b1; end
                        end
                        T_WRITE_BUFFER, T_READ_BUFFER: begin
                            if (!h_buf) er = error(ERR_HANDLE, f[0]);
                            else begin bt_rd = 1'b1; st_n = S_BUF1; end
                        end
                        T_DRAW_STATE: begin
                            if (xc_dsl_bad) er = error(ERR_LEN, {16'h0, blen});
                            else if (xc_dsr_bad) er = error(ERR_RANGE, f[0]);
                            else begin                  // (the builder takes the uniform count, the streamer 11 words: ds_ld / pl_ds)
                                x_ld_ds = 1'b1;
                                st_n = S_X;
                            end
                        end
                        T_FLUSH: begin
                            fl_new = 1'b1;
                            if (!h_img) ff = flush_fail(ERR_HANDLE, f[0]);
                            else begin it_rd_h = 1'b1; st_n = S_FL1; end
                        end
                        T_CREATE_IMAGE: begin
                            if (!h_img) er = error(ERR_HANDLE, f[0]);
                            else st_n = S_CI0;
                        end
                        T_MEM_WRITE, T_MEM_READ, T_MEMTEST: begin
                            if (xc_brd_bad) er = error(ERR_BOARD, f[0]);
                            else if (mtype == T_MEMTEST && xc_mt_bad) er = error(ERR_LEN, f[2]);
                            else if (mtype == T_MEM_READ && xc_rd0) fin = 1'b1;
                            else begin                  // (the payload count: pl_mw; the chunker's read: rc_ld_mr)
                                x_ld_mem = 1'b1;
                                st_n = S_X;
                            end
                        end
                        T_WRITE_IMAGE, T_READ_IMAGE, T_FILL_IMAGE: begin
                            dc_req = 1'b1; dc_wv = f[0];
                            dc_ret = (mtype == T_WRITE_IMAGE) ? S_WI3 : (mtype == T_READ_IMAGE) ? S_RI3 : S_FI3;
                        end
                        T_COPY_IMAGE: begin dc_req = 1'b1; dc_wv = f[0]; dc_ret = S_CP2; end
                        T_SET_PALETTE: begin
                            if (xc_pal_rng) er = error(ERR_RANGE, f[0]);
                            else if (xc_pal_len) er = error(ERR_LEN, {16'h0, blen});
                            else st_n = S_PALD;         // (the payload count and index: pl_pal)
                        end
                        T_CURSOR: case (f[0][7:0])
                            CUR_SHAPE: begin
                                if (xc_cs_len) er = error(ERR_LEN, {16'h0, blen});
                                else if (xc_cs_rng) er = error(ERR_RANGE, f[1]);
                                else st_n = S_CSD;      // (the payload count and index: pl_cs)
                            end
                            CUR_SHOW: begin
                                if (xc_cur_bad) er = error(ERR_RANGE, f[0]);
                                else begin cur_show = 1'b1; fin = 1'b1; end
                            end
                            CUR_HIDE: begin cur_hide = 1'b1; fin = 1'b1; end
                            CUR_MOVE: begin cur_move = 1'b1; fin = 1'b1; end
                            default: er = error(ERR_RANGE, f[0]);
                        endcase
                        T_CURSOR_POS: begin cur_pos = 1'b1; fin = 1'b1; end
                        default: er = error(ERR_TYPE, 32'h0);
                    endcase
                end
                // ---------------- end of a command: drop unread words, send its event ----------------
                S_DRAIN: begin
                    if (c_valid && !got_last && c_last) dr_last = 1'b1;
                    if (got_last) begin st_n = ev_pend ? S_EV : S_W0; f_clr = 1'b1; end
                end
                S_EV: if (!e_valid && !pd_v) begin            // (the event sender takes the event: ev_go)
                    ev_clr = 1'b1; st_n = S_W0;
                end
                // ---------------- SET_MODE ----------------
                S_MODE: if (!mode_busy) begin sm_go = 1'b1; st_n = S_MODEW; end
                S_MODEW: if (mode_done) begin
                    if (mode_ok) ev4 = event4(EV_MODE, {29'h0, set_mode_id}, 32'h0, 32'h0);
                    else er = error(ERR_MODE, {29'h0, set_mode_id});
                end
                // ---------------- PRESENT ----------------
                S_PRES1: begin it_w_n = ~it_w; if (it_w) st_n = S_PRES2; end   // table read latency (two cycles)
                S_PRES2: if (!pres_done && !pd_v) begin             // never coincide with a completion report
                    if (!pres_ok) er = error(ERR_HANDLE, f[0]);
                    else begin                                      // (the event sender records the present: pres_new)
                        pres_ld = 1'b1;
                        st_n = S_PRES3;
                    end
                end
                S_PRES3: begin hold_clr = 1'b1; if (f[0][17]) st_n = S_HOLD; else fin = 1'b1; end   // flags bit 1: hold
                S_HOLD: begin
                    hold_inc = 1'b1;
                    if (!op_v || !video_on || hold_to) fin = 1'b1;
                end
                // ---------------- CREATE_IMAGE ----------------
                S_CI0: begin ci0 = 1'b1; st_n = S_CI0A; end
                S_CI0A: begin ci0a = 1'b1; st_n = S_CI0B; end
                S_CI0B: begin
                    if (ci_bad_rng) er = error(ERR_RANGE, f[2]);
                    else if (ci_bad_heap) er = error(ERR_HEAP, ci_base);
                    else begin ci_g = 1'b1; st_n = S_CI1; end
                end
                S_CI1: if (g_done) begin
                    if (ci_heap_ovf) er = error(ERR_HEAP, ci_base);
                    else st_n = S_CI2;
                end
                S_CI2: begin
                    ci2 = 1'b1;
                    img_inc = 1'b1;
                    fin = 1'b1;
                end
                // ---------------- MEM_WRITE / MEM_READ / MEMTEST on xfer_lin ----------------
                S_X: if (x_cmd_ready && !x_cmd_valid) begin
                    x_go = 1'b1;
                    case (x_op)                                 // (the builder / the chunker start: ds_go / rc_go)
                        OP_WRITE: st_n = dw_mode ? S_DWW : S_MWD;
                        OP_READ:  st_n = S_RD;
                        default:  st_n = S_MTW;
                    endcase
                end
                S_MWD: if (dleft_z && !d_take && !d_pad) st_n = S_XWAIT;
                S_XWAIT: if (!x_busy && !x_cmd_valid && !xf_busy && !xf_cmd_valid) begin
                    if (dpad) er = error(ERR_LEN, {16'h0, blen}); else fin = 1'b1;
                end
                S_RD: if (rc_done) st_n = S_XWAIT;             // every READ_DATA packet is out
                S_MTW: if (x_mt_done) ev4 = event4(EV_MEMTEST, x_mt_errors, {2'b00, x_mt_first_bad}, {2'b00, x_len});
                // ---------------- descriptor subroutine: valid single-sample image, level / layer, geometry --------
                S_DS1: begin it_w_n = ~it_w; if (it_w) st_n = S_DS2; end     // table read latency (two cycles)
                S_DS2: begin
                    ds2 = 1'b1;
                    if (ds2_bad_h) er = error(ERR_HANDLE, ds_det);
                    else if (ds2_bad_r) er = error(ERR_RANGE, ds_det);
                    else begin
                        ds2_g = 1'b1; st_n = S_DS3;
                    end
                end
                S_DS3: if (g_done) begin
                    if (ds3_bad) er = error(ERR_RANGE, ds_det);
                    else st_n = ret_st;
                end
                // ---------------- WRITE_IMAGE ----------------
                S_WI3: begin
                    if (!tf_known(t_tf) || f[1][31:8] != 24'h0 || (raw_only(dfmt) && t_tf != TF_RAW)) er = error(ERR_RANGE, f[0]);
                    else if (t_bad)
                        er = error(ERR_RANGE, f[2]);
                    else begin
                        wi3 = 1'b1;
                        st_n = S_WI4;
                    end
                end
                S_WI4: if (dv_done) begin
                    if (wi4_rem) er = error(ERR_LEN, {16'h0, blen});
                    else if (wi4_none) fin = 1'b1;                                // no pixels: nothing to do
                    else if (wi4_rng) er = error(ERR_RANGE, f[4]);
                    else begin
                        wi4 = 1'b1;
                        st_n = S_WI5;
                    end
                end
                S_WI5: if (dv_done) begin wi5 = 1'b1; st_n = S_WI6; end
                S_WI6: begin
                    wi6 = 1'b1;
                    st_n = S_WI7;
                end
                S_WI7: if (iw_cmd_ready) begin                // (the payload count: pl_wi)
                    wi7 = 1'b1;
                    st_n = S_WI8;
                end
                S_WI8: st_n = S_WID;                         // the engine has taken the command
                S_WID: if (dleft_z && !d_take && !d_pad) st_n = S_WIW;
                S_WIW: if (!iw_busy && !iw_cmd_valid) begin
                    if (dpad) er = error(ERR_LEN, {16'h0, blen}); else fin = 1'b1;
                end
                // ---------------- READ_IMAGE ----------------
                S_RI3: begin
                    if (!tf_known(t_tf) || f[1][31:8] != 24'h0 || (raw_only(dfmt) && t_tf != TF_RAW)) er = error(ERR_RANGE, f[0]);
                    else if (t_bad)
                        er = error(ERR_RANGE, f[2]);
                    else begin
                        ri3 = 1'b1;
                        st_n = S_RI4;
                    end
                end
                S_RI4: if (dv_done) begin
                    if (ri4_rng)
                        er = error(ERR_RANGE, f[4]);
                    else begin
                        ri4 = 1'b1;
                        st_n = S_RI5;
                    end
                end
                S_RI5: if (xf_cmd_ready && !xf_cmd_valid) begin
                    ri5 = 1'b1;
                    st_n = S_RD;                             // (the chunker's read and start: rc_ld_ri)
                end
                // ---------------- FILL_IMAGE ----------------
                S_FI3: begin
                    // (RGBA4444 / RGBA5551 fill whole pixels: the engine's channel masks are RGB565's)
                    if (!tf_known(t_tf) || (raw_only(dfmt) && t_tf != TF_RAW) ||
                        ((dfmt == FMT_RGBA4444 || dfmt == FMT_RGBA5551) && f[1][11:8] != 4'hF)) er = error(ERR_RANGE, f[0]);
                    else if (t_bad)
                        er = error(ERR_RANGE, f[2]);
                    else st_n = S_FI4;
                end
                S_FI4: if (!xf_cmd_valid) begin                // the job waits in the xf_* registers until the engine takes it
                    fi4 = 1'b1;
                    fin = 1'b1;
                end
                // ---------------- COPY_IMAGE ----------------
                S_CP2: begin                                 // source checked: keep its level, check the destination
                    cp2 = 1'b1;
                    dc_req = 1'b1; dc_wv = f[1]; dc_ret = S_CP3;
                end
                S_CP3: begin
                    if (cp_fmt_bad || cp_bad_f) er = error(ERR_RANGE, f[6]);
                    else if (cp_bad_len) er = error(ERR_LEN, {16'h0, blen});
                    else if (cp_bad_s) er = error(ERR_RANGE, f[3]);           // (registered a cycle ahead)
                    else if (cp_bad_d) er = error(ERR_RANGE, f[5]);
                    else if (cp_fast) begin                               // 1:1 or a tile: the walk's steps without dividing
                        cp3_fast = 1'b1;
                        st_n = S_CP5;                                     // (the list's payload count: pl_cp)
                    end else begin
                        // DDA divisions (no list: the payload count 0, pl_cp)
                        cp3_div = 1'b1; st_n = S_CP4;
                    end
                end
                S_CP4: if (dv_done) begin
                    cp4 = 1'b1;
                    if (dvi_last) st_n = S_CP5;
                end
                // the job into the xf_* registers once they are free (the engine took the one before); the command ends
                // there, or goes on with its list
                S_CP5: if (!xf_cmd_valid) begin
                    cp5 = 1'b1;
                    if (dleft_z) fin = 1'b1; else st_n = S_CP6;
                end
                // ---------------- COPY_IMAGE's list: a pair, its checks, its job ----------------
                S_CP6: if (d_take) begin cp6 = 1'b1; st_n = S_CP7; end
                       else if (got_last) er = error(ERR_LEN, {16'h0, blen});
                S_CP7: if (d_take) begin cp7 = 1'b1; st_n = S_CP8; end
                       else if (got_last) er = error(ERR_LEN, {16'h0, blen});
                S_CP8: st_n = S_CP9;                                        // cl_bad settles
                S_CP9: if (cl_bad) er = error(ERR_RANGE, cl_xy);
                       else if (!xf_cmd_valid) begin
                    cp9 = 1'b1;
                    if (dleft_z) fin = 1'b1; else st_n = S_CP6;
                end
                // ---------------- SET_PALETTE ----------------
                S_PALD: if (dleft_z && !d_take) st_n = S_PALP;
                S_PALP: if (!pal_busy) begin pal_go = 1'b1; st_n = S_PALW; end
                S_PALW: if (!pal_busy && !pal_pub) fin = 1'b1;
                // ---------------- CURSOR SHAPE ----------------
                S_CSD: if (dleft_z && !d_take) fin = 1'b1;
                // ---------------- WRITE / READ_BUFFER (B buffers) ----------------
                S_BUF1: begin buf1 = 1'b1; st_n = S_BUF2; end                 // table read latency
                S_BUF2: begin buf2 = 1'b1; st_n = S_BUF3; end                 // the read registered
                S_BUF3: begin
                    if (!bq_v) er = error(ERR_HANDLE, f[0]);
                    else if (mtype == T_WRITE_BUFFER) begin
                        if (wb_rng) er = error(ERR_RANGE, f[1]);
                        else begin                                    // (the payload count: pl_wb)
                            x_ld_wb = 1'b1;
                            st_n = S_X;
                        end
                    end else begin
                        if (f[2] == 0) fin = 1'b1;
                        else if (rb_rng) er = error(ERR_RANGE, f[1]);
                        else begin                                    // (the chunker's read: rc_ld_rb)
                            x_ld_rb = 1'b1;
                            st_n = S_X;
                        end
                    end
                end
                // ---------------- DRAW_STATE: the bucket (the builder) ----------------
                S_DWW: if (ds_fin) begin                      // xfer_lin has written the bucket
                    if (ds_err) er = error(ds_ecode, ds_edet);
                    else if (dpad) er = error(ERR_LEN, {16'h0, blen});
                    else begin draw_inc = 1'b1; fin = 1'b1; end
                end
                // ---------------- FLUSH: one frame of the render stream into the image ----------------
                S_FL1: begin it_w_n = ~it_w; if (it_w) st_n = S_FL2; end     // table read latency (two cycles)
                S_FL2: begin                                 // the colour image
                    if (fl2_bad_h) ff = flush_fail(ERR_HANDLE, f[0]);
                    else if (fl2_bad_r)
                        ff = flush_fail(ERR_RANGE, f[0]);
                    else begin
                        fl2_ld = 1'b1;
                        if (f[6][15:0] == 16'h0) begin fl_ds0 = 1'b1; fgo = 1'b1; end
                        else if (!(f[6][15] && f[6][14] && f[6][13:10] == 4'h0)) ff = flush_fail(ERR_HANDLE, f[6]);
                        else begin it_rd_f6 = 1'b1; st_n = S_FL3; end
                    end
                end
                S_FL3: begin it_w_n = ~it_w; if (it_w) st_n = S_FL4; end     // table read latency (two cycles)
                S_FL4: begin                                 // the depth-stencil image: D24S8, the colour image's size
                    if (fl4_bad_h) ff = flush_fail(ERR_HANDLE, f[6]);
                    else if (fl4_bad_r)
                        ff = flush_fail(ERR_RANGE, f[6]);
                    else begin
                        fl4_ld = 1'b1;
                        fgo = 1'b1;
                    end
                end
                S_FLW: if (rd_done) begin                      // (a discarded frame: the error after it)
                    if (fl_err) er = error(fl_ecode, fl_edet);
                    else if (rd_frame_err) er = error(ERR_SHADER, f[0]);   // the frame is written, with holes: the GL error
                    else fin = 1'b1;
                end
                default: begin st_n = S_W0; f_clr = 1'b1; end
            endcase
            // the descriptor subroutine's call: w = {layer, level, handle}
            if (dc_req) begin
                if (!(dc_wv[15] && dc_wv[14] && dc_wv[13:10] == 4'h0)) er = error(ERR_HANDLE, dc_wv);
                else begin
                    dc_ld = 1'b1; dc_w = dc_wv;
                    ret_n = dc_ret; st_n = S_DS1;
                end
            end
            // a FLUSH that fails its checks still owns one frame of the render stream (board A streams it regardless):
            // b_render consumes that frame and drops it, then the error goes out (no stale beats in front of the next frame)
            if (ff[40]) begin
                fl_fail = 1'b1;
                if (fl_orphan) er = ff; else begin fl_disc = 1'b1; fl_go = 1'b1; st_n = S_FLW; end
            end
            if (fgo) begin
                if (fl_orphan) fin = 1'b1; else begin fl_go = 1'b1; st_n = S_FLW; end
            end
            // the command ends: with an error event, with an event, or with none
            if (er[40]) begin
                ev_ld = 1'b1; ev_code_d = EV_ERROR; ev_a0_d = {24'h0, er[39:32]}; ev_a1_d = {24'h0, mtype}; ev_a2_d = er[31:0];
                err_inc = 1'b1; x_rel = 1'b1; st_n = S_DRAIN;
            end
            if (ev4[104]) begin
                ev_ld = 1'b1; ev_code_d = ev4[103:96]; ev_a0_d = ev4[95:64]; ev_a1_d = ev4[63:32]; ev_a2_d = ev4[31:0];
                x_rel = 1'b1; st_n = S_DRAIN;
            end
            if (fin) begin
                x_rel = 1'b1; st_n = S_DRAIN;
            end
        end
    end

    always @(posedge clk) begin
        if (rst_q) begin
            st <= S_W0; it_w <= 1'b0; xq_pass <= 1'b0;
        end else begin
            st <= st_n; ret_st <= ret_n; it_w <= it_w_n; xq_pass <= xq_pass_n;
        end
    end

    // ---------------- the attached parts' jobs, started by the decisions of this cycle ----------------
    // S_EXEC goes on with the command in hand (no length error): the branches below mirror its case
    wire        ex_go  = !rst_q && (st == S_EXEC) && !h_active && !(xq_busy && !xq_pass) && !xc_len_bad;
    // the payload streamer's word count: DRAW_STATE's 11 passed-through words, MEM_WRITE, SET_PALETTE, CURSOR SHAPE,
    // WRITE_IMAGE (its command taken by img_write), COPY_IMAGE's list (0 without one), WRITE_BUFFER, DRAW_STATE's uniforms
    wire        pl_ds  = ex_go && mtype == T_DRAW_STATE && !xc_dsl_bad && !xc_dsr_bad;
    wire        pl_mw  = ex_go && mtype == T_MEM_WRITE && !xc_brd_bad;
    wire        pl_pal = ex_go && mtype == T_SET_PALETTE && !xc_pal_rng && !xc_pal_len;
    wire        pl_cs  = ex_go && mtype == T_CURSOR && f[0][7:0] == CUR_SHAPE && !xc_cs_len && !xc_cs_rng;
    wire        pl_wi  = !rst_q && (st == S_WI7) && iw_cmd_ready;
    wire        pl_cp  = !rst_q && (st == S_CP3) && !(cp_fmt_bad || cp_bad_f) &&
                         !cp_bad_len && !cp_bad_s && !cp_bad_d;
    wire        pl_wb  = !rst_q && (st == S_BUF3) && bq_v && mtype == T_WRITE_BUFFER && !wb_rng;
    assign      pl_ld  = pl_ds || pl_mw || pl_pal || pl_cs || pl_wi || pl_cp || pl_wb || ds_pl_ld;
    assign      pl_n   = pl_ds  ? 16'd11 :
                         pl_mw  ? 16'((blen - 16'd8 + 16'd3) >> 2) :
                         pl_pal ? f[0][31:16] :
                         pl_cs  ? 16'((blen - 16'd8) >> 2) :
                         pl_wi  ? 16'((pbytes + 16'd3) >> 2) :
                         pl_cp  ? ((cp_fast && cp_list) ? 16'((blen - 16'd36) >> 2) : 16'd0) :
                         pl_wb  ? 16'((bl8 + 16'd3) >> 2) : ds_pl_n;
    assign      pl_clr_k = pl_pal || pl_cs;
    assign      dpad_clr = !rst_q && st == S_W0 && c_valid && c_first;
    assign      sk_x   = (st == S_MWD) || dw_pass;
    assign      sk_iw  = st == S_WID;
    assign      sk_pal = st == S_PALD;
    assign      sk_cs  = st == S_CSD;
    assign      sk_cp  = (st == S_CP6) || (st == S_CP7);
    // the READ_DATA chunker's read: MEM_READ, READ_BUFFER (from xfer_lin), READ_IMAGE (from img_xfer, with its start)
    wire        rc_ld_mr = ex_go && mtype == T_MEM_READ && !xc_brd_bad && !xc_rd0;
    wire        rc_ld_rb = !rst_q && (st == S_BUF3) && bq_v && mtype != T_WRITE_BUFFER && f[2] != 0 && !rb_rng;
    assign      rc_ld_ri = !rst_q && (st == S_RI5) && xf_cmd_ready && !xf_cmd_valid;
    wire        x_take   = !rst_q && (st == S_X) && x_cmd_ready && !x_cmd_valid;   // xfer_lin takes the command this cycle
    assign      rc_ld    = rc_ld_mr || rc_ld_rb || rc_ld_ri;
    assign      rc_go    = (x_take && x_op == OP_READ) || rc_ld_ri;
    // the event sender: the command's event goes out; a PRESENT's image passed its checks
    assign      ev_go    = !rst_q && (st == S_EV) && !e_valid && !pd_v;
    assign      pres_new = !rst_q && (st == S_PRES2) && !pres_done && !pd_v && pres_ok;
    // the DRAW_STATE builder
    assign      ds_ld    = pl_ds;
    assign      ds_ld_n  = 7'((blen - 16'd96) >> 4);
    assign      ds_go    = x_take && x_op == OP_WRITE && dw_mode;

    // synthesis translate_off
    // the starts above and the decision's strobes for the same step are one decision
    always @(posedge clk) if (!rst_q) begin
        if (pl_wi != wi7 || rc_ld_ri != ri5 || x_take != x_go || pres_new != pres_ld || pl_ds != x_ld_ds ||
            pl_wb != x_ld_wb || rc_ld_rb != x_ld_rb || pl_cp != (cp3_fast || cp3_div) ||
            ev_go != (ev_clr && st == S_EV) || ((pl_mw || rc_ld_mr) && !x_ld_mem))
            $fatal(1, "cb_seq: a part's start differs from the state machine's decision (state %0d)", st);
        if (3'(er[40]) + 3'(ev4[104]) + 3'(fin) > 3'd1)
            $fatal(1, "cb_seq: a command ends twice in one cycle (state %0d)", st);
    end
    // synthesis translate_on
    wire _unused = &{1'b0, f[7], f[8], hnd[9:0]};
endmodule
`default_nettype wire
