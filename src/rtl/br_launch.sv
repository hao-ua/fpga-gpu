// br_launch — the render engine's launch: the quad FIFO, the exact early-depth test, and the forming and start of
// the fragment core's warps.
// The quad FIFO holds the collector's quads (qf_push with the qf_*_w fields). Two stages work over it (no serial steps
// per quad):
//   peek stage — runs ahead of the row stage (index qf_pk): the early-depth peeks of a quad's 2 ROWS (pixel pairs)
//   go out one per cycle on the shared peek port (l_*; granted whenever asked), back to back across quads; a row's
//   stored depths come back on pk_z three cycles later (pd3_v without pd3_e names the row); any covered pixel
//   passing keeps the quad; the verdict lands in qf_ez[slot] / qf_ezv[slot] (a quad not eligible passes at once).
//   Eligibility is decided at a quad's first row (it may change while the quad waits: the other bank's in-flight
//   count); a quad whose first row went out always gets its second, so the row toggles stay with their quads.
//   row stage — a quad whose verdict is in is dropped (one cycle, ev_drop) or joins the warp being formed (quad lq of
//   the core's next warp): its launch rows go out one per cycle (L_ROW: gl_FragCoord.xy, .zw, gl_PointCoord (mu1,
//   mu2), the weights lambda1, lambda2; two components per pixel; a program reading no built-in (ubi) needs only
//   row 3, the weights), its metadata is noted with the last row (the back end's ring: mw_we), and the next quad's
//   rows follow without a gap when its verdict is in. The warp starts (L_GO, fs_start) with its last (FS_NL / 4-th)
//   quad, or earlier — lf_force — when nothing is between the early queue and the warp and the sequencer waits for
//   quads to finish (seq_wait: a triangle slot, a draw change (so quads of two draws never share a warp), a band or
//   the frame end), or when no quad could join it for 32 cycles (counted with quads in the FIFO too: a head waiting
//   for the peek of a band two ahead, behind a partial warp of the current band, would wait for ever: the band
//   cannot end while the partial warp holds its quads).
// ≈ 4 cycles per quad, 1 without built-ins.
// The launched quads' metadata goes to the back end's ring in launch order: FS_NWARP + 1 warp entries, because the
// core's output latch lets a slot's next warp fill while the back end still reads the previous one.
//   mw_wd_q = {band slot, front, depth, triangle slot, coverage, qy, qx}, mw_wd_w = {the warp's draw-state bank, its
//   last quad}.
`default_nettype none
module br_launch import br_pkg::*; #(
    parameter int NTS      = 16,
    parameter int FS_NL    = 16,
    parameter int FS_NWARP = 4,
    parameter int NLMAX    = 8,
    parameter int CELLS    = 4096,
    parameter int QFD      = 16,
    parameter bit TEX_SKIP = 1'b1,
    parameter bit L_FAST   = 1'b0,
    parameter bit FS_PRE   = 1'b0,
    localparam int TSW = $clog2(NTS), RB_AW = $clog2(CELLS), RB_LB = $clog2(NLMAX),
    localparam int FQ = FS_NL / 4, LQB = (FQ > 1) ? $clog2(FQ) : 1,   // quads a fragment warp; a quad index's width
    localparam int QSW = (FS_NL > 16) ? 3 : 2,                        // ... at the fragment core's ports
    localparam int MQW = 2 + 1 + 96 + TSW + 4 + 12 + 12,
    localparam int MWW = $clog2(FS_NWARP + 1)                         // the ring pointers' width
)(
    input  wire             clk, rst,
    // the collector's push
    input  wire             qf_push,
    input  wire [95:0]      qf_fc_w,
    input  wire [11:0]      qf_qx_w, qf_qy_w,
    input  wire [3:0]       qf_cov_w,
    input  wire [TSW-1:0]   qf_ts_w,
    input  wire             qf_front_w, qf_bank_w,
    input  wire [1:0]       qf_slot_w,
    input  wire             qf_er_w,
    input  wire [191:0]     qf_pc_w,
    input  wire [95:0]      qf_d24_w, qf_fz_w, qf_fw_w,
    input  wire [191:0]     qf_lam_w,
    output wire [4:0]       qf_cnt,
    // draw state, per bank
    input  wire [DSW-1:0]   ds0, ds1,
    input  wire [1:0]       elig_b,
    input  wire [1:0]       ubi,                 // the program reads a built-in (all 4 launch rows)
    input  wire [1:0]       tsk,                 // the program may leave uncovered pixels unsampled
    // bands
    input  wire [1:0]       rs_slot, nx_slot,
    input  wire             nx_peek, band_run, pk_block,
    input  wire [4*11-1:0]  bq_y0_f,
    input  wire [NLMAX*RB_AW-1:0] rb_tab_f,
    // the peek port
    output wire             l_req, l_next,
    output wire [CW-1:0]    l_x, l_y,
    output wire [RB_AW-1:0] l_addr,
    output wire [3:0]       l_s,
    output wire             l_p,
    input  wire             pd3_v, pd3_e,
    input  wire [3:0]       pd3_s,
    input  wire             pd3_p,
    input  wire [47:0]      pk_z,
    // the quad path ahead and the sequencer (levels)
    input  wire             pi_run,
    input  wire [4:0]       qs_infl,
    input  wire             seq_wait,
    // the fragment core
    input  wire             fs_in_ready, fs_in_ready_nx,
    output reg              fs_start,
    output reg              fs_pre,
    output reg              fs_vw_we,
    output reg  [1:0]       fs_vw_row,
    output reg  [QSW-1:0]   fs_vw_quad,
    output reg  [8*W-1:0]   fs_vw_data,
    output reg  [FS_NL-1:0] fs_in_active,
    output reg  [FQ-1:0]    fs_in_front,
    output reg  [FQ*TSW-1:0] fs_in_tslot,
    output reg  [FS_NL-1:0] fs_in_tmask,         // the lanes whose texels are used (coverage, or all)
    output reg              cur_wbank,           // the bank of the warp being formed
    // the back end's metadata ring: the write
    output wire             mw_we,
    output wire [MWW-1:0]   mw_wa_w,
    output wire [MWW+LQB-1:0] mw_wa_q,
    output wire [MQW-1:0]   mw_wd_q,
    output wire [LQB:0]     mw_wd_w,
    // events and counters
    output reg              ev_drop,
    output reg  [TSW-1:0]   ev_drop_ts,
    output reg              ev_drop_bk,
    output reg  [1:0]       ev_drop_sl,
    output reg  [31:0]      c_quads, c_ezrej,
    output wire             lw_ctx               // (profiling) a quad waits for a warp slot
);
    (* max_fanout = 64 *) reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;
    dst_t ds [0:1];
    assign ds[0] = ds0; assign ds[1] = ds1;
    wire [10:0] bq_y0 [0:3];
    for (genvar i = 0; i < 4; i++) begin : BQF assign bq_y0[i] = bq_y0_f[i*11 +: 11]; end
    wire [RB_AW-1:0] rb_tab [0:NLMAX-1];
    for (genvar i = 0; i < NLMAX; i++) begin : RBF assign rb_tab[i] = rb_tab_f[i*RB_AW +: RB_AW]; end

    // ================================================================ quad FIFO (collector -> launch)
    reg  [11:0] qf_qx [0:QFD-1], qf_qy [0:QFD-1]; reg [3:0] qf_cov [0:QFD-1]; reg [TSW-1:0] qf_ts [0:QFD-1];
    reg         qf_front [0:QFD-1], qf_bank [0:QFD-1]; reg [1:0] qf_slot [0:QFD-1]; reg [191:0] qf_pc [0:QFD-1];
    reg  [95:0] qf_d24 [0:QFD-1]; reg [95:0] qf_fz [0:QFD-1], qf_fw [0:QFD-1]; reg [191:0] qf_lam [0:QFD-1];
    reg  [95:0] qf_fc [0:QFD-1];                 // gl_FragCoord.xy {y + 1.5, y + 0.5, x + 1.5, x + 0.5} (2 qx, 2 qy)
    reg         qf_er [0:QFD-1];                 // (+EZAUDIT) the early stage rejected it: the late test must too
    (* max_fanout = 32 *) reg [4:0] qf_wp;                     // write pointer of ≈ 900 LUTRAM bits: replicated (timing)
    reg  [4:0]  qf_rp;
    assign      qf_cnt = qf_wp - qf_rp;
    always @(posedge clk) begin
        if (rst_q) qf_wp <= 5'd0;
        else if (qf_push) begin
            qf_fc[qf_wp[3:0]] <= qf_fc_w;
            qf_qx[qf_wp[3:0]] <= qf_qx_w; qf_qy[qf_wp[3:0]] <= qf_qy_w; qf_cov[qf_wp[3:0]] <= qf_cov_w;
            qf_ts[qf_wp[3:0]] <= qf_ts_w; qf_front[qf_wp[3:0]] <= qf_front_w; qf_bank[qf_wp[3:0]] <= qf_bank_w;
            qf_slot[qf_wp[3:0]] <= qf_slot_w; qf_er[qf_wp[3:0]] <= qf_er_w;
            qf_pc[qf_wp[3:0]] <= qf_pc_w;
            qf_d24[qf_wp[3:0]] <= qf_d24_w; qf_fz[qf_wp[3:0]] <= qf_fz_w;
            qf_fw[qf_wp[3:0]] <= qf_fw_w; qf_lam[qf_wp[3:0]] <= qf_lam_w;
            qf_wp <= qf_wp + 5'd1;
        end
    end

    // ================================================================ launch: early depth, warps of FS_NL / 4 quads, start
    typedef enum logic [1:0] {L_IDLE, L_ROW, L_GO} ls_t;
    ls_t ls;
    wire [3:0] qh = qf_rp[3:0];
    reg [LQB-1:0] lq; reg [1:0] lrow; reg [5:0] lf_idle;             // lq: the warp's quad being added (< FQ)
    wire [LQB-1:0] lqi = (FQ > 1) ? lq : '0;                         // lq as a select index (one quad a warp: 0, so the
                                                                     // never-taken lq != 0 writes stay inside the vectors)
    wire qpath_empty = !pi_run && (qs_infl == 5'd0) && (qf_cnt == 5'd0);
    wire lf_force = (lq != '0) && ((qpath_empty && seq_wait) || (lf_idle == 6'd32));
    reg [MWW-1:0] mw_wp;
    // ---- peek stage ----
    reg  [4:0] qf_pk; reg pk_row;                           // the quad being peeked (qf_rp <= qf_pk <= qf_wp), its row
    reg        qf_ez [0:QFD-1], qf_ezv [0:QFD-1];           // early-depth verdict per FIFO slot, valid
    reg        pk_acc;                                       // row 0's result: a pixel passes
    wire [3:0] qp = qf_pk[3:0];
    wire pk_ne  = (qf_pk != qf_wp);
    wire l_elig = elig_b[qf_bank[qp]];
    wire l_band = ((qf_slot[qp] == rs_slot) && band_run) || ((qf_slot[qp] == nx_slot) && nx_peek);
    assign l_req  = pk_ne && (l_elig || pk_row) && !pk_block && l_band;
    assign l_next = !((qf_slot[qp] == rs_slot) && band_run);
    assign l_x    = {qf_qx[qp], 1'b0};
    assign l_y    = {qf_qy[qp], pk_row};
    assign l_addr = rb_tab[RB_LB'({qf_qy[qp], pk_row}) - bq_y0[qf_slot[qp]][RB_LB-1:0]] + RB_AW'(qf_qx[qp]);
    assign l_s    = qp;
    assign l_p    = pk_row;
    // the verdict, three cycles after a row's peek: a covered pixel of the row passes — lanes {row, 0} / {row, 1}
    // against the pair's depths pk_z[23:0] / [47:24]
    dst_t ds_pv;
    assign ds_pv = ds[qf_bank[pd3_s]];
    wire pk_hit = (qf_cov[pd3_s][{pd3_p, 1'b0}] && dcmp(ds_pv.depth_func, qf_d24[pd3_s][{pd3_p, 1'b0}*24 +: 24], pk_z[23:0])) ||
                  (qf_cov[pd3_s][{pd3_p, 1'b1}] && dcmp(ds_pv.depth_func, qf_d24[pd3_s][{pd3_p, 1'b1}*24 +: 24], pk_z[47:24]));
    // ---- row stage ----
    wire hd_ok   = (qf_cnt != 5'd0) && qf_ezv[qh];          // the head's verdict is in
    wire hd_pass = hd_ok && qf_ez[qh];
    wire rs_drop = (ls == L_IDLE) && hd_ok && !qf_ez[qh];   // every covered pixel of the head fails: drop
    // the first quad of a warp needs the next warp slot free. L_FAST: in the cycle of fs_start the core's slot pointer
    // still names the warp being started, so the slot after it is asked for (fs_in_ready_nx); a row decided now is
    // written two cycles later, after the launch moved the pointer. (lq != 0 never meets fs_start: it follows lq <= 0.)
    wire ctx_ok  = L_FAST ? ((lq != '0) || (fs_start ? fs_in_ready_nx : fs_in_ready))
                          : ((lq != '0 || fs_in_ready) && !fs_start);
    wire hd_bank = (lq == '0) || (qf_bank[qh] == cur_wbank);     // a warp never mixes draws: the head joins only its own bank's warp
    assign lw_ctx  = (ls == L_IDLE) && hd_pass && !ctx_ok;
    wire [3:0] qn = qf_rp[3:0] + 4'd1;
    wire nx_pass = (qf_cnt > 5'd1) && qf_ezv[qn] && qf_ez[qn] && (qf_bank[qn] == qf_bank[qh]);   // the quad after the head can follow at once
    wire [1:0] lrow0 = ubi[qf_bank[qh]] ? 2'd0 : 2'd3;     // the head's first launch row (nx_pass: the next quad has its bank)
    assign mw_we   = (ls == L_ROW) && (lrow == 2'd3);
    assign mw_wa_w = mw_wp;
    assign mw_wa_q = {mw_wp, lq};
    assign mw_wd_q = {qf_slot[qh], qf_front[qh], qf_d24[qh], qf_ts[qh], qf_cov[qh], qf_qy[qh], qf_qx[qh]};
    assign mw_wd_w = {qf_bank[qh], lq};
    always @(posedge clk) begin
        if (rst_q) begin ls <= L_IDLE; mw_wp <= '0; qf_rp <= 5'd0; qf_pk <= 5'd0; pk_row <= 1'b0; fs_start <= 1'b0; fs_vw_we <= 1'b0; fs_pre <= 1'b0;
                       ev_drop <= 1'b0; pk_acc <= 1'b0;
                       c_quads <= 0; c_ezrej <= 0; lq <= '0; lf_idle <= 6'd0; fs_in_active <= '0; fs_in_front <= '0; fs_in_tmask <= '1;
                       fs_in_tslot <= '0; cur_wbank <= 1'b0;
                       for (int i = 0; i < QFD; i++) begin qf_ez[i] <= 1'b0; qf_ezv[i] <= 1'b0; end end
        else begin
            fs_start <= 1'b0; fs_vw_we <= 1'b0; ev_drop <= 1'b0; fs_pre <= 1'b0;
            if (ls == L_IDLE && lq != '0 && !hd_ok) begin if (lf_idle != 6'd32) lf_idle <= lf_idle + 6'd1; end
            else lf_idle <= 6'd0;
            // ---- peeks: a quad not eligible gets its verdict (pass) at once; else its rows on the peek port ----
            if (pk_ne && !l_elig && !pk_row) begin qf_ez[qp] <= 1'b1; qf_ezv[qp] <= 1'b1; qf_pk <= qf_pk + 5'd1; end
            if (l_req) begin
                pk_row <= ~pk_row;
                if (pk_row) qf_pk <= qf_pk + 5'd1;
            end
            // ---- the verdicts (the depths are on pk_z three cycles after the issue) ----
            if (pd3_v && !pd3_e) begin
                if (pd3_p) begin qf_ez[pd3_s] <= pk_acc | pk_hit; qf_ezv[pd3_s] <= 1'b1; pk_acc <= 1'b0; end
                else pk_acc <= pk_hit;
            end
            // ---- row stage ----
            case (ls)
                L_IDLE: begin
                    if (rs_drop) begin
                        qf_rp <= qf_rp + 5'd1; qf_ezv[qh] <= 1'b0; ev_drop <= 1'b1; ev_drop_ts <= qf_ts[qh]; ev_drop_bk <= qf_bank[qh];
                        ev_drop_sl <= qf_slot[qh]; c_ezrej <= c_ezrej + 1;
                    end else if (hd_pass && !hd_bank) ls <= L_GO;        // the head is of another draw: start the warp as it is
                    // a warp's first quad: its bank is known and stays loaded until the warp has gone (its quads are counted
                    // in flight), so the core starts fetching the program now — >= 3 cycles before the start (fs_pre)
                    else if (hd_pass && ctx_ok) begin lrow <= lrow0; ls <= L_ROW; if (lq == '0) begin cur_wbank <= qf_bank[qh]; fs_pre <= FS_PRE; end end
                    else if (!hd_ok && lf_force) ls <= L_GO;
                end
                // rows 0..3 of quad lq: gl_FragCoord.xy, .zw, gl_PointCoord (mu1, mu2), the weights {lambda2, lambda1};
                // with the last row the quad's metadata, then the next quad's rows or the warp start
                L_ROW: begin
                    fs_vw_we <= 1'b1; fs_vw_row <= lrow; fs_vw_quad <= QSW'(lq);
                    case (lrow)
                        2'd0: for (int p = 0; p < 4; p++) fs_vw_data[p*2*W +: 2*W] <= {qf_fc[qh][48 + p[1]*24 +: 24], qf_fc[qh][p[0]*24 +: 24]};
                        2'd1: for (int p = 0; p < 4; p++) fs_vw_data[p*2*W +: 2*W] <= {qf_fw[qh][p*24 +: 24], qf_fz[qh][p*24 +: 24]};
                        2'd2: fs_vw_data <= qf_pc[qh];
                        default: fs_vw_data <= qf_lam[qh];
                    endcase
                    lrow <= lrow + 2'd1;
                    if (lrow == 2'd3) begin
                        fs_in_tslot[lqi*TSW +: TSW] <= qf_ts[qh];
                        if (lq == '0) begin fs_in_active <= FS_NL'(4'hF); fs_in_front <= FQ'(qf_front[qh]); end
                        else begin fs_in_active[lqi*4 +: 4] <= 4'hF; fs_in_front[lqi] <= qf_front[qh]; end
                        // TEX_SKIP: the quad's texels are used in its covered pixels only, when its program allows it
                        fs_in_tmask[lqi*4 +: 4] <= (TEX_SKIP && tsk[qf_bank[qh]]) ? qf_cov[qh] : 4'hF;
                        qf_rp <= qf_rp + 5'd1; qf_ezv[qh] <= 1'b0; c_quads <= c_quads + 1;
                        // the warp is full: L_FAST starts it with this row (the launch reads the registers written here
                        // one cycle later, beside the row's write into the slot it launches); else through L_GO
                        if (lq == LQB'(FQ-1) && L_FAST) begin
                            fs_start <= 1'b1; lq <= '0; ls <= L_IDLE; mw_wp <= (mw_wp == MWW'(FS_NWARP)) ? '0 : mw_wp + 1'b1;
                        end else if (lq == LQB'(FQ-1)) ls <= L_GO;
                        else begin lq <= lq + LQB'(1); if (nx_pass) lrow <= lrow0; else ls <= L_IDLE; end
                    end
                end
                L_GO: begin fs_start <= 1'b1; lq <= '0; ls <= L_IDLE; mw_wp <= (mw_wp == MWW'(FS_NWARP)) ? '0 : mw_wp + 1'b1; end
                default: ls <= L_IDLE;
            endcase
        end
    end
    // synthesis translate_off
    always @(posedge clk) if (!rst_q) begin
        if (pd3_v && !pd3_e && pd3_p && ls == L_IDLE && rs_drop && pd3_s == qh)
            $fatal(1, "br_launch: early-depth verdict and the head's drop on the same slot %0d", qh);
        if ((qf_pk - qf_rp) > qf_cnt) $fatal(1, "br_launch: the peek index ran past the quad FIFO");
        // +EZAUDIT: a quad the early queue rejected (sent on instead of dropped) must fail the exact test as well, against
        // depths at least as fresh: the bounds are conservative and stale depths only make the test pass more
        if (pd3_v && !pd3_e && pd3_p && qf_er[pd3_s] && (pk_acc | pk_hit))
            $fatal(1, "br_launch: the early depth test rejected a quad that passes at (%0d, %0d) cov %b", qf_qx[pd3_s], qf_qy[pd3_s], qf_cov[pd3_s]);
    end
    // synthesis translate_on
endmodule
`default_nettype wire
