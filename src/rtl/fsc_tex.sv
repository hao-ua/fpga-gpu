// fsc_tex — the fragment core's TEX control (a part of shader_core_fs2's frame): the live TEX entries (the coordinate
// staging's owner, the live count, the entries' meta in issue order), the warps' texel-use masks, the request
// sequencer (one request per quad with an active lane, lowest quad first), the receive side (a quad's 16 texels
// latched and handed to its lane module as four component rows; which entry and quad a result belongs to; "entry
// complete") and the drain's head (the entry and component the next buffered TEX write takes).
//   Protocols. s_tex1 with sel, s_ins, s_am: a TEX's first micro-op issues (the issue bus, combinational, fsc_issue).
//   launch with ap, in_tmask: strobe. x2_*: the X2 controls (registers, fsc_x2). tex_req_* / tex_res_*: the texture
//   unit's request (valid / ready; the coordinates combinational from the lane modules' staging, tq_uv_f / tq_zw_f) and
//   result (strobe) interface. tmw_v with tmw_e, tmw_d: an entry's meta write, strobe (registers). rr_endl / rr_ende,
//   null_done / tm_own: entries that become complete this cycle (strobes). rx_mine, rx_e, tr_wd_f: the receiving
//   quad (one-hot), its entry, the rows for the lane modules' result staging. tc_done, rs_rp, tm_w, tm_rd, tex_wc,
//   tm_l, tex_last: the drain's head, levels. bw_tex: the head writes a component this cycle (strobe, fsc_bufw).
//   tex_own_v, tex_full, tex_live: levels (registers). bank: levels (fsc_slots).
`default_nettype none
module fsc_tex import fsc_pkg::*; #(
    parameter int W = 24,                       // a scalar
    parameter int NL = 16,
    parameter int NWARP = 4, WW = 2,            // warps; a warp index
    parameter int NQ = 4, QXW = 2,              // lane modules; a quad index
    parameter int TEXQ = 8, TQW = 3, TLW = 4,   // TEX entries; an entry pointer; the live count
    parameter bit TEXW2 = 1'b1                  // two texture-result writers (even / odd quads)
)(
    input  wire clk, rst,
    input  wire        launch,
    input  wire [WW-1:0] ap,
    input  wire [NL-1:0] in_tmask,
    input  wire [NWARP-1:0] bank,
    input  wire        s_tex1,
    input  wire [WW-1:0] sel,
    input  wire [63:0] s_ins,
    input  wire [NL-1:0] s_am,
    input  wire        x2_valid, x2_tex, x2_tlast,
    input  wire [3:0]  x2_samp,
    input  wire [1:0]  x2_mode,
    input  wire [WW-1:0] x2_w,
    input  wire [NL-1:0] x2_am,
    output wire        tex_req_valid,
    input  wire        tex_req_ready,
    output wire [4:0]  tex_req_sampler,
    output wire [1:0]  tex_req_mode,
    output wire [3:0]  tex_req_mask,
    output wire        tex_req_cls,
    output wire [8*W-1:0] tex_req_uv, tex_req_zw,
    input  wire [NQ*8*W-1:0] tq_uv_f, tq_zw_f,
    input  wire        tex_res_valid,
    input  wire [16*W-1:0] tex_res_texels,
    input  wire        bw_tex,
    output reg         tex_own_v,
    output reg  [TLW-1:0] tex_live,
    output reg         tex_full,
    output reg         tmw_v,
    output reg  [TQW-1:0] tmw_e,
    output reg  [WW+NL+8:0] tmw_d,
    output reg  [TQW-1:0] tm_own,               // the staging owner's entry
    output wire        seq_done,
    output wire        null_done,
    output reg         rr_endl,
    output reg  [TQW-1:0] rr_ende,
    output wire [NQ-1:0] rx_mine,
    output reg  [TQW-1:0] rx_e,
    output wire [NQ*4*W-1:0] tr_wd_f,
    output reg  [TEXQ-1:0] tc_done,
    output reg  [TQW-1:0] rs_rp,
    output wire [WW-1:0] tm_w,
    output wire [4:0]  tm_rd,
    output reg  [1:0]  tex_wc,
    output wire [NL-1:0] tm_l,
    output wire        tex_last
);
    localparam int QTW = 16*W;                                      // one quad's 16 texels
    localparam int TMW = WW + 5 + 4 + NL;                           // TEX meta {warp, rd, wm, lanes}
    (* keep = "true" *) reg rst_t = 1'b1;                              // this part's own reset register
    always @(posedge clk) rst_t <= rst;
    (* ram_style = "distributed" *) reg [NL-1:0] tmk [0:NWARP-1];   // the warps' texel-use masks (in_tmask)
    always @(posedge clk) if (!rst_t && launch) tmk[ap] <= in_tmask;
    wire [8*W-1:0] tq_uv [0:NQ-1], tq_zw [0:NQ-1];  // a quad's coordinates in the TEX staging (the lane modules)
    genvar gq;
    generate for (gq = 0; gq < NQ; gq = gq + 1) begin : TQ
        assign tq_uv[gq] = tq_uv_f[gq*8*W +: 8*W]; assign tq_zw[gq] = tq_zw_f[gq*8*W +: 8*W];
    end endgenerate
    // TEX: the coordinate staging's owner (first micro-op issued, last request not yet accepted), TEXes live, their
    // meta in issue order (results return in the same order)
    reg  [TMW-1:0] tmeta [0:TEXQ-1]; reg [TQW-1:0] tm_wp;
    // (tmw_*: the meta write, one cycle after the S decision — off the issue -> LUTRAM WE path; the entry is read >= 3 cycles later)
    function automatic [TQW-1:0] nxt_t(input [TQW-1:0] p); nxt_t = (p == TQW'(TEXQ-1)) ? '0 : p + 1'b1; endfunction
    always @(posedge clk) begin
        if (rst_t) begin tex_own_v <= 1'b0; tex_live <= '0; tex_full <= 1'b0; tm_wp <= '0; tmw_v <= 1'b0; end
        else begin
            tmw_v <= s_tex1; tmw_e <= tm_wp; tmw_d <= {sel, f_rd(s_ins), f_wm(s_ins), s_am};
            if (tmw_v) tmeta[tmw_e] <= tmw_d;
            // TEX: the staging is owned from the first micro-op to the last request; live count; meta in issue order
            if (seq_done) tex_own_v <= 1'b0;
            if (s_tex1) begin tex_own_v <= 1'b1; tm_own <= tm_wp; tm_wp <= nxt_t(tm_wp); end
            tex_live <= tex_live + TLW'(s_tex1) - TLW'(bw_tex & tex_last);
            tex_full <= (tex_live + TLW'(s_tex1) - TLW'(bw_tex & tex_last)) == TLW'(TEXQ);   // = next cycle's (tex_live == TEXQ)
        end
    end
    // ================================================================ TEX: requests, results
    // Coordinate staging (the lane modules, a quad each): micro-op k writes its component of all the lanes (raw
    // register: no modifiers on TEX); the first micro-op zeroes the components outside the instruction's coordinate
    // set (the TMU reads what its mode needs; a zero there costs nothing and keeps X out of the simulation). After the
    // LAST micro-op the sequencer sends ONE request per quad that has an active lane (lanes 4q..4q+3; an inactive
    // quad's lanes hold undefined registers and would only cost TMU time), lowest quad first, then releases the
    // staging (seq_done). A TEX without any active lane sends nothing: its entry is complete at once (null entry).
    reg  [3:0] tstg_samp; reg [1:0] tstg_mode; reg tstg_bank; reg [NL-1:0] tstg_mk;
    reg  seq_run; reg [NQ-1:0] seq_rem; reg [QXW-1:0] seq_q;
    // the quads of a lane mask that hold an active lane
    function automatic [NQ-1:0] qm_of(input [NL-1:0] l);
        for (int q = 0; q < NQ; q++) qm_of[q] = |l[4*q +: 4];
    endfunction
    always @* begin seq_q = '0; for (int q = NQ-1; q >= 0; q--) if (seq_rem[q]) seq_q = QXW'(q); end
    wire [NQ-1:0] x2_qm = qm_of(x2_am);
    wire seq_acc = seq_run & tex_req_ready;
    wire seq_lastq = ((seq_rem & (seq_rem - NQ'(1))) == '0);
    wire tex_c3 = x2_valid & x2_tex & x2_tlast;                     // the staging is complete (the set's last component)
    assign null_done = tex_c3 & (x2_qm == '0);
    assign seq_done = (seq_acc & seq_lastq) | null_done;
    always @(posedge clk) begin
        if (x2_valid & x2_tex) begin
            tstg_samp <= x2_samp; tstg_mode <= x2_mode; tstg_bank <= bank[x2_w]; tstg_mk <= tmk[x2_w];
        end
        if (rst_t) begin seq_run <= 1'b0; seq_rem <= '0; end
        else if (tex_c3) begin seq_run <= (x2_qm != '0); seq_rem <= x2_qm; end
        else if (seq_acc) begin seq_rem <= seq_rem & ~(NQ'(1) << seq_q); if (seq_lastq) seq_run <= 1'b0; end
    end
    assign tex_req_valid = seq_run; assign tex_req_sampler = {tstg_bank, tstg_samp}; assign tex_req_mode = tstg_mode;
    assign tex_req_mask = tstg_mk[4*seq_q +: 4];
    assign tex_req_cls = TEXW2 & seq_q[0];
    assign tex_req_uv = tq_uv[seq_q];                               // quad seq_q's staged coordinates
    assign tex_req_zw = tq_zw[seq_q];
    // Results return in request order: entry rx_e (the oldest TEX with quads outstanding) expects its active quads
    // lowest first (rx_got marks the received ones); a quad's 16 texels are latched here and written over 4 cycles
    // (component c of its 4 pixels, row {entry, c}) into the quad's result staging in its lane module, whose own
    // writer counts the rows; the entry is complete (tc_done) after its last quad's last row, a null entry at once.
    // rx_e steps over complete null entries. W drains the head entry (rs_rp) one wm component per free write cycle:
    // row {rs_rp, tex_wc} of every lane module (a null entry's drain writes no lane and clears rd.wm); the frame's
    // drain state is what the write's address is formed from, the lane modules keep their own copy for the rows.
    // TEXW2: two latches — latch k takes the quads of index bit 0 = k and feeds the lane modules of those quads (each
    // module's write data is one latch's row: no data mux), so a warp's quads 0 1 2 3 may return back to back; every
    // quad takes exactly 4 cycles from its result, so the quads' last rows land in arrival order and the last quad's
    // last row still completes the entry.
    localparam int NRW = TEXW2 ? 2 : 1;
    reg  [NRW-1:0] rr_run, rr_last; reg [1:0] rr_c [0:NRW-1]; reg [TQW-1:0] rr_e [0:NRW-1]; reg [QTW-1:0] rr_d [0:NRW-1];
    reg  [NQ-1:0] rx_got; reg [TLW-1:0] rx_pend; reg [3:0] tex_done;
    wire [TMW-1:0] tm_h = tmeta[rs_rp], tm_x = tmeta[rx_e];
    assign tm_w = tm_h[TMW-1 -: WW]; assign tm_rd = tm_h[NL+4 +: 5]; wire [3:0] tm_wm = tm_h[NL +: 4]; assign tm_l = tm_h[NL-1:0];
    wire [NQ-1:0] rx_qm = qm_of(tm_x[NL-1:0]), rx_rem = rx_qm & ~rx_got;
    reg  [QXW-1:0] rx_next;
    always @* begin rx_next = '0; for (int q = NQ-1; q >= 0; q--) if (rx_rem[q]) rx_next = QXW'(q); end
    wire rx_lastq = ((rx_rem & (rx_rem - NQ'(1))) == '0);
    wire rx_skip = (rx_pend != '0) & tc_done[rx_e] & (rx_qm == '0);   // a complete null entry at the receive pointer
    wire [3:0] tex_rem = tm_wm & ~tex_done;                          // components of the head still to write
    always @* begin tex_wc = 2'd0; for (int c = 3; c >= 0; c--) if (tex_rem[c]) tex_wc = 2'(c); end
    assign tex_last = ((tex_rem & (tex_rem - 4'd1)) == 4'd0);
    reg  [4*W-1:0] rr_slice [0:NRW-1];                               // component rr_c of a latched quad's 4 pixels
    always @* for (int k = 0; k < NRW; k++) for (int p = 0; p < 4; p++) rr_slice[k][p*W +: W] = rr_d[k][(p*4 + rr_c[k])*W +: W];
    wire [4*W-1:0] tr_wd [0:NQ-1];                                   // the row for lane module gq's result staging
    generate for (gq = 0; gq < NQ; gq = gq + 1) begin : TR
        assign tr_wd[gq] = rr_slice[TEXW2 ? (gq % 2) : 0];
    end endgenerate
    wire rr_k = TEXW2 & rx_next[0];                                  // the arriving quad's latch
    reg  [NRW-1:0] rr_fin;                                           // a latch's last row (rr_endl, rr_ende: ... of an entry's last quad, that entry)
    always @* begin
        rr_endl = 1'b0; rr_ende = '0;
        for (int k = 0; k < NRW; k++) begin
            rr_fin[k] = rr_run[k] & (rr_c[k] == 2'd3);
            if (rr_fin[k] & rr_last[k]) begin rr_endl = 1'b1; rr_ende = rr_e[k]; end
        end
    end
    always @(posedge clk) begin
        if (rst_t) begin rr_run <= '0; rx_e <= '0; rx_got <= '0; rx_pend <= '0; rs_rp <= '0; tc_done <= '0; tex_done <= 4'd0;
                       for (int k = 0; k < NRW; k++) rr_c[k] <= 2'd0; end
        else begin
            for (int k = 0; k < NRW; k++) begin
                if (tex_res_valid && rr_k == 1'(k)) begin
                    rr_run[k] <= 1'b1; rr_c[k] <= 2'd0; rr_d[k] <= tex_res_texels; rr_e[k] <= rx_e; rr_last[k] <= rx_lastq;
                end else if (rr_run[k]) begin rr_c[k] <= rr_c[k] + 2'd1; if (rr_c[k] == 2'd3) rr_run[k] <= 1'b0; end
            end
            if (tex_res_valid) begin
                if (rx_lastq) begin rx_e <= nxt_t(rx_e); rx_got <= '0; end else rx_got <= rx_got | (NQ'(1) << rx_next);
            end else if (rx_skip) rx_e <= nxt_t(rx_e);
            rx_pend <= rx_pend + TLW'(s_tex1) - TLW'((tex_res_valid & rx_lastq) | (~tex_res_valid & rx_skip));
            for (int e = 0; e < TEXQ; e++) begin
                if ((rr_endl && rr_ende == TQW'(e)) || (null_done && tm_own == TQW'(e))) tc_done[e] <= 1'b1;
                else if (bw_tex && tex_last && rs_rp == TQW'(e)) tc_done[e] <= 1'b0;
            end
            if (bw_tex) begin tex_done <= tex_last ? 4'd0 : (tex_done | (4'd1 << tex_wc)); if (tex_last) rs_rp <= nxt_t(rs_rp); end
        end
    end
    // synthesis translate_off
    always @(posedge clk) if (!rst_t && tex_res_valid && rr_run[rr_k] && !rr_fin[rr_k]) $fatal(1, "shader_core_fs2: TEX results of one writer less than 4 cycles apart");
    always @(posedge clk) if (!rst_t && (&(rr_fin & rr_last)) && NRW == 2) $fatal(1, "shader_core_fs2: two TEX entries completed in one cycle");
    always @(posedge clk) if (!rst_t && tex_res_valid && (rx_pend == '0 || rx_qm == 4'd0)) $fatal(1, "shader_core_fs2: unexpected TEX result");
    // synthesis translate_on
    generate for (gq = 0; gq < NQ; gq = gq + 1) begin : RX
        assign rx_mine[gq] = (rx_next == QXW'(gq));                  // the arriving result is quad gq's
        assign tr_wd_f[gq*4*W +: 4*W] = tr_wd[gq];
    end endgenerate
endmodule
`default_nettype wire
