// br_early — the render engine's quad front: QUAD items -> edge values -> the early queue (conservative depth
// rejection ahead of quad_setup) -> the pixel issuer into quad_setup.
// The QUAD pipeline: a QUAD item (q_in with its coverage, position and the current triangle's slots, facing, bank and
// band slot) is taken into stage 0; stage 1 multiplies the current triangle's steps by the quad's position (2 qx,
// 2 qy), stage 2 registers the products (the DSPs' output register) and adds the reference values, stage 3 pushes the
// quad with its edge values into the early queue and the bounds lane. One quad per cycle. The triangle's steps and
// references (cur_st_f / cur_er_f / cur_zq) change only while this pipe and the lane are empty (qp_busy, zl_busy).
// The early queue: collected quads wait here for their conservative depth bounds (zq_lane, from the TRI item's depth-
// bound words) and a peek of the stored depths; a quad whose every covered pixel certainly fails the depth test is
// dropped here (ev_edrop; about 2 cycles instead of the whole quad path). The others take the exact test after
// quad_setup, with a fresh peek. In order: push -> bounds (lane, LAT 6) -> peek (eq_pp) -> issue (eq_rp).
// The early stage's quad (eq_pp): once its bounds are in it is skipped (ineligible: passes, no peek) or asks for the
// peeks of its 2 rows on the shared peek port (e_req .. e_gnt; the verdict comes back with pd3_* / pk_z).
// The pixel issuer takes the queue's head once its verdict is in: a rejected quad is dropped, any other goes to
// quad_setup when the quad path has room (qs_infl + qf_cnt); the next quad is taken in the cycle the issuer sends the
// last pixel of the previous one (4 cycles per quad). Issued quads' info waits in a ring (in issue order) that the
// collector reads at qi_rp.
// +EZAUDIT (simulation): rejected quads are not dropped but sent on and checked against the exact test at the launch.
// Ports:
//   q_* (strobe + data), cur_* (levels): the sequencer. eq_full: no room for another QUAD (the pipe counted).
//   qp_sn[i]: a quad of band slot i is in a pipe stage in the NEXT cycle (the stages only shift).
//   e_* / pd3_* / pk_z: the peek port (br_peek, b_rop). px_*: quad_setup's pixel input (strobe + data).
//   q_take (strobe): a quad goes to quad_setup now. qi_rp -> qi_*_r: the info ring's read port.
//   ev_col / ev_edrop (strobes, registered): a quad collected / dropped here.
`default_nettype none
module br_early import br_pkg::*; #(
    parameter int NTS   = 16,
    parameter int NLMAX = 8,
    parameter int CELLS = 4096,
    parameter int EQD   = 16,                    // the early queue's depth
    parameter int QFD   = 16,                    // quad_setup + the quad FIFO may hold this many quads
    localparam int TSW = $clog2(NTS), RB_AW = $clog2(CELLS), RB_LB = $clog2(NLMAX)
)(
    input  wire              clk, rst,
    input  wire              q_in,
    input  wire [3:0]        q_cov,
    input  wire [11:0]       q_qx, q_qy,
    input  wire [TSW-1:0]    q_ts,
    input  wire [1:0]        q_qs,
    input  wire              q_front, q_bank,
    input  wire [1:0]        q_slot,
    input  wire [6*32-1:0]   cur_st_f,           // the current TRI's edge steps A0 B0 A1 B1 A2 B2
    input  wire [3*32-1:0]   cur_er_f,           // ... reference edge values
    input  wire [127:0]      cur_zq,             // ... depth-bound words
    input  wire              depth16,
    output wire              eq_full, qp_busy, zl_busy,
    output wire [3:0]        qp_sn,
    input  wire [DSW-1:0]    ds0, ds1,
    input  wire [1:0]        elig_b,
    input  wire [1:0]        rs_slot, nx_slot,
    input  wire              nx_peek, band_run, pk_block,
    input  wire [4*11-1:0]   bq_y0_f,
    input  wire [NLMAX*RB_AW-1:0] rb_tab_f,
    output wire              e_req, e_next,
    output wire [CW-1:0]     e_x, e_y,
    output wire [RB_AW-1:0]  e_addr,
    output wire [3:0]        e_s,
    output wire              e_p,
    input  wire              e_gnt,
    input  wire              pd3_v, pd3_e,
    input  wire [3:0]        pd3_s,
    input  wire              pd3_p,
    input  wire [47:0]       pk_z,
    input  wire [4:0]        qs_infl, qf_cnt,
    output wire              q_take,
    output reg               pi_run,
    output reg               px_valid,
    output reg  [1:0]        px_slot,
    output reg  signed [31:0] px_e0, px_e1, px_e2,
    output reg  [1:0]        px_p,
    output reg  [12:0]       px_x, px_y,
    output reg  [1:0]        px_tag,
    input  wire [3:0]        qi_rp,
    output wire [11:0]       qi_qx_r, qi_qy_r,
    output wire [3:0]        qi_cov_r,
    output wire [TSW-1:0]    qi_ts_r,
    output wire [1:0]        qi_qs_r,
    output wire              qi_front_r, qi_bank_r,
    output wire [1:0]        qi_slot_r,
    output wire              qi_er_r,
    output reg               ev_col,
    output reg  [TSW-1:0]    ev_col_ts,
    output reg  [1:0]        ev_col_qs, ev_col_sl,
    output reg               ev_col_bk,
    output reg               ev_edrop,
    output reg  [TSW-1:0]    ev_edrop_ts,
    output reg  [1:0]        ev_edrop_qs, ev_edrop_sl,
    output reg               ev_edrop_bk,
    output reg  [31:0]       c_ezrej1,           // quads the early queue rejected (dropped ahead of quad_setup)
    // simulation checks only
    input  wire              chk_triqs,          // the sequencer makes a triangle current
    output wire [3:0]        chk_qp_inp, chk_qp_take,   // per band slot: a quad of it in a pipe stage / being taken
    output wire [1:0]        chk_qp_bank,               // per bank: a quad of it in a pipe stage
    output wire              chk_zl_in,                 // a quad enters the early queue, of band slot chk_zl_slot
    output wire [1:0]        chk_zl_slot
);
    (* max_fanout = 64 *) reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;
    dst_t ds [0:1];
    assign ds[0] = ds0; assign ds[1] = ds1;
    wire [10:0] bq_y0 [0:3];
    for (genvar i = 0; i < 4; i++) begin : BQF assign bq_y0[i] = bq_y0_f[i*11 +: 11]; end
    wire [RB_AW-1:0] rb_tab [0:NLMAX-1];
    for (genvar i = 0; i < NLMAX; i++) begin : RBF assign rb_tab[i] = rb_tab_f[i*RB_AW +: RB_AW]; end
    wire signed [31:0] cur_st [0:5], cur_er [0:2];
    for (genvar k = 0; k < 6; k++) begin : CSF assign cur_st[k] = cur_st_f[k*32 +: 32]; end
    for (genvar k = 0; k < 3; k++) begin : CEF assign cur_er[k] = cur_er_f[k*32 +: 32]; end
    wire        qp_in = q_in;

    // quad info (in issue order): coordinates, coverage, slots, facing; (+EZAUDIT) the early stage rejected it
    reg  [11:0] qi_qx [0:15], qi_qy [0:15]; reg [3:0] qi_cov [0:15]; reg [TSW-1:0] qi_ts [0:15]; reg [1:0] qi_qs [0:15];
    reg         qi_front [0:15], qi_bank [0:15]; reg [1:0] qi_slot [0:15]; reg qi_er [0:15];
    reg  [3:0]  qi_wp;
    assign qi_qx_r = qi_qx[qi_rp]; assign qi_qy_r = qi_qy[qi_rp]; assign qi_cov_r = qi_cov[qi_rp]; assign qi_ts_r = qi_ts[qi_rp];
    assign qi_qs_r = qi_qs[qi_rp]; assign qi_front_r = qi_front[qi_rp]; assign qi_bank_r = qi_bank[qi_rp];
    assign qi_slot_r = qi_slot[qi_rp]; assign qi_er_r = qi_er[qi_rp];
    // the early queue
    (* ram_style = "distributed" *) reg [11:0] eq_qx [0:EQD-1], eq_qy [0:EQD-1];
    (* ram_style = "distributed" *) reg [95:0] eq_e [0:EQD-1];          // {e2, e1, e0}
    (* ram_style = "distributed" *) reg [3:0] eq_cov [0:EQD-1];
    (* ram_style = "distributed" *) reg [TSW+6-1:0] eq_m [0:EQD-1];     // {ts, qs, front, bank, slot}
    (* ram_style = "distributed" *) reg [47:0] eq_bd [0:EQD-1];         // {dhi, dlo} from the lane
    reg  [EQD-1:0] eq_lv, eq_zok, eq_vd, eq_rej;           // bounds in / valid, verdict in / reject
    reg  [4:0]  eq_wp, eq_rp, eq_pp;
    wire [4:0]  eq_cnt = eq_wp - eq_rp;

    // ================================================================ the QUAD pipeline: position -> edge values -> early queue
    reg          qp_v [0:3]; reg [3:0] qp_cov [0:3]; reg [11:0] qp_qx [0:3], qp_qy [0:3]; reg [TSW+6-1:0] qp_m [0:3];
    reg signed [31:0] qp_pa [0:2], qp_pb [0:2];     // stage 1 -> 2: the products A_k (2 qx), B_k (2 qy) (low 32 bits)
    reg signed [31:0] qp_e [0:2];                   // stage 2 -> 3: the sums
    wire [2:0]  qp_cnt = 3'(qp_v[0]) + 3'(qp_v[1]) + 3'(qp_v[2]) + 3'(qp_v[3]);
    assign      qp_busy = qp_v[0] | qp_v[1] | qp_v[2] | qp_v[3];
    wire        zl_in;                              // a quad leaves the pipe: the lane's input and the early queue's write (below)
    reg  [5:0]  zl_sr;                                      // a quad in each stage of the lane (below)
    assign      zl_busy = |zl_sr;
    assign      eq_full = ((6'(eq_cnt) + 6'(qp_cnt)) >= 6'(EQD));   // no room for a QUAD in the early queue (the pipe counted)
    for (genvar i = 0; i < 4; i++) begin : QPSN
        assign qp_sn[i] = (qp_in && q_slot == 2'(i)) || (qp_v[0] && qp_m[0][1:0] == 2'(i)) ||
                          (qp_v[1] && qp_m[1][1:0] == 2'(i)) || (qp_v[2] && qp_m[2][1:0] == 2'(i));
    end
    always @(posedge clk) begin
        if (rst_q) begin for (int i = 0; i < 4; i++) qp_v[i] <= 1'b0; end
        else begin
            // stage 0: the item's words and the quad's metadata (the current triangle's slots, the active bank, the band slot)
            qp_v[0] <= qp_in;
            if (qp_in) begin qp_cov[0] <= q_cov; qp_qy[0] <= q_qy; qp_qx[0] <= q_qx; qp_m[0] <= {q_ts, q_qs, q_front, q_bank, q_slot}; end
            // stage 1: the products (DSP; the result registered again in stage 2)
            qp_v[1] <= qp_v[0];
            if (qp_v[0]) begin
                for (int k = 0; k < 3; k++) begin
                    qp_pa[k] <= 32'(cur_st[2*k]   * $signed({1'b0, qp_qx[0], 1'b0}));
                    qp_pb[k] <= 32'(cur_st[2*k+1] * $signed({1'b0, qp_qy[0], 1'b0}));
                end
                qp_cov[1] <= qp_cov[0]; qp_qx[1] <= qp_qx[0]; qp_qy[1] <= qp_qy[0]; qp_m[1] <= qp_m[0];
            end
            // stage 2: the sums with the reference values (32-bit wrapping: the true value of an emitted quad fits)
            qp_v[2] <= qp_v[1];
            if (qp_v[1]) begin
                for (int k = 0; k < 3; k++) qp_e[k] <= cur_er[k] + qp_pa[k] + qp_pb[k];
                qp_cov[2] <= qp_cov[1]; qp_qx[2] <= qp_qx[1]; qp_qy[2] <= qp_qy[1]; qp_m[2] <= qp_m[1];
            end
            // stage 3: the push (below, with the early queue's write); qp_v[3] marks the cycle of the push
            qp_v[3] <= qp_v[2];
            if (qp_v[2]) begin qp_cov[3] <= qp_cov[2]; qp_qx[3] <= qp_qx[2]; qp_qy[3] <= qp_qy[2]; qp_m[3] <= qp_m[2]; end
        end
    end
    wire [31:0] qp_e2 = qp_e[2], qp_e1 = qp_e[1], qp_e0 = qp_e[0];
    // ================================================================ early queue: bounds (zq_lane), peek, verdict
    // the lane: the quad's pixel-0 values e1 e2 (from the quad pipeline) and the current triangle's words; its bounds land in
    // the entry LAT cycles later.
    assign      zl_in = qp_v[2];
    wire        zl_v, zl_ok; wire [23:0] zl_lo, zl_hi; wire [3:0] zl_tag;
    zq_lane #(.TAGW(4)) u_zl (.clk, .rst(rst_q), .in_valid(zl_in), .in_e1(qp_e1), .in_e2(qp_e2), .in_zq(cur_zq), .in_d16(depth16),
        .in_tag(eq_wp[3:0]), .out_valid(zl_v), .out_ok(zl_ok), .out_dlo(zl_lo), .out_dhi(zl_hi), .out_tag(zl_tag));
    always @(posedge clk) begin
        zl_sr <= rst_q ? 6'd0 : {zl_sr[4:0], zl_in};
        if (zl_v) eq_bd[zl_tag] <= {zl_hi, zl_lo};
        // the early queue's entry (the room was checked when the item was taken; only this writes the queue)
        if (zl_in) begin
            eq_qx[eq_wp[3:0]] <= qp_qx[2]; eq_qy[eq_wp[3:0]] <= qp_qy[2]; eq_cov[eq_wp[3:0]] <= qp_cov[2];
            eq_e[eq_wp[3:0]] <= {qp_e2, qp_e1, qp_e0}; eq_m[eq_wp[3:0]] <= qp_m[2];
        end
    end
    // a QUAD leaves the quad pipeline into the early queue: the entry is written beside the lane's input
    always @(posedge clk) begin
        if (rst_q) begin eq_wp <= 5'd0; ev_col <= 1'b0; end
        else begin
            ev_col <= 1'b0;
            if (zl_in) begin
                eq_wp <= eq_wp + 5'd1;
                ev_col <= 1'b1; ev_col_ts <= qp_m[2][TSW+6-1 -: TSW]; ev_col_qs <= qp_m[2][5:4]; ev_col_bk <= qp_m[2][2]; ev_col_sl <= qp_m[2][1:0];
            end
        end
    end
    // the early stage's quad (eq_pp): its bounds are in (eq_lv), then it is skipped (ineligible: passes, no peek) or peeks.
    // The peek's band: the current band once it is set up, or the next band from the preload bank.
    wire [3:0] ep = eq_pp[3:0];
    wire       ep_ne = (eq_pp != eq_wp);
    wire [TSW+6-1:0] ep_m = eq_m[ep];
    wire       ep_bank = ep_m[2]; wire [1:0] ep_slot = ep_m[1:0];
    wire       ez_elig = elig_b[ep_bank];
    reg        ek_row;                                       // the early stage's row
    reg        ek_acc;                                       // row 0's result: both pixels reject
    wire e_band = ((ep_slot == rs_slot) && band_run) || ((ep_slot == nx_slot) && nx_peek);
    // eligibility is decided at a quad's first row (it may change while the quad waits: the other bank's in-flight count);
    // a quad whose first row went out always gets its second, so the row toggles stay with their quads
    assign e_req  = ep_ne && eq_lv[ep] && (ez_elig || ek_row) && !pk_block && e_band;
    assign e_next = !((ep_slot == rs_slot) && band_run);
    assign e_x    = {eq_qx[ep], 1'b0};
    assign e_y    = {eq_qy[ep], ek_row};
    assign e_addr = rb_tab[RB_LB'({eq_qy[ep], ek_row}) - bq_y0[ep_slot][RB_LB-1:0]] + RB_AW'(eq_qx[ep]);
    assign e_s    = ep;
    assign e_p    = ek_row;
    // the verdict, three cycles after a row's peek: every covered pixel of the row certainly fails (the bounds) against
    // the pair's depths pk_z[23:0] / [47:24]
    wire [47:0] pd_bd = eq_bd[pd3_s]; wire [3:0] pd_cov = eq_cov[pd3_s];
    wire [2:0]  pd_f  = ds[eq_m[pd3_s][2]].depth_func;
    wire pd_rej = (!pd_cov[{pd3_p, 1'b0}] || rejpx(pd_f, pd_bd[23:0], pd_bd[47:24], pk_z[23:0])) &&
                  (!pd_cov[{pd3_p, 1'b1}] || rejpx(pd_f, pd_bd[23:0], pd_bd[47:24], pk_z[47:24]));
    always @(posedge clk) begin
        if (rst_q) begin ek_acc <= 1'b0; ek_row <= 1'b0; eq_pp <= 5'd0; eq_lv <= '0; eq_vd <= '0; end
        else begin
            // ---- bounds in, a new entry ----
            if (zl_v) begin eq_lv[zl_tag] <= 1'b1; eq_zok[zl_tag] <= zl_ok; end
            if (zl_in) begin eq_lv[eq_wp[3:0]] <= 1'b0; eq_vd[eq_wp[3:0]] <= 1'b0; end
            // ---- a quad not eligible gets its verdict (pass) at once ----
            if (ep_ne && eq_lv[ep] && !ez_elig && !ek_row) begin eq_rej[ep] <= 1'b0; eq_vd[ep] <= 1'b1; eq_pp <= eq_pp + 5'd1; end
            // ---- a row's peek granted ----
            if (e_gnt) begin
                ek_row <= ~ek_row;
                if (ek_row) eq_pp <= eq_pp + 5'd1;
            end
            // ---- the verdicts (the depths are on pk_z three cycles after the issue) ----
            if (pd3_v && pd3_e) begin
                if (pd3_p) begin eq_rej[pd3_s] <= eq_zok[pd3_s] && ek_acc && pd_rej; eq_vd[pd3_s] <= 1'b1; end
                else ek_acc <= pd_rej;
            end
        end
    end

    // ================================================================ pixel issuer: the early queue's head -> quad_setup
    reg         ez_audit = 1'b0;
    // synthesis translate_off
    initial ez_audit = $test$plusargs("EZAUDIT");
    // synthesis translate_on
    reg  [1:0]  pi_n; reg signed [31:0] q_e_h [0:2]; reg [11:0] q_qx_h, q_qy_h;
    wire [3:0]  eq_h  = eq_rp[3:0];
    wire        eq_hv = (eq_cnt != 5'd0) && eq_vd[eq_h];
    wire        e_drop = eq_hv && eq_rej[eq_h] && !ez_audit;
    assign      q_take = eq_hv && (!eq_rej[eq_h] || ez_audit) && (!pi_run || pi_n == 2'd3) &&
                         ((6'(qs_infl) + 6'(qf_cnt)) < 6'(QFD));
    reg         ev_edrop_fr;
    always @(posedge clk) begin
        if (rst_q) begin pi_run <= 1'b0; px_valid <= 1'b0; qi_wp <= 4'd0; eq_rp <= 5'd0; ev_edrop <= 1'b0; c_ezrej1 <= 0; end
        else begin
            px_valid <= 1'b0; ev_edrop <= 1'b0;
            if (pi_run) begin
                px_valid <= 1'b1; px_slot <= qi_qs[qi_wp - 4'd1]; px_tag <= pi_n;
                px_e0 <= q_e_h[0]; px_e1 <= q_e_h[1]; px_e2 <= q_e_h[2]; px_p <= pi_n;
                px_x <= {q_qx_h, pi_n[0]}; px_y <= {q_qy_h, pi_n[1]};
                pi_n <= pi_n + 2'd1;
                if (pi_n == 2'd3) pi_run <= 1'b0;
            end
            if (q_take) begin                                    // (after the pixel above: the overlap restarts the issuer)
                pi_run <= 1'b1; pi_n <= 2'd0;
                qi_qx[qi_wp] <= eq_qx[eq_h]; qi_qy[qi_wp] <= eq_qy[eq_h]; qi_cov[qi_wp] <= eq_cov[eq_h];
                {qi_ts[qi_wp], qi_qs[qi_wp], qi_front[qi_wp], qi_bank[qi_wp], qi_slot[qi_wp]} <= eq_m[eq_h];
                qi_er[qi_wp] <= eq_rej[eq_h];
                qi_wp <= qi_wp + 4'd1; eq_rp <= eq_rp + 5'd1;
                if (eq_rej[eq_h]) c_ezrej1 <= c_ezrej1 + 1;      // (+EZAUDIT: counted, sent on, checked by the late test)
            end
            if (e_drop) begin                                    // certainly hidden: dropped before quad_setup
                eq_rp <= eq_rp + 5'd1; c_ezrej1 <= c_ezrej1 + 1;
                {ev_edrop_ts, ev_edrop_qs, ev_edrop_fr, ev_edrop_bk, ev_edrop_sl} <= eq_m[eq_h]; ev_edrop <= 1'b1;
            end
        end
    end
    // the issuer's copy of the quad (the head may change while the pixels go out)
    always @(posedge clk) if (q_take) begin
        q_e_h[0] <= eq_e[eq_h][31:0]; q_e_h[1] <= eq_e[eq_h][63:32]; q_e_h[2] <= eq_e[eq_h][95:64];
        q_qx_h <= eq_qx[eq_h]; q_qy_h <= eq_qy[eq_h];
    end

    // ================================================================ simulation checks
    for (genvar i = 0; i < 4; i++) begin : CKS
        assign chk_qp_inp[i]  = (qp_v[0] && qp_m[0][1:0] == 2'(i)) || (qp_v[1] && qp_m[1][1:0] == 2'(i)) ||
                                (qp_v[2] && qp_m[2][1:0] == 2'(i)) || (qp_v[3] && qp_m[3][1:0] == 2'(i));
        assign chk_qp_take[i] = qp_in && q_slot == 2'(i);
    end
    for (genvar b = 0; b < 2; b++) begin : CKB
        assign chk_qp_bank[b] = (qp_v[0] && qp_m[0][2] == 1'(b)) || (qp_v[1] && qp_m[1][2] == 1'(b)) ||
                                (qp_v[2] && qp_m[2][2] == 1'(b)) || (qp_v[3] && qp_m[3][2] == 1'(b));
    end
    assign chk_zl_in = zl_in;
    assign chk_zl_slot = qp_m[2][1:0];
    // synthesis translate_off
    always @(posedge clk) if (!rst_q) begin
        if ((eq_pp - eq_rp) > eq_cnt) $fatal(1, "br_early: the peek index ran past the early queue");
        if (chk_triqs && zl_in) $fatal(1, "br_early: a quad entered the lane while the triangle changes");
        if (zl_in && eq_cnt == 5'(EQD)) $fatal(1, "br_early: a quad pushed into a full early queue");
    end
    // synthesis translate_on
    wire _unused = &{1'b0, ev_edrop_fr};
endmodule
`default_nettype wire
