// fsc_issue — the fragment core's issue (a part of shader_core_fs2's frame): the select among the warps' grants,
// the issuing warp's micro-op as the issue bus (an AND-OR of the one-hot grant and every warp's bundle), the frame's
// copy of the micro-op in X, and the shared reservations an issue makes — the write slots ahead (wb_busy), the
// quarter-rate feeder's hold and the collectors' take cycles, the in-flight counts per quarter-rate class with their
// "full" flags, the divider's "in flight".
//   Protocols. rdy_v, grant and the bundles (ins_f .. xc_f): the warps' combinational outputs. issue, sel, s_*: the
//   issue bus, combinational, zero without an issue (the lane modules and the other parts register it). x_*: the
//   micro-op in X, registers. wb_busy, qr_hold, tk, qf_*, inf_idiv: levels (registers) the warps' ready logic reads.
//   bw_sfu .. bw_idiv: a buffered result of the class is written (strobes, fsc_bufw); fire_n_i: an LDV second step
//   starts next cycle and takes a write slot (strobe, fsc_x2).
`default_nettype none
module fsc_issue import fsc_pkg::*; #(
    parameter int NL = 16,
    parameter int NWARP = 4, WW = 2,            // warps; a warp index
    parameter int MADD_LAT = 6,
    parameter int LDV_MODE = 0,
    parameter int QR_INF = 8,                   // micro-ops in flight per quarter-rate class
    parameter bit QR_UNI = 1'b1,                // every kind's feed is equally long
    parameter int R_SFU = 1, R_SC = 1, R_CVT = 1, R_INT = 1,       // lane modules per unit, by kind
    parameter int DT_SFU = 22, DT_SC = 19, DT_CVT = 9, DT_IMUL = 10, TKW = 23,   // the collectors' take cycles after an issue
    parameter int HW = 3                        // the feeder's hold count
)(
    input  wire clk, rst,
    input  wire [NWARP-1:0] rdy_v, grant,
    input  wire [NWARP*64-1:0] ins_f,
    input  wire [NWARP*NL-1:0] am_f, sm_f,
    input  wire [NWARP*WBW-1:0] wbm_f,
    input  wire [NWARP*3-1:0] mk_f,
    input  wire [NWARP*2-1:0] rc_f, wc_f,
    input  wire [NWARP-1:0] first_v, last_v, tex1_v, two_v, late_v,
    input  wire [NWARP*CLS_W-1:0] cls_f,
    input  wire [NWARP*4-1:0] xc_f,
    input  wire        fire_n_i,
    input  wire        bw_sfu, bw_sc, bw_cvt, bw_imul, bw_idiv,
    output reg         issue,
    output reg  [WW-1:0] sel,
    output wire [63:0] s_ins,
    output wire [NL-1:0] s_am, s_sm,
    output wire [2:0]  s_mk,
    output wire [1:0]  s_rc, s_wc,
    output wire        s_first, s_last, s_two, s_late, s_tex1,
    output wire [3:0]  s_xc,
    output reg         x_valid,
    (* max_fanout = 32 *) output reg [WW-1:0] x_w,                  // (the fan-out limit of the lane modules' copies)
    output reg  [63:0] x_ins,
    output reg  [1:0]  x_rc, x_wc,
    output reg  [2:0]  x_mk,
    output reg  [NL-1:0] x_am,
    output reg         x_first, x_last,
    output reg         x_two,
    output reg  [1:0]  x_c2,
    output reg         x_late,
    (* shreg_extract = "no" *) output reg [WBW-1:0] wb_busy,       // bit j: a GPR write j cycles from now (from this S cycle); flops, not an SRL
    output reg  [HW-1:0] qr_hold,                                  // cycles until the next quarter-rate micro-op may issue
    output reg  [TKW-1:0] tk,
    output reg         qf_sfu, qf_sc, qf_cvt, qf_imul,
    output reg         inf_idiv
);
    localparam bit LDVR = (LDV_MODE == 1);
    localparam int QIW = $clog2(QR_INF + 1);       // an in-flight count 0..QR_INF
    (* keep = "true" *) reg rst_s = 1'b1;                              // this part's own reset register
    always @(posedge clk) rst_s <= rst;
    wire fire_n = LDVR & fire_n_i;                                  // (a constant without LDV_MODE 1)
    wire [63:0]   ins_v [0:NWARP-1];
    wire [CLS_W-1:0] cls_v [0:NWARP-1];
    wire [1:0]    rc_v [0:NWARP-1], wc_v [0:NWARP-1];
    wire [2:0]    mk_v [0:NWARP-1];
    wire [NL-1:0] am_v  [0:NWARP-1], sm_v [0:NWARP-1];
    wire [3:0]    xc_v [0:NWARP-1];
    wire [WBW-1:0] wbm_v [0:NWARP-1];
    genvar gg;
    generate for (gg = 0; gg < NWARP; gg = gg + 1) begin : UF
        assign ins_v[gg] = ins_f[gg*64 +: 64]; assign cls_v[gg] = cls_f[gg*CLS_W +: CLS_W];
        assign rc_v[gg] = rc_f[gg*2 +: 2]; assign wc_v[gg] = wc_f[gg*2 +: 2]; assign mk_v[gg] = mk_f[gg*3 +: 3];
        assign am_v[gg] = am_f[gg*NL +: NL]; assign sm_v[gg] = sm_f[gg*NL +: NL];
        assign xc_v[gg] = xc_f[gg*4 +: 4]; assign wbm_v[gg] = wbm_f[gg*WBW +: WBW];
    end endgenerate
    reg  [QIW-1:0] inf_sfu, inf_sc, inf_cvt, inf_imul;
    // sel = the OR-encode of the one-hot grant, one LUT per bit (a priority chain over the grants with 8:1 binary
    // muxes behind it costs two levels and 1.4 ns of select fan-out at 8 warps); sel is read only under issue
    always @* begin
        issue = |rdy_v; sel = '0;
        for (int k = 0; k < NWARP; k++) sel = sel | ({WW{grant[k]}} & WW'(k));
    end
    // ================================================================ S -> X, the shared counters
    // The issuing warp's fields = AND-OR of the one-hot grant and every warp's bundle: two LUT levels at 8 warps with no
    // select encode in front (`ins_v[sel]` behind a priority-encoded sel is 14 levels). Bundle layout,
    // top down: ins 64, am NL, sm NL, wbm WBW, mk 3, rc 2, wc 2, first, last, qr, sfu, sc, cvt, imul, idiv, tex1.
    localparam int BW = 80 + 2*NL + WBW;
    wire [BW-1:0] bnd_v [0:NWARP-1];
    generate for (gg = 0; gg < NWARP; gg = gg + 1) begin : BND
        assign bnd_v[gg] = {ins_v[gg], am_v[gg], sm_v[gg], wbm_v[gg], mk_v[gg], rc_v[gg], wc_v[gg], first_v[gg], last_v[gg],
                            cls_v[gg][C_QR], cls_v[gg][C_SFU], cls_v[gg][C_SC], cls_v[gg][C_CVT],
                            cls_v[gg][C_IMUL], cls_v[gg][C_IDIV], tex1_v[gg]};
    end endgenerate
    wire [BW-1:0] s_bnd;
    genvar gb;
    generate for (gb = 0; gb < BW; gb = gb + 1) begin : OH
        wire [NWARP-1:0] col;
        for (genvar k2 = 0; k2 < NWARP; k2 = k2 + 1) begin : C assign col[k2] = bnd_v[k2][gb]; end
        assign s_bnd[gb] = |(grant & col);
    end endgenerate
    assign s_ins = s_bnd[BW-1 -: 64];
    assign s_am = s_bnd[WBW+16+NL +: NL]; assign s_sm = s_bnd[WBW+16 +: NL];
    wire [WBW-1:0] s_wbm = s_bnd[16 +: WBW];
    assign s_mk = s_bnd[15:13];
    assign s_rc = s_bnd[12:11]; assign s_wc = s_bnd[10:9];
    assign s_first = s_bnd[8]; assign s_last = s_bnd[7];
    wire        s_qr = s_bnd[6], s_sfu = s_bnd[5], s_sc = s_bnd[4], s_cvt = s_bnd[3], s_imul = s_bnd[2],
                s_idiv = s_bnd[1];
    assign s_tex1 = s_bnd[0];                                       // s_tex1: a TEX's first micro-op issues
    // STO2 / TEX2: the issuing warp's "two components" class bit (one more one-hot column, the same depth as the
    // bundle's) and the component fields of its second read (four more columns)
    assign s_two = |(grant & two_v);
    assign s_late = |(grant & late_v);                              // WR_LATE: the issuing micro-op takes the late write cycle
    generate for (gb = 0; gb < 4; gb = gb + 1) begin : XCO
        wire [NWARP-1:0] col;
        for (genvar k3 = 0; k3 < NWARP; k3 = k3 + 1) begin : C assign col[k3] = xc_v[k3][gb]; end
        assign s_xc[gb] = |(grant & col);
    end endgenerate
    // the issuing quarter-rate micro-op's feed length less 1 (the feeder is busy that long from X2) and, with feeds of
    // different lengths, its collector's take cycle
    wire [HW-1:0] s_qfl = QR_UNI ? HW'(4*R_SFU - 1)
                        : (({HW{s_sfu}} & HW'(4*R_SFU - 1)) | ({HW{s_sc}} & HW'(4*R_SC - 1)) | ({HW{s_cvt}} & HW'(4*R_CVT - 1)) |
                           ({HW{s_imul | s_idiv}} & HW'(4*R_INT - 1)));
    wire [TKW-1:0] s_tk = ({TKW{s_sfu}} & (TKW'(1) << (DT_SFU - 1))) | ({TKW{s_sc}} & (TKW'(1) << (DT_SC - 1))) |
                          ({TKW{s_cvt}} & (TKW'(1) << (DT_CVT - 1))) | ({TKW{s_imul}} & (TKW'(1) << (DT_IMUL - 1)));
    // the frame's copy of the micro-op in X (the fields load every cycle: the issue bus is zero without an issue)
    always @(posedge clk) begin
        x_w <= sel; x_ins <= s_ins; x_rc <= s_rc; x_wc <= s_wc; x_mk <= s_mk;
        x_first <= s_first; x_last <= s_last; x_two <= s_two; x_c2 <= s_xc[1:0];
        x_am <= s_am; x_late <= s_late;
    end
    always @(posedge clk) begin
        if (rst_s) begin x_valid <= 1'b0; wb_busy <= '0; qr_hold <= '0; tk <= '0; inf_sfu <= '0; inf_sc <= '0; inf_cvt <= '0;
                       inf_imul <= '0; qf_sfu <= 1'b0; qf_sc <= 1'b0; qf_cvt <= 1'b0; qf_imul <= 1'b0;
                       inf_idiv <= 1'b0; end
        else begin
            x_valid <= issue;
            // the write lands 2 + lat cycles after this S cycle = 1 + lat cycles after the next one (checked there)
            // (LDV1: a second step starting next cycle writes MADD_LAT cycles after that; fire_n saw the slot free)
            wb_busy <= (wb_busy >> 1) | s_wbm | (fire_n ? (WBW'(1) << MADD_LAT) : WBW'(0));
            // quarter-rate micro-ops a feed apart (the feeder is busy 4 cycles from X2 with a unit per lane module);
            // in flight per class
            qr_hold <= s_qr ? s_qfl : (qr_hold != '0) ? qr_hold - HW'(1) : '0;
            if (!QR_UNI) tk <= (tk >> 1) | s_tk;
            inf_sfu <= inf_sfu + QIW'(s_sfu) - QIW'(bw_sfu);
            inf_sc  <= inf_sc  + QIW'(s_sc)  - QIW'(bw_sc);
            inf_cvt <= inf_cvt + QIW'(s_cvt) - QIW'(bw_cvt);
            inf_imul <= inf_imul + QIW'(s_imul) - QIW'(bw_imul);
            qf_sfu  <= (inf_sfu  + QIW'(s_sfu)  - QIW'(bw_sfu))  == QIW'(QR_INF);
            qf_sc   <= (inf_sc   + QIW'(s_sc)   - QIW'(bw_sc))   == QIW'(QR_INF);
            qf_cvt  <= (inf_cvt  + QIW'(s_cvt)  - QIW'(bw_cvt))  == QIW'(QR_INF);
            qf_imul <= (inf_imul + QIW'(s_imul) - QIW'(bw_imul)) == QIW'(QR_INF);
            inf_idiv <= (inf_idiv | s_idiv) & ~bw_idiv;
        end
    end
    // synthesis translate_off
    always @(posedge clk) if (!rst_s && (inf_sfu > QIW'(QR_INF) || inf_sc > QIW'(QR_INF) || inf_cvt > QIW'(QR_INF) || inf_imul > QIW'(QR_INF)))
        $fatal(1, "shader_core_fs2: more than QR_INF quarter-rate micro-ops of a class in flight");
    // synthesis translate_on
endmodule
`default_nettype wire
