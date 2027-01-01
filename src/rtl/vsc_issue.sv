// vsc_issue — the vertex core's issue (a part of shader_core_vs2's frame): the grant — the oldest ready warp in
// retire order, one-hot — with its select, the issuing warp's micro-op as the issue bus (an AND-OR of the grant and
// every warp's bundle), the frame's copy of the micro-op in X, and the shared reservations an issue makes — the
// write slots ahead (wb_busy), the quarter-rate feeder's hold and the collectors' take cycles, the in-flight counts
// per quarter-rate class, the divider's "in flight".
//   Protocols. rdy_v and the bundles (ins_f .. cls_f): the warps' combinational outputs; rp: level (vsc_slots).
//   grant, issue, sel, s_*: combinational, the issue bus zero without an issue (the lane modules and the other parts
//   register it). x_*: the micro-op in X, registers. wb_busy, qr_hold, tk, inf_*: levels (registers) the warps'
//   ready logic reads. bw_sfu .. bw_idiv: a buffered result of the class is written (strobes, vsc_bufw).
`default_nettype none
module vsc_issue import vsc_pkg::*; #(
    parameter int NL = 16,
    parameter int NWARP = 4, WW = 2,            // warps; a warp index
    parameter bit QR_UNI = 1'b1,                // every kind's feed is equally long
    parameter int R_SFU = 1, R_SC = 1, R_CVT = 1, R_INT = 1,       // lane modules per unit, by kind
    parameter int DT_SFU = 19, DT_SC = 19, DT_CVT = 9, DT_IMUL = 10, TKW = 20,   // the collectors' take cycles after an issue
    parameter int HW = 3                        // the feeder's hold count
)(
    input  wire clk, rst,
    input  wire [NWARP-1:0] rdy_v,
    input  wire [WW-1:0] rp,
    output wire [NWARP-1:0] grant,
    input  wire [NWARP*64-1:0] ins_f,
    input  wire [NWARP*NL-1:0] am_f,
    input  wire [NWARP*16-1:0] wbm_f,
    input  wire [NWARP*3-1:0] mk_f,
    input  wire [NWARP*2-1:0] rc_f, wc_f,
    input  wire [NWARP*CLS_W-1:0] cls_f,
    input  wire        bw_sfu, bw_sc, bw_cvt, bw_imul, bw_idiv,   // a buffered class writes this cycle
    output reg         issue,
    output reg  [WW-1:0] sel,
    output wire [63:0] s_ins,
    output wire [NL-1:0] s_am,
    output wire [2:0]  s_mk,
    output wire [1:0]  s_rc, s_wc,
    output reg         x_valid,
    (* max_fanout = 32 *) output reg [WW-1:0] x_w,                  // (the fan-out limit of the lane modules' copies)
    output reg  [63:0] x_ins,
    output reg  [1:0]  x_rc, x_wc,
    output reg  [2:0]  x_mk,
    output reg  [15:0] wb_busy,                 // bit j: a GPR write j cycles from now (from this S cycle)
    output reg  [HW-1:0] qr_hold,               // cycles until the next quarter-rate micro-op may issue
    output reg  [TKW-1:0] tk,
    output reg  [1:0]  inf_sfu, inf_sc, inf_cvt, inf_imul,
    output reg         inf_idiv
);
    (* keep = "true" *) reg rst_s = 1'b1;                              // this part's own reset register
    always @(posedge clk) rst_s <= rst;
    wire [15:0]   wbm_v [0:NWARP-1];                                // the wb_busy bit the warp's issue would set
    wire [63:0]   ins_v [0:NWARP-1];
    wire [CLS_W-1:0] cls_v [0:NWARP-1];
    wire [1:0]    rc_v [0:NWARP-1], wc_v [0:NWARP-1];
    wire [2:0]    mk_v [0:NWARP-1];
    wire [NL-1:0] am_v  [0:NWARP-1];
    genvar gg;
    generate for (gg = 0; gg < NWARP; gg = gg + 1) begin : UF
        assign ins_v[gg] = ins_f[gg*64 +: 64]; assign cls_v[gg] = cls_f[gg*CLS_W +: CLS_W];
        assign rc_v[gg] = rc_f[gg*2 +: 2]; assign wc_v[gg] = wc_f[gg*2 +: 2]; assign mk_v[gg] = mk_f[gg*3 +: 3];
        assign am_v[gg] = am_f[gg*NL +: NL]; assign wbm_v[gg] = wbm_f[gg*16 +: 16];
    end endgenerate
    // the oldest ready warp first: a one-hot grant (warp w wins when no older warp is ready), sel = its OR-encode, one LUT
    // per bit (a priority chain over the ready bits with binary muxes behind it is too slow in front of x_w and its
    // replicas); sel is read only under issue
    function automatic [NWARP-1:0] older_of(input int w, input int r);  // the warps ahead of w in the order rp, rp+1, ..
        older_of = '0;
        for (int v = 0; v < NWARP; v++) if ((v - r + NWARP) % NWARP < (w - r + NWARP) % NWARP) older_of[v] = 1'b1;
    endfunction
    generate for (gg = 0; gg < NWARP; gg = gg + 1) begin : GR
        assign grant[gg] = rdy_v[gg] & ~|(rdy_v & older_of(gg, int'(rp)));
    end endgenerate
    always @* begin
        issue = |rdy_v; sel = '0;
        for (int k = 0; k < NWARP; k++) sel = sel | ({WW{grant[k]}} & WW'(k));
    end
    // ================================================================ S -> X, the shared counters
    // The issuing warp's fields = AND-OR of the one-hot grant and every warp's bundle: no select encode in front
    // (`ins_v[sel]` and the x_w replicas behind a priority-encoded sel are too slow). Bundle layout, top down:
    // ins 64, am NL, wbm 16, mk 3, rc 2, wc 2, qr, sfu, sc, cvt, imul, idiv.
    localparam int BW = 93 + NL;
    wire [BW-1:0] bnd_v [0:NWARP-1];
    generate for (gg = 0; gg < NWARP; gg = gg + 1) begin : BND
        assign bnd_v[gg] = {ins_v[gg], am_v[gg], wbm_v[gg], mk_v[gg], rc_v[gg], wc_v[gg],
                            cls_v[gg][C_QR], cls_v[gg][C_SFU], cls_v[gg][C_SC], cls_v[gg][C_CVT],
                            cls_v[gg][C_IMUL], cls_v[gg][C_IDIV]};
    end endgenerate
    wire [BW-1:0] s_bnd;
    genvar gb;
    generate for (gb = 0; gb < BW; gb = gb + 1) begin : OH
        wire [NWARP-1:0] col;
        for (genvar k2 = 0; k2 < NWARP; k2 = k2 + 1) begin : C assign col[k2] = bnd_v[k2][gb]; end
        assign s_bnd[gb] = |(grant & col);
    end endgenerate
    assign s_ins = s_bnd[BW-1 -: 64];
    assign s_am = s_bnd[29 +: NL]; wire [15:0] s_wbm = s_bnd[28:13];
    assign s_mk = s_bnd[12:10];
    assign s_rc = s_bnd[9:8]; assign s_wc = s_bnd[7:6];
    wire        s_qr = s_bnd[5], s_sfu = s_bnd[4], s_sc = s_bnd[3], s_cvt = s_bnd[2], s_imul = s_bnd[1], s_idiv = s_bnd[0];
    // the issuing quarter-rate micro-op's feed length less 1 (the feeder is busy that long from X2) and, with feeds of
    // different lengths, its collector's take cycle
    wire [HW-1:0] s_qfl = QR_UNI ? HW'(4*R_SFU - 1)
                        : (({HW{s_sfu}} & HW'(4*R_SFU - 1)) | ({HW{s_sc}} & HW'(4*R_SC - 1)) | ({HW{s_cvt}} & HW'(4*R_CVT - 1)) |
                           ({HW{s_imul | s_idiv}} & HW'(4*R_INT - 1)));
    wire [TKW-1:0] s_tk = ({TKW{s_sfu}} & (TKW'(1) << (DT_SFU - 1))) | ({TKW{s_sc}} & (TKW'(1) << (DT_SC - 1))) |
                          ({TKW{s_cvt}} & (TKW'(1) << (DT_CVT - 1))) | ({TKW{s_imul}} & (TKW'(1) << (DT_IMUL - 1)));
    // the frame's copy of the micro-op in X (the fields load every cycle: the issue bus is zero without an issue)
    always @(posedge clk) begin x_w <= sel; x_ins <= s_ins; x_rc <= s_rc; x_wc <= s_wc; x_mk <= s_mk; end
    always @(posedge clk) begin
        if (rst_s) begin x_valid <= 1'b0; wb_busy <= 16'd0; qr_hold <= '0; tk <= '0; inf_sfu <= 2'd0; inf_sc <= 2'd0; inf_cvt <= 2'd0;
                       inf_imul <= 2'd0; inf_idiv <= 1'b0; end
        else begin
            x_valid <= issue;
            // the write lands 2 + lat cycles after this S cycle = 1 + lat cycles after the next one (checked there)
            wb_busy <= (wb_busy >> 1) | s_wbm;
            // quarter-rate micro-ops 4 cycles apart (the feeder is busy 4 cycles from X2); in flight per class
            qr_hold <= s_qr ? s_qfl : (qr_hold != '0) ? qr_hold - HW'(1) : '0;
            if (!QR_UNI) tk <= (tk >> 1) | s_tk;
            inf_sfu <= inf_sfu + 2'(s_sfu) - 2'(bw_sfu);
            inf_sc  <= inf_sc  + 2'(s_sc)  - 2'(bw_sc);
            inf_cvt <= inf_cvt + 2'(s_cvt) - 2'(bw_cvt);
            inf_imul <= inf_imul + 2'(s_imul) - 2'(bw_imul);
            inf_idiv <= (inf_idiv | s_idiv) & ~bw_idiv;
        end
    end
endmodule
`default_nettype wire
