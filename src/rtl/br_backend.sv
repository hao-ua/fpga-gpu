// br_backend — the render engine's back end: finished warps -> fragments at the ROP's input, in launch order.
// The launched quads' metadata waits in a ring written by the launch (mw_we; FS_NWARP + 1 warp entries: the core's
// output latch frees a warp's slot before its rows are read). One write site and one read site, so LUTRAM
// ({warp entry, quad}): mw_q = {band slot, front, depth, triangle slot, coverage, qy, qx}, mw_w = {the warp's
// draw-state bank, its last quad}.
// Warp rq (launch order): quads 0..its last, each read as 5 rows from the core's output store, TWO rows per cycle
// (out_sel / out_sel2 = {quad, 2k} / {quad, 2k + 1}: colour x y, z w, then depth) into the row buffer rb_*, handed to
// the pixel stage in the depth row's cycle when it is free (else B_HAND waits); the warp is acked (fs_ack) after its
// last quad's rows. Pixel stage: one quad ROW = one pixel PAIR per cycle through the conversion steps:
// c1 = lane select + A, c2 = B1, br_* = B2; the quad is done with its second row (ev_fin), and the next quad's rows
// may be handed over in that same cycle (≈ 3 cycles per quad: the rows). All steps advance together whenever the
// output register is free.
// A fragment is a pixel PAIR (a quad row): br_x even, br_pv the pixels present (covered, not killed, inside the
// scissor of its OWN draw-state bank — the ROP gets the pixels pre-masked), pixel p's fields at index p; its colour
// in the render target's channel units (round(c * 16 (2^n - 1)) per channel of n bits; its alpha also in the units
// of the colour channels, for the alpha factors) and its depth (gl_FragDepth if written, else the interpolated one)
// as unorm of the attachment's 24 or 16 bits; its cell address in the band buffer (br_addr; br_addr_n = the address
// presented next cycle, for the ROP's early hazard check).
// The ROP's state follows the fragment at its input: a fragment of the other bank waits until the RMW pipe is empty,
// then rop_bank switches (fragments arrive in launch order, so every fragment of the old bank is through by then);
// a fragment of a later band waits until the band manager has started its band.
//   tail_b[b] / tail_s[i]: a fragment of bank b / band slot i is in the conversion steps or at the ROP's input.
`default_nettype none
module br_backend import br_pkg::*; #(
    parameter int NTS      = 16,
    parameter int FS_NL    = 16,
    parameter int FS_NWARP = 4,
    parameter int NLMAX    = 8,
    parameter int CELLS    = 4096,
    parameter bit BE_NOZ   = 1'b0,               // a warp whose program writes no gl_FragDepth is read in 2 cycles per
                                                 // quad (no depth row) instead of 3
    localparam int TSW = $clog2(NTS), RB_AW = $clog2(CELLS), RB_LB = $clog2(NLMAX),
    localparam int FQ = FS_NL / 4, LQB = (FQ > 1) ? $clog2(FQ) : 1,
    localparam int QSW = (FS_NL > 16) ? 3 : 2,
    localparam int MQW = 2 + 1 + 96 + TSW + 4 + 12 + 12,
    localparam int MWW = $clog2(FS_NWARP + 1)
)(
    input  wire             clk, rst,
    // the frame's target (levels)
    input  wire [1:0]       rt_fmt,
    input  wire             depth16,
    // the launch: the metadata ring's write
    input  wire             mw_we,
    input  wire [MWW-1:0]   mw_wa_w,
    input  wire [MWW+LQB-1:0] mw_wa_q,
    input  wire [MQW-1:0]   mw_wd_q,
    input  wire [LQB:0]     mw_wd_w,
    // the fragment core's output store
    input  wire             fs_out_valid,
    output reg              fs_ack,
    output wire [QSW+2:0]   fs_out_sel, fs_out_sel2,
    input  wire [4*W-1:0]   fs_out_row, fs_out_row2,
    input  wire             fs_out_depthw,
    input  wire [FS_NL-1:0] fs_out_kill,
    // draw state and bands (levels)
    input  wire [DSW-1:0]   ds0, ds1,
    input  wire [1:0]       rs_slot,
    input  wire             band_on,
    input  wire [4*11-1:0]  bq_y0_f,
    input  wire [NLMAX*RB_AW-1:0] rb_tab_f,
    // the ROP's fragment input
    output wire             frag_valid,
    output reg  [1:0]       br_pv,
    output reg  [CW-1:0]    br_x, br_y,
    output wire [103:0]     br_c16,
    output wire [51:0]      br_sa,
    output reg  [47:0]      br_z,
    output reg              br_front,
    output reg  [RB_AW-1:0] br_addr,
    output wire [RB_AW-1:0] br_addr_n,
    input  wire             rop_ready, rmw_idle,
    output reg              rop_bank,
    // in flight
    output reg              ev_fin,
    output reg  [TSW-1:0]   ev_fin_ts,
    output reg              ev_fin_bk,
    output reg  [1:0]       ev_fin_sl,
    output wire [1:0]       tail_b,
    output wire [3:0]       tail_s,
    // (counters) fragments wait for their band / the ROP stalls the back end
    output wire             st_bandwait, st_ropstall
);
    (* max_fanout = 64 *) reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;
    dst_t ds [0:1];
    assign ds[0] = ds0; assign ds[1] = ds1;
    wire [10:0] bq_y0 [0:3];
    for (genvar i = 0; i < 4; i++) begin : BQF assign bq_y0[i] = bq_y0_f[i*11 +: 11]; end
    wire [RB_AW-1:0] rb_tab [0:NLMAX-1];
    for (genvar i = 0; i < NLMAX; i++) begin : RBF assign rb_tab[i] = rb_tab_f[i*RB_AW +: RB_AW]; end

    // ================================================================ conversions
    // Three pipeline steps each. Colour: the multiplier's operands, the product, the rounding (brb_cn, a DSP48 each).
    // Depth: A = kind, product, shift amount; B1 = shift and round bits; B2 = round, saturate.
    // channel value = clamp(f, 0, 1) * ONE rounded to nearest (no ties), NaN -> 0 (b_ref f24_cn); ONE = 16 (2^n - 1)
    // for a channel of n bits of the render target (4080 = c16 for RGBA8)
    function automatic [3:0] chn(input [1:0] f, input [1:0] ch);   // channel widths {R, G, B, A} per format (as tmu24)
        case (f)
            2'd0: chn = 4'd8;
            2'd1: chn = 4'd4;
            2'd2: chn = (ch == 2'd3) ? 4'd1 : 4'd5;
            default: chn = (ch == 2'd1) ? 4'd6 : (ch == 2'd3) ? 4'd0 : 4'd5;
        endcase
    endfunction
    // depth = clamp(f, 0, 1) * (2^b - 1) rounded to nearest even (b_ref f24_u24 / f24_u16): gl_FragDepth, b = 24 or 16
    function automatic [50:0] u24_a(input [W-1:0] f, input d16);   // {kind, rsh[6:0], p[41:0]}
        reg [6:0] e; reg [16:0] sig; reg [1:0] k;
        e = f[22:16]; sig = {1'b1, f[15:0]};
        k = (f[23] || e == 7'd0 || (e == 7'h7F && f[15:0] != 0)) ? 2'd1 : (e >= 7'd63) ? 2'd2 : 2'd0;
        u24_a = {k, 7'd79 - e, d16 ? (42'(sig) << 16) - 42'(sig) : (42'(sig) << 24) - 42'(sig)};
    endfunction
    function automatic [27:0] u24_b1(input [50:0] a);           // {kind, guard, sticky, q[23:0]}; q < 2^24
        reg [1:0] k; reg [6:0] rsh; reg [41:0] p;
        {k, rsh, p} = a;
        if (k != 2'd0 || rsh > 7'd41) u24_b1 = {k, 26'd0};
        else u24_b1 = {k, p[rsh - 7'd1], |(p & ((42'd1 << (rsh - 7'd1)) - 42'd1)), 24'(p >> rsh)};
    endfunction
    function automatic [23:0] u24_b2(input [27:0] b, input d16);   // half to even: up = guard & (sticky | odd)
        u24_b2 = (b[27:26] == 2'd1) ? 24'd0 : (b[27:26] == 2'd2) ? (d16 ? 24'h00FFFF : 24'hFFFFFF)
                                                                  : b[23:0] + 24'(b[25] & (b[24] | b[0]));
    endfunction
    wire [3:0] n_r = chn(rt_fmt, 2'd0), n_g = chn(rt_fmt, 2'd1), n_b = chn(rt_fmt, 2'd2), n_a = chn(rt_fmt, 2'd3);

    // ================================================================ the launched quads' metadata ring
    (* ram_style="distributed" *) reg [MQW-1:0] mw_q [0:((FS_NWARP+1) << LQB)-1];
    (* ram_style="distributed" *) reg [LQB:0] mw_w [0:FS_NWARP];
    always @(posedge clk) if (!rst_q && mw_we) begin
        mw_q[mw_wa_q] <= mw_wd_q;
        mw_w[mw_wa_w] <= mw_wd_w;
    end

    // ================================================================ the ROP's input stage
    reg         br_valid; reg br_bank;
    reg  [1:0]  br_slot, c1_slot, c2_slot;       // the fragments' band slots (back end -> ROP)
    reg         c1_v, c2_v, bq_v;                // back-end conversion steps / the quad being converted in use
    reg         c1_bank, c2_bank;                // the conversion steps' draw-state banks
    reg  [RB_AW-1:0] c2_addr;                    // the c2 fragment's cell address (see br_addr_c)
    wire [RB_AW-1:0] br_addr_c;
    wire        br_ready;
    wire        rop_sw   = br_valid && (br_bank != rop_bank);
    wire        rop_hold = rop_sw || (br_valid && (br_slot != rs_slot || !band_on));
    assign      br_ready = rop_ready && !rop_hold;
    assign      frag_valid = br_valid && !rop_hold;
    always @(posedge clk) begin
        if (rst_q) rop_bank <= 1'b0;
        else if (rop_sw && rmw_idle) rop_bank <= br_bank;
    end
    for (genvar b = 0; b < 2; b++) begin : TB
        assign tail_b[b] = (c1_v && c1_bank == 1'(b)) || (c2_v && c2_bank == 1'(b)) || (br_valid && br_bank == 1'(b));
    end
    for (genvar i = 0; i < 4; i++) begin : TS
        assign tail_s[i] = (c1_v && c1_slot == 2'(i)) || (c2_v && c2_slot == 2'(i)) || (br_valid && br_slot == 2'(i));
    end
    assign st_bandwait = rop_hold && !rop_sw;
    assign st_ropstall = br_valid && !br_ready;

    // ================================================================ back end: finished warps -> the ROP, in order
    typedef enum logic [1:0] {B_IDLE, B_ROW, B_HAND} bs_t;
    bs_t bs;
    reg [MWW-1:0] rq; reg [LQB-1:0] bqi; reg [1:0] brow; reg [VW-1:0] rb_col; reg [4*W-1:0] rb_dep;
    wire [LQB-1:0] bqx = (FQ > 1) ? bqi : '0;                          // bqi as a select index
    wire [LQB:0] mw_rw = mw_w[rq];                                     // {bank, last quad} of warp rq
    reg bl; reg [VW-1:0] bq_col; reg [4*W-1:0] bq_dep; reg bq_dw; reg [3:0] bq_kill;
    reg [11:0] bq_qx, bq_qy; reg [3:0] bq_cov; reg [95:0] bq_d24; reg bq_front, bq_bank; reg [TSW-1:0] bq_ts; reg [1:0] bq_slot;
    assign fs_out_sel  = {QSW'(bqi), brow, 1'b0};
    assign fs_out_sel2 = {QSW'(bqi), brow, 1'b1};
    wire bc_adv  = !br_valid || br_ready;
    wire bq_free = !bq_v || (bc_adv && bl);                           // empty, or its last row leaves this cycle
    // BE_NOZ: a warp whose program wrote no gl_FragDepth has no depth row to read — its quads are handed over in the
    // cycle of their second colour row (z w taken straight from the store's outputs), 2 cycles per quad instead of 3
    wire be_noz  = BE_NOZ && !fs_out_depthw;
    wire be_h1   = (bs == B_ROW) && (brow == 2'd1) && be_noz;          // the no-depth hand-over cycle
    wire hand_ok = (bs == B_ROW && brow == 2'd2) || be_h1 || (bs == B_HAND);    // the quad's rows are (being) read
    reg [CW-1:0] c1_x, c1_y, c2_x, c2_y; reg c1_front, c2_front, c1_dw, c2_dw; reg [1:0] c1_pv, c2_pv;
    reg [50:0] c1_z [0:1]; reg [27:0] c2_z [0:1]; reg [23:0] c1_d24 [0:1], c2_d24 [0:1];
    // the colour converters, one per channel of each of the row's two pixels and two more for its alpha (in G's and in
    // R / B's units): their three registers advance with c1, c2 and br, the last one is the ROP's input
    for (genvar p = 0; p < 2; p++) begin : CN
        wire [W-1:0]  f [0:3]; wire [12:0] q [0:5];
        for (genvar c = 0; c < 4; c++) begin : CH assign f[c] = bl ? bq_col[(2 + p)*TW + c*W +: W] : bq_col[p*TW + c*W +: W]; end
        brb_cn u_r   (.clk, .ce(bc_adv), .f(f[0]), .n(n_r), .q(q[0]));
        brb_cn u_g   (.clk, .ce(bc_adv), .f(f[1]), .n(n_g), .q(q[1]));
        brb_cn u_b   (.clk, .ce(bc_adv), .f(f[2]), .n(n_b), .q(q[2]));
        brb_cn u_a   (.clk, .ce(bc_adv), .f(f[3]), .n(n_a), .q(q[3]));
        brb_cn u_ag  (.clk, .ce(bc_adv), .f(f[3]), .n(n_g), .q(q[4]));
        brb_cn u_arb (.clk, .ce(bc_adv), .f(f[3]), .n(n_r), .q(q[5]));
        assign br_c16[p*52 +: 52] = {q[0], q[1], q[2], q[3]};
        assign br_sa[p*26 +: 26]  = {q[4], q[5]};
    end
    // the c2 fragment's cell address, a REGISTER formed as the fragment enters c2: its band line comes from ITS band's
    // y0 (a fragment of the next band waits at br while the ROP still runs the current one), the line's cell base from
    // rb_tab. Exact: rb_tab follows the target's width (constant within a frame) and a slot's y0 is rewritten only
    // once the slot is free — after its band's flush, which waits for every fragment of the slot to leave c1 / c2 / br
    assign br_addr_c = c2_addr;
    assign br_addr_n = bc_adv ? br_addr_c : br_addr;                   // what br_addr holds next cycle (the ROP's early hazard check)
    // synthesis translate_off
    always @(posedge clk) if (!rst_q && c2_v && c2_addr != rb_tab[RB_LB'(c2_y[RB_LB-1:0]) - bq_y0[c2_slot][RB_LB-1:0]] + RB_AW'(c2_x >> 1))
        $fatal(1, "br_backend: c2_addr %0d differs from the c2 fragment's (%0d, %0d) cell", c2_addr, c2_x, c2_y);
    // synthesis translate_on
    always @(posedge clk) begin
        if (rst_q) begin rq <= '0; bqi <= '0; brow <= 2'd0; bs <= B_IDLE; bq_v <= 1'b0; fs_ack <= 1'b0; br_valid <= 1'b0;
                       ev_fin <= 1'b0; c1_v <= 1'b0; c2_v <= 1'b0; bl <= 1'b0; end
        else begin
            fs_ack <= 1'b0; ev_fin <= 1'b0;
            // ---- pixel stage (first: the hand-over below may reload bq in the cycle its last row leaves) ----
            if (bc_adv) begin
                c1_v <= 1'b0;
                if (bq_v) begin : PX
                    reg [1:0] pv2;                                    // the row's pixels present: covered, not killed
                    pv2 = {bq_cov[{bl, 1'b1}] & ~bq_kill[{bl, 1'b1}], bq_cov[{bl, 1'b0}] & ~bq_kill[{bl, 1'b0}]};
                    c1_v <= |pv2; c1_pv <= pv2;
                    c1_x <= {bq_qx, 1'b0}; c1_y <= {bq_qy, bl}; c1_front <= bq_front; c1_dw <= bq_dw; c1_bank <= bq_bank; c1_slot <= bq_slot;
                    for (int p = 0; p < 2; p++) begin : LN
                        int l; l = 2 * int'(bl) + p;                  // the quad lane of pixel p of row bl
                        c1_z[p] <= u24_a(bq_dep[l*W +: W], depth16); c1_d24[p] <= bq_d24[l*24 +: 24];
                    end
                    bl <= ~bl;
                    if (bl) begin bq_v <= 1'b0; ev_fin <= 1'b1; ev_fin_ts <= bq_ts; ev_fin_bk <= bq_bank; ev_fin_sl <= bq_slot; end
                end
                c2_v <= c1_v; c2_pv <= c1_pv; c2_x <= c1_x; c2_y <= c1_y; c2_front <= c1_front; c2_dw <= c1_dw; c2_bank <= c1_bank;
                c2_slot <= c1_slot;
                c2_addr <= rb_tab[RB_LB'(c1_y[RB_LB-1:0]) - bq_y0[c1_slot][RB_LB-1:0]] + RB_AW'(c1_x >> 1);
                for (int p = 0; p < 2; p++) begin c2_z[p] <= u24_b1(c1_z[p]); c2_d24[p] <= c1_d24[p]; end
                br_valid <= c2_v; br_pv <= c2_pv & sc_mask(ds[c2_bank], c2_x, c2_y); br_x <= c2_x; br_y <= c2_y; br_front <= c2_front; br_bank <= c2_bank; br_slot <= c2_slot;
                br_addr <= br_addr_c;
                for (int p = 0; p < 2; p++) br_z[p*24 +: 24] <= c2_dw ? u24_b2(c2_z[p], depth16) : c2_d24[p];
            end
            // ---- rows: two per cycle; the hand-over with the depth row when the pixel stage is free ----
            case (bs)
                B_IDLE: if (fs_out_valid && !fs_ack) begin bqi <= '0; brow <= 2'd0; bs <= B_ROW; end
                B_ROW: begin                                        // out_sel / out_sel2 = {bqi, brow, 0 / 1} this cycle
                    if (brow == 2'd2) begin rb_dep <= fs_out_row; if (!bq_free) bs <= B_HAND; end
                    else begin : RW
                        int c0; c0 = brow[0] ? 2 : 0;               // components c0 (out_row) and c0 + 1 (out_row2)
                        for (int p = 0; p < 4; p++) begin
                            rb_col[p*TW + c0*W +: W]       <= fs_out_row[p*W +: W];
                            rb_col[p*TW + (c0 + 1)*W +: W] <= fs_out_row2[p*W +: W];
                        end
                        if (be_h1) begin if (!bq_free) bs <= B_HAND; end   // no depth row: the hand-over is now (below) or waits
                        else brow <= brow + 2'd1;
                    end
                end
                B_HAND: ;
                default: bs <= B_IDLE;
            endcase
            if (hand_ok && bq_free) begin                           // the quad's rows into the pixel stage
                bq_v <= 1'b1; bl <= 1'b0; bq_col <= rb_col; bq_dep <= (bs == B_ROW) ? fs_out_row : rb_dep; bq_dw <= fs_out_depthw;
                if (be_h1)                                          // z w are on the store's outputs this cycle (bq_dep: unused)
                    for (int p = 0; p < 4; p++) begin
                        bq_col[p*TW + 2*W +: W] <= fs_out_row[p*W +: W]; bq_col[p*TW + 3*W +: W] <= fs_out_row2[p*W +: W];
                    end
                bq_kill <= fs_out_kill[bqx*4 +: 4];
                {bq_slot, bq_front, bq_d24, bq_ts, bq_cov, bq_qy, bq_qx} <= mw_q[{rq, bqi}]; bq_bank <= mw_rw[LQB];
                if (bqi == mw_rw[LQB-1:0]) begin fs_ack <= 1'b1; rq <= (rq == MWW'(FS_NWARP)) ? '0 : rq + 1'b1; bs <= B_IDLE; end
                else begin bqi <= bqi + LQB'(1); brow <= 2'd0; bs <= B_ROW; end
            end
        end
    end
endmodule

// brb_cn — one colour channel: clamp(f, 0, 1) * 16 (2^n - 1) rounded to nearest, NaN -> 0 (FP24 f, n = the channel's
// bits, constant within a frame); q three enabled cycles after f. With f = sig * 2^(e - 79) the value is
// sig * ((2^n - 1) << (e - 50)) * 2^-25: a shift that never goes right, so one multiplier and the rounding constant
// 2^24 give it exactly. Below e = 50 the value is under one half; from 1.0 on f counts as 1.0.
module brb_cn (
    input  wire         clk, ce,
    input  wire [23:0]  f,
    input  wire [3:0]   n,
    output wire [12:0]  q
);
    wire [6:0]  e    = f[22:16];
    wire        zero = f[23] || e < 7'd50 || (e == 7'h7F && f[15:0] != 16'd0);
    wire        one  = e >= 7'd63;
    wire [7:0]  mx   = 8'((9'd1 << n) - 9'd1);
    reg  [16:0] sig;
    reg  [20:0] k;
    (* use_dsp = "yes" *) reg [37:0] m;
    (* use_dsp = "yes" *) reg [37:0] p;
    always @(posedge clk) if (ce) begin
        sig <= one ? 17'h10000 : {1'b1, f[15:0]};
        k   <= zero ? 21'd0 : 21'(mx) << (one ? 4'd13 : e[3:0] - 4'd2);      // e - 50 = 0 .. 12
        m   <= sig * k;
        p   <= m + 38'd16777216;
    end
    assign q = p[37:25];
endmodule
`default_nettype wire
