// asu_back — the back of a_setup (board A's triangle setup): it takes an accepted primitive from the front as a
// one-entry snapshot (with what the checks formed on the way: the edge deltas, the facing, the shifted key) and derives
// the rest from its copy — the per-pixel edge steps, the band range, the depth planes dz/dx = (dz1 * fdy2 - dz2 * fdy1) * rcp(area / 16), dz/dy = (dz2 * fdx1 - dz1 * fdx2) *
// rcp(area / 16) on its multiplier and the shared adder, the depth-bound words (zq_tri) — forms the record's 30
// header words, pushes {id, draw id, band range} to the binner and counts the records.
//   asu_front, asu_chk  hand (strobe: the snapshot is loaded from the levels sx_f .. sc, dx1 .. f_a2s and row_lo /
//                       row_hi); bk_busy, rec_full (levels)
//   asu_diff            dz_we + s_buf + as_r (write port of the dz1 / dz2 pair, one pair per record buffer),
//                       dz_ok (levels); b_sub2_iss + b_as_a / b_as_b (strobe + data: nx = m0 - m1, ny = m2 - m3 on
//                       the shared adder), as_v + as_r + ak_head (strobe + data + kind: kind 1 is the back's)
//   asu_recip           fd_f + fd_ok, r_R + ch_R, r_a2 + ch_done (data + valid levels); fd_free / rr_free (levels:
//                       the back no longer reads fd / its own r_a2 and r_R)
//   asu_rec             hr -> hdr_row (read port: header row hr of the snapshot, address in, data out in the same
//                       cycle), hw_ok (levels: the row's words are known — row 0 after the hand-off, row 1 once R and
//                       dz1 / dz2 are in, row 2 once the slopes are, row 3 once the depth bound is); bbuf (level:
//                       the record buffer of the snapshot); hw_pend1, w_run, nb (levels)
//   binner              push_valid / push_ready with push_*
`default_nettype none
module asu_back #(
    parameter int EXP_W = 7, MAN_W = 16,
    parameter int BANDW = 10,
    parameter int IDX_W = 20, DID_W = 13,
    parameter int REC_ENTRIES = 262144          // records a bank holds
)(
    input  wire        clk, rst,
    input  wire        frame_start,             // the record counter -> 0
    // the front's primitive (levels, loaded at the hand-off)
    input  wire        hand,
    input  wire [47:0] sx_f, sy_f,
    input  wire [3*(EXP_W+MAN_W+1)-1:0] zw_f, iw_f,
    input  wire signed [17:0] SX18, SY18,
    input  wire signed [16:0] dx1, dy1, dx2, dy2,   // asu_chk's: the edge deltas (vertices 1 and 2 minus vertex 0),
    input  wire        front,                   //   a triangle faces the front,
    input  wire [6:0]  lw_c,                    //   the line width clamped,
    input  wire [1:0]  f_esh,                   //   the shift s that keeps |key >> s| < 2^30 and the key >>> s
    input  wire signed [33:0] f_a2s,
    input  wire [1:0]  prim,
    input  wire [7:0]  fsmask,
    input  wire [DID_W-1:0] draw_id,
    input  wire [2:0]  zc,
    input  wire [11:0] row_lo, row_hi,
    input  wire [47:0] sc,
    input  wire [1:0]  band_sh,                 // (of the front's draw, not of the snapshot)
    output wire        bk_busy,
    output wire        rec_full,
    output reg  [IDX_W-1:0] tid,                // records emitted since frame_start
    // the difference stream and the shared adder
    input  wire        s_buf,
    input  wire [1:0]  dz_we, dz_ok,
    input  wire        as_v,
    input  wire [EXP_W+MAN_W:0] as_r,
    input  wire [1:0]  ak_head,
    output wire        b_sub2_iss,
    output wire [EXP_W+MAN_W:0] b_as_a, b_as_b,
    // the converter and the reciprocal chain
    input  wire        fd_ok,
    input  wire [4*(EXP_W+MAN_W+1)-1:0] fd_f,
    input  wire        ch_R, ch_done,
    input  wire [EXP_W+MAN_W:0] r_R, r_a2,
    output wire        fd_free, rr_free,
    // the record
    output reg         bbuf,
    output wire [3:0]  hw_ok,
    input  wire [1:0]  hr,
    output wire [255:0] hdr_row,
    input  wire        hw_pend1,                // header row 1 is still to be written
    input  wire        w_run,                   // the record's bursts are not all out
    input  wire [4:0]  nb,                      // the record's bursts
    // tri_binner push
    output reg         push_valid,
    input  wire        push_ready,
    output reg  [IDX_W-1:0] push_tri_idx,
    output reg  [DID_W-1:0] push_draw_id,
    output reg  [BANDW-1:0] push_band_lo, push_band_hi,
    output reg  [3:0]  push_tri_nb,             // the record's TRI bursts after its header burst (the binner's entry flags)
    // profile taps, registered: 0 busy, 1 it waits for the stream's depth differences and the converted deltas,
    // 2 it waits for the reciprocal chain, 3 it waits for the record's bursts or the push, 4 of 3: the record is
    // written, the binner has not taken the push
    output reg  [4:0]  prof_b
);
    localparam int W = 1 + EXP_W + MAN_W;
    // the part's own reset register: one cycle behind the input
    reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;
    // ---- the snapshot
    reg signed [15:0] bSX [0:2], bSY [0:2]; reg [W-1:0] bZW [0:2], bIW [0:2]; reg signed [17:0] bSX18, bSY18;
    reg signed [16:0] b_dx1, b_dy1, b_dx2, b_dy2; reg [1:0] b_prim; reg [7:0] b_fsmask; reg [DID_W-1:0] b_did;
    reg [1:0] b_esh; reg b_front; reg [6:0] b_lw; reg [31:0] b_a2s;   // the key's shift and the shifted key, the facing, the clamped line width
    reg [2:0] b_zc;
    reg [11:0] b_row_lo, b_row_hi;
    reg [47:0] b_sc;                                           // the rectangle of the primitive in the back, {y1, x1, y0, x0} (the header's)
    // the per-pixel edge steps >>> s. Lines: e1 = (c - a) . (b - a): steps A1 = 16 dx, B1 = 16 dy, A0 / B0 their negations, e2 = 0
    wire signed [31:0] lA1 = 32'($signed({b_dx1, 4'd0})) >>> b_esh, lB1 = 32'($signed({b_dy1, 4'd0})) >>> b_esh,
                       lA0 = 32'(-$signed({b_dx1, 4'd0})) >>> b_esh, lB0 = 32'(-$signed({b_dy1, 4'd0})) >>> b_esh;
    wire signed [22:0] eA1 = $signed({b_dy2, 4'd0}), eB1 = -$signed({b_dx2, 4'd0}), eA2 = -$signed({b_dy1, 4'd0}), eB2 = $signed({b_dx1, 4'd0});
    wire signed [23:0] eA0 = -24'(eA1) - 24'(eA2), eB0 = -24'(eB1) - 24'(eB2);
    wire signed [31:0] sA0 = 32'(eA0) >>> b_esh, sB0 = 32'(eB0) >>> b_esh, sA1 = 32'(eA1) >>> b_esh, sB1 = 32'(eB1) >>> b_esh,
                       sA2 = 32'(eA2) >>> b_esh, sB2 = 32'(eB2) >>> b_esh;
    wire [BANDW-1:0] band_lo = BANDW'(b_row_lo >> band_sh), band_hi = BANDW'(b_row_hi >> band_sh);
    // the six edge-step words as the header carries them, in registers that follow the snapshot one cycle behind. The
    // snapshot stands from one hand-off to the next, so they hold from the second cycle after it; no header row is
    // written in the cycle between (bk_go). Read straight from the snapshot, the negations, the shift and the header's
    // word select would all lie in front of the record memory's data inputs.
    reg [31:0] d_st [0:5];
    always @(posedge clk) begin
        d_st[0] <= (b_prim == 2'd2) ? 32'd0 : (b_prim == 2'd1) ? lA0 : sA0;
        d_st[1] <= (b_prim == 2'd2) ? 32'd0 : (b_prim == 2'd1) ? lB0 : sB0;
        d_st[2] <= (b_prim == 2'd2) ? 32'd16 : (b_prim == 2'd1) ? lA1 : sA1;
        d_st[3] <= (b_prim == 2'd2) ? 32'd0 : (b_prim == 2'd1) ? lB1 : sB1;
        d_st[4] <= (b_prim == 2'd0) ? sA2 : 32'd0;
        d_st[5] <= (b_prim == 2'd2) ? -32'sd16 : (b_prim == 2'd1) ? 32'd0 : sB2;
    end
    // ---- the multiplier
    reg mu_in; reg [W-1:0] mu_a, mu_b; wire mu_v; wire [W-1:0] mu_r;
    float_mul #(EXP_W, MAN_W) u_mu (.clk, .rst(rst_q), .in_valid(mu_in), .a(mu_a), .b(mu_b), .in_ready(), .out_valid(mu_v), .result(mu_r));
    // ---- the depth-bound words w18..w21 (zq_tri; board B's early depth test), started when R, z0, dz1, dz2
    //      are known and done long before the record's header goes out (the depth planes take longer)
    reg zq_go, zq_rdy, zq_pend; wire zq_done; wire [127:0] zq_w;
    // the stream's dz1 / dz2, a pair per record buffer (the stream lands its in s_buf, the back reads bbuf's)
    reg [W-1:0] dzq1 [0:1], dzq2 [0:1];
    // (its steps: the header's words 22 .. 25 — a triangle's and a point's are the ones it wants, a line's are not looked at)
    zq_tri u_zq (.clk, .rst(rst_q), .start(zq_go), .R(r_R), .z0(bZW[0]), .dz1(dzq1[bbuf]), .dz2(dzq2[bbuf]),
        .A1(d_st[2]), .B1(d_st[3]), .A2(d_st[4]), .B2(d_st[5]), .line(b_prim == 2'd1), .done(zq_done), .words(zq_w));
    reg bk_go, b_slp_ok;                                                                              // the hand-off pulse; the slopes have landed
    reg push_sent;                                                                                    // the binner push has been taken
    reg [W-1:0] b_dzdx, b_dzdy;                                                                       // dz/dx, dz/dy (words 18 / 19)
    wire [W-1:0] fd [0:3];
    genvar gk;
    generate for (gk = 0; gk < 4; gk++) begin : FD
        assign fd[gk] = fd_f[gk*W +: W];
    end endgenerate
    reg [W-1:0] mm [0:3], nx, ny;
    typedef enum logic [3:0] {B_IDLE, B_SUB, B_MUL1, B_SUB2, B_MUL2, B_HDR, B_WR, B_PUSH} bst_t;
    bst_t bst;
    assign bk_busy = (bst != B_IDLE);
    assign rec_full = (tid >= IDX_W'(REC_ENTRIES));
    reg [2:0] k_i, k_c;                                     // the mul / sub issue + collect counters
    assign b_sub2_iss = (bst == B_SUB2) && (k_i < 3'd2);    // the back's subtraction goes first; the stream waits a cycle
    assign b_as_a = k_i[0] ? mm[2] : mm[0];
    assign b_as_b = k_i[0] ? mm[3] : mm[1];
    assign rr_free = !bk_busy || ((bst == B_WR) && !hw_pend1 && !zq_pend);
    assign fd_free = !((bst == B_SUB) || (bst == B_MUL1 && k_i < 3'd4));
    // the header rows go out as their words become known: row 0 (words 0-7) at the hand-off, row 1 (8-15) once R and dz1 / dz2
    // are in, row 2 (16-23) once the slopes are, row 3 (24-29) once the depth bound is
    assign hw_ok = {zq_rdy, b_slp_ok, ch_R && dz_ok[bbuf], 1'b1} & {4{!bk_go}};
    // ---- the 30 header words of the snapshot (burst 0 = the raster header, words 8.. = the TRI item's start)
    wire [31:0] hw [0:31];
    // the rectangle (b_sc = {y1, x1, y0, x0}) in the header row's spare bits, for a_render: x0 = word 1 [31:20],
    // y0 = word 2 [31:20], y1 = {word 0 [7:0], word 2 [19:16]}, x1 = {word 7 [31:26], word 7 [15:10]}
    assign hw[0]  = {4'hA, b_prim, (b_prim == 2'd0) ? b_front : 1'b1, (b_prim == 2'd1) ? b_lw : 7'd0, b_esh, b_fsmask, b_sc[47:40]};
    assign hw[1]  = {b_sc[11:0], 20'(tid)};
    assign hw[2]  = {b_sc[23:12], b_sc[39:36], b_zc, 13'(b_did)};
    assign hw[3]  = b_a2s;
    assign hw[4]  = {bSY[0], bSX[0]};
    assign hw[5]  = (b_prim == 2'd2) ? 32'(bSX18) : {bSY[1], bSX[1]};             // a point: its 18-bit centre in words 5 / 6
    assign hw[6]  = (b_prim == 2'd0) ? {bSY[2], bSX[2]} : (b_prim == 2'd2) ? 32'(bSY18) : 32'd0;
    assign hw[7]  = {b_sc[35:30], 10'(band_hi), b_sc[29:24], 10'(band_lo)};
    assign hw[8]  = {4'd2, b_prim, (b_prim == 2'd0) ? b_front : 1'b1, 9'd0, b_fsmask, 8'd0};
    assign hw[9]  = 32'(tid);
    assign hw[10] = 32'(b_did);
    assign hw[11] = {8'd0, r_R};
    assign hw[12] = {8'd0, bZW[0]};
    assign hw[13] = {8'd0, dzq1[bbuf]};
    assign hw[14] = {8'd0, dzq2[bbuf]};
    assign hw[15] = {8'd0, bIW[0]};
    assign hw[16] = (b_prim == 2'd2) ? 32'd0 : {8'd0, bIW[1]};
    assign hw[17] = (b_prim == 2'd0) ? {8'd0, bIW[2]} : 32'd0;
    assign hw[18] = (b_prim == 2'd0) ? {8'd0, b_dzdx} : 32'd0;                     // no polygon offset slope for points / lines
    assign hw[19] = (b_prim == 2'd0) ? {8'd0, b_dzdy} : 32'd0;
    assign hw[20] = d_st[0];
    assign hw[21] = d_st[1];
    assign hw[22] = d_st[2];
    assign hw[23] = d_st[3];
    assign hw[24] = d_st[4];
    assign hw[25] = d_st[5];
    assign hw[26] = zq_w[31:0];
    assign hw[27] = zq_w[63:32];
    assign hw[28] = zq_w[95:64];
    assign hw[29] = zq_w[127:96];
    assign hw[30] = 32'd0;
    assign hw[31] = 32'd0;
    generate for (gk = 0; gk < 8; gk++) begin : HR
        assign hdr_row[gk*32 +: 32] = hw[{hr, 3'(gk)}];
    end endgenerate
    always @(posedge clk) begin                                  // the profile taps (the port's comment lists them)
        prof_b[0] <= bk_busy;
        prof_b[1] <= (bst == B_SUB);
        prof_b[2] <= (bst == B_MUL2) && !ch_done;
        prof_b[3] <= (bst == B_WR);
        prof_b[4] <= (bst == B_WR) && !w_run;
    end
    always @(posedge clk) begin
        if (rst_q) begin
            mu_in <= 1'b0;
            push_valid <= 1'b0; tid <= '0;
            zq_pend <= 1'b0;
            bst <= B_IDLE; bbuf <= 1'b0;
            bk_go <= 1'b0; b_slp_ok <= 1'b0; push_sent <= 1'b0;
            zq_go <= 1'b0; zq_rdy <= 1'b0;
        end else begin
            mu_in <= 1'b0; zq_go <= 1'b0;
            bk_go <= 1'b0;
            if (zq_done) zq_rdy <= 1'b1;
            if (frame_start) tid <= '0;
            // ---- the depth-bound words start once R (the chain's first reciprocal) and dz1 / dz2 are in
            if (zq_pend && ch_R && dz_ok[bbuf]) begin zq_go <= 1'b1; zq_pend <= 1'b0; end
            // ---- the stream's dz1 / dz2 land in its buffer's pair
            if (dz_we[0]) dzq1[s_buf] <= as_r;
            if (dz_we[1]) dzq2[s_buf] <= as_r;
            // ---- the hand-off: the front's primitive into the snapshot (the front waits while the back works)
            if (hand) begin
                for (int i = 0; i < 3; i++) begin bSX[i] <= sx_f[i*16 +: 16]; bSY[i] <= sy_f[i*16 +: 16]; bZW[i] <= zw_f[i*W +: W]; bIW[i] <= iw_f[i*W +: W]; end
                bSX18 <= SX18; bSY18 <= SY18; b_dx1 <= dx1; b_dy1 <= dy1; b_dx2 <= dx2; b_dy2 <= dy2; b_prim <= prim;
                b_esh <= f_esh; b_a2s <= f_a2s[31:0]; b_front <= front; b_lw <= lw_c; b_fsmask <= fsmask; b_did <= draw_id; b_zc <= zc; b_row_lo <= row_lo; b_row_hi <= row_hi;
                b_sc <= sc;
                bbuf <= s_buf;                                  //   the back takes this stream's buffer
                bk_go <= 1'b1; b_slp_ok <= 1'b0;                //   (the header writer: four rows pending; the slopes not yet)
                zq_pend <= 1'b1; zq_rdy <= 1'b0;                //   the record write and the depth bound alongside
                bst <= B_SUB;
            end
            // ---- the depth planes, the header, the record's bursts, the binner push of the primitive in the snapshot
            case (bst)
                B_IDLE: ;
                B_SUB: if (dz_ok[bbuf] && fd_ok) begin                  // dz1 / dz2 and the converted deltas (the front's) are in
                    k_i <= 3'd0; k_c <= 3'd0; bst <= B_MUL1;            // (the reciprocals may still be in flight: B_MUL2 waits for them)
                end
                B_MUL1: begin                                           // dz1*fdy2, dz2*fdy1, dz2*fdx1, dz1*fdx2
                    if (k_i < 3'd4) begin
                        mu_in <= 1'b1; k_i <= k_i + 1'b1;
                        case (k_i)
                            3'd0: begin mu_a <= dzq1[bbuf]; mu_b <= fd[3]; end 3'd1: begin mu_a <= dzq2[bbuf]; mu_b <= fd[1]; end
                            3'd2: begin mu_a <= dzq2[bbuf]; mu_b <= fd[0]; end default: begin mu_a <= dzq1[bbuf]; mu_b <= fd[2]; end
                        endcase
                    end
                    if (mu_v) begin mm[k_c[1:0]] <= mu_r; k_c <= k_c + 1'b1; if (k_c == 3'd3) begin k_i <= 3'd0; k_c <= 3'd0; bst <= B_SUB2; end end
                end
                B_SUB2: begin                                           // nx = m0 - m1, ny = m2 - m3 (kind 1 on the shared adder; the stream yields)
                    if (b_sub2_iss) k_i <= k_i + 1'b1;
                    if (as_v && ak_head == 2'd1) begin if (k_c[0]) ny <= as_r; else nx <= as_r; k_c <= k_c + 1'b1; if (k_c == 3'd1) begin k_i <= 3'd0; k_c <= 3'd0; bst <= B_MUL2; end end
                end
                B_MUL2: begin                                           // dz/dx = nx * r, dz/dy = ny * r (r = rcp(area / 16): the chain's second reciprocal)
                    if (k_i < 3'd2 && ch_done) begin mu_in <= 1'b1; k_i <= k_i + 1'b1; mu_a <= k_i[0] ? ny : nx; mu_b <= r_a2; end
                    if (mu_v) begin                                 // words 18 / 19, held for header row 2
                        if (k_c[0]) begin b_dzdy <= mu_r; b_slp_ok <= 1'b1; end else b_dzdx <= mu_r;
                        k_c <= k_c + 1'b1; if (k_c == 3'd1) bst <= B_WR;
                    end
                end
                // every burst accepted (a header burst needs its row written, so the rows are all in) and the binner has
                // taken the push (below). (B_HDR and B_PUSH are never entered.)
                B_WR: if (!w_run && push_sent) begin tid <= tid + 1'b1; bst <= B_IDLE; end
                default: bst <= B_IDLE;
            endcase
            // ---- the binner push goes out at the hand-off: the binner reads its band heads and writes its bin lines beside
            // the back's arithmetic and between the record's bursts. Its entries name a record that lands a little later;
            // the render side reads bins and records only once the geometry side is idle. The back ends when both the
            // record and the push are through (B_WR), so pushes stay in record order.
            if (bk_go) begin
                push_valid <= 1'b1; push_sent <= 1'b0; push_tri_idx <= tid; push_draw_id <= b_did; push_band_lo <= band_lo; push_band_hi <= band_hi;
                push_tri_nb <= 4'(nb - 5'd1);
            end else if (push_valid && push_ready) begin push_valid <= 1'b0; push_sent <= 1'b1; end
        end
    end
    // synthesis translate_off
`ifdef A_SETUP_DBG
    int dbg_c = 0;
    always @(posedge clk) begin
        dbg_c <= dbg_c + 1;
        if (!rst && (dbg_c % 20000 == 19999))
            $display("a_setup dbg back: bst %0d tid %0d bbuf %b | push v %b sent %b | zq pend %b rdy %b", bst, tid, bbuf, push_valid, push_sent, zq_pend, zq_rdy);
    end
`endif
    // synthesis translate_on
endmodule
`default_nettype wire
