// tmu_front — the texture unit's front (a part of tmu24): the request queue, the per-{bank, sampler} level table,
// F1 (a request and its descriptor), F2 (the coordinates to fixed point, the cube divider's operations) and the wait
// FIFO. A quad's record stays in its wait-FIFO slot from F2's take until the level-of-detail part (tmu_lod) has taken
// it at F4; this part holds the slot memories and answers that part's reads at three slots: F3's head (wr), the slot
// of F3's stage e (e_slot) and of stage f (f_slot). The level table's offsets go to the tap part's block RAM
// (lt_we / lt_wa / lt_wd); the chain stays here (F2 stores it with the quad).
`default_nettype none
module tmu_front #(
    parameter int EXP_W = 7,
    parameter int MAN_W = 16,
    parameter bit F2_DUAL = 1'b1,
    parameter bit VOL3D   = 1'b0
)(
    input  wire        clk, rst,
    input  wire        req_valid,
    output wire        req_ready,
    input  wire [4:0]  req_sampler,
    input  wire [1:0]  req_mode,
    input  wire [8*(1+EXP_W+MAN_W)-1:0] req_uv, req_zw,
    input  wire [3:0]  req_mask,
    input  wire        req_cls,
    output wire [4:0]  desc_idx,
    input  wire [28:0] desc_base,
    input  wire [11:0] desc_w, desc_h,
    input  wire [1:0]  desc_fmt,
    input  wire [3:0]  desc_levels,
    input  wire [3:0]  desc_filt,
    input  wire [1:0]  desc_wrap_s, desc_wrap_t,
    input  wire        desc_cube, desc_incomplete,
    input  wire        desc_vol,
    input  wire [7:0]  desc_depth,
    input  wire [1:0]  desc_wrap_r,
    // the level table's offsets: entry {sampler, level} (the tap part's block RAM)
    output wire        lt_we,
    output wire [8:0]  lt_wa,
    output wire [25:0] lt_wd,
    // the level-of-detail part: a quad may enter F3 (f3_in) from the head slot wr; F3 takes it (f3_pop); F4 frees the
    // oldest slot (f4_free); the slots of F3's stages e and f
    output wire        f3_in,
    output wire [3:0]  wr,
    input  wire        f3_pop, f4_free,
    input  wire [3:0]  e_slot, f_slot,
    // the head's values for F3's stage a (coordinates per pixel: CW = 44 bits each, pixel p at [p*44 +: 44])
    output wire [4*44-1:0] hd_ls, hd_lt,
    output wire [3*44-1:0] hd_r,
    output wire [11:0] hd_w, hd_h,
    output wire        hd_cube,
    output wire [7:0]  hd_d,
    output wire        hd_vol,
    // stage e's slot: the per-pixel lambda terms (15 bits each) and the LOD mode
    output wire [4*15-1:0] e_q8,
    output wire [1:0]  e_m,
    // stage f's slot: the quad's record as F4 takes it
    output wire [4*44-1:0] f_s, f_t, f_r,
    output wire [4*3-1:0]  f_face,
    output wire [4:0]  f_samp,
    output wire [3:0]  f_lv, f_filt,
    output wire [1:0]  f_fmt, f_ws, f_wt,
    output wire [28:0] f_base,
    output wire [11:0] f_w, f_h,
    output wire [25:0] f_chain,
    output wire [7:0]  f_d,
    output wire [1:0]  f_wr,
    output wire        f_vol, f_cube, f_inc,
    output wire [4:0]  f_mk,
    output wire        busy                              // a quad is in the queue, in F1 or in the wait FIFO
);
    localparam int W = 1 + EXP_W + MAN_W, M = MAN_W, E = EXP_W;
    // the part's own reset register: one cycle behind the input (kept: not merged with the other parts')
    (* keep = "true", max_fanout = 64 *) reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;
    localparam int BIAS = (1 << (E-1)) - 1, EMAX = (1 << E) - 1;
    localparam int CW = 44;                                  // coordinate fixed point: signed Q.24, |v| <= 2^41
    localparam signed [CW-1:0] LIMC = 44'sd2199023255552;    // 2^41
    localparam signed [14:0] LIMQ8 = 15'sd8191;              // lambda clamp

    // ================================================================ helpers
    // float -> signed fixed point with FB fraction bits, rounded toward -inf, saturated (tools/tmu_ref.py fix()), in
    // two pipeline stages. Stage A: {sat, neg, sticky, magnitude}: the mantissa shifted left by k (<= LB - M, larger
    // -> sat) or right by -k (the shifted-out bits -> sticky); LB = 41 (|v| <= 2^41) or 13 (Q.8 lambda: |v| <= 8191).
    function automatic [CW+2:0] fxa(input [W-1:0] b, input integer FB, input integer LB);
        reg s, sat, st; reg [E-1:0] e; reg [M:0] mant; reg signed [9:0] k; reg [5:0] kl, sh; reg [CW-1:0] mag;
        s = b[W-1]; e = b[W-2 -: E]; mant = {1'b1, b[M-1:0]};
        k = 10'(e) - 10'(BIAS) - 10'(M) + 10'(FB);
        sat = 1'b0; st = 1'b0; mag = '0;
        if (e == 0) ;
        else if (e == E'(EMAX)) sat = 1'b1;
        else if (LB == 41 ? ((k > 10'(41 - M)) || (k == 10'(41 - M) && b[M-1:0] != 0)) : (k >= 10'(13 - M))) sat = 1'b1;
        else if (k >= 0) begin kl = 6'(k); mag = CW'(mant) << kl; end
        else if (-k > 10'(M + 1)) st = 1'b1;
        else begin sh = 6'(-k); mag = CW'(mant >> sh); st = |(mant & (((M+1)'(1)) << sh) - 1'b1); end
        fxa = {sat, s & (e != 0), st, mag};
    endfunction
    // stage B: +-lim when saturated, -(mag + sticky) for negatives (floor), lim = 2^41 or 8191
    function automatic signed [CW-1:0] fxb(input [CW+2:0] a, input signed [CW-1:0] lim);
        reg sat, neg, st; reg [CW-1:0] mag; reg signed [CW-1:0] r;
        {sat, neg, st, mag} = a;
        if (sat) r = neg ? -lim : lim;
        else if (neg) begin r = -$signed(mag) - $signed(CW'(st)); if (r < -lim) r = -lim; end
        else r = $signed(mag);
        fxb = r;
    endfunction
    function automatic [11:0] ldim(input [11:0] d, input [3:0] l);
        ldim = ((d >> l) == 0) ? 12'd1 : (d >> l);
    endfunction

    // ================================================================ request queue (16 = four warps' TEXes)
    // (with 4, one warp's TEX fills it, the core's staging then waits for F1 / F2 to drain the four quads, so every
    // TEX's TMU time adds to the issue time: +4 cycles per quad per sample)
    localparam int RQ = 16;
    reg [4:0] rq_h, rq_t;
    // rq_c in LUTRAM: as a block RAM, f1_c would be its output (2 ns clock-to-out into F1 / F2's logic)
    reg [4:0] rq_s [0:RQ-1]; reg [1:0] rq_m [0:RQ-1]; (* ram_style="distributed" *) reg [16*W-1:0] rq_c [0:RQ-1];
    (* ram_style="distributed" *) reg [4:0] rq_mk [0:RQ-1];   // the request's {writer class, sample mask}
    assign req_ready = ((rq_t - rq_h) < 5'(RQ)) & ~rst_q;
    wire rq_ne = (rq_t != rq_h);
    assign desc_idx = rq_s[rq_h[3:0]];

    // ================================================================ per-{bank, sampler} level table
    // lt_off[{bank, samp, level}] = word offset of the level in one face (the tap part's block RAM, written from here);
    // lt_chain = one face's mip chain; key = what they depend on. Recomputed (16 cycles) when a request's descriptor
    // differs from the key. Keyed by the 5-bit request sampler: with the sampler's 4 bits alone, two draws in flight
    // binding textures of different sizes to the same slot would recompute the table on EVERY request (15 cycles, F1
    // blocked).
    // lt_chain / lt_key in LUTRAM (7 RAM32M read asynchronously from f1_s): in a block RAM, lt_key's 2.1 ns clock-to-out
    // sits in front of the 37-bit key compare -> f2_take
    (* ram_style = "distributed" *) reg [25:0] lt_chain [0:31];
    (* ram_style = "distributed" *) reg [36:0] lt_key [0:31];
    reg [31:0] lt_ok;
    reg lt_busy; reg [4:0] lt_l; reg [4:0] lt_s; reg [25:0] lt_o; reg [11:0] lt_w, lt_h, lt_wl, lt_hl; reg [23:0] lt_sz; reg [3:0] lt_lv; reg lt_b16;
    reg [7:0] lt_d, lt_dl, lt_dl2; reg [25:0] lt_sv;
    // the offset of level lt_l - 3 is written while the table is computed (the cycles lt_l >= 3)
    assign lt_we = ~rst_q & lt_busy & (lt_l >= 5'd3);
    assign lt_wa = {lt_s, 4'(lt_l - 5'd3)};
    assign lt_wd = lt_o;

    // ================================================================ F1: take a request + its descriptor
    reg f1_v; reg [4:0] f1_s; reg [1:0] f1_m; reg [16*W-1:0] f1_c; reg [4:0] f1_mk;
    reg [28:0] f1_base; reg [11:0] f1_w, f1_h; reg [1:0] f1_fmt, f1_ws, f1_wt; reg [3:0] f1_lv, f1_filt; reg f1_cube, f1_inc;
    reg [7:0] f1_d; reg [1:0] f1_wr; reg f1_vol;
    wire [36:0] f1_key = {f1_d, f1_w, f1_h, f1_lv, f1_fmt != 2'd0};
    wire f1_ltok = lt_ok[f1_s] && (lt_key[f1_s] == f1_key);
    wire f2_take;                                            // F2 accepts F1's quad this cycle
    wire f1_free = ~f1_v | f2_take;

    // ================================================================ F2: coordinates -> wait FIFO (+ divider ops)
    // One pixel per cycle (4 cycles a quad; a cube quad 4 + projections, issuing its divider ops): x, y -> Q.24 and
    // w -> Q.8 in two stages (fxa, fxb) into the per-pixel wait-FIFO memories; the quad's own fields at the take,
    // the entry committed one cycle later (after its last pixel's stage B).
    // A quad's record stays in its slot from the F2 take until F4 takes the quad (the 525-bit record does not travel
    // through F3's seven stages: that would be ≈ 2.4 k FF + 0.5 k SRL).
    // Pointers: wf_t fills, wf_r is F3's head (pop), wf_h frees (F4 take); WF 16 keeps F2's room ≥ 8 waiting quads.
    localparam int WF = 16;
    reg [4:0] wf_h, wf_t, wf_r; reg wf_cp;
    wire [3:0] wf_slot = 4'(wf_t + 5'(wf_cp));                // the slot F2 fills
    assign wr = wf_r[3:0];                                    // F3's head slot
    reg [2:0] wf_face [0:WF-1][0:3];
    reg [1:0] wf_psel [0:WF-1][1:3];                          // F3's coordinate source per pixel 1..3: projection j (0..2) or 3 = own face
                                                              // (decoded at the slot's fill: the face compares and the
                                                              // running count in front of stage a's subtract are 17 levels)
    wire signed [CW-1:0] wsx [0:3], wtx [0:3], wrx [0:3];     // the F3 head's per-pixel coordinates (stage a)
    wire signed [CW-1:0] fsx [0:3], ftx [0:3], frx [0:3]; wire [14:0] eq8 [0:3];   // F4's quad (stage f's slot); stage f's q8 (stage e's slot)
    reg [4:0] wf_s [0:WF-1]; reg [1:0] wf_m [0:WF-1]; reg [28:0] wf_base [0:WF-1]; reg [11:0] wf_w [0:WF-1], wf_h2 [0:WF-1];
    reg [1:0] wf_fmt [0:WF-1], wf_ws [0:WF-1], wf_wt [0:WF-1]; reg [3:0] wf_lv [0:WF-1], wf_filt [0:WF-1];
    reg wf_cube [0:WF-1], wf_inc [0:WF-1]; reg [2:0] wf_np [0:WF-1]; reg [25:0] wf_chain [0:WF-1];
    reg [7:0] wf_d [0:WF-1]; reg [1:0] wf_wr [0:WF-1]; reg wf_vol [0:WF-1];
    (* ram_style="distributed" *) reg [4:0] wf_mk [0:WF-1];   // the quad's {writer class, sample mask} (read at F4's take)
    wire wf_full = ((wf_t + 5'(wf_cp)) - wf_h) >= 5'(WF);
    // cube face per pixel (F1 registers)
    function automatic [2:0] cface(input [W-1:0] x, y, z);
        reg [W-2:0] ax, ay, az;
        ax = x[W-2:0]; ay = y[W-2:0]; az = z[W-2:0];
        if (ax >= ay && ax >= az) cface = {2'd0, x[W-1]};
        else if (ay >= az)        cface = {2'd1, y[W-1]};
        else                      cface = {2'd2, z[W-1]};
    endfunction
    // the faces are registered with the request at F1 (keeps cface off the path f1_c -> f2_diff -> f2_take -> the slot
    // arrays' write enables)
    (* max_fanout = 64 *) reg [2:0] f1_face [0:3];               // f1_face[0] drives ≈ 476 loads
    genvar gp;
    // divider ops of a cube quad: 0..3 own faces, then the pixels whose face differs from pixel 0's, projected
    reg [2:0] f2_op;                                         // cycle of the quad in F2 (pixel / op index)
    wire [3:0] f2_diff = {f1_face[3] != f1_face[0], f1_face[2] != f1_face[0], f1_face[1] != f1_face[0], 1'b0};
    wire [2:0] f1_np = 3'(f2_diff[1]) + 3'(f2_diff[2]) + 3'(f2_diff[3]);
    // op k -> (pixel, face, proj): k < 4: (k, face_k, 0); else the (k-4)-th pixel with a different face
    reg [1:0] op_p; reg [2:0] op_f; reg op_proj;
    always @* begin
        op_p = f2_op[1:0]; op_f = f1_face[f2_op[1:0]]; op_proj = 1'b0;
        if (f2_op >= 3'd4) begin
            op_proj = 1'b1; op_f = f1_face[0];
            case (f2_op - 3'd4)
                3'd0:    op_p = f2_diff[1] ? 2'd1 : f2_diff[2] ? 2'd2 : 2'd3;
                3'd1:    op_p = (f2_diff[1] & f2_diff[2]) ? 2'd2 : 2'd3;
                default: op_p = 2'd3;
            endcase
        end
    end
    wire [2:0] f2_nops = 3'd4 + f1_np;
    wire f2_cube = f1_cube & ~f1_inc;
    wire f2_run = f1_v & f1_ltok & ~wf_full;                 // divider results live per wait-FIFO slot: no back-pressure
    wire div_in_v = f2_run & f2_cube;                         // one divider op per cycle
    // F2 converts TWO pixels per cycle for 2D / 3D quads (at one pixel per cycle F2 is 4 cycles of the round trip
    // and sets the front end's rate); cube quads keep one
    // pixel per cycle, each with its divider op. The pair of cycle f2_op: pixels {f2_hi, 0} (set A) and {f2_hi, 1} (set B).
    wire f2_dual = F2_DUAL & ~f2_cube;
    wire f2_hi = f2_dual ? f2_op[0] : f2_op[1];
    wire [1:0] f2_pa = f2_dual ? {f2_hi, 1'b0} : f2_op[1:0];    // set A's pixel (set B's: {f2_hi, 1})
    assign f2_take = f2_run & (f2_op == (f2_dual ? 3'd1 : f2_cube ? f2_nops - 3'd1 : 3'd3));
    // stage A of the conversions, stage B writes the pixels' memories: with F2_DUAL even pixels come from set A and odd
    // ones from set B (cube quads' odd pixels too, one per cycle); without it every pixel comes through set A
    reg fb_va, fb_vb, fb_hi; reg [1:0] fb_pa;
    reg [CW+2:0] fba_s, fba_t, fba_r, fba_q, fbb_s, fbb_t, fbb_r, fbb_q;
    generate for (gp = 0; gp < 4; gp++) begin : WFP
        (* ram_style="distributed" *) reg [CW-1:0] sx [0:WF-1], tx [0:WF-1], rx [0:WF-1];
        (* ram_style="distributed" *) reg [14:0] q8 [0:WF-1];
        wire fb_we; wire [CW+2:0] fb_s, fb_t, fb_r, fb_q;
        (* keep = "true" *) reg [3:0] fb_slot;                 // the slot being written: each pixel's memories have their own copy
        always @(posedge clk) fb_slot <= wf_slot;
        if (F2_DUAL && (gp % 2)) begin : SB
            assign fb_we = fb_vb & (fb_hi == ((gp / 2) != 0));
            assign fb_s = fbb_s; assign fb_t = fbb_t; assign fb_r = fbb_r; assign fb_q = fbb_q;
        end else begin : SA
            assign fb_we = fb_va & (F2_DUAL ? (fb_hi == ((gp / 2) != 0)) : (fb_pa == 2'(gp)));
            assign fb_s = fba_s; assign fb_t = fba_t; assign fb_r = fba_r; assign fb_q = fba_q;
        end
        always @(posedge clk) if (fb_we) begin
            sx[fb_slot] <= fxb(fb_s, LIMC); tx[fb_slot] <= fxb(fb_t, LIMC); rx[fb_slot] <= fxb(fb_r, LIMC);
            q8[fb_slot] <= 15'(fxb(fb_q, CW'(LIMQ8)));
        end
        assign wsx[gp] = sx[wr]; assign wtx[gp] = tx[wr]; assign wrx[gp] = rx[wr];                   // stage a: the F3 head
        assign fsx[gp] = sx[f_slot]; assign ftx[gp] = tx[f_slot]; assign frx[gp] = rx[f_slot];        // F4's take: stage f's quad
        assign eq8[gp] = q8[e_slot];                                       // stage f: the per-pixel lambda term of stage e's quad
    end endgenerate

    // ---- cube divider pipeline: R = floor(2^(M+26) / A); then q = sc / |ma|, sfix = (+-q*2^25 + 2^25) / 4 ----
    // op operands (sc, tc, ma with the table's signs), special cases resolved up front
    function automatic [3*W-1:0] cube_sel(input [W-1:0] x, y, z, input [2:0] f);   // {ma, tc, sc}
        reg [W-1:0] sc, tc, ma; reg [W-1:0] sb; sb = {1'b1, {(W-1){1'b0}}};
        case (f)
            3'd0: begin sc = z ^ sb; tc = y ^ sb; ma = x; end   // +X: -rz, -ry
            3'd1: begin sc = z;      tc = y ^ sb; ma = x; end   // -X: +rz, -ry
            3'd2: begin sc = x;      tc = z;      ma = y; end   // +Y: +rx, +rz
            3'd3: begin sc = x;      tc = z ^ sb; ma = y; end   // -Y: +rx, -rz
            3'd4: begin sc = x;      tc = y ^ sb; ma = z; end   // +Z: +rx, -ry
            default: begin sc = x ^ sb; tc = y ^ sb; ma = z; end   // -Z: -rx, -ry
        endcase
        cube_sel = {ma, tc, sc};
    endfunction
    wire [3*W-1:0] opv = cube_sel(f1_c[(op_p*4+0)*W +: W], f1_c[(op_p*4+1)*W +: W], f1_c[(op_p*4+2)*W +: W], op_f);
    wire [W-1:0] op_sc = opv[0 +: W], op_tc = opv[W +: W], op_ma = opv[2*W +: W];
    wire [E-1:0] op_me = op_ma[W-2 -: E];
    wire op_spec = (op_me == 0) | (op_proj & (op_ma[W-1] != op_f[0]));
    // the reciprocal R = floor(2^(M+26) / A), A = {1, ma}: for M = 16 cube_rcp (a 12-stage Newton pipeline with an exact
    // final correction, verified exhaustively by sim/tb_cube_rcp.sv), for other mantissa
    // widths a 27-stage restoring divider (≈ 3.0 k LUT at M = 16). DQ = the latency from the registered
    // operand to R; RW = R's width (R <= 2^26).
    localparam int RW = 27, DQ = (M == 16) ? 12 : 27;
    reg [DQ:0] dv_v;
    // side data (fixed latency, no reset -> shift registers): {slot, pixel, projection index, spec, proj, ma exponent,
    // tc, sc, 0}; slot / pixel / index name where the result is stored
    localparam int SDW = 2*W + E + 4 + 7;                      // the slot is 4 bits (WF 16)
    reg [SDW-1:0] dv_sd [0:DQ];
    wire [RW-1:0] dR;
    always @(posedge clk) begin
        dv_v[0] <= div_in_v & ~rst_q;
        dv_sd[0] <= {wf_slot, op_p, 2'(f2_op - 3'd4), op_spec, op_proj, (op_me == E'(EMAX)) ? E'(EMAX - 1) : op_me,
                     op_tc, op_sc, 1'b0};
        for (int k = 0; k < DQ; k++) begin dv_v[k+1] <= dv_v[k] & ~rst_q; dv_sd[k+1] <= dv_sd[k]; end
    end
    generate if (M == 16) begin : RCP
        cube_rcp #(.M(M)) U_RCP(.clk, .a({1'b1, op_ma[M-1:0]}), .r(dR));
    end else begin : DIV                                      // restoring: compare, subtract, next dividend bit (0) in
        reg [M+1:0] dv_r [0:DQ]; reg [M:0] dv_a [0:DQ]; reg [RW-1:0] dv_q [0:DQ];
        always @(posedge clk) begin
            dv_a[0] <= {1'b1, op_ma[M-1:0]}; dv_r[0] <= (M+2)'(1) << M; dv_q[0] <= '0;   // the dividend's leading 1 and M zeros
            for (int k = 0; k < DQ; k++) begin
                dv_a[k+1] <= dv_a[k];
                if (dv_r[k] >= {1'b0, dv_a[k]}) begin dv_r[k+1] <= (dv_r[k] - {1'b0, dv_a[k]}) << 1; dv_q[k+1] <= {dv_q[k][RW-2:0], 1'b1}; end
                else                             begin dv_r[k+1] <= dv_r[k] << 1;                     dv_q[k+1] <= {dv_q[k][RW-2:0], 1'b0}; end
            end
        end
        assign dR = dv_q[DQ];
    end endgenerate
    // post: P = S * R, shift by M + 1 + ea - es, sfix = (+-qq + 2^25) >> 2
    wire [SDW-1:0] dsd = dv_sd[DQ];
    wire [3:0] d_slot = dsd[SDW-1 -: 4]; wire [1:0] d_px = dsd[SDW-5 -: 2], d_j = dsd[SDW-7 -: 2];
    wire d_spec = dsd[SDW-9], d_proj = dsd[SDW-10]; wire [E-1:0] d_me = dsd[SDW-11 -: E];
    wire [W-1:0] d_tc = dsd[1+W +: W], d_sc = dsd[1 +: W];
    reg p1_v, p1_spec, p1_proj; reg [M+RW:0] p1_ps, p1_pt; reg signed [9:0] p1_shs, p1_sht; reg p1_ss, p1_st, p1_zs, p1_zt;
    reg [3:0] p1_slot, p2_slot, d2_slot; reg [1:0] p1_px, p1_j, p2_px, p2_j;
    always @(posedge clk) begin
        p1_v <= dv_v[DQ] & ~rst_q; p1_spec <= d_spec; p1_proj <= d_proj; p1_slot <= d_slot; p1_px <= d_px; p1_j <= d_j;
        p1_ps <= {1'b1, d_sc[M-1:0]} * dR; p1_pt <= {1'b1, d_tc[M-1:0]} * dR;
        p1_shs <= 10'(M + 1) + 10'(d_me) - 10'(d_sc[W-2 -: E]); p1_sht <= 10'(M + 1) + 10'(d_me) - 10'(d_tc[W-2 -: E]);
        p1_ss <= d_sc[W-1]; p1_st <= d_tc[W-1]; p1_zs <= (d_sc[W-2 -: E] == 0); p1_zt <= (d_tc[W-2 -: E] == 0);
    end
    // p1b: |P| shifted (the two-way 64-bit barrel shift and the zero cases in a stage of their own: shift + clamp
    //      into p2 are 18 levels, too many at 120 MHz); p2: |q| clamped to LIMC;
    //      d2: sfix = (+-|q| + 2^25) >> 2. The pipe is latency-transparent: results land in the wait-FIFO slots, F3 counts them.
    function automatic [63:0] cq_sh(input [M+RW:0] P, input signed [9:0] sh, input z);
        if (z) cq_sh = 64'd0;
        else if (sh >= 0) cq_sh = (sh > 63) ? 64'd0 : (64'(P) >> sh);
        else cq_sh = (-sh > 30) ? 64'(LIMC) : (64'(P) << (-sh));
    endfunction
    function automatic [CW-1:0] cq_clamp(input [63:0] qq);
        cq_clamp = (qq > 64'(LIMC)) ? CW'(LIMC) : CW'(qq);
    endfunction
    function automatic signed [CW-1:0] cq_fix(input [CW-1:0] q, input sg);
        reg signed [CW-1:0] v;
        v = (sg ? -q : q) + (CW'(1) << 25);
        cq_fix = v >>> 2;
    endfunction
    reg p1b_v, p1b_spec, p1b_proj, p1b_ss, p1b_st; reg [63:0] p1b_qs, p1b_qt; reg [3:0] p1b_slot; reg [1:0] p1b_px, p1b_j;
    always @(posedge clk) begin
        p1b_v <= p1_v & ~rst_q; p1b_spec <= p1_spec; p1b_proj <= p1_proj; p1b_ss <= p1_ss; p1b_st <= p1_st;
        p1b_slot <= p1_slot; p1b_px <= p1_px; p1b_j <= p1_j;
        p1b_qs <= cq_sh(p1_ps, p1_shs, p1_zs); p1b_qt <= cq_sh(p1_pt, p1_sht, p1_zt);
    end
    reg p2_v, p2_spec, p2_proj, p2_ss, p2_st; reg [CW-1:0] p2_qs, p2_qt;
    always @(posedge clk) begin
        p2_v <= p1b_v & ~rst_q; p2_spec <= p1b_spec; p2_proj <= p1b_proj; p2_ss <= p1b_ss; p2_st <= p1b_st;
        p2_slot <= p1b_slot; p2_px <= p1b_px; p2_j <= p1b_j;
        p2_qs <= cq_clamp(p1b_qs); p2_qt <= cq_clamp(p1b_qt);
    end
    reg d2_v; reg signed [CW-1:0] d2_s, d2_t;
    always @(posedge clk) begin
        d2_v <= p2_v & ~rst_q; d2_slot <= p2_slot;
        if (p2_spec) begin d2_s <= p2_proj ? LIMC : CW'(1 << 23); d2_t <= p2_proj ? LIMC : CW'(1 << 23); end
        else begin d2_s <= cq_fix(p2_qs, p2_ss); d2_t <= cq_fix(p2_qt, p2_st); end
    end
    // results per wait-FIFO slot: the own-face (s, t) of pixel p in cs / ct [p], the j-th projection
    // (the j-th pixel whose face differs from pixel 0's) in ps / pt [j]; F3 reads its head slot's fixed positions, F4
    // its quad's own-face coordinates. wf_rc[slot] counts the results landed: F3 waits for 4 + np of them.
    // Each memory pair has its own copy of the slot and its write strobe as a register (loaded with d2).
    wire signed [CW-1:0] cs_h [0:3], ct_h [0:3], ps_h [0:2], pt_h [0:2], cs_f [0:3], ct_f [0:3];
    generate for (gp = 0; gp < 4; gp++) begin : CSP
        (* ram_style="distributed" *) reg [CW-1:0] cs [0:WF-1], ct [0:WF-1];
        (* keep = "true" *) reg [3:0] slot; (* keep = "true" *) reg we;
        always @(posedge clk) begin slot <= p2_slot; we <= p2_v & ~rst_q & ~p2_proj & (p2_px == 2'(gp)); end
        always @(posedge clk) if (we) begin cs[slot] <= d2_s; ct[slot] <= d2_t; end
        assign cs_h[gp] = cs[wr]; assign ct_h[gp] = ct[wr];
        assign cs_f[gp] = cs[f_slot]; assign ct_f[gp] = ct[f_slot];
    end endgenerate
    generate for (gp = 0; gp < 3; gp++) begin : PSP
        (* ram_style="distributed" *) reg [CW-1:0] ps [0:WF-1], pt [0:WF-1];
        (* keep = "true" *) reg [3:0] slot; (* keep = "true" *) reg we;
        always @(posedge clk) begin slot <= p2_slot; we <= p2_v & ~rst_q & p2_proj & (p2_j == 2'(gp)); end
        always @(posedge clk) if (we) begin ps[slot] <= d2_s; pt[slot] <= d2_t; end
        assign ps_h[gp] = ps[wr]; assign pt_h[gp] = pt[wr];
    end endgenerate
    reg [2:0] wf_rc [0:WF-1];

    // ================================================================ the slots' reads for the level-of-detail part
    // F3's head: 2D quads go as soon as they are at the head; cube quads once their 4 + np divider results are in
    wire wf_ne = (wf_t != wf_r);
    wire [2:0] hd_ops = 3'd4 + wf_np[wr];
    assign f3_in = wf_ne & (~wf_cube[wr] | wf_inc[wr] | (wf_rc[wr] == hd_ops));
    // the head's coordinates for the derivatives: 2D from the FIFO; cube from the slot's divider results (own face,
    // then the projections of the pixels whose face differs from pixel 0's)
    reg signed [CW-1:0] h_ls [0:3], h_lt [0:3];
    always @* begin
        h_ls[0] = wf_cube[wr] ? cs_h[0] : wsx[0]; h_lt[0] = wf_cube[wr] ? ct_h[0] : wtx[0];
        for (int p = 1; p < 4; p++) begin : proj
            reg [1:0] k; k = wf_psel[wr][p];                   // (the j-th pixel with a face other than pixel 0's: projection j)
            h_ls[p] = ~wf_cube[wr] ? wsx[p] : (k == 2'd3) ? cs_h[p] : ps_h[(k == 2'd3) ? 2'd2 : k];
            h_lt[p] = ~wf_cube[wr] ? wtx[p] : (k == 2'd3) ? ct_h[p] : pt_h[(k == 2'd3) ? 2'd2 : k];
        end
    end
    generate for (gp = 0; gp < 4; gp++) begin : HD
        assign hd_ls[gp*CW +: CW] = h_ls[gp]; assign hd_lt[gp*CW +: CW] = h_lt[gp];
        if (gp < 3) begin : R assign hd_r[gp*CW +: CW] = wrx[gp]; end
    end endgenerate
    assign hd_w = wf_w[wr]; assign hd_h = wf_h2[wr]; assign hd_cube = wf_cube[wr]; assign hd_d = wf_d[wr]; assign hd_vol = wf_vol[wr];
    // stage e's slot
    generate for (gp = 0; gp < 4; gp++) begin : EQ assign e_q8[gp*15 +: 15] = eq8[gp]; end endgenerate
    assign e_m = wf_m[e_slot];
    // stage f's slot: the quad's record (its coordinates: 2D from the FIFO, cube from the divider's own-face results)
    wire fcube = wf_cube[f_slot];
    generate for (gp = 0; gp < 4; gp++) begin : FO
        assign f_s[gp*CW +: CW] = fcube ? cs_f[gp] : fsx[gp]; assign f_t[gp*CW +: CW] = fcube ? ct_f[gp] : ftx[gp];
        assign f_r[gp*CW +: CW] = frx[gp];
        assign f_face[gp*3 +: 3] = wf_face[f_slot][gp];
    end endgenerate
    assign f_samp = wf_s[f_slot]; assign f_lv = wf_lv[f_slot]; assign f_filt = wf_filt[f_slot];
    assign f_fmt = wf_fmt[f_slot]; assign f_ws = wf_ws[f_slot]; assign f_wt = wf_wt[f_slot];
    assign f_base = wf_base[f_slot]; assign f_w = wf_w[f_slot]; assign f_h = wf_h2[f_slot];
    assign f_chain = wf_chain[f_slot]; assign f_d = wf_d[f_slot]; assign f_wr = wf_wr[f_slot]; assign f_vol = wf_vol[f_slot];
    assign f_cube = fcube; assign f_inc = wf_inc[f_slot]; assign f_mk = wf_mk[f_slot];
    assign busy = rq_ne | f1_v | wf_ne;

    // ================================================================ request queue, F1, F2, level table: control
    wire rq_push = req_valid & req_ready;
    wire f1_load = f1_free & rq_ne & ~lt_busy;               // F1 takes the queue's head
    wire lt_go   = ~lt_busy & f1_v & ~f1_ltok;                // F1's sampler needs its table computed
    always @(posedge clk) begin
        if (rst_q) begin rq_h <= 0; rq_t <= 0; f1_v <= 0; f2_op <= 0; wf_h <= 0; wf_t <= 0; wf_r <= 0; wf_cp <= 0; fb_va <= 0; fb_vb <= 0;
                       lt_ok <= 0; lt_busy <= 0; for (int i = 0; i < WF; i++) wf_rc[i] <= 3'd0; end
        else begin
            if (rq_push) rq_t <= rq_t + 5'd1;
            // F1
            if (f1_load) begin f1_v <= 1'b1; rq_h <= rq_h + 5'd1; end
            else if (f2_take) f1_v <= 1'b0;
            // level table: start for F1's sampler when its key differs, 16 cycles
            if (lt_go) lt_busy <= 1'b1;
            else if (lt_busy && lt_l == 5'd15) begin lt_busy <= 1'b0; lt_ok[lt_s] <= 1'b1; end
            // F2: pixel f2_op's conversions (stage A) and cube ops; the quad's own fields at the take, commit next cycle
            if (f2_run) f2_op <= f2_take ? 3'd0 : f2_op + 3'd1;
            fb_va <= f2_run & (F2_DUAL ? (f2_dual | ((f2_op < 3'd4) & ~f2_op[0])) : (f2_op < 3'd4));
            fb_vb <= f2_run & F2_DUAL & (f2_dual | ((f2_op < 3'd4) & f2_op[0]));
            wf_cp <= f2_take;
            if (wf_cp) wf_t <= wf_t + 5'd1;
            if (f3_pop) wf_r <= wf_r + 5'd1;                  // F3 took the head: the slot stays allocated
            if (f4_free) wf_h <= wf_h + 5'd1;                 // F4 took stage f's quad (the oldest allocated slot): free it
            // divider results landed per slot; a slot's count restarts when F2 allocates it (its previous occupant's
            // results all landed before it was popped; none of its own can land in the allocation cycle: the divider
            // is >= 15 cycles deep (DQ + the post stages) and a quad issues at most 7 ops)
            for (int i = 0; i < WF; i++) begin
                if (f2_take && wf_slot == 4'(i)) wf_rc[i] <= 3'd0;
                else if (d2_v && d2_slot == 4'(i)) wf_rc[i] <= wf_rc[i] + 3'd1;
            end
        end
    end
    // ================================================================ request queue, F1, F2, level table: data (no
    // reset: each register is read only behind a valid bit or a pointer of the control part)
    always @(posedge clk) begin
        if (rq_push) begin
            rq_s[rq_t[3:0]] <= req_sampler; rq_m[rq_t[3:0]] <= req_mode;
            rq_mk[rq_t[3:0]] <= {req_cls, (req_mask == 4'd0) ? 4'd1 : req_mask};
            for (int p = 0; p < 4; p++) begin
                rq_c[rq_t[3:0]][(p*4+0)*W +: W] <= req_uv[p*2*W +: W]; rq_c[rq_t[3:0]][(p*4+1)*W +: W] <= req_uv[p*2*W+W +: W];
                rq_c[rq_t[3:0]][(p*4+2)*W +: W] <= req_zw[p*2*W +: W]; rq_c[rq_t[3:0]][(p*4+3)*W +: W] <= req_zw[p*2*W+W +: W];
            end
        end
        // F1
        if (f1_load) begin
            f1_s <= rq_s[rq_h[3:0]]; f1_m <= rq_m[rq_h[3:0]]; f1_c <= rq_c[rq_h[3:0]];   // the level table is per {bank, sampler}
            f1_mk <= rq_mk[rq_h[3:0]];                         // (with the writer class)
            for (int p = 0; p < 4; p++)
                f1_face[p] <= cface(rq_c[rq_h[3:0]][(p*4+0)*W +: W], rq_c[rq_h[3:0]][(p*4+1)*W +: W], rq_c[rq_h[3:0]][(p*4+2)*W +: W]);
            f1_base <= desc_base; f1_w <= desc_w; f1_h <= desc_h;   // (a size of zero comes only with desc_incomplete)
            f1_fmt <= desc_fmt; f1_lv <= desc_levels; f1_filt <= desc_filt; f1_ws <= desc_wrap_s; f1_wt <= desc_wrap_t;
            f1_cube <= desc_cube; f1_inc <= desc_incomplete;
            f1_d <= (VOL3D && desc_depth != 0) ? desc_depth : 8'd1; f1_wr <= desc_wrap_r; f1_vol <= VOL3D & desc_vol;
        end
        // level table, pipelined: level dims (lt_l), w h (lt_l - 1),
        // w h d (lt_l - 2), the offset accumulation (lt_l - 3); 16 cycles for the 12 levels of a texture <= 2048
        // (MAX_TEXTURE_SIZE 2048: levels 1..12, fb_cmd_b CREATE_IMAGE), entries 13..15 of a sampler unused
        if (lt_go) begin
            lt_s <= f1_s; lt_l <= 0; lt_o <= 0; lt_w <= f1_w; lt_h <= f1_h; lt_d <= f1_d; lt_lv <= f1_lv; lt_b16 <= (f1_fmt != 2'd0);
        end else if (lt_busy) begin : ltc
            reg [3:0] la;
            lt_wl <= ldim(lt_w, lt_l[3:0]); lt_hl <= ldim(lt_h, lt_l[3:0]); lt_dl <= 8'(ldim(12'(lt_d), lt_l[3:0]));
            lt_sz <= lt_wl * lt_hl; lt_dl2 <= lt_dl;
            lt_sv <= lt_sz * lt_dl2;
            if (lt_l >= 5'd3) begin
                la = 4'(lt_l - 5'd3);
                // (the offset itself: lt_we / lt_wa / lt_wd into the tap part)
                if (la < lt_lv) lt_o <= lt_o + (lt_b16 ? ((lt_sv + 26'd1) >> 1) : lt_sv);
                // the face stride = the chain rounded up to a 32-byte burst (8 words): img_geom lays the faces out
                // so (CREATE_IMAGE / WRITE_IMAGE); the unrounded sum would sample 8- and 9-level 256^2 cube maps
                // from the wrong face offset
                if (la == lt_lv) lt_chain[lt_s] <= (lt_o + 26'd7) & ~26'd7;
            end
            lt_l <= lt_l + 5'd1;
            if (lt_l == 5'd15) lt_key[lt_s] <= {lt_d, lt_w, lt_h, lt_lv, lt_b16};
        end
        // F2: stage A's conversions, the quad's own fields at the take
        fb_hi <= f2_hi; fb_pa <= f2_pa;
        begin : f2a
            reg [1:0] pa, pb; pa = f2_pa; pb = {f2_hi, 1'b1};
            fba_s <= fxa(f1_c[(pa*4+0)*W +: W], 24, 41); fba_t <= fxa(f1_c[(pa*4+1)*W +: W], 24, 41);
            fba_r <= fxa(f1_c[(pa*4+2)*W +: W], 24, 41); fba_q <= fxa(f1_c[(pa*4+3)*W +: W], 8, 13);
            fbb_s <= fxa(f1_c[(pb*4+0)*W +: W], 24, 41); fbb_t <= fxa(f1_c[(pb*4+1)*W +: W], 24, 41);
            fbb_r <= fxa(f1_c[(pb*4+2)*W +: W], 24, 41); fbb_q <= fxa(f1_c[(pb*4+3)*W +: W], 8, 13);
        end
        if (f2_take) begin
            for (int p = 0; p < 4; p++) wf_face[wf_slot][p] <= f1_face[p];
            wf_psel[wf_slot][1] <= f2_diff[1] ? 2'd0 : 2'd3;
            wf_psel[wf_slot][2] <= f2_diff[2] ? (f2_diff[1] ? 2'd1 : 2'd0) : 2'd3;
            wf_psel[wf_slot][3] <= f2_diff[3] ? 2'(f2_diff[1]) + 2'(f2_diff[2]) : 2'd3;
            wf_s[wf_slot] <= f1_s; wf_m[wf_slot] <= f1_m; wf_base[wf_slot] <= f1_base; wf_w[wf_slot] <= f1_w;
            wf_h2[wf_slot] <= f1_h; wf_fmt[wf_slot] <= f1_fmt; wf_ws[wf_slot] <= f1_ws; wf_wt[wf_slot] <= f1_wt;
            wf_lv[wf_slot] <= f1_lv; wf_filt[wf_slot] <= f1_filt; wf_cube[wf_slot] <= f1_cube; wf_inc[wf_slot] <= f1_inc;
            wf_np[wf_slot] <= f1_np; wf_chain[wf_slot] <= lt_chain[f1_s];
            wf_d[wf_slot] <= f1_d; wf_wr[wf_slot] <= f1_wr; wf_vol[wf_slot] <= f1_vol; wf_mk[wf_slot] <= f1_mk;
        end
    end
    // synthesis translate_off
    always @(posedge clk) if (!rst_q && f1_load && !desc_incomplete && (desc_w == 0 || desc_h == 0))
        $fatal(1, "tmu24: sampler %0d is %0d x %0d and not incomplete", desc_idx, desc_w, desc_h);
    always @(posedge clk) if (!rst_q && f2_take && d2_v && d2_slot == wf_slot)
        $fatal(1, "tmu24: a divider result lands in the cycle its slot %0d is reallocated", wf_slot);
    // synthesis translate_on
endmodule
`default_nettype wire
