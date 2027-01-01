// tmu_lod — the texture unit's level of detail (a part of tmu24): F3, the differences of the quad's coordinates,
// their log2 and the per-pixel lambda. It carries the quad's wait-FIFO slot only and reads the quad's values from the
// front part (tmu_front) at that slot: stage a at the head (wr), stage f the lambda terms at stage e's slot. A quad
// waits in stage f (f_v, with its lambdas f_lam and its slot f_slot, where the front part shows its record) until
// the F4 of its back half (tmu_jobs) takes it (f_take).
`default_nettype none
module tmu_lod #(
    parameter int EXP_W = 7,
    parameter int MAN_W = 16,
    parameter int TOK   = 3                   // quads between F3's take and F4's, at most (>= 3: stage f, stage e and
                                              // TOK - 2 hold entries behind the five free-running stages; a quad is
                                              // 8 cycles from take to take, so TOK / 8 quads per cycle pass)
)(
    input  wire        clk, rst,
    // the front part: a quad may enter at the head slot wr; F3 takes it, F4 frees the oldest slot; stage e / f slots
    input  wire        f3_in,
    input  wire [3:0]  wr,
    output wire        f3_pop, f4_free,
    output wire [3:0]  e_slot, f_slot,
    input  wire [4*44-1:0] hd_ls, hd_lt,
    input  wire [3*44-1:0] hd_r,
    input  wire [11:0] hd_w, hd_h,
    input  wire        hd_cube,
    input  wire [7:0]  hd_d,
    input  wire        hd_vol,
    input  wire [4*15-1:0] e_q8,
    input  wire [1:0]  e_m,
    // stage f: a quad waits (f_v) with its four lambdas (pixel p at [p*15 +: 15]); f_take = the F4 it goes to takes a
    // quad this cycle
    output wire        f_v,
    output wire [4*15-1:0] f_lam,
    input  wire        f_take,
    output wire        busy                              // a quad is in F3
);
    localparam int CW = 44;
    // the part's own reset register: one cycle behind the input (kept: not merged with the other parts')
    (* keep = "true", max_fanout = 64 *) reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;
    localparam signed [14:0] LIMQ8 = 15'sd8191, NEGL = -15'sd16384;   // lambda clamp / "minus infinity"
    function automatic [5:0] msb64(input [63:0] v);           // index of the leading one (0 for v == 0)
        msb64 = 0; for (int i = 0; i < 64; i++) if (v[i]) msb64 = 6'(i);
    endfunction
    // round(256 * log2(1 + k/256)) (exact at powers of two; tools/tmu_ref.py LOG2T)
    localparam logic [7:0] LOG2T [0:255] = '{
        8'd0, 8'd1, 8'd3, 8'd4, 8'd6, 8'd7, 8'd9, 8'd10, 8'd11, 8'd13, 8'd14, 8'd16, 8'd17, 8'd18, 8'd20, 8'd21,
        8'd22, 8'd24, 8'd25, 8'd26, 8'd28, 8'd29, 8'd30, 8'd32, 8'd33, 8'd34, 8'd36, 8'd37, 8'd38, 8'd40, 8'd41, 8'd42,
        8'd44, 8'd45, 8'd46, 8'd47, 8'd49, 8'd50, 8'd51, 8'd52, 8'd54, 8'd55, 8'd56, 8'd57, 8'd59, 8'd60, 8'd61, 8'd62,
        8'd63, 8'd65, 8'd66, 8'd67, 8'd68, 8'd69, 8'd71, 8'd72, 8'd73, 8'd74, 8'd75, 8'd77, 8'd78, 8'd79, 8'd80, 8'd81,
        8'd82, 8'd84, 8'd85, 8'd86, 8'd87, 8'd88, 8'd89, 8'd90, 8'd92, 8'd93, 8'd94, 8'd95, 8'd96, 8'd97, 8'd98, 8'd99,
        8'd100, 8'd102, 8'd103, 8'd104, 8'd105, 8'd106, 8'd107, 8'd108, 8'd109, 8'd110, 8'd111, 8'd112, 8'd113, 8'd114, 8'd116, 8'd117,
        8'd118, 8'd119, 8'd120, 8'd121, 8'd122, 8'd123, 8'd124, 8'd125, 8'd126, 8'd127, 8'd128, 8'd129, 8'd130, 8'd131, 8'd132, 8'd133,
        8'd134, 8'd135, 8'd136, 8'd137, 8'd138, 8'd139, 8'd140, 8'd141, 8'd142, 8'd143, 8'd144, 8'd145, 8'd146, 8'd147, 8'd148, 8'd149,
        8'd150, 8'd151, 8'd152, 8'd153, 8'd154, 8'd155, 8'd155, 8'd156, 8'd157, 8'd158, 8'd159, 8'd160, 8'd161, 8'd162, 8'd163, 8'd164,
        8'd165, 8'd166, 8'd167, 8'd168, 8'd169, 8'd169, 8'd170, 8'd171, 8'd172, 8'd173, 8'd174, 8'd175, 8'd176, 8'd177, 8'd178, 8'd178,
        8'd179, 8'd180, 8'd181, 8'd182, 8'd183, 8'd184, 8'd185, 8'd185, 8'd186, 8'd187, 8'd188, 8'd189, 8'd190, 8'd191, 8'd192, 8'd192,
        8'd193, 8'd194, 8'd195, 8'd196, 8'd197, 8'd198, 8'd198, 8'd199, 8'd200, 8'd201, 8'd202, 8'd203, 8'd203, 8'd204, 8'd205, 8'd206,
        8'd207, 8'd208, 8'd208, 8'd209, 8'd210, 8'd211, 8'd212, 8'd212, 8'd213, 8'd214, 8'd215, 8'd216, 8'd216, 8'd217, 8'd218, 8'd219,
        8'd220, 8'd220, 8'd221, 8'd222, 8'd223, 8'd224, 8'd224, 8'd225, 8'd226, 8'd227, 8'd228, 8'd228, 8'd229, 8'd230, 8'd231, 8'd231,
        8'd232, 8'd233, 8'd234, 8'd234, 8'd235, 8'd236, 8'd237, 8'd238, 8'd238, 8'd239, 8'd240, 8'd241, 8'd241, 8'd242, 8'd243, 8'd244,
        8'd244, 8'd245, 8'd246, 8'd247, 8'd247, 8'd248, 8'd249, 8'd249, 8'd250, 8'd251, 8'd252, 8'd252, 8'd253, 8'd254, 8'd255, 8'd255};
    genvar gp;
    // the front part's values, per pixel
    wire signed [CW-1:0] h_ls [0:3], h_lt [0:3], wrx [0:2]; wire [14:0] eq8 [0:3];
    generate for (gp = 0; gp < 4; gp++) begin : UNP
        assign h_ls[gp] = hd_ls[gp*CW +: CW]; assign h_lt[gp] = hd_lt[gp*CW +: CW];
        if (gp < 3) begin : R assign wrx[gp] = hd_r[gp*CW +: CW]; end
        assign eq8[gp] = e_q8[gp*15 +: 15];
    end endgenerate

    // ================================================================ F3: LOD (from the wait FIFO's F3 head, slot wr)
    // 2D quads go as soon as they are at the head; cube quads once their 4 + np divider results are in (f3_in). The
    // pipeline carries the quad's SLOT and its LOD terms only; everything else stays in the slot (read again by stage
    // f and F4).
    // F3 runs freely (no enable on its flops); its stage e and the hold entries form a skid buffer towards stage f
    // (the per-pixel lambda), and f3_n counts the quads popped and not yet taken by an F4 (≤ TOK: with every quad
    // stopped they fill stage f, stage e and the hold entries). One F4 takes a quad per ≥ 4 cycles and three in
    // flight keep it fed; two F4s take one per ≥ 2 cycles, which needs five.
    localparam int HD = TOK - 2, HW = $clog2(HD + 1), NW = $clog2(TOK + 1);
    reg [NW-1:0] f3_n;
    assign f3_pop = f3_in & (f3_n != NW'(TOK));
    // F3 pipeline: a |differences| (TR - TL, BL - TL; six terms, r's two count for 3D only) -> b leading one + 18-bit
    // mantissa -> c x dim -> d log2 per term -> d3 max per axis pair -> e max -> f per-pixel lambda. Each stage carries
    // its quad's slot. (d3: the max of six in one stage is three compares in a row.)
    // |a - b|: both differences side by side and the sign of the first selects (a negate behind the subtract would
    // put a second carry chain into stage a)
    function automatic [CW:0] absd(input signed [CW-1:0] a, input signed [CW-1:0] b);
        reg signed [CW:0] d, n;
        d = {a[CW-1], a} - {b[CW-1], b}; n = {b[CW-1], b} - {a[CW-1], a};
        absd = d[CW] ? n : d;
    endfunction
    function automatic signed [14:0] mx2(input signed [14:0] a, input signed [14:0] b); mx2 = (a > b) ? a : b; endfunction
    reg f3a_v, f3b_v, f3c_v, f3d2_v, f3d3_v, f3e_v, f3a_vol;
    reg [3:0] f3a_slot, f3b_slot, f3c_slot, f3d2_slot, f3d3_slot;
    reg  [3:0] f3e_slot, f3f_slot;                            // the slots of the quads in F3's stages e and f
    assign e_slot = f3e_slot; assign f_slot = f3f_slot;
    reg [CW:0] f3a_d [0:5]; reg [11:0] f3a_dim [0:5], f3b_dim [0:5];
    reg [5:0] f3b_ed [0:5], f3c_ed [0:5]; reg [17:0] f3b_m [0:5]; reg [5:0] f3b_nz, f3c_nz;
    reg [29:0] f3c_t [0:5]; reg signed [14:0] f3d2_l [0:5], f3d3_l [0:2]; reg signed [14:0] f3e_lb; reg f3e_neg;
    // the hold entries between d3 and e, the oldest in entry 0; h_n of them hold a quad
    reg [HW-1:0] h_n; reg [3:0] h_slot [0:HD-1]; reg signed [14:0] h_lb [0:HD-1]; reg h_neg [0:HD-1];
    // f: the per-pixel lambda (lambda_base + the per-pixel q8 term, clamped) in a stage of its own ahead of F4's level
    // select (f3e_lb -> add -> clamp -> the level thresholds -> f4_sel in one stage is 15 levels)
    reg f3f_v; reg signed [14:0] f3f_lam [0:3];
    function automatic signed [14:0] clq(input signed [15:0] v);
        clq = (v > 16'(LIMQ8)) ? LIMQ8 : (v < -16'(LIMQ8)) ? -LIMQ8 : 15'(v);
    endfunction
    wire [1:0] f3e_m = e_m;
    wire f4_take = f_take;                                    // an F4 takes the F3f quad
    wire f3f_free = ~f3f_v | f4_take;                         // f is empty or emptied this cycle
    wire f3f_take = f3e_v & f3f_free;                         // f takes e
    wire f3e_free = ~f3e_v | f3f_take;                        // e is empty or emptied this cycle
    assign f4_free = f4_take & f3f_v;
    wire h_ne   = (h_n != '0);
    wire h_pop  = f3e_free & h_ne;                            // e takes the oldest hold entry
    wire h_push = f3d3_v & (h_ne | ~f3e_free);                // d3's quad waits behind the entries, or for e
    // ---- e's input: the max of d3's three ----
    wire signed [14:0] mx_lb = mx2(mx2(f3d3_l[0], f3d3_l[1]), f3d3_l[2]);
    wire mx_neg = (mx_lb == NEGL);
    always @(posedge clk) begin
        if (rst_q) begin f3a_v <= 0; f3b_v <= 0; f3c_v <= 0; f3d2_v <= 0; f3d3_v <= 0; f3e_v <= 0; h_n <= '0; f3f_v <= 0; f3_n <= '0; end
        else begin
            f3a_v <= f3_pop; f3b_v <= f3a_v; f3c_v <= f3b_v; f3d2_v <= f3c_v; f3d3_v <= f3d2_v;
            if (f3f_free) f3f_v <= f3e_v;
            // the skid: e takes the oldest hold entry first, else d3's quad; d3's quad goes to the hold entries while
            // e does not take it (one is free then: stage f, stage e and the entries hold TOK quads)
            if (f3e_free) f3e_v <= h_ne | f3d3_v;
            h_n <= h_n + HW'(h_push) - HW'(h_pop);
            f3_n <= f3_n + NW'(f3_pop) - NW'(f4_take & f3f_v);
        end
        // the data advances every cycle (no enable); e / hold as above
        begin
            // ---- f: the per-pixel lambda (the q8 term read from stage e's slot) ----
            if (f3f_free) begin
                f3f_slot <= f3e_slot;
                for (int p = 0; p < 4; p++) begin : lm
                    reg signed [14:0] q8; q8 = eq8[p];
                    if (f3e_m == 2'd2)      f3f_lam[p] <= q8;
                    else if (f3e_neg)       f3f_lam[p] <= NEGL;
                    else if (f3e_m == 2'd1) f3f_lam[p] <= clq(16'(f3e_lb) + 16'(q8));
                    else                    f3f_lam[p] <= clq(16'(f3e_lb));
                end
            end
            // ---- a ----
            f3a_slot <= wr;
            f3a_d[0] <= absd(h_ls[1], h_ls[0]); f3a_d[1] <= absd(h_ls[2], h_ls[0]);
            f3a_d[2] <= absd(h_lt[1], h_lt[0]); f3a_d[3] <= absd(h_lt[2], h_lt[0]);
            f3a_d[4] <= absd(wrx[1], wrx[0]);   f3a_d[5] <= absd(wrx[2], wrx[0]);
            f3a_dim[0] <= hd_w; f3a_dim[1] <= hd_w;
            f3a_dim[2] <= hd_cube ? hd_w : hd_h; f3a_dim[3] <= hd_cube ? hd_w : hd_h;
            f3a_dim[4] <= 12'(hd_d); f3a_dim[5] <= 12'(hd_d); f3a_vol <= hd_vol;
            // ---- b: ed = leading one of |d|, m18 = its top 18 bits: shifted to bit 63 by 63 - ed, which is ~ed ----
            f3b_slot <= f3a_slot;
            for (int k = 0; k < 6; k++) begin : nb
                reg [5:0] ed; reg [63:0] n;
                ed = msb64(64'(f3a_d[k])); n = 64'(f3a_d[k]) << ~ed;
                f3b_m[k] <= n[63:46];
                f3b_ed[k] <= ed; f3b_nz[k] <= (f3a_d[k] != 0) & ((k < 4) | f3a_vol); f3b_dim[k] <= f3a_dim[k];
            end
            // ---- c: t = m18 * dim ----
            f3c_slot <= f3b_slot;
            for (int k = 0; k < 6; k++) begin f3c_t[k] <= f3b_m[k] * f3b_dim[k]; f3c_ed[k] <= f3b_ed[k]; end
            f3c_nz <= f3b_nz;
            // ---- d: lambda_k = (ed - 17 + mt - 24) * 256 + log2t(next 8 bits of t) ----
            f3d2_slot <= f3c_slot;
            for (int k = 0; k < 6; k++) begin : lg
                reg [5:0] mt; reg [7:0] k8; reg [63:0] n;
                mt = msb64(64'(f3c_t[k])); n = 64'(f3c_t[k]) << ~mt;       // the leading one at bit 63
                k8 = n[62:55];
                f3d2_l[k] <= f3c_nz[k] ? (15'(signed'(7'(f3c_ed[k]) - 7'sd17 + 7'(mt) - 7'sd24)) * 15'sd256 + 15'(LOG2T[k8])) : NEGL;
            end
            // ---- d3: max per axis ----
            f3d3_slot <= f3d2_slot;
            for (int k = 0; k < 3; k++) f3d3_l[k] <= mx2(f3d2_l[2*k], f3d2_l[2*k+1]);
            // ---- e: lambda_base = max (the oldest hold entry when there is one; d3's quad into the hold entries
            //      while e does not take it) ----
            if (f3e_free) begin
                if (h_ne) begin f3e_slot <= h_slot[0]; f3e_lb <= h_lb[0]; f3e_neg <= h_neg[0]; end
                else begin f3e_slot <= f3d3_slot; f3e_lb <= mx_lb; f3e_neg <= mx_neg; end
            end
            // entry i's next occupant: with a pop the entries move one down and d3's quad lands behind the last one
            // left; without a pop it takes the first free entry
            for (int i = 0; i < HD; i++) begin : hq
                if (h_pop && HW'(i + 1) < h_n) begin
                    h_slot[i] <= h_slot[(i + 1 < HD) ? i + 1 : i]; h_lb[i] <= h_lb[(i + 1 < HD) ? i + 1 : i];
                    h_neg[i] <= h_neg[(i + 1 < HD) ? i + 1 : i];
                end else if (h_push && h_n == HW'(h_pop ? i + 1 : i)) begin
                    h_slot[i] <= f3d3_slot; h_lb[i] <= mx_lb; h_neg[i] <= mx_neg;
                end
            end
        end
    end
    // synthesis translate_off
    always @(posedge clk) if (!rst_q && h_push && !h_pop && h_n == HW'(HD))
        $fatal(1, "tmu24: F3's hold entries overflow (%0d quads between F3's take and F4's)", f3_n);
    // synthesis translate_on
    // stage f as the F4s read it
    assign f_v = f3f_v;
    generate for (gp = 0; gp < 4; gp++) begin : FL assign f_lam[gp*15 +: 15] = f3f_lam[gp]; end endgenerate
    assign busy = f3a_v | f3b_v | f3c_v | f3d2_v | f3d3_v | f3e_v | h_ne | f3f_v;
endmodule
`default_nettype wire
