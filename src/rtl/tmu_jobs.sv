// tmu_jobs — the texture unit's tap jobs (a part of a back half, tmu_back): F4 takes the quad waiting in the
// level-of-detail part's stage f — its record read from the front part (tmu_front) at that stage's slot, its per-pixel
// lambda from the stage — selects the levels per pixel and offers the tap jobs one at a time: one per pixel and level,
// and per slice of a 3D LINEAR level. The tap part (tmu_taps) takes the offered job when t_en.
`default_nettype none
module tmu_jobs (
    input  wire        clk, rst,
    // stage f's quad: f_v = a quad for this back half waits there; f_rdy = F4 takes a quad this cycle (it is empty,
    // or its last job leaves)
    input  wire        f_v,
    output wire        f_rdy,
    input  wire [4*15-1:0] f_lam,
    input  wire [4*44-1:0] f_s, f_t, f_r,
    input  wire [4*3-1:0]  f_face,
    input  wire [4:0]  f_samp,
    input  wire [3:0]  f_lv, f_filt,
    input  wire [1:0]  f_fmt, f_ws, f_wt,
    input  wire [28:0] f_base,
    input  wire [11:0] f_w, f_h,
    input  wire [25:0] f_chain,
    input  wire [7:0]  f_d,
    input  wire [1:0]  f_wr,
    input  wire        f_vol, f_cube, f_inc,
    input  wire [4:0]  f_mk,
    // the tap part takes the offered job when t_en (t_take)
    input  wire        t_en,
    output wire        t_take,
    // the job offered: its pixel's coordinates and the level's parameters
    output wire        j_v,
    output wire signed [43:0] j_s, j_t, j_r,
    output wire [11:0] j_w, j_h,
    output wire [7:0]  j_d,
    output wire [1:0]  j_ws, j_wt, j_wr,
    output wire [3:0]  j_lvl,
    output wire        j_lin,
    output wire [8:0]  j_lw,
    output wire        j_first, j_last,
    output wire [1:0]  j_p,
    output wire        j_plast, j_cl, j_inc,
    output wire [4:0]  j_samp,
    output wire [28:0] j_base,
    output wire [25:0] j_chain,
    output wire [2:0]  j_face,
    output wire [1:0]  j_fmt,
    output wire        j_zl, j_z,
    output wire        busy                              // a quad is in F4
);
    localparam int CW = 44;
    // the part's own reset register: one cycle behind the input (kept: not merged with the other parts')
    (* keep = "true", max_fanout = 64 *) reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;
    genvar gp;
    // stage f's values, per pixel
    wire signed [CW-1:0] f3d_s [0:3], f3d_t [0:3], frx [0:3]; wire [2:0] f3d_face [0:3]; wire signed [14:0] f3f_lam [0:3];
    generate for (gp = 0; gp < 4; gp++) begin : UNP
        assign f3d_s[gp] = f_s[gp*CW +: CW]; assign f3d_t[gp] = f_t[gp*CW +: CW]; assign frx[gp] = f_r[gp*CW +: CW];
        assign f3d_face[gp] = f_face[gp*3 +: 3]; assign f3f_lam[gp] = f_lam[gp*15 +: 15];
    end endgenerate
    // ================================================================ F4: level select per pixel, jobs
    // select: {two, lin, d1, d2, lw1, lw2}
    function automatic [27:0] sel_lv(input signed [14:0] lam, input [3:0] filt, input [3:0] levels);
        reg magl, minl; reg [1:0] mip; reg [3:0] q, d1; reg signed [14:0] c; reg [8:0] fr; reg two, lin; reg [3:0] dd2;
        reg [8:0] w1, w2;
        magl = filt[3]; mip = filt[2:1]; minl = filt[0];
        q = (levels == 0) ? 4'd0 : levels - 4'd1;
        c = (magl & ~minl & (mip != 2'd0) & (mip != 2'd3)) ? 15'sd128 : 15'sd0;   // c = 0.5: MAG LINEAR, MIN NEAREST_MIPMAP_*
        two = 1'b0; d1 = 0; dd2 = 0; w1 = 9'd256; w2 = 9'd0;
        if (lam <= c) lin = magl;
        else begin
            lin = minl;
            if (mip == 2'd1) begin
                if (lam <= 15'sd128) d1 = 0;
                else begin : nm
                    reg signed [14:0] dn; dn = (lam + 15'sd127) >>> 8;
                    d1 = (dn > 15'(q)) ? q : 4'(dn);
                end
            end else if (mip >= 2'd2) begin
                if (lam >= 15'(q) * 15'sd256) d1 = q;
                else begin
                    d1 = 4'(lam >>> 8); fr = {1'b0, lam[7:0]};
                    if (fr != 0) begin two = 1'b1; dd2 = d1 + 4'd1; w1 = 9'd256 - fr; w2 = fr; end
                end
            end
        end
        sel_lv = {two, lin, d1, dd2, w1, w2};
    endfunction
    reg f4_v; reg [27:0] f4_sel [0:3];
    reg signed [CW-1:0] f4_s [0:3], f4_t [0:3]; reg [2:0] f4_face [0:3];
    reg [4:0] f4_samp; reg [28:0] f4_base; reg [11:0] f4_w, f4_h; reg [1:0] f4_fmt, f4_ws, f4_wt; reg f4_inc; reg [25:0] f4_chain;
    reg signed [CW-1:0] f4_r [0:3]; reg [7:0] f4_d; reg [1:0] f4_wr; reg f4_vol;
    reg [1:0] f4_p; reg f4_k, f4_z;                           // job emission: pixel, level index, slice index
    // jobs for the pixels of the quad's sample mask only: the emission starts at the mask's first
    // pixel and steps to its next one; the quad's last job is the last job of the mask's last pixel
    reg [3:0] f4_mk; reg f4_cl;
    wire [3:0] f3d_mk = f_mk[3:0];
    wire [3:0] f4_above = f4_mk & (4'hE << f4_p);             // the mask's pixels after f4_p
    wire f4_plast = (f4_above == 4'd0);
    wire [1:0] f4_pn = f4_above[1] ? 2'd1 : f4_above[2] ? 2'd2 : 2'd3;
    assign t_take = f4_v & t_en;                              // the tap stage takes a job this cycle
    wire f4_two = f4_sel[f4_p][27];
    wire f4_zl = f4_vol & f4_sel[f4_p][26];                   // 3D LINEAR: two jobs per level
    wire f4_zlast = ~f4_zl | f4_z;                            // the level's last job
    wire f4_lastjob = f4_plast & (f4_inc | (f4_zlast & (~f4_two | f4_k)));
    wire f4_take = ~f4_v | (t_take & f4_lastjob);
    assign f_rdy = f4_take;
    always @(posedge clk) begin
        if (rst_q) f4_v <= 1'b0;
        else if (f4_take) f4_v <= f_v;
    end
    // the quad and the emission's state: all of it is set as F4 takes the quad, so none of it is reset
    always @(posedge clk) begin
        if (f4_take) begin
            f4_k <= 0; f4_z <= 0; f4_mk <= f3d_mk; f4_cl <= f_mk[4];
            f4_p <= f3d_mk[0] ? 2'd0 : f3d_mk[1] ? 2'd1 : f3d_mk[2] ? 2'd2 : 2'd3;
            for (int p = 0; p < 4; p++) begin : sl
                f4_sel[p] <= sel_lv(f3f_lam[p], f_filt, f_lv);
                f4_s[p] <= f3d_s[p]; f4_t[p] <= f3d_t[p]; f4_r[p] <= frx[p]; f4_face[p] <= f_cube ? f3d_face[p] : 3'd0;
            end
            f4_samp <= f_samp; f4_base <= f_base; f4_w <= f_w; f4_h <= f_cube ? f_w : f_h; f4_fmt <= f_fmt;
            f4_ws <= f_ws; f4_wt <= f_wt; f4_inc <= f_inc; f4_chain <= f_chain;
            f4_d <= f_d; f4_wr <= f_wr; f4_vol <= f_vol;
        end else if (t_take) begin
            if (~f4_inc & f4_zl & ~f4_z) f4_z <= 1'b1;
            else begin
                f4_z <= 1'b0;
                if (~f4_inc & f4_two & ~f4_k) f4_k <= 1'b1;
                else begin f4_k <= 1'b0; f4_p <= f4_pn; end
            end
        end
    end
    // the job being offered
    wire [27:0] js = f4_sel[f4_p];
    wire        j_two = js[27];
    assign j_lin = js[26];
    assign j_lvl = f4_k ? js[21:18] : js[25:22];
    assign j_lw  = f4_k ? js[8:0] : js[17:9];
    assign j_first = ~f4_k & ~f4_z; assign j_last = f4_inc | (f4_zlast & (~j_two | f4_k));
    assign j_v = f4_v;
    assign j_s = f4_s[f4_p]; assign j_t = f4_t[f4_p]; assign j_r = f4_r[f4_p]; assign j_face = f4_face[f4_p];
    assign j_w = f4_w; assign j_h = f4_h; assign j_d = f4_d; assign j_ws = f4_ws; assign j_wt = f4_wt; assign j_wr = f4_wr;
    assign j_p = f4_p; assign j_plast = f4_plast; assign j_cl = f4_cl; assign j_inc = f4_inc; assign j_samp = f4_samp;
    assign j_base = f4_base; assign j_chain = f4_chain; assign j_fmt = f4_fmt; assign j_zl = f4_zl; assign j_z = f4_z;
    assign busy = f4_v;
endmodule
`default_nettype wire
