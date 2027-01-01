// asu_vset — the per-vertex setup of a_setup (board A's triangle setup): the vtx_setup2 unit (1/w, window x / y in
// 1/16 pixel, window z) with the draw's viewport and depth range, its two sources — the front's vertices and the
// window positions sent ahead by the vertex assembler — and the queue of the results of the positions ahead.
//   The unit's results come out in issue order: svk says which are positions ahead (they go into the result queue
//   laq: {reject, 1/w, window z, y, x}, 8 entries = two triangles and room) and which were issued by the front.
//   la_out counts the positions ahead from their beat until the front has taken or discarded them (la_drop: the
//   three of a triangle that turned out to need the clipper, or was clipped away).
//   vertex assembler  pa_req_first / pa_grant (level: three positions ahead may come; for a draw's first, the front
//                     is idle and nothing of the draw before is in the unit), pa_valid + pa_pos / pa_first (strobe +
//                     data, taken unconditionally; a draw's first loads the viewport)
//   asu_front         st_ld (strobe: load the viewport), sv_req + sv_x..sv_w (strobe + data: one vertex, never with
//                     pa_valid), sv_dir_out + s_* (strobe + data: a result of the front's own issue), law_req /
//                     la_take + la_head (valid / ready: the queue's head is taken in a cycle with la_take),
//                     la_giveup (strobe: three results are to be discarded), ps_conv (level: the unit converts a
//                     point size — the x scale and offset are the conversion's)
`default_nettype none
module asu_vset #(
    parameter int EXP_W = 7, MAN_W = 16,
    parameter bit ADD3 = 1'b1                   // the unit's three multiply-adds in 3 stages instead of 5
)(
    input  wire        clk, rst,
    input  wire        rst_ok,                  // 63 cycles after the reset: the stage takes input
    // the draw's viewport in 1/16 pixel and its depth range (window z = ndc_z * zs + zo)
    input  wire [EXP_W+MAN_W:0] sxs_i, sxo_i, sys_i, syo_i,
    input  wire [EXP_W+MAN_W:0] zs_i, zo_i,
    // the window positions ahead
    input  wire        pa_req_first,
    output wire        pa_grant,
    input  wire        pa_valid,
    input  wire [4*(EXP_W+MAN_W+1)-1:0] pa_pos,
    input  wire        pa_first,
    // the front
    input  wire        st_ld, front_idle, ps_conv,
    input  wire        sv_req,
    input  wire [EXP_W+MAN_W:0] sv_x, sv_y, sv_z, sv_w,
    output wire        sv_dir_out,
    output wire signed [15:0] s_sx, s_sy,
    output wire signed [17:0] s_sx18, s_sy18,
    output wire [EXP_W+MAN_W:0] s_zw, s_iw,
    output wire        s_rej,
    input  wire        la_giveup, law_req,
    output wire        la_take,
    output wire [80:0] la_head,
    output wire        la_out_nz
);
    localparam int W = 1 + EXP_W + MAN_W;
    localparam [W-1:0] F8 = ((((1 << (EXP_W-1)) - 1) + 3) << MAN_W);       // 8.0 (the point size in 1/8 pixel: an even 1/16-pixel size)
    // the part's own reset register: one cycle behind the input
    reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;
    // the viewport and depth range of the draw in the unit
    reg [W-1:0] sxs, sxo, sys, syo, zs, zo;
    reg sv_in; reg [W-1:0] svx, svy, svz, svw; wire sv_out;
    // the point size goes through the same unit as a pseudo vertex (x = size, w = 1, scale 16, offset 0): sx = RNE(16 size)
    wire [W-1:0] vs_sxs = ps_conv ? F8 : sxs, vs_sxo = ps_conv ? '0 : sxo;
    vtx_setup2 #(.EXP_W(EXP_W), .MAN_W(MAN_W), .ADD3(ADD3)) u_set (.clk, .rst(rst_q), .in_valid(sv_in), .x(svx), .y(svy), .z(svz), .w(svw),
        .sxs(vs_sxs), .sxo(vs_sxo), .sys, .syo, .zs, .zo, .out_valid(sv_out), .sx(s_sx), .sy(s_sy), .sx18(s_sx18), .sy18(s_sy18), .zw(s_zw), .iw_out(s_iw), .reject(s_rej));
    // the unit's result kinds (pushed with an issue, popped with its result) and the positions-ahead queue
    reg  sv_kind; reg [15:0] svk; reg [3:0] svk_wp, svk_rp;
    wire svk_ne = (svk_wp != svk_rp);            // a result is owed (a valid out of the unit after a reset, with none owed, is not one)
    wire sv_la_out = sv_out && svk_ne && svk[svk_rp];
    assign sv_dir_out = sv_out && svk_ne && !svk[svk_rp];
    (* ram_style = "distributed" *) reg [80:0] laq [0:7];
    reg  [2:0] la_wp, la_rp; reg [3:0] la_cnt, la_out, la_drop;
    assign la_head = laq[la_rp];
    wire la_have = (la_cnt != 4'd0);
    wire la_dpop = la_have && (la_drop != 4'd0);
    assign la_take = law_req && la_have && (la_drop == 4'd0);
    assign la_out_nz = (la_out != 4'd0);
    assign pa_grant = rst_ok && (la_out <= 4'd3) && (!pa_req_first || (front_idle && (la_out == 4'd0)));
    always @(posedge clk) if (sv_la_out) laq[la_wp] <= {s_rej, s_iw, s_zw, s_sy, s_sx};
    always @(posedge clk) begin
        if (rst_q) begin
            sv_in <= 1'b0;
            sv_kind <= 1'b0; svk_wp <= 4'd0; svk_rp <= 4'd0; la_wp <= 3'd0; la_rp <= 3'd0; la_cnt <= 4'd0; la_out <= 4'd0; la_drop <= 4'd0;
        end else begin
            sv_in <= 1'b0;
            sv_kind <= 1'b0;
            if (sv_in) begin svk[svk_wp] <= sv_kind; svk_wp <= svk_wp + 4'd1; end
            if (sv_out && svk_ne) svk_rp <= svk_rp + 4'd1;
            if (sv_la_out) la_wp <= la_wp + 3'd1;
            if (la_dpop || la_take) la_rp <= la_rp + 3'd1;
            la_cnt  <= la_cnt + 4'(sv_la_out) - 4'(la_dpop || la_take);
            la_out  <= la_out + 4'(pa_valid) - 4'(la_dpop || la_take);
            la_drop <= la_drop - 4'(la_dpop);
            // the front: the viewport with a primitive's first vertex; three results given up; a vertex of its own
            if (st_ld) begin sxs <= sxs_i; sxo <= sxo_i; sys <= sys_i; syo <= syo_i; zs <= zs_i; zo <= zo_i; end
            if (la_giveup) la_drop <= la_drop + 4'd3 - 4'(la_dpop);
            if (sv_req) begin sv_in <= 1'b1; svx <= sv_x; svy <= sv_y; svz <= sv_z; svw <= sv_w; end
            // a position ahead goes into the unit the cycle it arrives (after the front's issue, which waits for it).
            // A draw's first one loads the viewport and depth range: the front is idle and the unit empty then
            // (pa_grant), and every position of the draw — ahead or issued by the front — uses them.
            if (pa_valid) begin
                sv_in <= 1'b1; sv_kind <= 1'b1; svx <= pa_pos[0 +: W]; svy <= pa_pos[W +: W]; svz <= pa_pos[2*W +: W]; svw <= pa_pos[3*W +: W];
                if (pa_first) begin sxs <= sxs_i; sxo <= sxo_i; sys <= sys_i; syo <= syo_i; zs <= zs_i; zo <= zo_i; end
            end
        end
    end
    // synthesis translate_off
    // the result-kind queue and the positions-ahead accounting
    always @(posedge clk) if (!rst && !rst_q && rst_ok) begin
        if (la_cnt > 4'd8) $fatal(1, "a_setup: the positions-ahead queue overflowed (%0d)", la_cnt);
        if (la_out > 4'd6) $fatal(1, "a_setup: %0d positions ahead outstanding (two triangles at most)", la_out);
        if (sv_out && !svk_ne) $fatal(1, "a_setup: a vtx_setup2 result that no issue owns");
    end
`ifdef A_SETUP_DBG
    int dbg_c = 0;
    always @(posedge clk) begin
        dbg_c <= dbg_c + 1;
        if (!rst && (dbg_c % 20000 == 19999)) $display("a_setup dbg vset: la out %0d cnt %0d drop %0d | svk %0d/%0d", la_out, la_cnt, la_drop, svk_wp, svk_rp);
    end
`endif
    // synthesis translate_on
endmodule
`default_nettype wire
