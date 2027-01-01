// ag_dstate — the per-draw setup state of board A's geometry stage (a part of a_geom): the registers the command
// port's state write loads, and the queue that holds that state for the draws in flight (draws overlap: the setup
// stage still works on a draw when the command port has written the next draw's state). A draw's start pushes the
// registers as they are, the assembler's draw_done pops; the setup stage uses the head entry. Four entries.
// Ports, by neighbour:
//   the command port   g_st_we (a strobe) with the state fields g_st_* (levels, taken in the strobe's cycle);
//                      g_dr_start (a strobe: the registers go into the queue as they are in this cycle);
//   a_vertex           draw_done (a strobe: the oldest draw in the queue has presented its last vertex); fsmask (a
//                      level, the register);
//   a_setup            sf_head (a level: the head entry, read combinationally from the queue's registers; fields
//                      from bit 0 up: sxs, sxo, sys, syo, zs, zo, cull, cw, lw, fsmask, w, h, did, the guard band, the
//                      rectangle, z0, zc);
//   a_render           scr_w, scr_h, lazy (levels, the registers);
//   ag_ctl             sf_cnt (a level, registered: the entries in the queue), sf_full (a level decoded from it).
`default_nettype none
module ag_dstate #(
    parameter int W = 24
)(
    input  wire        clk, rst,
    input  wire        g_st_we,
    input  wire [95:0] g_st_vp,                  // {syo, sys, sxo, sxs}
    input  wire [47:0] g_st_z,                   // {zo, zs}
    input  wire [95:0] g_st_gb,                  // {gyhi, gylo, gxhi, gxlo}
    input  wire [47:0] g_st_sc,                  // {y1, x1, y0, x0}
    input  wire [1:0]  g_st_cull,
    input  wire        g_st_cw,
    input  wire        g_st_z0,
    input  wire [3:0]  g_st_zc,
    input  wire        g_st_lazy,
    input  wire [6:0]  g_st_lw,
    input  wire [7:0]  g_st_fsmask,
    input  wire [11:0] g_st_w, g_st_h,
    input  wire [12:0] g_st_did,
    input  wire        g_dr_start,
    input  wire        draw_done,
    output reg  [7:0]  fsmask,
    output reg  [11:0] scr_w, scr_h,
    output reg         lazy,
    output wire [6*W + 2 + 1 + 7 + 8 + 12 + 12 + 13 + 96 + 48 + 1 + 4 - 1:0] sf_head,
    output reg  [2:0]  sf_cnt,
    output wire        sf_full
);
    // the part's own reset register: one cycle behind the input
    reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;

    // ---- per-draw state registers
    reg [W-1:0] sxs, sxo, sys, syo, zs, zo; reg [1:0] cull; reg cw, z0; reg [6:0] lw; reg [12:0] did; reg [95:0] gbv; reg [47:0] scv;
    reg [3:0] zc;
    always @(posedge clk) if (g_st_we) begin
        sxs <= g_st_vp[0 +: W]; sxo <= g_st_vp[W +: W]; sys <= g_st_vp[2*W +: W]; syo <= g_st_vp[3*W +: W]; zs <= g_st_z[0 +: W]; zo <= g_st_z[W +: W];
        cull <= g_st_cull; cw <= g_st_cw; z0 <= g_st_z0; lw <= g_st_lw; fsmask <= g_st_fsmask; scr_w <= g_st_w; scr_h <= g_st_h; did <= g_st_did; gbv <= g_st_gb; scv <= g_st_sc;
        zc <= g_st_zc;
    end
    always @(posedge clk) if (rst_q) lazy <= 1'b0; else if (g_st_we) lazy <= g_st_lazy;
    // ---- the queue of the draws in flight
    localparam int SFW = 6*W + 2 + 1 + 7 + 8 + 12 + 12 + 13 + 96 + 48 + 1 + 4;   // the state entry: vp, z, cull, cw, lw, fsmask, w, h, did, the guard band, the rectangle, z0, zc
    assign sf_full = (sf_cnt == 3'd4);
    wire [SFW-1:0] sf_new = {zc, z0, scv, gbv, did, scr_h, scr_w, fsmask, lw, cw, cull, zo, zs, syo, sys, sxo, sxs};
    always @(posedge clk) begin
        if (rst_q) sf_cnt <= 3'd0; else sf_cnt <= sf_cnt + 3'(g_dr_start) - 3'(draw_done);
    end
    // the entries in slices, each with its own copy of the two pointers
    localparam int SLW = 72, NSL = (SFW + SLW - 1) / SLW;
    generate for (genvar g = 0; g < NSL; g++) begin : SL
        localparam int LO = g * SLW, WD = (SFW - LO < SLW) ? SFW - LO : SLW;
        (* ram_style = "distributed" *) reg [WD-1:0] q [0:3];
        (* keep = "true" *) reg [1:0] wp, rp;
        assign sf_head[LO +: WD] = q[rp];
        always @(posedge clk) begin
            if (rst_q) begin wp <= 2'd0; rp <= 2'd0; end
            else begin
                if (g_dr_start) begin q[wp] <= sf_new[LO +: WD]; wp <= wp + 2'd1; end
                if (draw_done) rp <= rp + 2'd1;
            end
        end
    end endgenerate
endmodule
`default_nettype wire
