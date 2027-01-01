// rop_band — the render band's sequencer (a part of b_rop). It owns the roles of the three banks (render / flush /
// preload, rotated when a band is handed to the flush), every bank's epoch and preload record, and sets the render
// bank up for a band: under the lazy fast clear (colour, depth and stencil all cleared, no scissor, no masks) a new
// epoch — every cell then reads as the clear cell —, or a wipe of the bank when the epochs run out; else the band
// preloaded for it, or its load from the render target (one group of 1 + nds bursts at a time, written one cell = one
// pixel pair per cycle). The DDR read master is shared with the preload: the band load has it while it runs.
// The band load issues its bursts from row products kept in registers (y x bursts per line): no multiply in the
// issue cycle; the bank selects are one-hot copies.
`default_nettype none
module rop_band #(
    parameter int CW      = 13,
    parameter int CELLS   = 2560,
    parameter int SAMPLES = 1
)(
    input  wire        clk, rst,
    input  wire [10:0] width, band_y0,
    input  wire [3:0]  nl,                        // this frame's band rows
    input  wire [1:0]  fmt,                       // render-target format (tmu24 codes)
    input  wire [28:0] color_base,                // render target, 32-bit word address
    input  wire [10:0] bursts_per_line,
    input  wire        ds_en,                     // a depth-stencil image is attached
    input  wire [28:0] ds_base,
    input  wire [10:0] ds_bpl,
    // the band's sequencer (b_render). band_start (strobe): set the render bank up for band band_y0; band_run
    // (level): done, fragments and peeks are valid; band_flush_req (level, held): hand the band to the flush —
    // band_flush_done (strobe) when the banks have rotated
    input  wire        band_start, band_flush_req,
    output reg         band_flush_done,
    output wire        band_busy,
    output wire        band_run,
    // a frame starts (strobe): no bank holds a preloaded band
    input  wire        pf_clear,
    // levels: the preload bank holds band pl_rdy_y0 complete
    output wire        pl_rdy,
    output wire [10:0] pl_rdy_y0,
    // the clear of the pass (levels)
    input  wire [51:0] clear_c16,
    input  wire        clear_dither,
    input  wire [3:0]  clear_cmask,
    input  wire [23:0] clear_depth,
    input  wire [7:0]  clear_stencil,
    input  wire        clear_color_en, clear_scissor_en,
    input  wire        clear_depth_en, clear_stencil_en,
    input  wire [7:0]  clear_smask,
    input  wire signed [CW-1:0] clear_sc_x0, clear_sc_y0, clear_sc_x1, clear_sc_y1,
    // the DDR read master of the band load and the preload (valid / ready command, data strobe in order); the preload's
    // command (rop_preload) passes through while no band load runs
    output wire        lr_en,
    output wire [28:0] lr_addr,
    input  wire        lr_rdy, lr_rd_valid,
    input  wire [255:0] lr_rd_data,
    input  wire        pl_lren,
    input  wire [28:0] pl_lraddr,
    // levels to the other parts: the banks' roles (one-hot); the render and the preload bank's epoch; the lazy fast
    // clear is in use; a band load is reading; the render band is fast-cleared / has had a fragment accepted
    output reg  [2:0]  rbk1, fbk1, pbk1,
    output wire [rop_pkg::EPOCHW-1:0] ep_r, ep_p,
    output wire        fast,
    output wire        ld_active,
    output reg         band_fast, touched,
    // rop_banks, port A of the render bank: the set-up's write (wipe, band load)
    output wire        su_we,
    output wire [$clog2(CELLS)-1:0] su_addr,
    output wire [2*SAMPLES*rop_pkg::CELLW+rop_pkg::EPOCHW-1:0] su_wdata,
    // rop_rmw: a fragment pair accepted this cycle (strobe); no pair in the pipe (level)
    input  wire        accept,
    input  wire        pipe_empty,
    // rop_flush: cells of the flush bank still to be read (level); fl_go (strobe): the banks rotate at this edge, the
    // flush takes the band over
    input  wire        pk_busy,
    output wire        fl_go,
    // rop_preload: idle (level); pl_done (strobe): the preload bank's band is complete at this edge — pl_done_ok: it
    // counts (not of an earlier frame), pl_done_y0: its first row
    input  wire        pst_idle,
    input  wire        pl_done, pl_done_ok,
    input  wire [10:0] pl_done_y0,
    output wire [3:0]  dbg_st
);
    import rop_pkg::*;
    localparam int NS    = SAMPLES;
    localparam int AW    = $clog2(CELLS);
    localparam int PW    = NS*CELLW;                // one pixel
    localparam int P2W   = 2*PW;                    // one cell = the pair {pixel 1, pixel 0}
    localparam int BW    = P2W + EPOCHW;
    // the part's own reset register: one cycle behind the input
    (* max_fanout = 64 *) reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;

    // the frame's width and band rows are levels, set before the frame's first band starts: the part works from its
    // own registers of them, and a wipe's last cell is a register behind those
    reg  [10:0]  width_q; reg [3:0] nl_q;
    always @(posedge clk) begin width_q <= width; nl_q <= nl; end
    wire [10:0]  cw      = (width_q + 11'd1) >> 1;  // cells per line
    reg  [AW-1:0] wipe_last;
    always @(posedge clk) wipe_last <= AW'(cw*nl_q-1);
    // ---- the target's pixel groups ----
    wire        bpp16 = (fmt != 2'd0);
    wire [3:0]  psh   = bpp16 ? 4'd4 : 4'd3;            // log2 pixels per colour burst
    wire [3:0]  pxl   = bpp16 ? 4'd15 : 4'd7;           // last pixel of a group
    wire [1:0]  nds   = ds_en ? (bpp16 ? 2'd2 : 2'd1) : 2'd0;   // depth-stencil bursts per group
    wire [10:0] nl_1 = 11'(nl_q) - 11'd1;                       // the band's last line

    reg [1:0] rbk, fbk, pbk;                      // the banks' roles (rbk1 / fbk1 / pbk1: the same, one-hot)
    reg [AW-1:0] addr_a; reg [BW-1:0] wr_a; reg we_a;
    assign su_we = we_a; assign su_addr = addr_a; assign su_wdata = wr_a;
    reg [EPOCHW-1:0] cur_epoch [0:2];
    reg pf_ok [0:2]; reg [10:0] pf_y0 [0:2];
    assign ep_r = cur_epoch[rbk];
    assign ep_p = cur_epoch[pbk];

    typedef enum logic [3:0] {S_IDLE,S_CLR,S_RUN,S_LD_RD,S_LD_WR,S_WIPE,S_PACK} st_t; st_t st;
    assign dbg_st = st;
    reg [AW-1:0] caddr;
    reg sld_lren; reg [28:0] sld_lraddr;
    reg [21:0] ld_rowc, ld_rowd;                               // row x bursts per line (colour / depth-stencil)
    reg [AW-1:0] ld_lc;                                        // the load's line x cells per line
    assign ld_active = (st==S_LD_RD);
    assign lr_en   = ld_active ? sld_lren   : pl_lren;
    assign lr_addr = ld_active ? sld_lraddr : pl_lraddr;
    // lazy fast clear: colour, depth and stencil all cleared, no scissor, no masks (else the band is loaded)
    wire ds_clr_all = clear_depth_en & clear_stencil_en & (clear_smask == 8'hFF);
    assign fast = clear_color_en & ~clear_scissor_en & (clear_cmask == 4'hf) & (~ds_en | ds_clr_all);
    assign pl_rdy = pf_ok[pbk]; assign pl_rdy_y0 = pf_y0[pbk];
    // ---- foreground load ----
    // (the load writes one cell = the pair of pixels ld_px (even) and + 1 of the group per cycle)
    reg [10:0] ld_line, ld_burst; reg [3:0] ld_px; reg [255:0] ld_data, ld_ds0, ld_ds1; reg [1:0] ld_iss, ld_got;
    // (the burst's first pixel and the row: registers behind the two counters, which move with a group's last cell, a
    // memory read before the next group's first; the first pixel is a multiple of the group, so the sum is an OR)
    reg  [10:0] ld_bx; reg signed [CW-1:0] ld_row;
    always @(posedge clk) begin ld_bx <= ld_burst << psh; ld_row <= $signed({2'b0,band_y0}) + $signed({8'd0,ld_line[3:0]}); end
    wire signed [CW-1:0] ld_x   = CW'(ld_bx | 11'(ld_px));
    wire signed [CW-1:0] ld_x1  = CW'(ld_bx | 11'(ld_px | 4'd1));
    wire [3:0]  ld_px1 = ld_px | 4'd1;
    wire [31:0] ld_dsw  = ld_px[3] ? ld_ds1[ld_px[2:0]*32 +: 32]  : ld_ds0[ld_px[2:0]*32 +: 32];
    wire [31:0] ld_dsw1 = ld_px[3] ? ld_ds1[ld_px1[2:0]*32 +: 32] : ld_ds0[ld_px1[2:0]*32 +: 32];
    wire [31:0] ld_col  = unpack(ld_data, ld_px,  fmt);
    wire [31:0] ld_col1 = unpack(ld_data, ld_px1, fmt);
    wire [PW-1:0] ld_c0, ld_c1;                                // the cell's pixel 0 (even x) / pixel 1
    rop_ldcell #(.CW(CW), .SAMPLES(SAMPLES)) u_ld0 (.x(ld_x), .y(ld_row), .c(ld_col), .dsw(ld_dsw), .ds_en,
        .clear_c16, .clear_dither, .clear_cmask, .clear_depth, .clear_stencil, .clear_color_en, .clear_scissor_en,
        .clear_depth_en, .clear_stencil_en, .clear_smask, .clear_sc_x0, .clear_sc_y0, .clear_sc_x1, .clear_sc_y1, .px(ld_c0));
    rop_ldcell #(.CW(CW), .SAMPLES(SAMPLES)) u_ld1 (.x(ld_x1), .y(ld_row), .c(ld_col1), .dsw(ld_dsw1), .ds_en,
        .clear_c16, .clear_dither, .clear_cmask, .clear_depth, .clear_stencil, .clear_color_en, .clear_scissor_en,
        .clear_depth_en, .clear_stencil_en, .clear_smask, .clear_sc_x0, .clear_sc_y0, .clear_sc_x1, .clear_sc_y1, .px(ld_c1));
    wire [P2W-1:0] ld_cellv = {ld_c1, ld_c0};

    assign band_busy  = (st!=S_IDLE) & (st!=S_RUN);
    assign band_run   = (st==S_RUN);
    // the previous band's cells all read (its writes may go on), no preload running, the pipe drained: rotate
    assign fl_go      = (st==S_RUN) & band_flush_req & ~pk_busy & pst_idle & pipe_empty;

    always @(posedge clk) begin
        if (rst_q) begin st<=S_IDLE; rbk<=2'd0; fbk<=2'd1; pbk<=2'd2;
                       rbk1<=3'b001; fbk1<=3'b010; pbk1<=3'b100;
                       band_fast<=1'b0; touched<=1'b0;
                       we_a<=0;
                       band_flush_done<=0; caddr<=0; sld_lren<=0; ld_iss<=2'd0; ld_got<=2'd0;
                       pf_ok[0]<=1'b0; pf_ok[1]<=1'b0; pf_ok[2]<=1'b0;
                       cur_epoch[0]<=EPOCH_MAX; cur_epoch[1]<=EPOCH_MAX; cur_epoch[2]<=EPOCH_MAX; end
        else begin
            we_a<=0; band_flush_done<=0;
            case (st)
                S_IDLE: if (band_start) begin
                    band_fast <= fast; touched <= 1'b0;
                    if (fast) st<=S_CLR;
                    else if (pf_ok[rbk] && pf_y0[rbk]==band_y0) begin pf_ok[rbk]<=1'b0; st<=S_PACK; end
                    else begin ld_line<=0; ld_lc<=0; ld_burst<=0; ld_iss<=2'd0; ld_got<=2'd0; st<=S_LD_RD;
                               pf_ok[rbk]<=1'b0;                // a preload of another band (none in a whole frame) is dropped
                               ld_rowc<=22'({11'd0, band_y0} * {11'd0, bursts_per_line}); ld_rowd<=22'({11'd0, band_y0} * {11'd0, ds_bpl}); end
                end
                S_PACK: st<=S_RUN;
                S_CLR: begin
                    if (cur_epoch[rbk]==EPOCH_MAX) begin caddr<=0; st<=S_WIPE; end
                    else begin cur_epoch[rbk]<=cur_epoch[rbk]+1'b1; st<=S_RUN; end
                end
                S_WIPE: begin
                    addr_a<=caddr; wr_a<={BW{1'b0}}; we_a<=1'b1;
                    if (caddr==wipe_last) begin cur_epoch[rbk]<=1; st<=S_RUN; end else caddr<=caddr+1'b1;
                end
                S_RUN: begin
                    if (band_flush_req) begin                 // the previous band's cells all read (its writes may go on)
                        if (!pk_busy && pst_idle && pipe_empty) begin
                            rbk<=pbk; fbk<=rbk; pbk<=fbk; rbk1<=pbk1; fbk1<=rbk1; pbk1<=fbk1;
                            band_flush_done<=1'b1; st<=S_IDLE;
                        end
                    end
                end
                // the group's bursts: colour, then the depth-stencil ones; issued back to back, collected in order
                S_LD_RD: begin
                    if (!sld_lren) begin
                        if (ld_iss != 2'd1 + nds) begin
                            sld_lren<=1'b1;
                            sld_lraddr<=(ld_iss == 2'd0) ? cbaddr(color_base, ld_rowc, ld_burst)
                                                         : dbaddr(ds_base, bpp16, ld_rowd, ld_burst, ld_iss - 2'd1);
                        end
                    end else if (lr_rdy) begin sld_lren<=1'b0; ld_iss<=ld_iss + 2'd1; end
                    if (lr_rd_valid) begin
                        if (ld_got == 2'd0) ld_data<=lr_rd_data; else if (ld_got == 2'd1) ld_ds0<=lr_rd_data; else ld_ds1<=lr_rd_data;
                        ld_got<=ld_got + 2'd1;
                        if (ld_got + 2'd1 == 2'd1 + nds) begin ld_px<=4'd0; st<=S_LD_WR; end
                    end
                end
                S_LD_WR: begin                            // one cell (pixel pair) per cycle
                    addr_a <= ld_lc + AW'(ld_x[10:1]);
                    wr_a   <= {cur_epoch[rbk], ld_cellv};
                    we_a   <= (ld_x < $signed({2'b00, width_q}));
                    if (ld_px==pxl - 4'd1) begin
                        ld_iss<=2'd0; ld_got<=2'd0;
                        if (ld_burst==bursts_per_line-1) begin ld_burst<=0;
                            if (ld_line==nl_1) st<=S_RUN;
                            else begin ld_line<=ld_line+1'b1; ld_lc<=ld_lc + AW'(cw); st<=S_LD_RD;
                                       ld_rowc<=ld_rowc + {11'd0, bursts_per_line}; ld_rowd<=ld_rowd + {11'd0, ds_bpl}; end
                        end else begin ld_burst<=ld_burst+1'b1; st<=S_LD_RD; end
                    end else ld_px<=ld_px+4'd2;
                end
                default: st<=S_IDLE;
            endcase
            // a fragment of the band accepted
            if (accept) touched <= 1'b1;
            // the preload bank's band is complete
            if (pl_done) begin pf_ok[pbk]<=pl_done_ok; pf_y0[pbk]<=pl_done_y0; end
            // a frame starts (after the preload's completion: it wins over one in the same cycle)
            if (pf_clear) begin pf_ok[0]<=1'b0; pf_ok[1]<=1'b0; pf_ok[2]<=1'b0; end
        end
    end
    // synthesis translate_off
    // a band started with a preload of another band in its bank: only after a frame that ended early, never within one
    int n_pl_drop = 0;
    always @(posedge clk) if (!rst_q && st==S_IDLE && band_start && !fast && pf_ok[rbk] && pf_y0[rbk]!=band_y0) begin
        n_pl_drop++; $display("b_rop: band y0 %0d starts with a preload of band %0d in its bank (dropped, loaded)", band_y0, pf_y0[rbk]);
    end
    // the part's registers of the frame's width and band rows hold the frame's values while a band is set up or runs;
    // a wipe ends at, and a load addresses, what the inputs give in that cycle
    wire [10:0] cw_in = (width + 11'd1) >> 1;
    always @(posedge clk) if (!rst_q && st!=S_IDLE) begin
        if (width_q !== width || nl_q !== nl)
            $error("rop_band: width_q %0d, nl_q %0d with width %0d, nl %0d (st %0d)", width_q, nl_q, width, nl, st);
        if (st==S_WIPE && wipe_last !== AW'(cw_in*nl-1))
            $error("rop_band: wipe_last %0d with width %0d, nl %0d", wipe_last, width, nl);
        if (st==S_LD_WR && ld_lc !== AW'(ld_line*cw_in))
            $error("rop_band: ld_lc %0d with ld_line %0d, width %0d", ld_lc, ld_line, width);
    end
    // synthesis translate_on
endmodule
`default_nettype wire
