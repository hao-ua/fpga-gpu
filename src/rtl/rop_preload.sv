// rop_preload — the background load of the NEXT band into the preload bank (a part of b_rop), on passes that load
// their bands (no lazy fast clear): while the band renders, the groups of the band after it (1 + nds bursts each:
// colour, then depth-stencil) are read from the render target through a FIFO and written one cell (a pixel pair) per
// cycle, the clear of the pass laid over them. It starts when the next band is announced and the preload bank holds
// none; pl_done reports the band complete. A frame start (pf_clear) while it runs voids it: the load completes and
// is not counted.
// The bursts are issued from row products kept in registers (y x bursts per line): no multiply in the issue cycle.
`default_nettype none
module rop_preload #(
    parameter int CW      = 13,
    parameter int CELLS   = 2560,
    parameter int SAMPLES = 1
)(
    input  wire        clk, rst,
    input  wire [10:0] width,
    input  wire [3:0]  nl,                        // this frame's band rows
    input  wire [1:0]  fmt,                       // render-target format (tmu24 codes)
    input  wire [28:0] color_base,                // render target, 32-bit word address
    input  wire [10:0] bursts_per_line,
    input  wire        ds_en,                     // a depth-stencil image is attached
    input  wire [28:0] ds_base,
    input  wire [10:0] ds_bpl,
    // the band after the rendering one (levels): it is announced, its first row; pf_clear (strobe): a frame starts
    input  wire        next_ok,
    input  wire [10:0] next_y0,
    input  wire        pf_clear,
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
    // rop_band (levels): the lazy fast clear is in use; the render band is set up; the preload bank holds a band; a
    // band load is reading; the preload bank's epoch. band_flush_req: the sequencer's request to hand the band over
    input  wire        fast,
    input  wire        run,
    input  wire        band_flush_req,
    input  wire        pl_rdy,
    input  wire        ld_active,
    input  wire [rop_pkg::EPOCHW-1:0] ep_p,
    // the DDR read master, through rop_band (valid / ready command pl_lren / pl_lraddr, data strobe in order)
    output reg         pl_lren,
    output reg  [28:0] pl_lraddr,
    input  wire        lr_rdy, lr_rd_valid,
    input  wire [255:0] lr_rd_data,
    // rop_banks, port A of the preload bank: the write of one cell
    output reg         pl_we,
    output reg  [$clog2(CELLS)-1:0] pl_addr,
    output reg  [2*SAMPLES*rop_pkg::CELLW+rop_pkg::EPOCHW-1:0] pl_wdata,
    // rop_band: idle (level); pl_done (strobe): the band's last cell is formed this cycle — pl_done_ok: the band
    // counts (not voided), pl_done_y0: its first row
    output wire        pst_idle,
    output wire        pl_done, pl_done_ok,
    output wire [10:0] pl_done_y0,
    output wire [1:0]  dbg_pst
);
    import rop_pkg::*;
    localparam int NS    = SAMPLES;
    localparam int AW    = $clog2(CELLS);
    localparam int PW    = NS*CELLW;                // one pixel
    localparam int P2W   = 2*PW;                    // one cell = the pair {pixel 1, pixel 0}
    // the part's own reset register: one cycle behind the input
    (* max_fanout = 64 *) reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;

    wire [10:0]  cw      = (width + 11'd1) >> 1;    // cells per line
    // ---- the target's pixel groups ----
    wire        bpp16 = (fmt != 2'd0);
    wire [3:0]  psh   = bpp16 ? 4'd4 : 4'd3;            // log2 pixels per colour burst
    wire [3:0]  pxl   = bpp16 ? 4'd15 : 4'd7;           // last pixel of a group
    wire [1:0]  nds   = ds_en ? (bpp16 ? 2'd2 : 2'd1) : 2'd0;   // depth-stencil bursts per group

    typedef enum logic [1:0] {PL_IDLE,PL_POP,PL_WR} pst_t; pst_t pst;
    assign dbg_pst = pst;
    reg [21:0] pl_rowc, pl_rowd;                                // row x bursts per line (colour / depth-stencil)
    wire load_modify = ~fast;
    localparam int PLFD = 8;
    (* ram_style="distributed" *) reg [255:0] plfifo [0:PLFD-1];
    reg [3:0]  plf_wp, plf_rp, pl_out;
    reg [10:0] pl_line, pl_burst; reg [3:0] pl_px; reg [255:0] pl_ld_data, pl_ds0, pl_ds1; reg [10:0] pl_y0;
    reg [1:0]  pl_pk, pl_ik;                                    // burst of the group being popped / issued
    reg [10:0] pl_iline, pl_iburst;
    reg        pl_active, pl_iss_active;
    reg        pl_mul;                                          // the cycle after the start: the row products of pl_y0, then the issue
    reg        pl_void;                                         // the running preload belongs to an earlier frame (pf_clear)
    wire       plf_empty   = (plf_wp == plf_rp);
    wire [10:0] nl_1 = 11'(nl) - 11'd1;                         // the band's last line
    wire       pl_iss_last = (pl_iburst==bursts_per_line-1) && (pl_iline==nl_1) && (pl_ik == nds);
    // (the preload writes one cell = the pair of pixels pl_px (even) and + 1 of the group per cycle)
    wire signed [CW-1:0] pl_x   = CW'((pl_burst << psh) + pl_px);
    wire signed [CW-1:0] pl_x1  = pl_x + 1'b1;
    wire signed [CW-1:0] pl_row = $signed({2'b0,pl_y0}) + $signed({8'd0,pl_line[3:0]});
    wire [3:0]  pl_px1 = pl_px | 4'd1;
    wire [31:0] pl_dsw  = pl_px[3] ? pl_ds1[pl_px[2:0]*32 +: 32]  : pl_ds0[pl_px[2:0]*32 +: 32];
    wire [31:0] pl_dsw1 = pl_px[3] ? pl_ds1[pl_px1[2:0]*32 +: 32] : pl_ds0[pl_px1[2:0]*32 +: 32];
    wire [31:0] pl_col  = unpack(pl_ld_data, pl_px,  fmt);
    wire [31:0] pl_col1 = unpack(pl_ld_data, pl_px1, fmt);
    wire [PW-1:0] pl_c0, pl_c1;                                // the cell's pixel 0 (even x) / pixel 1
    rop_ldcell #(.CW(CW), .SAMPLES(SAMPLES)) u_ld0 (.x(pl_x), .y(pl_row), .c(pl_col), .dsw(pl_dsw), .ds_en,
        .clear_c16, .clear_dither, .clear_cmask, .clear_depth, .clear_stencil, .clear_color_en, .clear_scissor_en,
        .clear_depth_en, .clear_stencil_en, .clear_smask, .clear_sc_x0, .clear_sc_y0, .clear_sc_x1, .clear_sc_y1, .px(pl_c0));
    rop_ldcell #(.CW(CW), .SAMPLES(SAMPLES)) u_ld1 (.x(pl_x1), .y(pl_row), .c(pl_col1), .dsw(pl_dsw1), .ds_en,
        .clear_c16, .clear_dither, .clear_cmask, .clear_depth, .clear_stencil, .clear_color_en, .clear_scissor_en,
        .clear_depth_en, .clear_stencil_en, .clear_smask, .clear_sc_x0, .clear_sc_y0, .clear_sc_x1, .clear_sc_y1, .px(pl_c1));
    wire [P2W-1:0] pl_cell = {pl_c1, pl_c0};

    assign pst_idle   = (pst==PL_IDLE);
    assign pl_done    = (pst==PL_WR) && (pl_px==pxl - 4'd1) && (pl_burst==bursts_per_line-1) && (pl_line==nl_1);
    assign pl_done_ok = !pl_void;
    assign pl_done_y0 = pl_y0;

    always @(posedge clk) begin
        if (rst_q) begin pst<=PL_IDLE;
                       pl_we<=0;
                       pl_lren<=0;
                       pl_active<=1'b0; pl_iss_active<=1'b0; pl_mul<=1'b0; plf_wp<=4'd0; plf_rp<=4'd0; pl_out<=4'd0; pl_pk<=2'd0; pl_ik<=2'd0;
                       pl_void<=1'b0; end
        else begin
            pl_we<=0;
            pl_mul<=1'b0;
            if (pl_mul) begin
                pl_rowc <= 22'({11'd0, pl_y0} * {11'd0, bursts_per_line}); pl_rowd <= 22'({11'd0, pl_y0} * {11'd0, ds_bpl});
                pl_iss_active <= 1'b1;
            end
            // ===== groups of 1 + nds bursts through a FIFO =====
            if (pl_active && lr_rd_valid) begin plfifo[plf_wp[2:0]] <= lr_rd_data; plf_wp <= plf_wp + 1'b1; end
            if (pl_iss_active) begin
                if (!pl_lren) begin
                    if (pl_out < 4'(PLFD)) begin
                        pl_lren   <= 1'b1;
                        pl_lraddr <= (pl_ik == 2'd0) ? cbaddr(color_base, pl_rowc, pl_iburst)
                                                     : dbaddr(ds_base, bpp16, pl_rowd, pl_iburst, pl_ik - 2'd1);
                    end
                end else if (lr_rdy) begin
                    pl_lren <= 1'b0;
                    if (pl_iss_last) pl_iss_active <= 1'b0;
                    else if (pl_ik != nds) pl_ik <= pl_ik + 2'd1;
                    else begin
                        pl_ik <= 2'd0;
                        if (pl_iburst==bursts_per_line-1) begin pl_iburst<=0; pl_iline<=pl_iline+1'b1;
                                                                pl_rowc<=pl_rowc + {11'd0, bursts_per_line}; pl_rowd<=pl_rowd + {11'd0, ds_bpl}; end
                        else pl_iburst<=pl_iburst+1'b1;
                    end
                end
            end
            pl_out <= pl_out + ((pl_iss_active && pl_lren && lr_rdy) ? 4'd1 : 4'd0)
                             - ((pst==PL_POP && !plf_empty)          ? 4'd1 : 4'd0);
            case (pst)
                PL_IDLE: if (load_modify && next_ok && run && ~band_flush_req && ~pl_rdy && ~ld_active) begin
                    pl_y0 <= next_y0; pl_mul <= 1'b1;
                    pl_line<=0; pl_burst<=0; pl_iline<=0; pl_iburst<=0; pl_ik<=2'd0; pl_pk<=2'd0;
                    plf_wp<=4'd0; plf_rp<=4'd0; pl_out<=4'd0; pl_active<=1'b1; pl_void<=1'b0; pst<=PL_POP;
                end
                PL_POP: if (!plf_empty) begin
                    if (pl_pk == 2'd0) pl_ld_data <= plfifo[plf_rp[2:0]]; else if (pl_pk == 2'd1) pl_ds0 <= plfifo[plf_rp[2:0]];
                    else pl_ds1 <= plfifo[plf_rp[2:0]];
                    plf_rp<=plf_rp+1'b1;
                    if (pl_pk == nds) begin pl_pk<=2'd0; pl_px<=4'd0; pst<=PL_WR; end else pl_pk<=pl_pk+2'd1;
                end
                PL_WR: begin                              // one cell (pixel pair) per cycle
                    pl_addr  <= AW'(pl_line*cw) + AW'(((pl_burst << psh) + pl_px) >> 1);
                    pl_wdata <= {ep_p, pl_cell};
                    pl_we    <= (pl_x < $signed({2'b00, width}));
                    if (pl_px==pxl - 4'd1) begin
                        if (pl_burst==bursts_per_line-1) begin pl_burst<=0;
                            if (pl_line==nl_1) begin pl_active<=1'b0; pst<=PL_IDLE; end   // (pl_done: rop_band records the band)
                            else begin pl_line<=pl_line+1'b1; pst<=PL_POP; end
                        end else begin pl_burst<=pl_burst+1'b1; pst<=PL_POP; end
                    end else pl_px<=pl_px+4'd2;
                end
                default: pst<=PL_IDLE;
            endcase
            // a frame starts: a preload still running is of the frame before
            if (pf_clear) begin if (pst!=PL_IDLE) pl_void<=1'b1; end
        end
    end
endmodule
`default_nettype wire
