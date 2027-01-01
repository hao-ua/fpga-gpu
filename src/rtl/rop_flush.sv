// rop_flush — the flush of a rendered band to the render-target image (a part of b_rop). The band (the flush bank
// since fl_go) is read one cell (a pixel pair) per cycle and packed into one of two group accumulators (a group = the
// pixels of one colour burst, 8 or 16); the writer issues each full group's 1 + nds bursts while the next group is
// packed (the packer reserves an accumulator at a group's first pair, so it never stalls inside a group). A cell that
// is not of the band's epoch is written as the clear cell; MSAA samples are box-resolved. A fast-cleared band no
// fragment touched (every cell misses the band's epoch: the whole band is the clear pattern, which repeats every
// 4 pixels) is read for the first and the last group of each line only; the writer repeats the first group's words
// for the bursts in between (bit-exact when those bursts are fully inside the width: const_ok). The band's cells are
// all read when pk_busy falls; the writes of its last groups overlap the next band's start.
// The bursts are issued from row products kept in registers (y x bursts per line): no multiply in the issue path.
`default_nettype none
module rop_flush #(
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
    // the clear values a never-written cell reads as
    input  wire [51:0] clear_c16,
    input  wire        clear_dither,
    input  wire [23:0] clear_depth,
    input  wire [7:0]  clear_stencil,
    // rop_band. fl_go (strobe): the banks rotate at this edge — the band band_y0 just rendered is the flush bank's
    // from the next cycle; with it (levels) the band was fast-cleared / had a fragment accepted, and the epoch its
    // written cells carry
    input  wire        fl_go,
    input  wire        band_fast, touched,
    input  wire [rop_pkg::EPOCHW-1:0] ep_r,
    // rop_banks, port A of the flush bank: cell fl_addr, its data fl_rd the cycle after
    output reg  [$clog2(CELLS)-1:0] fl_addr,
    input  wire [2*SAMPLES*rop_pkg::CELLW+rop_pkg::EPOCHW-1:0] fl_rd,
    // levels: cells of the flush bank still to be read; that, or groups still to be written
    output wire        pk_busy,
    output wire        flush_busy,
    // the DDR write master (command and data: valid / ready each)
    output reg         w_en,
    output reg  [28:0] w_addr,
    output reg  [255:0] w_data,
    output reg  [31:0] w_mask,
    output reg         w_wren, w_wend,
    input  wire        w_rdy, w_wdf_rdy,
    output wire [2:0]  dbg_fst
);
    import rop_pkg::*;
    localparam int NS    = SAMPLES;
    localparam int AW    = $clog2(CELLS);
    localparam int PW    = NS*CELLW;                // one pixel
    localparam int P2W   = 2*PW;                    // one cell = the pair {pixel 1, pixel 0}
    localparam int SH    = (NS==4)?2 : (NS==2)?1 : 0;
    // the part's own reset register: one cycle behind the input
    (* max_fanout = 64 *) reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;

    wire [10:0]  cw      = (width + 11'd1) >> 1;    // cells per line
    // ---- the target's pixel groups ----
    wire        bpp16 = (fmt != 2'd0);
    wire [3:0]  psh   = bpp16 ? 4'd4 : 4'd3;            // log2 pixels per colour burst
    wire [3:0]  pxl   = bpp16 ? 4'd15 : 4'd7;           // last pixel of a group
    wire [1:0]  nds   = ds_en ? (bpp16 ? 2'd2 : 2'd1) : 2'd0;   // depth-stencil bursts per group
    wire [10:0] nl_1 = 11'(nl) - 11'd1;                         // the band's last line

    // the clear colour at pixel (x, y)
    function automatic [31:0] dclear(input [CW-1:0] x, input [CW-1:0] y);
        dclear = dclear_px(x[1:0], y[1:0], clear_dither, clear_c16);
    endfunction
    function automatic [31:0] resolve(input [PW-1:0] px);
        integer k; reg [11:0] sr,sg,sb,sa; begin
            sr=0; sg=0; sb=0; sa=0;
            for (k=0;k<NS;k=k+1) begin
                sr = sr + px[k*CELLW+24 +: 8]; sg = sg + px[k*CELLW+16 +: 8];
                sb = sb + px[k*CELLW+8  +: 8]; sa = sa + px[k*CELLW+0  +: 8];
            end
            resolve = {sr[7+SH:SH], sg[7+SH:SH], sb[7+SH:SH], sa[7+SH:SH]};
        end
    endfunction

    // the cell read, registered with its epoch's compare: the block RAM's output delay and the wires from the banks get a
    // cycle of their own ahead of the pack logic
    reg [EPOCHW-1:0] fl_epoch;
    reg [P2W-1:0]  fl_q; reg fl_hit;
    always @(posedge clk) begin fl_q <= fl_rd[0 +: P2W]; fl_hit <= (fl_rd[P2W +: EPOCHW] == fl_epoch); end
    wire       const_ok = ({4'd0, bursts_per_line - 11'd1} << psh) < {4'd0, width};   // bursts 0 .. bpl-2 fully visible
    reg        fl_const;                                      // the band being flushed uses the constant pattern
    reg        pk_run;                                        // the packer walks the band's groups
    reg [10:0] fl_line, fl_burst; reg [3:0] fl_px;            // the pair being issued: pixels fl_px, fl_px + 1 of its group
    reg [AW-1:0] fl_lbase;                                    // fl_line x width
    reg [21:0] fl_rowc, fl_rowd;                              // row products of fl_line (no multiply in the issue path)
    reg [10:0] fl_band_y0;
    reg        ia, pa, wa;                                    // accumulator being issued into / packed into / written
    reg        acc_full [0:1];
    reg [255:0] acc_col [0:1], acc_ds0 [0:1], acc_ds1 [0:1];
    reg [21:0] acc_rowc [0:1], acc_rowd [0:1]; reg [10:0] acc_burst [0:1], acc_rep [0:1];
    // the pair in flight: issue (fl_addr, one cell) -> RAM read -> the cell's register -> pack, three cycles. An
    // accumulator is reserved when its group's first pair is issued: the group before last, which filled it, was issued
    // at least four cycles earlier and is packed by then
    reg        sh1_v, sh2_v, sh3_v, sh1_last, sh2_last, sh3_last;
    reg [3:0]  sh1_px, sh2_px, sh3_px; reg [CW-1:0] sh1_x, sh2_x, sh3_x, sh1_y, sh2_y, sh3_y;
    reg [21:0] sh1_rowc, sh2_rowc, sh3_rowc, sh1_rowd, sh2_rowd, sh3_rowd;
    reg [10:0] sh1_burst, sh2_burst, sh3_burst, sh1_rep, sh2_rep, sh3_rep;
    assign     pk_busy  = pk_run | sh1_v | sh2_v;             // cells of the flush bank still to be read
    wire       grp_last = (fl_burst == bursts_per_line - 11'd1);                 // the line's last group
    wire [10:0] grp_rep  = (fl_const && fl_burst == 11'd0 && !grp_last) ? bursts_per_line - 11'd1 : 11'd1;
    wire [10:0] grp_next = fl_const ? bursts_per_line - 11'd1 : fl_burst + 11'd1;   // the line's next group
    wire [AW-1:0] fl_gaddr = fl_lbase + AW'(((fl_burst << psh) + fl_px) >> 1);   // the pair's cell
    // the pack stage: the cell's pixel 0 (even x) / pixel 1 (odd x) -> colour and depth-stencil words
    wire [CW-1:0] sh3_xb = sh3_x + 1'b1;
    wire [PW-1:0] fl_p0 = fl_q[0 +: PW], fl_p1 = fl_q[PW +: PW];
    wire        fl_visa = (sh3_x  < {2'b00, width});          // padding pixels of the pitch are written as 0
    wire        fl_visb = (sh3_xb < {2'b00, width});
    wire [31:0] fl_cola = !fl_visa ? 32'd0 : fl_hit ? resolve(fl_p0) : dclear(sh3_x,  sh3_y);
    wire [31:0] fl_colb = !fl_visb ? 32'd0 : fl_hit ? resolve(fl_p1) : dclear(sh3_xb, sh3_y);
    wire [31:0] fl_dswa = !fl_visa ? 32'd0 : fl_hit ? {fl_p0[32+DW +: 8], fl_p0[32 +: DW]} : {clear_stencil, clear_depth};
    wire [31:0] fl_dswb = !fl_visb ? 32'd0 : fl_hit ? {fl_p1[32+DW +: 8], fl_p1[32 +: DW]} : {clear_stencil, clear_depth};
    wire [63:0] fl_pair = bpp16 ? {32'd0, pack16(fl_colb, fmt), pack16(fl_cola, fmt)} : {fl_colb, fl_cola};
    // the writer: the full accumulator wa, 1 + nds bursts per group, acc_rep groups (the constant pattern)
    typedef enum logic [1:0] {W_IDLE, W_WB, W_WK} wst_t; wst_t ws;
    // W_WB presents burst fwi and steps the registers to the burst after it, with w_more: there is one in this group (or
    // its repetition). W_WK's end — the arbiter's ready, the cycle's latest signal — then only moves the state: w_* of the
    // next group are loaded in every W_WK cycle of a group's last burst (the next W_WB reads those of the last one)
    reg [1:0]  fwi; reg [10:0] w_burst, w_rep; reg [21:0] w_rowc, w_rowd; reg w_more;
    (* keep = "true" *) reg [1:0] fwi_d [0:3];                // fwi again, one for each 64 bits of the burst's data
    reg        fl_cmd_ack, fl_wdf_ack;
    assign flush_busy = pk_busy | sh3_v | acc_full[0] | acc_full[1] | (ws != W_IDLE);
    assign dbg_fst = {1'b0, ws};
    always @(posedge clk) begin
        if (rst_q) begin
                       pk_run<=1'b0; sh1_v<=1'b0; sh2_v<=1'b0; sh3_v<=1'b0; ia<=1'b0; pa<=1'b0; wa<=1'b0; acc_full[0]<=1'b0; acc_full[1]<=1'b0;
                       ws<=W_IDLE; fwi<=2'd0; for (int l = 0; l < 4; l++) fwi_d[l] <= 2'd0; fl_const<=1'b0;
                       w_en<=0; w_wren<=0; w_wend<=0; end
        else begin
            // the band is handed over: its walk starts
            if (fl_go) begin
                            fl_band_y0 <= band_y0; fl_epoch <= ep_r; fl_const <= band_fast & ~touched & const_ok;
                            fl_line<=0; fl_burst<=0; fl_px<=0; fl_lbase<='0;
                            fl_rowc<=22'({11'd0, band_y0} * {11'd0, bursts_per_line}); fl_rowd<=22'({11'd0, band_y0} * {11'd0, ds_bpl});
                            pk_run<=1'b1;
            end
            // ===== packer =====
            // issue: one cell (pixel pair) per cycle; a group's first pair waits for its accumulator (the one the writer
            // freed last). The cell is read the next cycle, registered, and packed the cycle after (sh1 -> sh2 -> sh3).
            if (pk_run && (fl_px != 4'd0 || !acc_full[ia])) begin
                fl_addr <= fl_gaddr;
                sh1_v <= 1'b1; sh1_px <= fl_px; sh1_last <= (fl_px == pxl - 4'd1);
                sh1_x <= CW'((fl_burst << psh) + fl_px); sh1_y <= CW'(fl_band_y0 + fl_line);
                sh1_rowc <= fl_rowc; sh1_rowd <= fl_rowd; sh1_burst <= fl_burst; sh1_rep <= grp_rep;
                if (fl_px == pxl - 4'd1) begin                       // the group's last pair: the next group
                    fl_px <= 4'd0; ia <= ~ia;
                    if (grp_last) begin
                        fl_burst <= 11'd0; fl_lbase <= fl_lbase + AW'(cw);
                        fl_rowc <= fl_rowc + {11'd0, bursts_per_line}; fl_rowd <= fl_rowd + {11'd0, ds_bpl};
                        if (fl_line == nl_1) pk_run <= 1'b0; else fl_line <= fl_line + 11'd1;
                    end else fl_burst <= grp_next;
                end else fl_px <= fl_px + 4'd2;
            end else sh1_v <= 1'b0;
            sh2_v <= sh1_v; sh2_px <= sh1_px; sh2_last <= sh1_last; sh2_x <= sh1_x; sh2_y <= sh1_y;
            sh2_rowc <= sh1_rowc; sh2_rowd <= sh1_rowd; sh2_burst <= sh1_burst; sh2_rep <= sh1_rep;
            sh3_v <= sh2_v; sh3_px <= sh2_px; sh3_last <= sh2_last; sh3_x <= sh2_x; sh3_y <= sh2_y;
            sh3_rowc <= sh2_rowc; sh3_rowd <= sh2_rowd; sh3_burst <= sh2_burst; sh3_rep <= sh2_rep;
            // pack: the pair into accumulator pa (RGBA8: 64-bit lane sh3_px[2:1]; 16-bit formats: 32-bit lane sh3_px[3:1];
            // depth-stencil: 64-bit lane sh3_px[2:1] of the first or the second burst)
            if (sh3_v) begin
                for (int a = 0; a < 2; a++) if (pa == 1'(a)) begin
                    if (bpp16) begin for (int l = 0; l < 8; l++) if (sh3_px[3:1] == 3'(l)) acc_col[a][l*32 +: 32] <= fl_pair[31:0]; end
                    else       begin for (int l = 0; l < 4; l++) if (sh3_px[2:1] == 2'(l)) acc_col[a][l*64 +: 64] <= fl_pair; end
                    for (int l = 0; l < 4; l++) if (sh3_px[2:1] == 2'(l)) begin
                        if (sh3_px[3]) acc_ds1[a][l*64 +: 64] <= {fl_dswb, fl_dswa}; else acc_ds0[a][l*64 +: 64] <= {fl_dswb, fl_dswa};
                    end
                    if (sh3_last) begin
                        acc_full[a] <= 1'b1; acc_rowc[a] <= sh3_rowc; acc_rowd[a] <= sh3_rowd; acc_burst[a] <= sh3_burst; acc_rep[a] <= sh3_rep;
                    end
                end
                if (sh3_last) pa <= ~pa;
            end
            // ===== writer (the arbiter's ready only ends the wait; the next burst is set up in W_WB) =====
            case (ws)
                W_IDLE: if (acc_full[wa]) begin
                    w_rowc <= acc_rowc[wa]; w_rowd <= acc_rowd[wa]; w_burst <= acc_burst[wa]; w_rep <= acc_rep[wa]; ws <= W_WB;
                end                        // (fwi is 0 between groups)
                W_WB: begin                // burst fwi of the group: 0 the colour burst, 1.. the depth-stencil bursts
                    w_en<=1'b1; w_wren<=1'b1; w_wend<=1'b1; w_mask<=32'd0;
                    w_addr<=(fwi == 2'd0) ? cbaddr(color_base, w_rowc, w_burst) : dbaddr(ds_base, bpp16, w_rowd, w_burst, fwi - 2'd1);
                    for (int l = 0; l < 4; l++)
                        w_data[l*64 +: 64] <= (fwi_d[l] == 2'd0) ? acc_col[wa][l*64 +: 64] :
                                              (fwi_d[l] == 2'd1) ? acc_ds0[wa][l*64 +: 64] : acc_ds1[wa][l*64 +: 64];
                    fl_cmd_ack<=0; fl_wdf_ack<=0; ws<=W_WK;
                    // the group's last burst is in w_data: its accumulator is free while the arbiter takes the burst
                    if (fwi == nds && w_rep == 11'd1) acc_full[wa] <= 1'b0;
                    w_more <= (fwi != nds) || (w_rep != 11'd1);
                    if (fwi != nds) begin fwi <= fwi + 2'd1; for (int l = 0; l < 4; l++) fwi_d[l] <= fwi + 2'd1; end
                    else begin
                        fwi <= 2'd0; for (int l = 0; l < 4; l++) fwi_d[l] <= 2'd0;
                        w_rep <= w_rep - 11'd1; w_burst <= w_burst + 11'd1;       // (the group's repetition, when there is one)
                    end
                end
                W_WK: begin
                    if (w_en   && w_rdy)     begin w_en<=0;   fl_cmd_ack<=1; end
                    if (w_wren && w_wdf_rdy) begin w_wren<=0; w_wend<=0; fl_wdf_ack<=1; end
                    if (!w_more) begin w_rowc <= acc_rowc[~wa]; w_rowd <= acc_rowd[~wa]; w_burst <= acc_burst[~wa]; w_rep <= acc_rep[~wa]; end
                    if ((fl_cmd_ack||(w_en&&w_rdy)) && (fl_wdf_ack||(w_wren&&w_wdf_rdy))) begin
                        if (w_more) ws <= W_WB;
                        else begin                                   // the group is written: the next one without a gap
                            wa <= ~wa; ws <= acc_full[~wa] ? W_WB : W_IDLE;
                        end
                    end
                end
                default: ws <= W_IDLE;
            endcase
        end
    end
endmodule
`default_nettype wire
