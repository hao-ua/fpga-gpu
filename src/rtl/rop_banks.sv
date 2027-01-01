// rop_banks — the triple-buffered band buffer (a part of b_rop): three banks of CELLS cells (a cell = a pixel pair
// with its epoch), each a true-dual-port RAM, in the roles render / flush / preload that rop_band rotates (one-hot
// selects). Port A of a bank serves its role: the render bank the RMW pipe's read and write and the band set-up's
// write (wipe, band load), the flush bank the flush's read, the preload bank the preload's write. Port B is the
// early-depth peek's read, in every bank (the peek part takes the render or the preload bank's).
// Read data is registered in the RAM: one cycle after the address. No state besides the cells: no reset.
// BBUF_BLOCKS selects explicit 1k x 36 RAMB36 blocks (bb_bank) at the price of their wider output muxes.
`default_nettype none
module rop_banks #(
    parameter int CELLS       = 2560,
    parameter int SAMPLES     = 1,
    parameter bit BBUF_BLOCKS = 1'b0
)(
    input  wire        clk,
    // the banks' roles (rop_band; levels, one-hot)
    input  wire [2:0]  rbk1, fbk1, pbk1,
    // port A of the render bank. The RMW pipe (rop_rmw): rmw_rd reads cell rmw_raddr (a fragment accepted), rmw_we
    // writes rmw_wdata to cell rmw_waddr (the pipe's last stage); the two never share a cycle, and neither comes with
    // the set-up's write. The band set-up (rop_band): su_we writes su_wdata to cell su_addr. rd_a = the cell read
    input  wire        rmw_rd,
    input  wire [$clog2(CELLS)-1:0] rmw_raddr,
    input  wire        rmw_we,
    input  wire [$clog2(CELLS)-1:0] rmw_waddr,
    input  wire [2*SAMPLES*rop_pkg::CELLW+rop_pkg::EPOCHW-1:0] rmw_wdata,
    input  wire        su_we,
    input  wire [$clog2(CELLS)-1:0] su_addr,
    input  wire [2*SAMPLES*rop_pkg::CELLW+rop_pkg::EPOCHW-1:0] su_wdata,
    output wire [2*SAMPLES*rop_pkg::CELLW+rop_pkg::EPOCHW-1:0] rd_a,
    // port A of the flush bank (rop_flush): the cell fl_addr, read every cycle
    input  wire [$clog2(CELLS)-1:0] fl_addr,
    output wire [2*SAMPLES*rop_pkg::CELLW+rop_pkg::EPOCHW-1:0] fl_rd,
    // port A of the preload bank (rop_preload): pl_we writes pl_wdata to cell pl_addr
    input  wire        pl_we,
    input  wire [$clog2(CELLS)-1:0] pl_addr,
    input  wire [2*SAMPLES*rop_pkg::CELLW+rop_pkg::EPOCHW-1:0] pl_wdata,
    // port B (the peek): pk_en reads cell pk_addr of every bank; rd_b = the render bank's, rd_bn = the preload bank's
    input  wire        pk_en,
    input  wire [$clog2(CELLS)-1:0] pk_addr,
    output wire [2*SAMPLES*rop_pkg::CELLW+rop_pkg::EPOCHW-1:0] rd_b, rd_bn
);
    import rop_pkg::*;
    localparam int NS  = SAMPLES;
    localparam int AW  = $clog2(CELLS);
    localparam int PW  = NS*CELLW;                  // one pixel
    localparam int P2W = 2*PW;                      // one cell = the pair {pixel 1, pixel 0}
    localparam int BW  = P2W + EPOCHW;

    wire [AW-1:0] ren_addr  = rmw_rd ? rmw_raddr : (rmw_we ? rmw_waddr : su_addr);
    wire          ren_we    = su_we | rmw_we;
    wire [BW-1:0] ren_wdata = rmw_we ? rmw_wdata : su_wdata;

    wire [BW-1:0] bqa [0:2], bqb [0:2];           // the banks' port A / port B read data (registered in the RAM)
    genvar gb;
    generate for (gb = 0; gb < 3; gb = gb + 1) begin : BANK
        wire [AW-1:0] aa = rbk1[gb] ? ren_addr : fbk1[gb] ? fl_addr : pl_addr;
        wire          wea = rbk1[gb] ? ren_we : pbk1[gb] ? pl_we : 1'b0;
        wire [BW-1:0] da = rbk1[gb] ? ren_wdata : pl_wdata;
        wire [AW-1:0] ab = pk_addr;
        wire          eb = pk_en;                     // the peek reads the render bank, or the preload bank (pk_next)
        if (BBUF_BLOCKS) begin : BLK
            bb_bank #(.W(BW), .AW(AW), .DEPTH(CELLS)) u_bb (.clk, .a_addr(aa), .a_we(wea), .a_wdata(da), .a_rdata(bqa[gb]),
                                                               .b_en(eb), .b_addr(ab), .b_rdata(bqb[gb]));
        end else begin : INF                      // the inferred array (port A read-first)
            (* ram_style="block" *) reg [BW-1:0] m [0:CELLS-1];
            reg [BW-1:0] qa, qb;
            always @(posedge clk) begin if (wea) m[aa] <= da; qa <= m[aa]; end
            always @(posedge clk) if (eb) qb <= m[ab];
            assign bqa[gb] = qa; assign bqb[gb] = qb;
            // synthesis translate_off
            // cross-port collision: port B reads the cell port A writes this cycle (the RAMB36 does not guarantee the
            // read value; the model returns the old cell) — counted for the benches
            integer n_col = 0;
            always @(posedge clk) if (wea && eb && aa == ab) n_col = n_col + 1;
            // synthesis translate_on
        end
    end endgenerate
    assign rd_a  = rbk1[0] ? bqa[0] : rbk1[1] ? bqa[1] : bqa[2];
    assign fl_rd = fbk1[0] ? bqa[0] : fbk1[1] ? bqa[1] : bqa[2];   // the flush's cell: pixel 0 at [0 +: PW], 1 at [PW +: PW]
    assign rd_b  = rbk1[0] ? bqb[0] : rbk1[1] ? bqb[1] : bqb[2];
    assign rd_bn = pbk1[0] ? bqb[0] : pbk1[1] ? bqb[1] : bqb[2];     // the preload bank (the next band's)
endmodule
`default_nettype wire
