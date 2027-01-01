// ix_wjob — img_xfer's write-job walker: takes a write job once its half is complete in the row buffer and walks it.
//   pixel path  stage A: per destination pixel the buffer index (COPY: horizontal DDA, mirror; a wrapped tile: the
//               column modulo the tile; FILL / READ: first index + i) and the pixel read; stage B: the pixel's
//               destination byte address and its last flag, beside the buffer's read;
//   burst path  (bm) per row its geometry (the destination bursts, the shift between the source's and destination's
//               alignment, the first and last byte), then one lane-row read a cycle: nout destination bursts come from
//               nout + 1 reads; stage P1: what the burst shifter needs beside each read.
// Output burst j holds destination bytes 32 j + b - d0 of the row; source byte offset so (in its first burst) against
// d0: delta = so - d0, sh = delta mod 32, output j = ({src[base + 1], src[base]} >> 8 sh), base = j - (delta < 0).
// Read r (r = 0 .. nout) is source burst r - (delta < 0) (none for r = 0 when delta < 0: zeros); output j follows read
// j + 1 with the read before it as `prev`.
//   run, bm, op ..   the running command (levels from ix_cmd)
//   wj_v / wj_d / wj_pop   the write jobs (ix_seq's FIFO): [59] last, [58] no half (plain FILL), [57] keep the half,
//               [56] half, [55:26] row address, [25:13] first buffer index, [12:0] pixels
//   half_full, so0 / so1   levels from the reader: the half's row is in the buffer, its first source byte's offset
//   go          level from stage F: the stages advance
//   rb_re / rb_ra, bb_re / bb_ra   the row buffer's pixel and burst read ports
//   rel_v / rel_half   strobe + data to the reader: the half is free again
//   b_v / b_addr / b_last   the pixel beside the buffer's read (valid + data, advances with go)
//   p1_v ..     the lane-row read in flight: no read (zeros), an output burst follows, the command's last, the shift,
//               the output burst's byte enables and its burst address
//   bw_rend / bw_npix   strobe + data: a burst-path row's last read, its pixels
//   wj_idle     level: no job and nothing in stage B or P1
`default_nettype none
module ix_wjob import ix_pkg::*; #(
    parameter int RB_LOG2 = 12                    // row buffer half: 2**RB_LOG2 pixels
)(
    input  wire         clk, rst,
    input  wire         run, bm,
    input  wire [1:0]   op, dbl,
    input  wire         wrap, mx,
    input  wire [12:0]  px, hu0, hq, dw, sw,
    input  wire [13:0]  ha0, hr2,
    input  wire         wj_v,
    input  wire [59:0]  wj_d,
    output wire         wj_pop,
    input  wire [1:0]   half_full,
    input  wire [4:0]   so0, so1,
    input  wire         go,
    output wire         rb_re,
    output wire [RB_LOG2:0] rb_ra,
    output wire         bb_re,
    output wire [RB_LOG2-3:0] bb_ra,
    output reg          rel_v, rel_half,          // the writer releases a half
    output reg          b_v, b_last,
    output reg  [29:0]  b_addr,
    output reg          p1_v, p1_null, p1_out, p1_lrow,
    output reg  [4:0]   p1_sh,
    output reg  [31:0]  p1_be,
    output reg  [24:0]  p1_bi,
    output wire         bw_rend,                  // the row's last read
    output reg  [12:0]  bw_npix,
    output wire         wj_idle
);
    localparam int   RBA = RB_LOG2 + 1;           // row buffer address bits (half + index)
    localparam int   RBR = RBA - 3;               // lane row address bits: {half, row in the half}
    reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;

    wire [4:0]  so_half [0:1];                    // a half's row: its first source byte's offset in its first burst
    assign so_half[0] = so0;
    assign so_half[1] = so1;
    reg         wj_hold;                          // one cycle after a write job ends
    // ---------------- writer: stage A (index / address), B (buffer read) ----------------
    reg         wr_act, wr_half, wr_keep, wr_noh, wr_last;
    reg  [29:0] wr_addr;
    reg  [12:0] wr_i, wr_cnt, wr_start, wr_u;
    reg  [13:0] wr_acc;
    wire [14:0] hsum = {1'b0, wr_acc} + {1'b0, hr2};
    wire        hcar = hsum >= {1'b0, dw, 1'b0};
    // write job fields: [59] last, [58] no half (plain FILL), [57] keep the half, [56] half, [55:26] row address,
    // [25:13] first buffer index, [12:0] pixels
    reg         bw_act;                           // burst path: a row's lane reads being issued
    wire        wj_take = run && !wr_act && !bw_act && wj_v && (wj_d[58] || half_full[wj_d[56]]) && !wj_hold;
    assign wj_pop = wj_take;
    // ---------------- burst writer (burst path): per row, nout destination bursts from nout + 1 lane reads ----------------
    reg         bw_half, bw_keep, bw_lrow;        // the row's half, keep the half, the command's last row
    reg  [24:0] bw_bi;                            // the destination burst of output 0
    reg  [9:0]  bw_n, bw_r;                       // output bursts, the next read
    reg         bw_neg;                           // delta < 0
    reg  [4:0]  bw_sh, bw_d0, bw_d1;              // the shift (bytes), output 0's first byte, the last output's last byte
    wire        bw_null  = bw_neg && (bw_r == 10'd0);
    wire        bw_issue = bw_act && go;
    assign      bw_rend  = bw_issue && (bw_r == bw_n);                     // the row's last read
    wire [9:0]  bw_ri    = bw_r - {9'h0, bw_neg};
    assign bb_re = bw_issue && !bw_null;
    assign bb_ra = {bw_half, bw_ri[RBR-2:0]};
    wire [31:0]  bw_be0 = (bw_r == 10'd1) ? (32'hFFFF_FFFF << bw_d0) : 32'hFFFF_FFFF;   // output bw_r - 1's byte enables
    wire [31:0]  bw_be  = (bw_r == bw_n) ? (bw_be0 & (32'hFFFF_FFFF >> (5'd31 - bw_d1))) : bw_be0;
    wire        a_v   = wr_act;
    wire [12:0] a_idx = (op == OP_COPY) ? (mx ? (sw - 13'd1 - wr_u) : wr_u) : (wr_start + wr_i);
    wire        a_end = (wr_i == wr_cnt - 13'd1);
    assign rb_re = go && a_v;
    assign rb_ra = {wr_half, a_idx[RB_LOG2-1:0]};
    assign wj_idle = !wr_act && !b_v && !bw_act && !p1_v;
    always @(posedge clk) begin
        rel_v <= 1'b0; wj_hold <= 1'b0;
        if (rst_q || !run) begin
            wr_act <= 1'b0; b_v <= 1'b0;
            bw_act <= 1'b0; p1_v <= 1'b0;
        end else begin
            if (wj_take && !bm) begin
                wr_act <= 1'b1; wr_last <= wj_d[59]; wr_noh <= wj_d[58]; wr_keep <= wj_d[57]; wr_half <= wj_d[56];
                wr_addr <= wj_d[55:26]; wr_start <= wj_d[25:13]; wr_cnt <= wj_d[12:0];
                wr_i <= 13'd0; wr_u <= wrap ? px : hu0; wr_acc <= ha0;
            end
            // ---- burst path: a row's geometry, then nout + 1 lane reads ----
            if (wj_take && bm) begin : BWT
                reg [15:0] e; reg [4:0] so;
                so = so_half[wj_d[56]];
                e = {11'h0, wj_d[30:26]} + ({3'h0, wj_d[12:0]} << dbl) - 16'd1;      // the row's last byte from burst 0
                bw_act <= 1'b1; bw_lrow <= wj_d[59]; bw_keep <= wj_d[57]; bw_half <= wj_d[56];
                bw_bi <= wj_d[55:31]; bw_d0 <= wj_d[30:26]; bw_d1 <= e[4:0]; bw_n <= 10'(e >> 5) + 10'd1;
                bw_neg <= so < wj_d[30:26]; bw_sh <= so - wj_d[30:26]; bw_r <= 10'd0; bw_npix <= wj_d[12:0];
            end
            if (bw_issue) begin
                bw_r <= bw_r + 10'd1;
                if (bw_rend) begin
                    bw_act <= 1'b0; wj_hold <= 1'b1;
                    if (!bw_keep) begin rel_v <= 1'b1; rel_half <= bw_half; end
                end
            end
            p1_v <= bw_issue; p1_null <= bw_null; p1_out <= bw_r != 10'd0; p1_lrow <= bw_lrow && bw_rend;
            p1_sh <= bw_sh; p1_be <= bw_be; p1_bi <= bw_bi + 25'(bw_r) - 25'd1;
            if (go) begin
                // A -> B
                b_v <= a_v; b_addr <= wr_addr + ({17'h0, wr_i} << dbl); b_last <= a_v && a_end && wr_last;
                if (a_v) begin
                    wr_i <= wr_i + 13'd1;
                    wr_u <= wrap ? ((wr_u == sw - 13'd1) ? 13'd0 : wr_u + 13'd1) : wr_u + hq + {12'h0, hcar};
                    wr_acc <= hcar ? 14'(hsum - {1'b0, dw, 1'b0}) : hsum[13:0];
                    if (a_end) begin
                        wr_act <= 1'b0; wj_hold <= 1'b1;
                        if (!wr_keep && !wr_noh) begin rel_v <= 1'b1; rel_half <= wr_half; end
                    end
                end
            end
        end
    end
endmodule
`default_nettype wire
