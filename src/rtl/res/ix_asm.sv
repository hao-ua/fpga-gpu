// ix_asm — img_xfer's stage F: what the pixel path and the burst path produce becomes 32-byte destination bursts
// (COPY / FILL) or READ output words.
//   COPY / FILL  a pixel's bytes are merged into the burst being assembled (data and byte enables); the burst is pushed
//                when a pixel of another burst arrives or with the command's last pixel; a burst-path burst is pushed
//                as it comes;
//   READ         the transfer bytes are packed little-endian into 32-bit words -> the output FIFO this part keeps.
//   run, op, tbpp   the running command (levels from ix_cmd)
//   e_v / e_addr / e_last / e_val / e_be   the pixel in stage E (from ix_pix), taken when go
//   p2_v / p2_bi / p2_be / bw_out   a burst-path burst (strobe + data from ix_bshift)
//   bw_rend / bw_npix   strobe + data from ix_wjob: a burst-path row's pixels, for the pixel counter
//   bf_wen / bf_wd   push port of the burst FIFO (ix_wport): {burst address, byte mask (1 = keep), data}
//   bf_cnt       level: the burst FIFO's fill
//   go           level to the stages before: they advance (room in both FIFOs, no leftover being flushed)
//   o_valid / o_data / o_ready   the READ words
//   asm_idle     level: nothing assembled, pending or on its way into a FIFO, the output FIFO empty
`default_nettype none
module ix_asm import ix_pkg::*; (
    input  wire         clk, rst,
    input  wire         run,
    input  wire [1:0]   op,
    input  wire [2:0]   tbpp,
    input  wire         e_v, e_last,
    input  wire [29:0]  e_addr,
    input  wire [31:0]  e_val,
    input  wire [3:0]   e_be,
    input  wire         p2_v,
    input  wire [24:0]  p2_bi,
    input  wire [31:0]  p2_be,
    input  wire [255:0] bw_out,
    input  wire         bw_rend,
    input  wire [12:0]  bw_npix,
    output reg          bf_wen,
    output reg  [312:0] bf_wd,
    input  wire [5:0]   bf_cnt,
    output wire         go,
    output reg  [31:0]  c_pixels,
    output wire         o_valid,
    output wire [31:0]  o_data,
    input  wire         o_ready,
    output wire         asm_idle
);
    reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;

    // ---------------- stage F: burst assembly (COPY / FILL) ----------------
    reg  [255:0] bur_d = '0;
    reg  [31:0]  bur_be;
    reg  [24:0]  bur_i;
    reg          bur_have, fin_pend;
    wire [24:0]  e_bi  = e_addr[29:5];
    wire [4:0]   e_o   = e_addr[4:0];
    wire [31:0]  e_be32 = {28'h0, e_be} << e_o;
    reg  [255:0] e_bm;                            // byte mask of the pixel as bits
    integer      bq;
    always @(*) for (bq = 0; bq < 32; bq = bq + 1) e_bm[bq*8 +: 8] = {8{e_be32[bq]}};
    wire [255:0] e_dv  = {224'h0, e_val} << {e_o, 3'b000};
    wire         e_new = bur_have && e_bi != bur_i;
    wire [255:0] m_d   = (bur_d & ~e_bm) | (e_dv & e_bm);
    wire [31:0]  m_be  = bur_be | e_be32;
    // the FIFO's write register takes, every cycle (bf_wen says when it counts): the burst path's burst, else the burst
    // being assembled, with the pixel in it when that one completes it (the last pixel, of the same burst)
    wire         w_mrg = !fin_pend && e_last && !e_new;
    wire [31:0]  w_be  = w_mrg ? e_be32 : 32'h0;
    always @(posedge clk) begin : WD
        integer b;
        for (b = 0; b < 32; b = b + 1)
            bf_wd[b*8 +: 8] <= p2_v ? bw_out[b*8 +: 8] : w_be[b] ? e_dv[b*8 +: 8] : bur_d[b*8 +: 8];
        bf_wd[256 +: 32] <= p2_v ? ~p2_be : ~(bur_be | w_be);
        bf_wd[288 +: 25] <= p2_v ? p2_bi  : w_mrg ? e_bi : bur_i;
    end
    // synthesis translate_off
    always @(posedge clk) if (!rst_q && run && p2_v && (fin_pend || (go && e_v))) $fatal(1, "ix_asm: a burst-path burst beside a pixel");
    // synthesis translate_on

    // ---------------- stage F': byte packer (READ) -> output FIFO ----------------
    reg          of_wen; reg [31:0] of_wd;
    wire [6:0]   of_cnt;
    sfifo #(.W(32), .AW(5), .RAM_STYLE("distributed")) u_of (.clk(clk), .rst(rst_q), .wen(of_wen), .wdata(of_wd),
        .full(), .count(of_cnt), .ren(o_valid && o_ready), .rdata(o_data), .rvalid(o_valid));
    reg  [63:0]  pk_b;
    reg  [3:0]   pk_n;
    wire [3:0]   pk_n2  = pk_n + {1'b0, tbpp};
    wire [63:0]  pk_b2  = pk_b | ({32'h0, e_val} << (8 * pk_n));
    assign go = (bf_cnt < 6'd11) && (of_cnt < 7'd26) && !fin_pend;
    assign asm_idle = !fin_pend && !bur_have && !bf_wen && !of_wen && of_cnt == 0;

    always @(posedge clk) begin
        bf_wen <= 1'b0; of_wen <= 1'b0;
        if (rst_q || !run) begin
            bur_have <= 1'b0; bur_be <= 0; fin_pend <= 1'b0; pk_n <= 0; pk_b <= 0;
            if (rst_q) c_pixels <= 0;
        end else begin
            if (p2_v) bf_wen <= 1'b1;                // a burst-path burst
            if (bw_rend) c_pixels <= c_pixels + {19'h0, bw_npix};
            if (fin_pend) begin                       // a final burst / word left over from the last pixel
                if (op == OP_READ) begin
                    of_wen <= 1'b1; of_wd <= pk_b[31:0]; pk_n <= 0;
                end else if (bur_have) begin
                    if (bur_be != 0) bf_wen <= 1'b1;
                    bur_have <= 1'b0;
                end
                fin_pend <= 1'b0;
            end else if (go && e_v) begin
                c_pixels <= c_pixels + 1;
                if (op == OP_READ) begin
                    if (pk_n2 >= 4'd4) begin
                        of_wen <= 1'b1; of_wd <= pk_b2[31:0];
                        pk_b <= pk_b2 >> 32; pk_n <= pk_n2 - 4'd4;
                        if (e_last && pk_n2 > 4'd4) fin_pend <= 1'b1;
                    end else begin
                        pk_b <= pk_b2; pk_n <= pk_n2;
                        if (e_last) begin of_wen <= 1'b1; of_wd <= pk_b2[31:0]; pk_n <= 0; end
                    end
                end else begin
                    bur_i <= e_bi; bur_d <= m_d;              // (a new burst's other bytes: masked by bur_be)
                    if (e_new) begin
                        if (bur_be != 0) bf_wen <= 1'b1;
                        bur_be <= e_be32; bur_have <= 1'b1;
                        if (e_last) fin_pend <= 1'b1;
                    end else if (e_last) begin
                        if (m_be != 0) bf_wen <= 1'b1;
                        bur_have <= 1'b0; bur_be <= 0;
                    end else begin
                        bur_be <= m_be; bur_have <= 1'b1;
                    end
                end
            end
        end
    end
endmodule
`default_nettype wire
