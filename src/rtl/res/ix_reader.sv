// ix_reader — img_xfer's reader: takes a read job when its half is free, issues the row segment's bursts on the memory
// read port (up to 16 in flight) and fills the row buffer half, one row ahead of the writer.
//   pixel path   every landed burst is unpacked (1 / 2 / 4 bytes a pixel), the source colour key is compared, and the
//                pixels go to the half one a cycle as {key, raw};
//   burst path   (bm) every landed burst goes into the half's next lane row as it is.
//   run, bm, rbl, rf, key_en, klo, khi   the running command (levels from ix_cmd)
//   rj_v / rj_d / rj_pop   the read jobs (ix_seq's FIFO): {half, start byte address, pixels}
//   r_en / r_addr / r_rdy, r_valid / rd_data   the memory arbiter's read port
//   rb_we / rb_wa / rb_wd, bb_we / bb_wa / bb_wd   the row buffer's pixel and burst write ports (registered here)
//   half_full   level per half: its row is complete in the buffer; set a cycle after the row's last write
//   so0, so1    per half: the offset of the row's first source byte in its first burst (burst path), with half_full
//   rel_v / rel_half   strobe + data from the writer: the half is free again
//   rd_act      level: a job is issuing and / or unpacking
`default_nettype none
module ix_reader #(
    parameter int RB_LOG2 = 12                    // row buffer half: 2**RB_LOG2 pixels
)(
    input  wire         clk, rst,
    input  wire         run, bm,
    input  wire [1:0]   rbl, rf,
    input  wire         key_en,
    input  wire [31:0]  klo, khi,
    input  wire         rj_v,
    input  wire [43:0]  rj_d,
    output wire         rj_pop,
    output wire         r_en,
    output wire [28:0]  r_addr,
    input  wire         r_rdy, r_valid,
    input  wire [255:0] rd_data,
    output reg          rb_we,
    output reg  [RB_LOG2:0] rb_wa,
    output reg  [32:0]  rb_wd,
    output reg          bb_we,
    output reg  [RB_LOG2-3:0] bb_wa,
    output reg  [255:0] bb_wd,
    output reg  [1:0]   half_full,
    output wire [4:0]   so0, so1,
    input  wire         rel_v, rel_half,
    output reg          rd_act                    // a job: issuing and / or unpacking
);
    localparam int   RBA = RB_LOG2 + 1;           // row buffer address bits (half + index)
    localparam int   RBR = RBA - 3;               // lane row address bits: {half, row in the half}
    reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;

    reg         rb_last_q;                        // the row buffer write in flight is a job's last pixel
    // ---------------- reader ----------------
    reg         rd_half;
    reg  [24:0] rd_bi;                            // next burst to issue
    reg  [9:0]  rd_left;                          // bursts still to issue
    reg  [12:0] up_left;                          // pixels still to unpack
    reg  [4:0]  up_p;                             // pixel index inside the head burst
    reg  [12:0] up_idx;                           // buffer index of the next pixel
    reg  [7:0]  infl;                             // bursts issued and not yet taken from the data FIFO
    reg         room, rd_nz;                      // infl < 16, rd_left != 0: REGISTERS, so that r_en is three flags (the
                                                  // arbiter's grant to every other port follows it)
    wire [7:0]  infl_p = infl + 8'd1, infl_m = infl - 8'd1;
    assign r_en   = rd_act && rd_nz && room;
    assign r_addr = {1'b0, rd_bi, 3'b000};
    wire        iss = r_en && r_rdy;
    wire        df_v; wire [255:0] df_d; wire df_pop;
    sfifo #(.W(256), .AW(4), .RAM_STYLE("block")) u_df (.clk(clk), .rst(rst_q), .wen(r_valid), .wdata(rd_data),      // block RAM (172 LUT as LUTRAM; same cycles)
        .full(), .count(), .ren(df_pop), .rdata(df_d), .rvalid(df_v));
    wire [4:0]  ppb_m1 = (rbl == 2'd2) ? 5'd7 : (rbl == 2'd1) ? 5'd15 : 5'd31;
    wire        up_emit = rd_act && !bm && up_left != 0 && df_v;
    // burst path: every landed burst goes into the half's next lane row as it is
    reg  [9:0]  bu_left;                          // bursts still to store
    reg  [RBR-2:0] bu_idx;                        // the next burst's row in the half
    reg         bb_last_q;                        // the burst being written is the job's last
    reg  [4:0]  so_half [0:1];                    // a half's row: its first source byte's offset in its first burst
    assign so0 = so_half[0];
    assign so1 = so_half[1];
    wire        bu_emit = rd_act && bm && bu_left != 0 && df_v;
    assign df_pop = (up_emit && (up_p == ppb_m1 || up_left == 13'd1)) || bu_emit;
    // job start: the half must be free
    wire        rj_take = run && !rd_act && rj_v && !half_full[rj_d[43]];
    assign rj_pop = rj_take;
    wire [29:0] rj_s  = rj_d[42:13];
    wire [12:0] rj_n  = rj_d[12:0];
    wire [29:0] rj_e1 = rj_s + ({17'h0, rj_n} << rbl) - 30'd1;
    wire [9:0]  rj_nb = 10'(rj_e1[29:5] - rj_s[29:5]) + 10'd1;      // the job's bursts
    // unpack stage K0 (pixel extracted) and K1 (key compared, written)
    reg         k0_v, k0_last, k0_half;
    reg  [31:0] k0_raw;
    reg  [RB_LOG2-1:0] k0_idx;
    function automatic bit in_rng(input [7:0] v, input [7:0] lo, input [7:0] hi);
        in_rng = (v >= lo) && (v <= hi);
    endfunction
    wire        k0_key = key_en && (
                    (rf == 2'd0) ? (in_rng(k0_raw[31:24], klo[31:24], khi[31:24]) && in_rng(k0_raw[23:16], klo[23:16], khi[23:16]) &&
                                    in_rng(k0_raw[15:8], klo[15:8], khi[15:8])) :
                    (rf == 2'd1) ? (in_rng({3'b0, k0_raw[15:11]}, {3'b0, klo[15:11]}, {3'b0, khi[15:11]}) &&
                                    in_rng({2'b0, k0_raw[10:5]}, {2'b0, klo[10:5]}, {2'b0, khi[10:5]}) &&
                                    in_rng({3'b0, k0_raw[4:0]}, {3'b0, klo[4:0]}, {3'b0, khi[4:0]})) :
                                   in_rng(k0_raw[7:0], klo[7:0], khi[7:0]));
    always @(posedge clk) begin
        rb_we <= 1'b0; k0_v <= 1'b0; bb_we <= 1'b0; bb_last_q <= 1'b0;
        if (rst_q || !run) begin
            rd_act <= 1'b0; infl <= 0; room <= 1'b1; half_full <= 2'b00;
        end else begin
            if (iss) begin rd_bi <= rd_bi + 25'd1; rd_left <= rd_left - 10'd1; rd_nz <= (rd_left != 10'd1); end
            // the count one up and one down stand ready with their flags: the grant and the pop only select
            if (iss && !df_pop) begin infl <= infl_p; room <= (infl_p < 8'd16); end
            else if (df_pop && !iss) begin infl <= infl_m; room <= (infl_m < 8'd16); end
            if (rj_take) begin
                rd_act <= 1'b1; rd_half <= rj_d[43]; rd_bi <= rj_s[29:5];
                rd_left <= rj_nb; rd_nz <= (rj_nb != 10'd0);
                up_left <= rj_n; up_idx <= 13'd0;
                up_p <= (rbl == 2'd2) ? {2'b00, rj_s[4:2]} : (rbl == 2'd1) ? {1'b0, rj_s[4:1]} : rj_s[4:0];
                bu_left <= rj_nb; bu_idx <= '0; so_half[rj_d[43]] <= rj_s[4:0];
            end
            if (bu_emit) begin
                bb_we <= 1'b1; bb_wa <= {rd_half, bu_idx}; bb_wd <= df_d; bb_last_q <= (bu_left == 10'd1);
                bu_idx <= bu_idx + 1'b1; bu_left <= bu_left - 10'd1;
                if (bu_left == 10'd1) rd_act <= 1'b0;
            end
            if (bb_we && bb_last_q) half_full[bb_wa[RBR-1]] <= 1'b1;
            if (up_emit) begin
                k0_v <= 1'b1; k0_half <= rd_half; k0_idx <= up_idx[RB_LOG2-1:0]; k0_last <= (up_left == 13'd1);
                case (rbl)
                    2'd2:    k0_raw <= df_d[up_p[2:0] * 32 +: 32];
                    2'd1:    k0_raw <= {16'h0, df_d[up_p[3:0] * 16 +: 16]};
                    default: k0_raw <= {24'h0, df_d[up_p * 8 +: 8]};
                endcase
                up_left <= up_left - 13'd1; up_idx <= up_idx + 13'd1;
                up_p <= (up_p == ppb_m1) ? 5'd0 : up_p + 5'd1;
                if (up_left == 13'd1) rd_act <= 1'b0;                // the issue side is done by then
            end
            if (k0_v) begin
                rb_we <= 1'b1; rb_wa <= {k0_half, k0_idx}; rb_wd <= {k0_key, k0_raw};
            end
            // the half is complete once its last pixel is written (rb write lands the cycle after)
            if (rb_we && rb_last_q) half_full[rb_wa[RBA-1]] <= 1'b1;
            if (rel_v) half_full[rel_half] <= 1'b0;
        end
    end
    always @(posedge clk) rb_last_q <= k0_v && k0_last;
endmodule
`default_nettype wire
