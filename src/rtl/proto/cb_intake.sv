// cb_intake — board B command processor: the command in hand. Holds the header (type, body length, sub-message
// index, sequence number), the body's first words as fields f[0..8] and the registered field checks S_EXEC decides on.
// Ports:
//   the command stream's word (c_valid, c_data, c_last; c_old, sync_wipe: the head word is older than a wiping SYNC)
//   from the sequencer, strobes in the cycle it takes a word: w0_take (the head word), w1_take (the sequence number),
//     f_take (a field), dr_last (the last word while draining); f_clr (the fields cleared at the command's end);
//     in_cmd (level: a command is in hand)
//   d_take, h_take: the payload streamer / the DRAW_STATE builder takes a word this cycle
//   levels out: the header, the fields (f_v, field i at [32 i +: 32]), got_last (the command's last word has been
//     taken), cm_old, f_more (a field is still to come), f_end (the word in hand is the last field), nf_z (no fields),
//     the checks xc_* (valid from the cycle after the last field)
`default_nettype none
module cb_intake
    import fb_pkg::*;
    import cb_pkg::*;
#(
    parameter bit    SIM_MODE4 = 1'b0,
    parameter [31:0] HEAP_LO   = 32'h1000_0000,
    parameter [31:0] HEAP_HI   = 32'h4000_0000
)(
    input  wire         clk, rst,
    input  wire         c_valid,
    input  wire [31:0]  c_data,
    input  wire         c_last, c_old,
    input  wire         sync_wipe,
    input  wire         w0_take, w1_take, f_take, dr_last, f_clr, in_cmd,
    input  wire         d_take, h_take,
    output reg  [7:0]   mtype,
    output reg  [15:0]  blen,
    output reg  [7:0]   msub,
    output reg  [31:0]  mseq,
    output wire [287:0] f_v,
    output reg          got_last,
    output reg          cm_old,
    output wire         f_more, f_end, nf_z,
    output reg          xc_len_bad,                 // fewer fields than the type needs / a short blen
    output reg          xc_sm_bad, xc_hp_bad, xc_dsl_bad, xc_dsr_bad, xc_brd_bad, xc_mt_bad, xc_rd0,
    output reg          xc_pal_rng, xc_pal_len, xc_cs_len, xc_cs_rng, xc_cur_bad
);
    reg rst_q = 1'b1;                               // the part's own reset register
    always @(posedge clk) rst_q <= rst;

    reg  [31:0] f [0:8];
    reg  [3:0]  fi, nf;
    wire [3:0]  nf_now = (mtype == T_CURSOR && fi == 4'd0) ? cur_nf(c_data[7:0]) : nf;
    assign f_more = fi < nf_now;
    assign f_end  = (fi + 4'd1 == nf_now);
    assign nf_z   = (nf == 0);
    genvar gi;
    generate for (gi = 0; gi < 9; gi = gi + 1) begin : FV
        assign f_v[32*gi +: 32] = f[gi];
    end endgenerate

    always @(posedge clk) begin
        if (rst_q) begin
            got_last <= 1'b0;
            for (int i = 0; i < 9; i++) f[i] <= 0;
            cm_old <= 1'b0;
        end else begin
            if (sync_wipe && in_cmd) cm_old <= 1'b1;            // a wipe in the middle of a command: it is older (the head word sets it below)
            // payload words and DRAW_STATE's held words: the command's last word taken
            if ((d_take || h_take) && c_last) got_last <= 1'b1;
            if (w0_take) begin
                cm_old <= c_old || sync_wipe;
                mtype <= c_data[23:16]; blen <= c_data[15:0]; msub <= c_data[31:24]; got_last <= c_last; mseq <= 0;
                fi <= 0;                                        // (the fields were cleared when the last command ended)
                nf <= nfields(c_data[23:16]);
            end
            if (w1_take) begin
                mseq <= c_data; got_last <= c_last;
            end
            if (f_take) begin
                f[fi] <= c_data; fi <= fi + 4'd1; got_last <= c_last; nf <= nf_now;
            end
            if (dr_last) got_last <= 1'b1;
            // the fields cleared at the command's end, not at the next first word (timing at 120 MHz: keeps the command
            // buffer's block RAM -> c_first off the clear of 288 field flops)
            if (f_clr) for (int i = 0; i < 9; i++) f[i] <= 0;
        end
    end

    // S_EXEC's field checks REGISTERED (timing at 120 MHz: the fields -> the 32 / 33-bit compares and sums -> the type case
    // -> the event / request registers is 15 levels in one cycle). The sequencer's S_EXEC0, one cycle between the last
    // field's write and S_EXEC, lets them settle: the fields, blen, fi and nf stand from then on, so every value below
    // is that of the command in hand throughout S_EXEC.
    always @(posedge clk) begin
        xc_len_bad <= (fi < nf) || (blen < {10'h0, nf, 2'b00});
        xc_sm_bad  <= f[0] > (SIM_MODE4 ? 32'd6 : 32'd4);
        xc_hp_bad  <= f[1][4:0] != 0 || f[1] < HEAP_LO || f[2] == 0 || {1'b0, f[1]} + {1'b0, f[2]} > {1'b0, HEAP_HI};
        xc_dsl_bad <= blen < 16'd96 || blen[3:0] != 4'd0 || blen > 16'd96 + 16'd1024;
        xc_dsr_bad <= f[0][31:13] != 19'h0;
        xc_brd_bad <= f[0][7:0] != 8'd1;
        xc_mt_bad  <= f[1][4:0] != 0 || f[2][4:0] != 0;
        xc_rd0     <= f[2] == 0;
        xc_pal_rng <= f[0][31:16] == 16'd0 || {16'h0, f[0][15:0]} + {16'h0, f[0][31:16]} > 32'd256;
        xc_pal_len <= blen != 16'd4 + {f[0][29:16], 2'b00};
        xc_cs_len  <= blen < 16'd8 || blen[1:0] != 2'b00;
        xc_cs_rng  <= {16'h0, f[1][15:0]} + {18'h0, (blen - 16'd8) >> 2} > 32'd4096;
        xc_cur_bad <= f[0][15:8] > 8'd2 || f[1][7:0] > 8'd63 || f[1][15:8] > 8'd63;
    end
endmodule
`default_nettype wire
