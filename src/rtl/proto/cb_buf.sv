// cb_buf — board B command processor: B buffers (fragment programs). Drives the buffer table's write port (CREATE_BUFFER,
// DESTROY) and read index, and keeps a WRITE / READ_BUFFER's looked-up entry with its range checks.
// Ports:
//   from the sequencer, strobes: bt_new (an accepted CREATE_BUFFER), bt_del (DESTROY of a buffer), bt_rd (look the
//     command's buffer up), buf1 (the write length), buf2 (the table's entry is out: keep it)
//   ds_bt_ld + ds_bt_idx: the DRAW_STATE builder's look-up (strobe + data)
//   levels: the body length and the fields f0, f1, f2 (intake)
//   the table: write port (bt_we pulse + data), read index; its entry (bt_rv, bt_rb, bt_rs: two cycles after the index)
//   out (levels): bq_v / bq_b (the kept entry: valid, base), bl8 (the write's byte count), wb_rng / rb_rng (the
//     write / the read leaves the buffer)
// No reset state.
`default_nettype none
module cb_buf (
    input  wire         clk,
    input  wire         bt_new, bt_del, bt_rd, buf1, buf2,
    input  wire         ds_bt_ld,
    input  wire [9:0]   ds_bt_idx,
    input  wire [15:0]  blen,
    input  wire [31:0]  f0, f1, f2,
    output reg          bt_we, bt_wv,
    output reg  [9:0]   bt_widx, bt_ridx,
    output reg  [3:0]   bt_wu,
    output reg  [29:0]  bt_wb, bt_ws,
    input  wire         bt_rv,
    input  wire [29:0]  bt_rb, bt_rs,
    output reg          bq_v,
    output reg  [29:0]  bq_b,
    output reg  [15:0]  bl8,
    output wire         wb_rng, rb_rng
);
    // the table read registered, and blen - 8 ahead of the range check (timing: the table's block-RAM output ->
    // adder -> 33-bit compare -> the error event does not fit one cycle)
    reg  [29:0] bq_s;
    assign wb_rng = {1'b0, f1} + {17'h0, bl8} > {3'b000, bq_s};
    assign rb_rng = {1'b0, f1} + {1'b0, f2} > {3'b000, bq_s};

    always @(posedge clk) begin
        bt_we <= 1'b0;
        if (ds_bt_ld) bt_ridx <= ds_bt_idx;
        if (bt_del) begin bt_we <= 1'b1; bt_widx <= f0[9:0]; bt_wv <= 1'b0; end
        if (bt_new) begin
            bt_we <= 1'b1; bt_widx <= f0[9:0]; bt_wv <= 1'b1; bt_wu <= f0[19:16];
            bt_wb <= f1[29:0]; bt_ws <= f2[29:0];
        end
        if (bt_rd) bt_ridx <= f0[9:0];
        if (buf1) bl8 <= blen - 16'd8;                                // table read latency
        if (buf2) begin bq_v <= bt_rv; bq_b <= bt_rb; bq_s <= bt_rs; end   // the read registered
    end
    wire _unused = &{1'b0, f0[31:20], f0[15:10]};
endmodule
`default_nettype wire
