// lbp_cbuf — link_b_port's command buffer: CMD_BUF_WORDS words {first, last, word} in block RAM between the lane and
// the command processor. Board A sends a CMD packet only when it fits (credit), so the buffer's full flag is a safety
// net. The words in the buffer at a SYNC that empties the render buffer are older than it (a SYNC beat writes no CMD
// word): c_old marks them at the head until they have left.
// Ports:
//   w_take + cb_wd       strobe + data: write; cb_full level (registered in the FIFO)
//   c_valid / c_data / c_first / c_last / c_ready   the word stream to the command processor (valid / ready, first word
//                        falls through); c_take = a word leaves in this cycle
//   rs_sync              strobe: the SYNC that makes the buffered words old
//   c_old                level
`default_nettype none
module lbp_cbuf (
    input  wire         clk, rst,
    input  wire         w_take,
    input  wire [33:0]  cb_wd,
    output wire         cb_full,
    output wire         c_valid,
    output wire [31:0]  c_data,
    output wire         c_first, c_last,
    input  wire         c_ready,
    output wire         c_take,
    input  wire         rs_sync,
    output wire         c_old
);
    wire        cb_v; wire [33:0] cb_d; wire [13:0] cb_cnt;
    sfifo #(.W(34), .AW(12), .RAM_STYLE("block"), .OREG(1'b1)) u_cb (.clk(clk), .rst(rst), .wen(w_take),   // OREG: else the block RAM's latch feeds fb_cmd_b's decode directly (timing at 120 MHz)
        .wdata(cb_wd), .full(cb_full), .count(cb_cnt),
        .ren(c_valid && c_ready), .rdata(cb_d), .rvalid(cb_v));
    assign c_valid = cb_v;
    assign c_data  = cb_d[31:0];
    assign c_first = cb_d[33];
    assign c_last  = cb_d[32];
    assign c_take = c_valid && c_ready;
    // the words in the command buffer at a wiping SYNC are older than it (a SYNC beat writes no CMD word)
    reg  [13:0] ps_left;
    assign      c_old = (ps_left != 14'd0);
    always @(posedge clk) begin
        if (rst) ps_left <= 14'd0;
        else if (rs_sync) ps_left <= cb_cnt - 14'(c_take);
        else if (c_take && ps_left != 14'd0) ps_left <= ps_left - 14'd1;
    end
endmodule
`default_nettype wire
