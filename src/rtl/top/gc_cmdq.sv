// gc_cmdq — the one-chip core's command queue: the dispatcher's commands for the pixel side, 2**AW words
// {first, last, word} in block RAM in front of the command processor.
// A command enters whole: its first word is taken only when the queue has room for all f_len words, so a command
// that has begun is never held up by the queue, and the wipe (which waits for at_bound) is never kept waiting by a
// full queue.
// The wipe makes every word in the queue old: c_old marks them at the head until they have left. A word written in
// the wipe's cycle is not old (at_bound: it starts a command).
// Ports:
//   f_valid / f_data / f_len / f_last / f_ready   the dispatcher's word stream (valid / ready; f_len = the command's
//                        words, on every word; f_last on the last)
//   at_bound             level: no command is partly written
//   c_valid / c_data / c_first / c_last / c_ready   the word stream to the command processor (first word falls through)
//   wipe                 strobe: the words in the queue become old
//   c_old                level: the head word is old
//   c_in, c_out          words written / taken (levels)
//   c_cmds, c_wait       commands taken; cycles a word waited to be written (levels)
`default_nettype none
module gc_cmdq #(
    parameter int AW = 12
)(
    input  wire         clk, rst,
    input  wire         f_valid,
    input  wire [31:0]  f_data,
    input  wire [15:0]  f_len,
    input  wire         f_last,
    output wire         f_ready,
    output wire         at_bound,
    output wire         c_valid,
    output wire [31:0]  c_data,
    output wire         c_first, c_last,
    input  wire         c_ready,
    input  wire         wipe,
    output wire         c_old,
    output reg  [31:0]  c_in, c_out, c_cmds, c_wait
);
    localparam int CAP = 1 << AW;
    wire        full, qv; wire [33:0] qd; wire [AW+1:0] cnt;
    reg         first_pend;                         // the next word written starts a command
    reg  [AW:0] room;                               // words free of CAP, one cycle old (the FIFO holds two more)
    wire        fits   = (f_len <= 16'(room));
    assign      f_ready  = !full && (!first_pend || fits);
    assign      at_bound = first_pend;
    wire        w_take = f_valid && f_ready;
    wire        c_take = c_valid && c_ready;
    sfifo #(.W(34), .AW(AW), .RAM_STYLE("block"), .OREG(1'b1)) u_q (.clk(clk), .rst(rst), .wen(w_take),
        .wdata({first_pend, f_last, f_data}), .full(full), .count(cnt),
        .ren(c_take), .rdata(qd), .rvalid(qv));
    assign c_valid = qv;
    assign c_data  = qd[31:0];
    assign c_first = qd[33];
    assign c_last  = qd[32];

    reg  [AW+1:0] ps_left;                          // old words still in the queue
    reg           wait_q;                           // a word was refused the cycle before
    assign      c_old = (ps_left != '0);
    always @(posedge clk) begin
        if (rst) begin
            wait_q <= 1'b0; first_pend <= 1'b1; room <= (AW+1)'(CAP); ps_left <= '0; c_in <= 0; c_out <= 0; c_cmds <= 0; c_wait <= 0;
        end else begin
            if (w_take) begin first_pend <= f_last; c_in <= c_in + 1; end
            if (c_take) begin c_out <= c_out + 1; if (c_first) c_cmds <= c_cmds + 1; end
            wait_q <= f_valid && !f_ready;
            if (wait_q) c_wait <= c_wait + 1;
            room <= (cnt >= (AW+2)'(CAP)) ? '0 : (AW+1)'((AW+2)'(CAP) - cnt);
            if (wipe) ps_left <= cnt - (AW+2)'(c_take);
            else if (c_take && ps_left != '0) ps_left <= ps_left - 1'b1;
        end
    end
    // synthesis translate_off
    always @(posedge clk) if (!rst && f_valid && first_pend && f_len > 16'(CAP))
        $fatal(1, "gc_cmdq: a command of %0d words can never enter", f_len);
    // synthesis translate_on
endmodule
`default_nettype wire
