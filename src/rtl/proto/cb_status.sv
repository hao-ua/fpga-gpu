// cb_status — board B command processor: the event the command in hand ends with (one at a time; the next command
// waits until the event sender has taken it) and the processor's counters.
// Ports:
//   ev_ld (strobe) with the event's code and three argument words: the event is kept, with the command's sequence
//     number and sub-message index (mseq, msub: levels from the intake); ev_clr (strobe): no event pending (a new
//     command's head word, or the sender took the event)
//   cmd_inc / err_inc / img_inc / draw_inc (strobes): a command executes, ends with an error, a CREATE_IMAGE is
//     accepted, a DRAW_STATE is stored
//   ev_pend (level), ev_word (level: the EVENT's five words for the sender), the counters
`default_nettype none
module cb_status (
    input  wire         clk, rst,
    input  wire         ev_ld,
    input  wire [7:0]   ev_code_d,
    input  wire [31:0]  ev_a0_d, ev_a1_d, ev_a2_d,
    input  wire [31:0]  mseq,
    input  wire [7:0]   msub,
    input  wire         ev_clr,
    input  wire         cmd_inc, err_inc, img_inc, draw_inc,
    output reg          ev_pend,
    output wire [159:0] ev_word,
    output reg  [15:0]  c_cmds, c_errs,
    output reg  [31:0]  c_images,
    output reg  [31:0]  c_draws
);
    reg rst_q = 1'b1;                               // the part's own reset register
    always @(posedge clk) rst_q <= rst;

    reg  [7:0]  ev_code; reg [31:0] ev_a0, ev_a1, ev_a2, ev_seq;
    // the command's sub-message index (its place in a host BATCH, 0 otherwise), echoed in the EVENT's code word bits
    // [15:8] so the host can tell the events of one batch apart
    reg  [7:0]  ev_sub;
    assign ev_word = {ev_a2, ev_a1, ev_a0, {16'h0, ev_sub, ev_code}, ev_seq};

    always @(posedge clk) begin
        if (rst_q) begin
            ev_pend <= 1'b0;
            c_cmds <= 0; c_errs <= 0; c_images <= 0; c_draws <= 0;
        end else begin
            if (ev_clr) ev_pend <= 1'b0;
            if (cmd_inc) c_cmds <= c_cmds + 16'd1;
            if (ev_ld) begin
                ev_pend <= 1'b1; ev_code <= ev_code_d; ev_a0 <= ev_a0_d; ev_a1 <= ev_a1_d; ev_a2 <= ev_a2_d;
                ev_seq <= mseq; ev_sub <= msub;
            end
            if (err_inc) c_errs <= c_errs + 16'd1;
            if (img_inc) c_images <= c_images + 1;
            if (draw_inc) c_draws <= c_draws + 1;
        end
    end
endmodule
`default_nettype wire
