// lc_retrain — retrain monitor (user clock). Asks the receiver to train again when the deframer cannot hold lock:
// lock lost by an error and not regained within RELOCK_WORDS received words (RELOCK_CYCLES is the backstop for a
// lane that delivers nothing), or RETRAIN_DROPS error-induced lock losses within RETRAIN_WINDOW cycles. The idle
// timeout alone never asks for a retrain.
`default_nettype none
module lc_retrain #(
    parameter int RELOCK_CYCLES  = 100_000,
    parameter int RELOCK_WORDS   = 4096,
    parameter int RETRAIN_WINDOW = 100_000_000,
    parameter int RETRAIN_DROPS  = 4
)(
    input  wire clk, rst,
    input  wire trained_i,
    input  wire err_drop,           // the deframer lost lock by an error
    input  wire lock_i,
    input  wire rx_pop,             // a word popped from the RX FIFO
    output wire retrain
);
    reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;

    reg        relock_arm = 0, retrain_r = 0;
    reg [31:0] relock_t = 0, relock_w = 0, win_t = 0;
    reg [7:0]  drops_w = 0;
    always @(posedge clk) begin
        retrain_r <= 0;
        if (rst_q || !trained_i) begin
            relock_arm <= 0; relock_t <= 0; win_t <= 0; drops_w <= 0;
        end else begin
            if (err_drop) begin
                relock_arm <= 1; relock_t <= 0; relock_w <= 0;
                if (drops_w != 8'hFF) drops_w <= drops_w + 1;
            end else if (relock_arm) begin
                if (lock_i) relock_arm <= 0;
                else if (relock_w == RELOCK_WORDS || relock_t == RELOCK_CYCLES) begin retrain_r <= 1; relock_arm <= 0; end
                else begin relock_t <= relock_t + 1; if (rx_pop) relock_w <= relock_w + 1; end
            end
            if (win_t == RETRAIN_WINDOW) begin win_t <= 0; drops_w <= 0; end
            else win_t <= win_t + 1;
            if (drops_w >= RETRAIN_DROPS) begin retrain_r <= 1; drops_w <= 0; end
        end
    end
    assign retrain = retrain_r;
endmodule
`default_nettype wire
