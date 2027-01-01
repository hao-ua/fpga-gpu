// lap_stat — link_a_port's view of board B: the words of B's STATUS packets (b_stat; a shorter packet fills the first
// words), "B is alive" (a STATUS packet ended within ALIVE_CYCLES) and the packet count.
// Ports: the lane's word (rx_valid, rx_take, rx_hdr, rx_last, rw) with the parser's state rs and word index ri as
// levels; b_alive, b_stat, c_bstat levels.
`default_nettype none
module lap_stat #(
    parameter int ALIVE_CYCLES = 1_000_000
)(
    input  wire         clk, rst,
    input  wire         rx_valid, rx_take,
    input  wire         rx_hdr, rx_last,
    input  wire [31:0]  rw,
    input  wire [3:0]   rs,
    input  wire [4:0]   ri,
    output reg          b_alive,
    output reg  [fb_pkg::B_LSTAT_WORDS*32-1:0] b_stat,
    output reg  [31:0]  c_bstat
);
    import lap_pkg::*;
    reg  [31:0] alive_t;
    // the STATUS words in a block of their own (timing at 120 MHz: under rx_take their clock enable would carry
    // rx_ready's whole mux — fb_reply's word-count compare of the read-data path included; in R_STAT rx_ready is 1,
    // so the condition is rx_valid alone)
    always @(posedge clk) begin
        if (rst) b_stat <= '0;
        else if (rx_valid && !rx_hdr && rs == R_STAT) b_stat[ri*32 +: 32] <= rw;
    end
    always @(posedge clk) begin
        if (rst) begin
            b_alive <= 1'b0; alive_t <= 0; c_bstat <= 0;
        end else begin
            if (alive_t >= ALIVE_CYCLES) b_alive <= 1'b0; else alive_t <= alive_t + 1;
            if (rx_take && !rx_hdr && rx_last && rs == R_STAT) begin c_bstat <= c_bstat + 1; b_alive <= 1'b1; alive_t <= 0; end
        end
    end
endmodule
`default_nettype wire
