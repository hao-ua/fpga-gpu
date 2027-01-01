// lbp_acct — link_b_port's credit accounting in board A's origin: CMD words written into the command buffer (rcvd)
// and taken by the command processor (consumed), render beats written into the render buffer (rs_rcvd) and taken by
// b_render (rs_consumed). A SYNC re-bases them on A's counts: rcvd := A's words sent (every CMD word ahead of the SYNC
// is in the buffer), consumed := that minus the buffer's occupancy; with the render word the render buffer is emptied,
// so every beat A counts as sent counts as taken.
// The take strobes arrive late in the cycle (c_take ends the command processor's ready chain), so the counters' sums
// are formed from registers for both values of the strobe and the strobe only selects (no carry chain behind it).
// Ports:
//   sync_now + rx_cnt2 + rx_data   strobe + data: the SYNC's count beat {render beats sent, words sent}
//   w_take, c_take       strobes: a CMD word enters / leaves the command buffer
//   rs_take, rs_pop, rs_pop2   strobes: a beat enters the render buffer; the head beat leaves; the one after it too
//   consumed, rs_consumed   levels
`default_nettype none
module lbp_acct (
    input  wire         clk, rst,
    input  wire         sync_now,
    input  wire         rx_cnt2,
    input  wire [63:0]  rx_data,
    input  wire         w_take, c_take,
    input  wire         rs_take, rs_pop, rs_pop2,
    output reg  [31:0]  consumed,               // CMD words taken by the command processor (credit, A's origin)
    output reg  [31:0]  rs_consumed             // render beats taken by b_render (render credit, A's origin)
);
    reg  [31:0] rcvd;                           // CMD words written into the buffer (same origin as consumed)
    reg  [31:0] rs_rcvd;                        // render beats written into the buffer (same origin as rs_consumed)
    // both values of each sum, from registers
    wire [31:0] c_p1  = consumed + 32'd1;
    wire [31:0] c_sy  = rx_data[31:0] - rcvd + consumed;        // a SYNC's re-base without a take in its cycle
    wire [31:0] c_sy1 = rx_data[31:0] - rcvd + consumed + 32'd1;
    wire [31:0] r_p1  = rs_consumed + 32'd1, r_p2 = rs_consumed + 32'd2;
    always @(posedge clk) begin
        if (rst) begin
            consumed <= 0; rcvd <= 0;
            rs_rcvd <= 0; rs_consumed <= 0;
        end else begin
            // a SYNC beat writes no CMD word, so rcvd counts every word ahead of it
            if (sync_now) begin
                rcvd <= rx_data[31:0];
                consumed <= c_take ? c_sy1 : c_sy;
            end else begin
                if (w_take) rcvd <= rcvd + 1;
                if (c_take) consumed <= c_p1;
            end
            // the same for the render stream when the SYNC has its third word — and the buffer is emptied, so every beat
            // A counts as sent counts as taken
            if (sync_now && rx_cnt2) begin
                rs_rcvd <= rx_data[63:32];
                rs_consumed <= rx_data[63:32];
            end else begin
                if (rs_take) rs_rcvd <= rs_rcvd + 1;
                if (rs_pop) rs_consumed <= rs_pop2 ? r_p2 : r_p1;
            end
        end
    end
endmodule
`default_nettype wire
