// gc_wipe — the one-chip core's wipe: what the render monitor's re-sync does when both sides sit in one design. A
// frame the render engine does not finish is given up: the render stream queue is emptied, the commands queued for
// the pixel side become old (a FLUSH among them owns no frame any more) and the render engine leaves its frame.
//   g_resync : strobe from the render monitor;  at_bound : the command queue has no command partly written
//   sync_go  : one cycle, the wipe: the command queue marks its words old, the render stream queue is emptied, the
//              dispatcher and its render monitor give the frame up. It waits for at_bound, so a command is old or
//              new as a whole, for the dispatcher (forwarded before the wipe) and for the command processor alike.
//   rs_abort : one cycle, a register, the cycle after: the render engine ends its frame, the command processor marks
//              the command in hand old
//   c_wipes  : wipes (level)
`default_nettype none
module gc_wipe (
    input  wire         clk, rst,
    input  wire         g_resync,
    input  wire         at_bound,
    output wire         sync_go,
    output reg          rs_abort,
    output reg  [31:0]  c_wipes
);
    reg pend;
    assign sync_go = pend && at_bound;
    initial rs_abort = 1'b0;
    always @(posedge clk) begin
        rs_abort <= sync_go && !rst;
        if (rst) begin pend <= 1'b0; c_wipes <= 0; end
        else if (sync_go) begin pend <= 1'b0; c_wipes <= c_wipes + 1; end
        else if (g_resync) pend <= 1'b1;
    end
endmodule
`default_nettype wire
