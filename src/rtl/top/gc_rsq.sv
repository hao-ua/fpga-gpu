// gc_rsq — the one-chip core's render stream queue: the geometry side's beats on their way to the render engine,
// 2 x 2**AW beats in TWO interleaved banks (even / odd beats by arrival): the head bank's output is the oldest beat,
// the other bank's the one after it, so the render engine sees two beats at once and may take one or both.
// wpar / rpar: the bank the next beat is written to / read from. The geometry side gets ahead by the queue's depth
// while the render engine works on what it has.
// Ports:
//   in_valid / in_data / in_ready   the beats in (valid / ready)
//   clr                  level: empty the queue (resets both banks and the parities; wins over a write and a read, so
//                        a beat offered in the same cycle is dropped)
//   rs_valid / rs_data, rs_valid2 / rs_data2   the head beat and the beat after it (first word falls through);
//                        rs_ready takes the head, rs_take2 both
//   held                 level, registered: more than HELD beats are queued (the frame that ended has not drained far
//                        enough for the next one's stream to begin)
//   level                beats queued
`default_nettype none
module gc_rsq #(
    parameter int AW   = 11,                    // per bank: 2**AW beats (+ 1 in the output register)
    parameter int HELD = 1 << AW
)(
    input  wire         clk, rst,
    input  wire         in_valid,
    input  wire [63:0]  in_data,
    output wire         in_ready,
    input  wire         clr,
    output wire         rs_valid, rs_valid2,
    output wire [63:0]  rs_data, rs_data2,
    input  wire         rs_ready, rs_take2,
    output reg          held,
    output wire [AW+2:0] level
);
    wire        full0, full1; wire [AW+1:0] cnt0, cnt1;
    assign      in_ready = !(full0 | full1);
    assign      level    = (AW+3)'(cnt0) + (AW+3)'(cnt1);
    reg         wpar, rpar;
    wire        w_take = in_valid && in_ready;
    wire        pop  = rs_valid && (rs_ready || rs_take2);              // the head beat leaves
    wire        pop2 = rs_valid && rs_valid2 && rs_take2;               // the beat after it too
    wire        v0, v1; wire [63:0] d0, d1;
    sfifo #(.W(64), .AW(AW), .RAM_STYLE("block")) u_b0 (.clk(clk), .rst(rst | clr), .wen(w_take && !wpar), .wdata(in_data),
        .full(full0), .count(cnt0), .ren(rpar ? pop2 : pop), .rdata(d0), .rvalid(v0));
    sfifo #(.W(64), .AW(AW), .RAM_STYLE("block")) u_b1 (.clk(clk), .rst(rst | clr), .wen(w_take && wpar), .wdata(in_data),
        .full(full1), .count(cnt1), .ren(rpar ? pop : pop2), .rdata(d1), .rvalid(v1));
    assign rs_valid  = rpar ? v1 : v0;  assign rs_data  = rpar ? d1 : d0;
    assign rs_valid2 = rpar ? v0 : v1;  assign rs_data2 = rpar ? d0 : d1;
    always @(posedge clk) begin
        if (rst | clr) begin wpar <= 1'b0; rpar <= 1'b0; held <= 1'b0; end
        else begin
            if (w_take) wpar <= ~wpar;
            if (pop && !pop2) rpar <= ~rpar;                            // two beats taken: the parity stays
            held <= (level > (AW+3)'(HELD));
        end
    end
endmodule
`default_nettype wire
