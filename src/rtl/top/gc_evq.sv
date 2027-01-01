// gc_evq — the one-chip core's event sender for the pixel side: the command processor's events {a2, a1, a0, code,
// seq} are queued (4 events) and sent to the host as EVENT datagrams {header, seq, code, a0, a1, a2} through an
// fb_reply source.
// Ports:
//   e_valid / e_data / e_ready   the event (valid / ready)
//   ev_req / ev_len / ev_valid / ev_data / ev_ready / ev_done   the fb_reply source: request held until done
//   c_ev                 events sent (level)
`default_nettype none
module gc_evq (
    input  wire         clk, rst,
    input  wire         e_valid,
    input  wire [159:0] e_data,
    output wire         e_ready,
    output wire         ev_req,
    output wire [15:0]  ev_len,
    output wire         ev_valid,
    output wire [31:0]  ev_data,
    input  wire         ev_ready, ev_done,
    output reg  [31:0]  c_ev
);
    import fb_pkg::*;
    reg  [159:0] evq [0:3];
    reg  [2:0]  ev_w, ev_r;
    wire        full  = (ev_w - ev_r) == 3'd4;
    wire        empty = (ev_w == ev_r);
    assign      e_ready = !full;
    always @(posedge clk) begin
        if (rst) ev_w <= 0;
        else if (e_valid && e_ready) begin evq[ev_w[1:0]] <= e_data; ev_w <= ev_w + 3'd1; end
    end

    reg  [2:0]  oi;
    reg         o_pend;
    wire [159:0] eh = evq[ev_r[1:0]];
    assign ev_req   = o_pend;
    assign ev_len   = 16'd24;
    assign ev_valid = o_pend;
    assign ev_data  = (oi == 3'd0) ? hdr_w0(R_EVENT) : eh[(oi - 3'd1)*32 +: 32];
    always @(posedge clk) begin
        if (rst) begin o_pend <= 1'b0; ev_r <= 0; oi <= 0; c_ev <= 0; end
        else if (!o_pend) begin
            if (!empty) begin o_pend <= 1'b1; oi <= 0; end
        end else begin
            if (ev_valid && ev_ready) oi <= oi + 3'd1;
            if (ev_done) begin o_pend <= 1'b0; ev_r <= ev_r + 3'd1; c_ev <= c_ev + 1; end
        end
    end
endmodule
`default_nettype wire
