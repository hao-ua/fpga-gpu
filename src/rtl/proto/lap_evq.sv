// lap_evq — link_a_port's EVENT path: the five words {seq, code, a0, a1, a2} of an EVENT packet are collected, queued
// (4 events) and sent to the host as EVENT datagrams {header, the five words} through an fb_reply source.
// Ports:
//   rx_take, rx_hdr, rx_last, rw with the parser's rs and ri as levels   the lane's word; the last word pushes the event
//   evq_full             level to the parser: EVENT words wait while the queue is full
//   ev_req / ev_len / ev_valid / ev_data / ev_ready / ev_done   the fb_reply source: request held until done
//   c_bev                events sent (level)
`default_nettype none
module lap_evq (
    input  wire         clk, rst,
    input  wire         rx_take,
    input  wire         rx_hdr, rx_last,
    input  wire [31:0]  rw,
    input  wire [3:0]   rs,
    input  wire [4:0]   ri,
    output wire         evq_full,
    output wire         ev_req,
    output wire [15:0]  ev_len,
    output wire         ev_valid,
    output wire [31:0]  ev_data,
    input  wire         ev_ready, ev_done,
    output reg  [31:0]  c_bev
);
    import fb_pkg::*;
    import lap_pkg::*;
    reg  [159:0] ev_acc;
    // event FIFO: 4 entries of 5 words
    reg  [159:0] evq [0:3];
    reg  [2:0]  ev_w, ev_r;
    assign      evq_full  = (ev_w - ev_r) == 3'd4;
    wire        evq_empty = (ev_w == ev_r);
    always @(posedge clk) begin
        if (rst) ev_w <= 0;
        else if (rx_take && !rx_hdr && rs == R_EV) begin
            ev_acc[ri*32 +: 32] <= rw;
            if (rx_last) begin
                evq[ev_w[1:0]] <= {rw, ev_acc[127:0]};
                ev_w <= ev_w + 3'd1;
            end
        end
    end

    // ---------------- EVENT datagrams ----------------
    reg  [2:0]  oi;
    reg         o_pend;
    wire [159:0] eh = evq[ev_r[1:0]];
    assign ev_req   = o_pend;
    assign ev_len   = 16'd24;
    assign ev_valid = o_pend;
    assign ev_data  = (oi == 3'd0) ? hdr_w0(R_EVENT) : eh[(oi - 3'd1)*32 +: 32];
    always @(posedge clk) begin
        if (rst) begin o_pend <= 1'b0; ev_r <= 0; oi <= 0; c_bev <= 0; end
        else if (!o_pend) begin
            if (!evq_empty) begin o_pend <= 1'b1; oi <= 0; end
        end else begin
            if (ev_valid && ev_ready) oi <= oi + 3'd1;
            if (ev_done) begin o_pend <= 1'b0; ev_r <= ev_r + 3'd1; c_bev <= c_bev + 1; end
        end
    end
endmodule
`default_nettype wire
