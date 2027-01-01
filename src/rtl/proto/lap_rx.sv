// lap_rx — link_a_port's RX parser (backward lane, one word per beat) and the credit it receives:
//   * the header word selects the packet's state; a packet that is unknown or has a wrong length is skipped and
//     counted;
//   * CREDIT {restarted, sync id} {words taken}: the count goes to consumed when the id is the current SYNC's (others
//     are from before it); id 0 and "restarted" are reported to the credit sync;
//   * RCREDIT {restarted, sync id} {render beats taken}: to rs_consumed under the same id rule;
//   * the words of STATUS, EVENT and READ_DATA packets are taken by the parts that keep them: they follow rs and ri.
// Ports:
//   rx_valid / rw / rx_last / rx_hdr / rx_ready   the lane (valid / ready; rx_ready is combinational); rx_take = a
//                        word is taken in this cycle
//   rs, ri               levels: the parser's state and the index of the payload word at the lane
//   evq_full             level from the event queue: EVENT words wait while it is full
//   rd_pend, rd_oi, rd_need, rd_ready, rd_done   the READ_DATA relay's state and the reply channel: a prefix waits for
//                        the previous datagram, data words pass while the datagram takes them, a packet that ends
//                        early is padded there (R_RDP), words beyond the byte count are skipped
//   sync_id, ys          levels from the credit sync
//   y_zero / y_restart / y_ack   one cycle each to the credit sync
//   consumed, rs_consumed, c_unk   counters (levels)
`default_nettype none
module lap_rx (
    input  wire         clk, rst,
    input  wire         rx_valid,
    input  wire [31:0]  rw,
    input  wire         rx_last, rx_hdr,
    output wire         rx_ready,
    output wire         rx_take,
    output reg  [3:0]   rs,
    output reg  [4:0]   ri,                     // payload word index (STATUS: B_LSTAT_WORDS <= 32)
    input  wire         evq_full,
    input  wire         rd_pend,
    input  wire [15:0]  rd_oi,
    input  wire [15:0]  rd_need,
    input  wire         rd_ready, rd_done,
    input  wire [6:0]   sync_id,
    input  wire [2:0]   ys,
    output reg          y_zero, y_restart, y_ack,
    output reg  [31:0]  consumed,
    output reg  [31:0]  rs_consumed,
    output reg  [31:0]  c_unk
);
    import fb_pkg::*;
    import lap_pkg::*;

    reg  [7:0]  cr_h;                           // CREDIT header bits [23:16]: {restarted, sync id}
    wire [15:0] need_of = (rw[15:0] + 16'd3) >> 2;
    // headers, STATUS, CREDIT and skipped words are always taken; only EVENT words need room in the event FIFO
    assign rx_ready = (rs == R_RDS) ? (rd_pend && rd_oi >= 16'd4 && rd_need != 0 && rd_ready) :
                      (rs == R_RDH) ? !rd_pend :
                      (rs == R_RDP) ? 1'b0 :
                      (rs == R_EV)  ? !evq_full : 1'b1;
    assign rx_take = rx_valid && rx_ready;

    always @(posedge clk) begin
        if (rst) begin
            rs <= R_HDR; c_unk <= 0;
            consumed <= 0; rs_consumed <= 0;
            y_zero <= 1'b0; y_restart <= 1'b0; y_ack <= 1'b0;
        end else begin
            y_zero <= 1'b0; y_restart <= 1'b0; y_ack <= 1'b0;
            if (rd_done) begin
                if (rs == R_RDP) rs <= R_HDR;
                if (rs == R_RDS) rs <= R_SKIP;                  // link words beyond the byte count
            end
            if (rx_take) begin
                if (rx_hdr) begin
                    ri <= 0;
                    if (rx_last) rs <= R_HDR;                   // header-only packet (none from B yet)
                    else if (rw[31:24] == L_STATUS && rw[15:0] != 16'd0 && rw[15:0] <= 16'(B_LSTAT_WORDS)) rs <= R_STAT;   // a shorter packet (a board B with fewer STATUS words) fills the first words
                    else if (rw[31:24] == L_EVENT && rw[15:0] == 16'd5) rs <= R_EV;
                    else if (rw[31:24] == L_READ_DATA && rw[15:0] >= 16'd4) rs <= R_RDH;
                    else if (rw[31:24] == L_CREDIT && rw[15:0] == 16'd2) rs <= R_CRED;
                    else if (rw[31:24] == L_RCREDIT && rw[15:0] == 16'd2) rs <= R_RCRED;
                    else begin rs <= R_SKIP; c_unk <= c_unk + 1; end
                end else begin
                    ri <= ri + 5'd1;
                    case (rs)
                        R_STAT: ;                                   // (the STATUS part)
                        R_EV:   ;                                   // (the event queue)
                        R_RDH:  begin
                            if (ri == 5'd3) begin
                                rs <= rx_last ? ((need_of != 0) ? R_RDP : R_HDR) : R_RDS;
                            end else if (rx_last) rs <= R_HDR;     // shorter than its prefix: nothing to send
                        end
                        R_RDS:  begin
                            if (rx_last) rs <= (rd_need != 16'd1) ? R_RDP : R_HDR;
                        end
                        R_CRED: if (ri == 5'd0) begin                   // w0 {restarted, sync id}
                            cr_h <= rw[7:0];
                            if (rx_last) rs <= R_HDR;
                        end else begin                                  // w1 the count
                            // only the current SYNC's count is in our origin (its id differs from 0 and from every
                            // CREDIT before the flush)
                            if (cr_h[6:0] == 7'd0) y_zero <= 1'b1;
                            else if (cr_h[6:0] == sync_id && (ys == Y_SYNC_W || ys == Y_OK)) begin
                                consumed <= rw; y_ack <= 1'b1;
                            end
                            y_restart <= cr_h[7];
                            if (rx_last) rs <= R_HDR; else rs <= R_SKIP;
                        end
                        R_RCRED: if (ri == 5'd0) begin                  // render credit: w0 {restarted, sync id}, w1 beats taken
                            cr_h <= rw[7:0];
                            if (rx_last) rs <= R_HDR;
                        end else begin
                            if (cr_h[6:0] != 7'd0 && cr_h[6:0] == sync_id && (ys == Y_SYNC_W || ys == Y_OK)) rs_consumed <= rw;
                            if (rx_last) rs <= R_HDR; else rs <= R_SKIP;
                        end
                        default: if (rx_last) rs <= R_HDR;
                    endcase
                end
            end
        end
    end
endmodule
`default_nettype wire
