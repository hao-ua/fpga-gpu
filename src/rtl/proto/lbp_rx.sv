// lbp_rx — link_b_port's RX parser (forward lane, 64-bit beats {hi, lo}, words in the order lo, hi):
//   * CMD packets: the payload words go to the command buffer one a cycle (cb_wd with the first / last marks);
//   * RSTREAM packets: the payload beats go to the render buffer;
//   * CURSOR {y, x}: fp_valid / fp_x / fp_y at once;
//   * SYNC {id} {words A sent, render beats A sent}: the id is kept, sync_ev asks for a CREDIT; with the render word
//     the render buffer is emptied (rs_sync) and rs_sync_ev asks for an RCREDIT;
//   * IDLE and unknown packets are dropped (unknown ones counted).
// A beat is held until both of its words were taken; the header word is consumed here.
// hi_turn: the next word to take from the current beat is hi. A CMD header beat (lo = header) sets it one cycle after
// the header is seen, so its first payload word comes from hi.
// Ports:
//   rx_valid / rx_data / rx_cnt2 / rx_last / rx_hdr / rx_ready   the lane (valid / ready; rx_ready is combinational)
//   cb_full, rsf_full    levels: the command buffer / the render buffer cannot take a word / a beat
//   w_take + cb_wd       strobe + data: a CMD word {first, last, word} is written into the command buffer
//   rs_take              strobe: the beat at the lane is written into the render buffer
//   sync_now             strobe: the SYNC's count beat is at the lane (its words re-base the counters)
//   rs_sync              the same when the beat has the render word: the render buffer is emptied
//   sync_ev, rs_sync_ev  one cycle, registered: a SYNC was taken / it re-based the render counters
//   sync_id, rs_seen     levels: the id of the last SYNC; a render stream or a SYNC with render count arrived since reset
//   fp_valid + fp_x, fp_y   strobe + data (the cursor fast path)
//   c_cmd_pkts, c_unk, c_cur_pkts, c_sync, c_rs_pkts   counters (levels)
`default_nettype none
module lbp_rx (
    input  wire         clk, rst,
    input  wire         rx_valid,
    input  wire [63:0]  rx_data,
    input  wire         rx_cnt2, rx_last, rx_hdr,
    output wire         rx_ready,
    input  wire         cb_full,
    input  wire         rsf_full,
    output wire         w_take,
    output wire [33:0]  cb_wd,
    output wire         rs_take,
    output wire         sync_now,
    output wire         rs_sync,
    output reg          sync_ev,                // a SYNC was taken (one cycle): send a CREDIT
    output reg          rs_sync_ev,             // a SYNC re-based the render counters (one cycle): send an RCREDIT
    output reg  [6:0]   sync_id,                // id of the last SYNC (0: none since reset, or a flush)
    output reg          rs_seen,                // a render stream or a SYNC with render count arrived since reset
    output reg          fp_valid,
    output reg  [15:0]  fp_x, fp_y,
    output reg  [31:0]  c_cmd_pkts, c_unk, c_cur_pkts,
    output reg  [31:0]  c_sync,                 // SYNC packets received
    output reg  [31:0]  c_rs_pkts               // RSTREAM packets received
);
    import fb_pkg::*;
    reg         in_cmd, first_pend, hi_turn;
    reg         sync_pend;                      // a SYNC header beat (w0 = id in hi) was taken, w1 comes next
    reg  [6:0]  sync_nid;
    reg         in_rs;                          // inside an RSTREAM packet: payload beats go to the render buffer
    wire        rs_beat = rx_valid && !rx_hdr && in_rs;
    assign      rs_take = rs_beat && !rsf_full;
    // a SYNC carrying the render count empties the buffer: A sends one at link start (nothing buffered) and after an
    // aborted frame (the stale beats of the frame B never took must not reach the next frame's parser)
    assign      rs_sync = rx_valid && !rx_hdr && sync_pend && rx_cnt2;
    wire        in_cmd_now = rx_hdr ? (rx_data[31:24] == L_CMD) : in_cmd;
    wire        w_avail = rx_valid && in_cmd_now && (hi_turn ? rx_cnt2 : (!rx_hdr));
    wire        w_is_last = rx_last && (hi_turn ? 1'b1 : !rx_cnt2);
    assign      w_take = w_avail && !cb_full;
    assign      cb_wd = {first_pend, w_is_last, hi_turn ? rx_data[63:32] : rx_data[31:0]};
    // the beat is released when its last word was taken, or at once if it carries nothing for the buffer
    wire        beat_done = rs_beat ? rs_take : rx_valid && (
                    (!in_cmd_now) ||                                         // IDLE / CURSOR / SYNC / unknown packet
                    (rx_hdr && !rx_cnt2) ||                                  // CMD header alone
                    (w_take && (hi_turn || !rx_cnt2)));
    assign rx_ready = beat_done;
    assign      sync_now = rx_valid && !rx_hdr && sync_pend;    // SYNC w1 (lo)
    always @(posedge clk) begin
        fp_valid <= 1'b0; sync_ev <= 1'b0; rs_sync_ev <= 1'b0;
        if (rst) begin
            in_cmd <= 1'b0; first_pend <= 1'b0; hi_turn <= 1'b0; c_cmd_pkts <= 0; c_unk <= 0; c_cur_pkts <= 0;
            sync_id <= 7'd0; sync_pend <= 1'b0; c_sync <= 0;
            in_rs <= 1'b0; rs_seen <= 1'b0; c_rs_pkts <= 0;
        end else begin
            if (sync_now && rx_cnt2) begin
                rs_seen <= 1'b1; rs_sync_ev <= 1'b1;
            end
            if (rs_take && rx_last) in_rs <= 1'b0;
            if (sync_now) begin sync_pend <= 1'b0; sync_id <= sync_nid; sync_ev <= 1'b1; c_sync <= c_sync + 1; end
            if (rx_valid && rx_hdr && !hi_turn) begin
                // header beat: lo = header; a CMD's first payload word may follow in hi
                sync_pend <= 1'b0;
                if (rx_data[31:24] == L_CMD) begin
                    in_cmd <= !rx_last; first_pend <= 1'b1; c_cmd_pkts <= c_cmd_pkts + 1;
                    hi_turn <= rx_cnt2;
                end else begin
                    in_cmd <= 1'b0;
                    if (rx_data[31:24] == L_RSTREAM) begin
                        in_rs <= !rx_last; c_rs_pkts <= c_rs_pkts + 1; rs_seen <= 1'b1;
                    end else if (rx_data[31:24] == L_CURSOR && rx_cnt2) begin
                        fp_valid <= 1'b1; fp_x <= rx_data[47:32]; fp_y <= rx_data[63:48]; c_cur_pkts <= c_cur_pkts + 1;
                    end else if (rx_data[31:24] == L_SYNC && rx_cnt2 && !rx_last) begin
                        sync_pend <= 1'b1; sync_nid <= rx_data[38:32];
                    end else if (rx_data[31:24] != L_IDLE) c_unk <= c_unk + 1;
                end
            end
            if (w_take) begin
                first_pend <= 1'b0;
                if (!hi_turn && rx_cnt2) hi_turn <= 1'b1; else hi_turn <= 1'b0;
                if (w_is_last) in_cmd <= 1'b0;
            end
        end
    end
endmodule
`default_nettype wire
