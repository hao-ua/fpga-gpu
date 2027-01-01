// link_b_port — board B's packet layer on the board link, clk_sys.
// RX (forward lane, 64-bit beats {hi, lo}, words in the order lo, hi):
//   * CMD packets -> a CMD_BUF_WORDS-word command buffer (block RAM) -> word stream to the command processor
//     (c_first marks w0 = {0, type, bytes}, c_last the last word). Board A sends a CMD packet only when it fits
//     (credit), so the receiver never back-pressures the link because the command processor is busy (a held
//     PRESENT, a long copy); the buffer's full flag remains a safety net (then the link's XOFF takes over).
//   * CURSOR packets {y, x} (fast path) -> fp_valid / fp_x / fp_y at once, never queued behind commands;
//   * SYNC {id} {words A sent before it} (credit sync): every CMD word ahead of it in the stream is in the
//     buffer, so both counters are re-based on A's count (rcvd := it, consumed := it - occupancy), the sync id is
//     kept for the CREDIT header, and a CREDIT goes out at once (the answer A waits for);
//   * RSTREAM (3D render stream): payload beats -> the RS_BUF_BEATS-beat render buffer (block RAM)
//     -> b_render (rs_*); a full buffer back-pressures the link (A respects the render credit, so it does not);
//     a SYNC with a third word re-bases the render counters as its second word does the CMD ones; A sends one only
//     when the credit sync restarts (A's start, B restarted), never for a single aborted frame (that one
//     ends in-band, FRAME_END with its abort bit), so every FLUSH still in the command buffer then has lost its
//     frame: c_old marks those words for the command processor;
//   * IDLE and unknown packets are dropped (unknown ones counted).
// TX (backward lane, one 32-bit word per beat), packets never interleave; priority CREDIT, EVENT, STATUS when due,
// READ_DATA (so a long read cannot starve STATUS: board A declares B gone after 10 ms without one):
//   * CREDIT {restarted, sync id} {words taken by the command processor, cumulative} when CREDIT_EVERY words were
//     taken since the last report, CREDIT_DELAY cycles after any smaller change, after a SYNC, and once after
//     reset (restarted = 1 on that first one: board A then synchronises again);
//   * RCREDIT {restarted, sync id} {render beats taken by b_render} by the same rules, but only once a render stream
//     or a SYNC with render count has arrived since reset (board A without 3D never sees one);
//   * STATUS every STATUS_CYCLES: header {L_STATUS, 0, B_LSTAT_WORDS} + the words of `stat` (snapshot);
//   * EVENT {seq, code, a0, a1, a2} from the command processor (one-entry handshake: e_valid / e_ready);
//   * READ_DATA: while r_req, a packet {L_READ_DATA, 0, r_words} + r_words words pulled from r_valid / r_data
//     (the command processor supplies {seq, tag, offset, bytes, data...}; it drops r_req with the last word).
// A frame of parts: lbp_rx (the parser), lbp_acct (credit accounting), lbp_cbuf (command buffer), lbp_rbuf (render
// buffer), lbp_tx (the backward lane's packets).
`default_nettype none
module link_b_port #(
    parameter int STATUS_CYCLES = 100_000,     // 1 ms
    parameter int CREDIT_EVERY  = 256,
    parameter int CREDIT_DELAY  = 200          // 2 us
)(
    input  wire         clk, rst,
    // link_core user side (role B)
    output wire         tx_valid,
    output wire [63:0]  tx_data,
    output wire         tx_cnt2,
    output wire         tx_last,
    input  wire         tx_ready,
    input  wire         rx_valid,
    input  wire [63:0]  rx_data,
    input  wire         rx_cnt2, rx_last, rx_hdr,
    output wire         rx_ready,
    // CMD word stream to the command processor
    output wire         c_valid,
    output wire [31:0]  c_data,
    output wire         c_first, c_last,
    input  wire         c_ready,
    // EVENT from the command processor
    input  wire         e_valid,
    input  wire [159:0] e_data,                 // {a2, a1, a0, code, seq}
    output wire         e_ready,
    // READ_DATA from the command processor
    input  wire         r_req,
    input  wire [15:0]  r_words,
    input  wire         r_valid,
    input  wire [31:0]  r_data,
    output wire         r_ready,
    // render stream to b_render (first-word-fall-through): the head beat and the beat after it (b_render parses TRI
    // items two beats a cycle); rs_ready takes the head, rs_take2 both
    output wire         rs_valid, rs_valid2,
    output wire [63:0]  rs_data, rs_data2,
    input  wire         rs_ready, rs_take2,
    // cursor fast path
    output wire         fp_valid,
    output wire [15:0]  fp_x, fp_y,
    // status snapshot source
    input  wire [fb_pkg::B_LSTAT_WORDS*32-1:0] stat,
    output wire [31:0]  c_cmd_pkts, c_unk, c_cur_pkts,
    output wire [31:0]  consumed,               // CMD words taken by the command processor (credit, A's origin)
    output wire [31:0]  c_sync,                 // SYNC packets received
    output wire [31:0]  c_rs_pkts,              // RSTREAM packets received
    output wire [31:0]  rs_consumed,            // render beats taken by b_render (render credit, A's origin)
    output wire         rs_abort,               // one cycle, a register: a SYNC with the render count arrived — A (re)started
                                                // the credit sync (its own start, or B restarted): the render buffer was
                                                // emptied in the cycle before, b_render leaves its frame
    output wire         c_old                   // the CMD word at the head (c_data) arrived before the last such SYNC: a FLUSH
                                                // there lost its frame with the wipe
);
    wire        cb_full, w_take, c_take;
    wire [33:0] cb_wd;
    wire        rsf_full, rs_take, rs_pop, rs_pop2;
    wire        sync_now, sync_ev, rs_sync_ev, rs_seen;
    wire [6:0]  sync_id;
    // rs_sync: the SYNC that empties the render buffer, in the cycle of its count beat (it comes from the lane's word:
    // the buffers and the accounting here take it as it is). The render engine and the command processor get it from a
    // register, one cycle later: no CMD word and no render beat that follows the SYNC can be at a buffer's output
    // before three cycles after it (a header beat, the write, the FIFO's read).
    wire        rs_sync;
    reg         rs_abort_q = 1'b0;
    always @(posedge clk) rs_abort_q <= rs_sync & ~rst;
    assign      rs_abort = rs_abort_q;

    lbp_rx u_rx (
        .clk(clk), .rst(rst),
        .rx_valid(rx_valid), .rx_data(rx_data), .rx_cnt2(rx_cnt2), .rx_last(rx_last), .rx_hdr(rx_hdr),
        .rx_ready(rx_ready),
        .cb_full(cb_full), .rsf_full(rsf_full), .w_take(w_take), .cb_wd(cb_wd), .rs_take(rs_take),
        .sync_now(sync_now), .rs_sync(rs_sync), .sync_ev(sync_ev), .rs_sync_ev(rs_sync_ev),
        .sync_id(sync_id), .rs_seen(rs_seen),
        .fp_valid(fp_valid), .fp_x(fp_x), .fp_y(fp_y),
        .c_cmd_pkts(c_cmd_pkts), .c_unk(c_unk), .c_cur_pkts(c_cur_pkts), .c_sync(c_sync), .c_rs_pkts(c_rs_pkts));

    lbp_acct u_acct (
        .clk(clk), .rst(rst),
        .sync_now(sync_now), .rx_cnt2(rx_cnt2), .rx_data(rx_data),
        .w_take(w_take), .c_take(c_take), .rs_take(rs_take), .rs_pop(rs_pop), .rs_pop2(rs_pop2),
        .consumed(consumed), .rs_consumed(rs_consumed));

    lbp_cbuf u_cbuf (
        .clk(clk), .rst(rst),
        .w_take(w_take), .cb_wd(cb_wd), .cb_full(cb_full),
        .c_valid(c_valid), .c_data(c_data), .c_first(c_first), .c_last(c_last), .c_ready(c_ready),
        .c_take(c_take), .rs_sync(rs_sync), .c_old(c_old));

    lbp_rbuf u_rbuf (
        .clk(clk), .rst(rst),
        .rs_take(rs_take), .rx_data(rx_data), .rs_sync(rs_sync), .rsf_full(rsf_full),
        .rs_valid(rs_valid), .rs_valid2(rs_valid2), .rs_data(rs_data), .rs_data2(rs_data2),
        .rs_ready(rs_ready), .rs_take2(rs_take2), .rs_pop(rs_pop), .rs_pop2(rs_pop2));

    lbp_tx #(.STATUS_CYCLES(STATUS_CYCLES), .CREDIT_EVERY(CREDIT_EVERY), .CREDIT_DELAY(CREDIT_DELAY)) u_tx (
        .clk(clk), .rst(rst),
        .tx_valid(tx_valid), .tx_data(tx_data), .tx_cnt2(tx_cnt2), .tx_last(tx_last), .tx_ready(tx_ready),
        .consumed(consumed), .rs_consumed(rs_consumed), .sync_id(sync_id), .rs_seen(rs_seen),
        .sync_ev(sync_ev), .rs_sync_ev(rs_sync_ev),
        .e_valid(e_valid), .e_data(e_data), .e_ready(e_ready),
        .r_req(r_req), .r_words(r_words), .r_valid(r_valid), .r_data(r_data), .r_ready(r_ready),
        .stat(stat));
endmodule
`default_nettype wire
