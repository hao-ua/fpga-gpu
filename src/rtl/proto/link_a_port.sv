// link_a_port — board A's packet layer on the board link, clk_sys.
// TX (forward lane, 64-bit beats {hi, lo}, words in the order lo, hi):
//   * CMD packets from fb_dispatch_a: a word stream (first word with f_len = payload words, f_last on the
//     last); the link header {L_CMD, 0, len} goes in front. Credit: a packet starts only while the credit
//     is synchronised and if the words sent minus the words B reported as taken (CREDIT packets) plus its length
//     fit B's CMD_BUF_WORDS-word command buffer;
//   * SYNC {id, words sent} (credit sync), after A's reset and whenever B reports a restart: first a flush
//     (id 0), answered by a CREDIT with id 0 once every CREDIT B sent before it has arrived; then id k (1..127),
//     answered by the CREDIT with id k, whose count B has re-based on A's count at that point of the stream;
//   * CURSOR {y, x} (fast path): the latest position from cur_valid / cur_pos, sent at the next packet
//     boundary ahead of any CMD packet (no credit needed: B takes it at once);
//   * RSTREAM (the 3D render stream of a_render): beats queued in block-RAM FIFOs (run-ahead, then packet) go out in
//     packets of up to RS_PKT beats (a packet starts when RS_PKT beats wait, or after RS_FLUSH_CYCLES without a new
//     beat) under the render credit: the beats sent minus the beats B reported as taken (RCREDIT) plus the packet
//     must fit B's RS_BUF_BEATS render buffer; the header beat {0, header} has len = 1 + 2 beats (as tb_board_b3d
//     drives B). The SYNC carries a third word {render beats sent} so B re-bases the render counters as the CMD ones
//     (and empties its render buffer: a SYNC drops the render FIFO here and every frame whose FLUSH went before it).
//     A SYNC goes out at A's start, when B restarted, and when the dispatcher gives a frame up for good (resync);
//   * IDLE keep-alive (header only) after IDLE_CYCLES without a transmitted beat.
// RX (backward lane, one word per beat):
//   * CREDIT {restarted, sync id} {words taken}: -> consumed when the id is the current SYNC's (others are from
//     before it); id 0 completes a flush, and outside one (or "restarted" anywhere) means B restarted -> sync again;
//   * RCREDIT {restarted, sync id} {render beats taken}: -> rs_consumed under the same id rule;
//   * STATUS: B_LSTAT_WORDS words, kept in b_stat; b_alive = a STATUS arrived within ALIVE_CYCLES;
//   * EVENT: {seq, code, a0, a1, a2} -> FIFO -> host EVENT datagram (fb_reply source protocol);
//   * READ_DATA: {seq, tag, offset, bytes, data...} -> host READ_DATA datagram {hdr, seq, tag, offset, data},
//     streamed from the link into its own fb_reply source once the four prefix words are in (the link is held
//     while the reply channel is busy);
//   * anything else is dropped and counted.
// A frame of parts: lap_tx (the packer and the output register), lap_sync (credit sync state), lap_credit (the
// registered credit), lap_rsq (the render stream's two FIFOs), lap_rx (the parser and the credit it receives),
// lap_stat (B's STATUS words, alive), lap_evq (EVENT queue and datagrams), lap_rdata (READ_DATA relay).
`default_nettype none
module link_a_port #(
    parameter int IDLE_CYCLES  = 100_000,      // 1 ms
    parameter int ALIVE_CYCLES = 1_000_000,    // 10 ms
    parameter int RS_PKT       = 64,           // render beats per RSTREAM packet at most
    parameter int RS_FLUSH_CYCLES = 32,        // a shorter packet goes after this many cycles without a new beat
    parameter int RS_AHEAD_AW  = 12            // the run-ahead FIFO in front of the packet FIFO holds 2**RS_AHEAD_AW + 2 render
                                               // beats (block RAM); 0: no such FIFO
)(
    input  wire         clk, rst,
    // link_core user side (role A)
    output wire         tx_valid,
    output wire [63:0]  tx_data,
    output wire         tx_cnt2,
    output wire         tx_last,
    input  wire         tx_ready,
    input  wire         rx_valid,
    input  wire [63:0]  rx_data,
    input  wire         rx_last, rx_hdr,
    output wire         rx_ready,
    // CMD word stream from the dispatcher
    input  wire         f_valid,
    input  wire [31:0]  f_data,
    input  wire [15:0]  f_len,
    input  wire         f_last,
    output wire         f_ready,
    // the render stream (a_render): 64-bit beats, in order
    input  wire         rs_valid,
    input  wire [63:0]  rs_data,
    output wire         rs_ready,
    input  wire         rs_abort,                // the frame is given up: drop the queued beats, pad the packet in flight
                                                 // with NOP items
    input  wire         resync,                  // re-sync the credit now (a SYNC; the dispatcher's last resort for a frame B
                                                 // cannot finish: B empties its render buffer and drops the older FLUSHes)
    output wire         sync_go,                 // one cycle: a SYNC goes out (a credit re-sync: A's start, B restarted);
                                                 // the render FIFO is dropped, every FLUSH forwarded before it is lost
    // cursor fast path (fb_proto_a): the latest position wins
    input  wire         cur_valid,
    input  wire [31:0]  cur_pos,                // {y, x}
    // EVENT reply source (fb_reply)
    output wire         ev_req,
    output wire [15:0]  ev_len,
    output wire         ev_valid,
    output wire [31:0]  ev_data,
    input  wire         ev_ready, ev_done,
    // READ_DATA reply source (fb_reply)
    output wire         rd_req,
    output wire [15:0]  rd_len,
    output wire         rd_valid,
    output wire [31:0]  rd_data,
    input  wire         rd_ready, rd_done,
    // board B
    output wire         b_alive,
    output wire [fb_pkg::B_LSTAT_WORDS*32-1:0] b_stat,
    output wire [31:0]  c_bstat, c_bev, c_unk, c_brd,
    output wire [31:0]  sent, consumed,         // credit: CMD words sent / reported taken by B
    output wire [31:0]  c_cur_sent, c_credit_wait, c_sync,
    output wire [31:0]  rs_sent, rs_consumed,   // render credit: beats sent / reported taken by B
    output wire [31:0]  c_rs_pkts,
    output wire [31:0]  c_rs_wait,              // cycles the render FIFO held beats without credit room
    output wire         rs_held                 // the run-ahead FIFO holds beats (they have not reached the packet FIFO)
);
    // credit sync and credit
    wire [2:0]  ys;
    wire [6:0]  sync_id, next_id;
    wire        sync_start;
    wire        y_zero, y_restart, y_ack;
    wire        synced;
    wire [12:0] room;
    wire [11:0] rs_room;
    // the render stream's packet FIFO
    wire        rsf_v;
    wire [63:0] rsf_d;
    wire [8:0]  rsf_cnt;
    wire        rs_take, ra_take;
    // the backward lane's word and the parser's state
    wire        rx_take;
    wire [3:0]  rs;
    wire [4:0]  ri;
    wire        evq_full;
    wire        rd_pend;
    wire [15:0] rd_oi, rd_need;

    lap_tx #(.IDLE_CYCLES(IDLE_CYCLES), .RS_PKT(RS_PKT), .RS_FLUSH_CYCLES(RS_FLUSH_CYCLES)) u_tx (
        .clk(clk), .rst(rst),
        .tx_valid(tx_valid), .tx_data(tx_data), .tx_cnt2(tx_cnt2), .tx_last(tx_last), .tx_ready(tx_ready),
        .f_valid(f_valid), .f_data(f_data), .f_len(f_len), .f_last(f_last), .f_ready(f_ready),
        .rs_abort(rs_abort), .cur_valid(cur_valid), .cur_pos(cur_pos),
        .ys(ys), .next_id(next_id), .synced(synced), .room(room), .rs_room(rs_room),
        .rsf_v(rsf_v), .rsf_d(rsf_d), .rsf_cnt(rsf_cnt), .ra_take(ra_take),
        .sync_start(sync_start), .rs_take(rs_take), .sync_go(sync_go),
        .sent(sent), .c_cur_sent(c_cur_sent), .c_credit_wait(c_credit_wait), .c_sync(c_sync),
        .rs_sent(rs_sent), .c_rs_pkts(c_rs_pkts), .c_rs_wait(c_rs_wait));

    lap_sync u_sync (
        .clk(clk), .rst(rst),
        .sync_start(sync_start), .y_zero(y_zero), .y_restart(y_restart), .y_ack(y_ack), .resync(resync),
        .ys(ys), .sync_id(sync_id), .next_id(next_id));

    lap_credit u_credit (
        .clk(clk), .rst(rst),
        .ys(ys), .sent(sent), .consumed(consumed), .rs_sent(rs_sent), .rs_consumed(rs_consumed),
        .room(room), .rs_room(rs_room), .synced(synced));

    lap_rsq #(.RS_AHEAD_AW(RS_AHEAD_AW)) u_rsq (
        .clk(clk), .rst(rst),
        .rs_valid(rs_valid), .rs_data(rs_data), .rs_ready(rs_ready),
        .rs_abort(rs_abort), .sync_start(sync_start), .rs_take(rs_take),
        .rsf_v(rsf_v), .rsf_d(rsf_d), .rsf_cnt(rsf_cnt), .ra_take(ra_take), .rs_held(rs_held));

    lap_rx u_rx (
        .clk(clk), .rst(rst),
        .rx_valid(rx_valid), .rw(rx_data[31:0]), .rx_last(rx_last), .rx_hdr(rx_hdr), .rx_ready(rx_ready),
        .rx_take(rx_take), .rs(rs), .ri(ri),
        .evq_full(evq_full), .rd_pend(rd_pend), .rd_oi(rd_oi), .rd_need(rd_need),
        .rd_ready(rd_ready), .rd_done(rd_done),
        .sync_id(sync_id), .ys(ys), .y_zero(y_zero), .y_restart(y_restart), .y_ack(y_ack),
        .consumed(consumed), .rs_consumed(rs_consumed), .c_unk(c_unk));

    lap_stat #(.ALIVE_CYCLES(ALIVE_CYCLES)) u_stat (
        .clk(clk), .rst(rst),
        .rx_valid(rx_valid), .rx_take(rx_take), .rx_hdr(rx_hdr), .rx_last(rx_last), .rw(rx_data[31:0]),
        .rs(rs), .ri(ri),
        .b_alive(b_alive), .b_stat(b_stat), .c_bstat(c_bstat));

    lap_evq u_evq (
        .clk(clk), .rst(rst),
        .rx_take(rx_take), .rx_hdr(rx_hdr), .rx_last(rx_last), .rw(rx_data[31:0]), .rs(rs), .ri(ri),
        .evq_full(evq_full),
        .ev_req(ev_req), .ev_len(ev_len), .ev_valid(ev_valid), .ev_data(ev_data),
        .ev_ready(ev_ready), .ev_done(ev_done), .c_bev(c_bev));

    lap_rdata u_rdata (
        .clk(clk), .rst(rst),
        .rx_valid(rx_valid), .rx_take(rx_take), .rx_hdr(rx_hdr), .rw(rx_data[31:0]), .rs(rs), .ri(ri),
        .rd_pend(rd_pend), .rd_oi(rd_oi), .rd_need(rd_need),
        .rd_req(rd_req), .rd_len(rd_len), .rd_valid(rd_valid), .rd_data(rd_data),
        .rd_ready(rd_ready), .rd_done(rd_done), .c_brd(c_brd));
endmodule
`default_nettype wire
