// link_core — one board's end of the asymmetric board link:
//   forward lane A -> B: 64-bit beats on 40 wires (all of JM1 + JM2 bits [29:22]);
//   backward lane B -> A: 32-bit words on 22 wires (JM2 bits [21:0]).
// ROLE "A" transmits on the forward lane and receives the backward one; ROLE "B" the reverse.
// Both user interfaces are 2-word beats {hi, lo}; on the 32-bit lane only `lo` is used (cnt2 = 0).
//
// Stack per direction: user FIFO (clk -> lclk) -> link_arq_tx (retransmit ring) -> framer -> PHY
// ... PHY -> RX FIFO (lclk_rx -> clk) -> deframer -> link_arq_rx (commit/rollback) -> user.
// Acknowledgements travel as control packets on the opposite lane; the two link_rec_sync
// instances carry "received ACK/NAK" and "send ACK/NAK" from the clk-domain receiver to the
// lclk-domain transmitter.
//
// Clock domains:  clk      user domain (FIFO far sides, deframer, ARQ RX, trainer, status)
//                 lclk     TX lane launch clock (from the MMCM), lclk90/lclk270 its phase copies
//                 lclk_rx  recovered RX lane clock (internal, phase set by the trainer)
//
// UP wire semantics: our UP = our receiver is trained on the far lane. The far framer sends TRAIN
// beats while it sees our UP low, data (after a boundary beat) once it is high. XOFF: our RX FIFO
// fill level -> the far framer pauses. fill_en: our framer sends fill words between packets; fill
// words received are dropped before the RX FIFO. diag: receive diagnostics (link_rx_diag) as plain
// register snapshots in clk.
//
// This module is a frame: the stack's blocks and the parts below, and the wires between them.
//   lc_txin    (g_a / g_b . u_txin)    user side of the TX FIFO
//   lc_lsync   (u_lsync)               crossings into lclk
//   lc_named   (u_link)                the crossings whose registers the timing exceptions address by name
//   lc_rxrst   (u_rxrst)               reset of the lclk_rx domain
//   lc_rxgate  (g_a / g_b . u_rxgate)  which received words enter the RX FIFO
//   lc_xoff    (u_xoff)                XOFF from the RX FIFO's fill level
//   lc_status  (u_status)              status crossings into clk, XOFF event count
//   lc_dgsnap  (u_dgsnap)              receive diagnostics into clk
//   lc_retrain (u_retrain)             retrain monitor
//   lc_guard   (u_guard)               contention guard, TX lane enable
`default_nettype none
module link_core #(
    parameter [7:0] ROLE      = "A",
    parameter int LINK_MHZ     = 50,
    parameter int MMCM_RST_CYCLES = 1_000_000,
    parameter int GUARD_CYCLES = 10_000_000,   // clk cycles of tri-state watch before enabling TX (100 ms @100 MHz)
    parameter int GUARD_TOGGLES = 100_000,     // LCLK-pin toggles within GUARD_CYCLES that mean "foreign driver" (a real
                                               // clock gives millions; crosstalk glitches on the floating pin a few)
    parameter int IDLE_TIMEOUT = 10_000_000,
    parameter int LOCK_WORDS   = 64,
    parameter int XOFF_ON      = 384,
    parameter int XOFF_OFF     = 256,
    parameter int TRAIN_WORDS  = 1024,
    parameter int SETTLE_CYCLES= 64,
    parameter int RETRY_CYCLES = 100_000,
    parameter int RELOCK_CYCLES= 100_000,     // backstop: lock not regained within this many clk cycles -> retrain
    parameter int RELOCK_WORDS = 4096,        // lock not regained within this many received words -> retrain
    parameter int RETRAIN_WINDOW = 100_000_000,
    parameter int RETRAIN_DROPS  = 4,
    parameter int ARQ_TO_CYCLES  = 20000,      // lane cycles without ACK progress -> resend (link_arq_tx)
    parameter int ARQ_ACK_EVERY  = 4,
    parameter int ARQ_ACK_TO     = 200,
    parameter int ARQ_NAK_HOLD   = 2000,
    parameter bit SIM_SHIFTER  = 1'b0
)(
    input  wire        clk, rst,
    input  wire        lclk, lclk90, lclk270, rst_lclk,
    input  wire        fill_en,               // clk domain (static setting)
    // user TX beats (packet: header in lo of the first beat, tx_last on the final beat, cnt2 = hi valid)
    input  wire        tx_valid,
    input  wire [63:0] tx_data,
    input  wire        tx_cnt2,
    input  wire        tx_last,
    output wire        tx_ready,
    // user RX beats (only complete, CRC-checked, in-order packets)
    output wire        rx_valid,
    output wire [63:0] rx_data,
    output wire        rx_cnt2,
    output wire        rx_last,
    output wire        rx_hdr,
    input  wire        rx_ready,
    output wire        pkt_done, pkt_ok,      // deframer level (before ARQ)
    // status (clk domain)
    output wire        lock, trained, rx_clk_ok, far_up, training,
    output wire        guard_fail,
    output wire        tx_enabled,
    output wire [31:0] xoff_events,
    output wire [7:0]  eye_width, phase, train_cnt,
    output wire [31:0] tx_pkts, rx_words, rx_pkts, par_errs, crc_errs, seq_errs, frm_errs, lock_drops,
    output wire [31:0] par_map,         // parity errors per half (see the deframers)
    output wire [31:0] retx,            // {timeouts, rewinds} of our transmitter
    output wire [31:0] disc,            // {NAKs requested, packets discarded} by our receiver
    output wire [8*32-1:0] diag,        // link_rx_diag {perrs, fill_perr, fills, last_word, last_err, hist, bursts_lg, bursts}
    // headers
    inout  wire [31:0] jm1,
    inout  wire [31:0] jm2
);
    // ------------------------------------------------------------------ shared wires
    wire        rx_xoff_raw, rx_up_raw, lclk_rx, rx_locked, trained_i, lclk_sense;
    wire        tx_training_l; wire [31:0] tx_pkts_l;
    wire        lock_i, err_drop, retrain, rst_rx;
    wire [9:0]  rxf_count;
    wire [15:0] rewinds_l, timeouts_l, disc_c, naks_c;
    // ARQ records: receiver (clk) -> transmitter (lclk)
    wire        a_ack_stb, a_ack_nak, a_ctl_stb, a_ctl_nak;     // clk side (from link_arq_rx)
    wire [7:0]  a_ack_seq, a_ctl_seq;
    wire        l_ack_stb, l_ctl_stb; wire [8:0] l_ack_rec, l_ctl_rec;   // lclk side
    link_rec_sync #(.W(9)) u_sync_ack (.sclk(clk), .srst(rst), .s_stb(a_ack_stb), .s_data({a_ack_nak, a_ack_seq}),
                                       .dclk(lclk), .drst(rst_lclk), .d_stb(l_ack_stb), .d_data(l_ack_rec));
    link_rec_sync #(.W(9)) u_sync_ctl (.sclk(clk), .srst(rst), .s_stb(a_ctl_stb), .s_data({a_ctl_nak, a_ctl_seq}),
                                       .dclk(lclk), .drst(rst_lclk), .d_stb(l_ctl_stb), .d_data(l_ctl_rec));

    // far-end XOFF / UP, our XOFF / UP, the fill setting and the lane's output enable, in lclk
    wire        xoff_r;                                     // our RX FIFO asks the far end to pause (lclk_rx)
    wire        l_far_xoff, l_far_up, l_our_xoff, l_our_up, l_fill, l_oe;
    lc_lsync u_lsync (
        .lclk(lclk), .rx_xoff_raw(rx_xoff_raw), .rx_up_raw(rx_up_raw), .xoff_r(xoff_r), .trained_i(trained_i),
        .fill_en(fill_en), .far_xoff(l_far_xoff), .far_up(l_far_up), .our_xoff(l_our_xoff), .our_up(l_our_up),
        .fill(l_fill));
    lc_named u_link (
        .clk(clk), .lclk(lclk), .tx_enabled(tx_enabled), .oe(l_oe),
        .tx_pkts_l(tx_pkts_l), .timeouts_l(timeouts_l), .rewinds_l(rewinds_l), .tx_pkts(tx_pkts), .retx(retx));
    // reset for the recovered-clock domain
    lc_rxrst u_rxrst (.lclk_rx(lclk_rx), .rst(rst), .rx_locked(rx_locked), .rst_rx(rst_rx));
    // receive diagnostics (recovered-clock domain)
    wire        rx_pop;                                     // a word popped from the RX FIFO (clk)
    wire [31:0] dg [0:7];
    // XOFF hysteresis in the RX FIFO write domain
    lc_xoff #(.XOFF_ON(XOFF_ON), .XOFF_OFF(XOFF_OFF)) u_xoff (
        .lclk_rx(lclk_rx), .rst_rx(rst_rx), .rxf_count(rxf_count), .xoff(xoff_r));

    generate
    if (ROLE == "A") begin : g_a
        // ---------------- TX: forward lane (64-bit beats) ----------------
        wire txf_full, txf_empty, txf_ren, txf_wen; wire [65:0] txf_rdata;
        lc_txin u_txin (.tx_valid(tx_valid), .txf_full(txf_full), .tx_ready(tx_ready), .txf_wen(txf_wen));
        async_fifo #(.W(66), .AW(9)) u_txfifo (
            .wclk(clk),  .wrst(rst),      .wen(txf_wen), .wdata({tx_last, tx_cnt2, tx_data}), .wfull(txf_full), .wcount(),
            .rclk(lclk), .rrst(rst_lclk), .ren(txf_ren), .rdata(txf_rdata), .rempty(txf_empty));
        wire arq_empty, arq_ren, arq_abort, bnd_fresh; wire [65:0] arq_rdata; wire [7:0] bnd_seq;
        link_arq_tx #(.W(66), .TO_CYCLES(ARQ_TO_CYCLES)) u_arq_tx (
            .clk(lclk), .rst(rst_lclk), .u_empty(txf_empty), .u_data(txf_rdata), .u_ren(txf_ren),
            .f_empty(arq_empty), .f_data(arq_rdata), .f_ren(arq_ren), .abort(arq_abort), .bnd_seq(bnd_seq), .bnd_fresh(bnd_fresh), .far_up(l_far_up), .our_up(l_our_up),
            .ack_stb(l_ack_stb), .ack_nak(l_ack_rec[8]), .ack_seq(l_ack_rec[7:0]),
            .ctl_stb(l_ctl_stb), .ctl_nak(l_ctl_rec[8]), .ctl_seq(l_ctl_rec[7:0]),
            .rewinds(rewinds_l), .timeouts(timeouts_l));
        wire [31:0] tlo, thi; wire tvlo, tvhi, tlast;
        link_fwd_framer u_framer (.clk(lclk), .rst(rst_lclk), .f_empty(arq_empty), .f_data(arq_rdata), .f_ren(arq_ren),
            .abort(arq_abort), .bnd_seq(bnd_seq), .bnd_fresh(bnd_fresh), .xoff(l_far_xoff), .far_up(l_far_up), .fill(l_fill), .lo(tlo), .hi(thi), .valid_lo(tvlo), .valid_hi(tvhi), .last(tlast),
            .tx_pkts(tx_pkts_l), .training(tx_training_l));
        link_fwd_phy_tx u_phy_tx (.lclk(lclk), .lclk90(lclk90), .lclk270(lclk270), .oe(l_oe),
            .lo(tlo), .hi(thi), .valid_lo(tvlo), .valid_hi(tvhi), .last(tlast),
            .xoff(l_our_xoff), .up(l_our_up), .lclk_sense(lclk_sense), .j1(jm1), .j2x(jm2[29:22]));
        // ---------------- RX: backward lane (32-bit words) ----------------
        wire [31:0] rword; wire rv, rl; wire [1:0] rperr;
        link_phy_rx #(.LINK_MHZ(LINK_MHZ), .MMCM_RST_CYCLES(MMCM_RST_CYCLES), .TRAIN_WORDS(TRAIN_WORDS),
                      .SETTLE_CYCLES(SETTLE_CYCLES), .RETRY_CYCLES(RETRY_CYCLES), .SIM_SHIFTER(SIM_SHIFTER)) u_phy_rx (
            .clk(clk), .rst(rst), .rst_rx(rst_rx), .retrain(retrain), .pins(jm2[21:0]), .lclk_rx(lclk_rx), .rx_locked(rx_locked),
            .word(rword), .valid(rv), .last(rl), .xoff(rx_xoff_raw), .up(rx_up_raw), .par_err(rperr),
            .trained(trained_i), .eye_width(eye_width), .phase(phase), .train_cnt(train_cnt));
        wire rxf_full, rxf_empty, rxf_ren, rxf_wen, rx_en; wire [34:0] rxf_rdata;
        wire is_fill;
        lc_rxgate u_rxgate (
            .lclk_rx(lclk_rx), .rst_rx(rst_rx), .trained_i(trained_i), .rv(rv), .rl(rl), .rtype(rword[31:24]),
            .rxf_full(rxf_full), .en(rx_en), .is_fill(is_fill), .rxf_wen(rxf_wen));
        link_rx_diag #(.PW(2)) u_diag (.lclk_rx(lclk_rx), .rst_rx(rst_rx), .en(rx_en), .valid(rv), .last(rl), .fill(is_fill),
            .word(rword), .perr(rperr), .bursts(dg[0]), .bursts_lg(dg[1]), .hist(dg[2]), .last_err(dg[3]), .last_word(dg[4]),
            .fills(dg[5]), .fill_perr(dg[6]), .perrs(dg[7]));
        assign rx_pop = rxf_ren;
        async_fifo #(.W(35), .AW(9)) u_rxfifo (
            .wclk(lclk_rx), .wrst(rst_rx), .wen(rxf_wen), .wdata({rperr, rl, rword}), .wfull(rxf_full), .wcount(rxf_count),
            .rclk(clk),     .rrst(rst),    .ren(rxf_ren), .rdata(rxf_rdata), .rempty(rxf_empty));
        wire [31:0] dfd; wire dfv, dfl, dfh, in_rdy, pabort, pbnd; wire [31:0] phdr;
        link_deframer #(.LOCK_WORDS(LOCK_WORDS), .IDLE_TIMEOUT(IDLE_TIMEOUT)) u_deframer (
            .clk(clk), .rst(rst), .enable(trained_i), .f_empty(rxf_empty), .f_data(rxf_rdata), .f_ren(rxf_ren),
            .rx_valid(dfv), .rx_data(dfd), .rx_last(dfl), .rx_hdr(dfh), .rx_ready(in_rdy),
            .pkt_done(pkt_done), .pkt_ok(pkt_ok), .pkt_abort(pabort), .bnd_seen(pbnd), .pkt_hdr(phdr), .lock(lock_i), .err_drop(err_drop),
            .rx_words(rx_words), .rx_pkts(rx_pkts), .par_errs(par_errs), .crc_errs(crc_errs),
            .seq_errs(seq_errs), .frm_errs(frm_errs), .lock_drops(lock_drops), .par_map(par_map));
        wire [31:0] od; wire oc2;
        link_arq_rx #(.DW(32), .ACK_EVERY(ARQ_ACK_EVERY), .ACK_TO(ARQ_ACK_TO), .NAK_HOLD(ARQ_NAK_HOLD)) u_arq_rx (
            .clk(clk), .rst(rst), .enable(trained_i),
            .in_valid(dfv), .in_data(dfd), .in_cnt2(1'b0), .in_last(dfl), .in_hdr(dfh),
            .pkt_done(pkt_done), .pkt_ok(pkt_ok), .pkt_abort(pabort), .bnd_seen(pbnd), .pkt_hdr(phdr), .in_ready(in_rdy),
            .out_valid(rx_valid), .out_data(od), .out_cnt2(oc2), .out_last(rx_last), .out_hdr(rx_hdr), .out_ready(rx_ready),
            .ack_stb(a_ack_stb), .ack_nak(a_ack_nak), .ack_seq(a_ack_seq),
            .ctl_stb(a_ctl_stb), .ctl_nak(a_ctl_nak), .ctl_seq(a_ctl_seq),
            .disc(disc_c), .naks(naks_c), .good_pkts());
        assign rx_data = {32'd0, od};
        assign rx_cnt2 = 1'b0;
    end else begin : g_b
        // ---------------- TX: backward lane (32-bit words, lo only) ----------------
        wire txf_full, txf_empty, txf_ren, txf_wen; wire [32:0] txf_rdata;
        lc_txin u_txin (.tx_valid(tx_valid), .txf_full(txf_full), .tx_ready(tx_ready), .txf_wen(txf_wen));
        async_fifo #(.W(33), .AW(9)) u_txfifo (
            .wclk(clk),  .wrst(rst),      .wen(txf_wen), .wdata({tx_last, tx_data[31:0]}), .wfull(txf_full), .wcount(),
            .rclk(lclk), .rrst(rst_lclk), .ren(txf_ren), .rdata(txf_rdata), .rempty(txf_empty));
        wire arq_empty, arq_ren, arq_abort, bnd_fresh; wire [32:0] arq_rdata; wire [7:0] bnd_seq;
        link_arq_tx #(.W(33), .TO_CYCLES(ARQ_TO_CYCLES)) u_arq_tx (
            .clk(lclk), .rst(rst_lclk), .u_empty(txf_empty), .u_data(txf_rdata), .u_ren(txf_ren),
            .f_empty(arq_empty), .f_data(arq_rdata), .f_ren(arq_ren), .abort(arq_abort), .bnd_seq(bnd_seq), .bnd_fresh(bnd_fresh), .far_up(l_far_up), .our_up(l_our_up),
            .ack_stb(l_ack_stb), .ack_nak(l_ack_rec[8]), .ack_seq(l_ack_rec[7:0]),
            .ctl_stb(l_ctl_stb), .ctl_nak(l_ctl_rec[8]), .ctl_seq(l_ctl_rec[7:0]),
            .rewinds(rewinds_l), .timeouts(timeouts_l));
        wire [31:0] tword; wire tv, tl;
        link_framer u_framer (.clk(lclk), .rst(rst_lclk), .f_empty(arq_empty), .f_data(arq_rdata), .f_ren(arq_ren),
            .abort(arq_abort), .bnd_seq(bnd_seq), .bnd_fresh(bnd_fresh), .xoff(l_far_xoff), .far_up(l_far_up), .fill(l_fill), .word(tword), .valid(tv), .last(tl), .tx_pkts(tx_pkts_l),
            .training(tx_training_l));
        link_phy_tx u_phy_tx (.lclk(lclk), .lclk90(lclk90), .lclk270(lclk270), .oe(l_oe),
            .word(tword), .valid(tv), .last(tl), .xoff(l_our_xoff), .up(l_our_up),
            .lclk_sense(lclk_sense), .pins(jm2[21:0]));
        // ---------------- RX: forward lane (64-bit beats) ----------------
        wire [31:0] rlo, rhi; wire rvlo, rvhi, rl; wire [3:0] rperr;
        link_fwd_phy_rx #(.LINK_MHZ(LINK_MHZ), .MMCM_RST_CYCLES(MMCM_RST_CYCLES), .TRAIN_WORDS(TRAIN_WORDS),
                          .SETTLE_CYCLES(SETTLE_CYCLES), .RETRY_CYCLES(RETRY_CYCLES), .SIM_SHIFTER(SIM_SHIFTER)) u_phy_rx (
            .clk(clk), .rst(rst), .rst_rx(rst_rx), .retrain(retrain), .j1(jm1), .j2x(jm2[29:22]),
            .lclk_rx(lclk_rx), .rx_locked(rx_locked),
            .lo(rlo), .hi(rhi), .valid_lo(rvlo), .valid_hi(rvhi), .last(rl), .xoff(rx_xoff_raw), .up(rx_up_raw), .par_err(rperr),
            .trained(trained_i), .eye_width(eye_width), .phase(phase), .train_cnt(train_cnt));
        wire rxf_full, rxf_empty, rxf_ren, rxf_wen, rx_en; wire [69:0] rxf_rdata;
        wire is_fill;
        lc_rxgate u_rxgate (
            .lclk_rx(lclk_rx), .rst_rx(rst_rx), .trained_i(trained_i), .rv(rvlo), .rl(rl), .rtype(rlo[31:24]),
            .rxf_full(rxf_full), .en(rx_en), .is_fill(is_fill), .rxf_wen(rxf_wen));
        link_rx_diag #(.PW(4)) u_diag (.lclk_rx(lclk_rx), .rst_rx(rst_rx), .en(rx_en), .valid(rvlo), .last(rl), .fill(is_fill),
            .word(rlo), .perr(rperr), .bursts(dg[0]), .bursts_lg(dg[1]), .hist(dg[2]), .last_err(dg[3]), .last_word(dg[4]),
            .fills(dg[5]), .fill_perr(dg[6]), .perrs(dg[7]));
        assign rx_pop = rxf_ren;
        async_fifo #(.W(70), .AW(9)) u_rxfifo (
            .wclk(lclk_rx), .wrst(rst_rx), .wen(rxf_wen), .wdata({rperr, rl, rvhi, rhi, rlo}), .wfull(rxf_full), .wcount(rxf_count),
            .rclk(clk),     .rrst(rst),    .ren(rxf_ren), .rdata(rxf_rdata), .rempty(rxf_empty));
        wire [63:0] dfd; wire dfv, dfc2, dfl, dfh, in_rdy, pabort, pbnd; wire [31:0] phdr;
        link_fwd_deframer #(.LOCK_WORDS(LOCK_WORDS), .IDLE_TIMEOUT(IDLE_TIMEOUT)) u_deframer (
            .clk(clk), .rst(rst), .enable(trained_i), .f_empty(rxf_empty), .f_data(rxf_rdata), .f_ren(rxf_ren),
            .rx_valid(dfv), .rx_data(dfd), .rx_cnt2(dfc2), .rx_last(dfl), .rx_hdr(dfh), .rx_ready(in_rdy),
            .pkt_done(pkt_done), .pkt_ok(pkt_ok), .pkt_abort(pabort), .bnd_seen(pbnd), .pkt_hdr(phdr), .lock(lock_i), .err_drop(err_drop),
            .rx_words(rx_words), .rx_pkts(rx_pkts), .par_errs(par_errs), .crc_errs(crc_errs),
            .seq_errs(seq_errs), .frm_errs(frm_errs), .lock_drops(lock_drops), .par_map(par_map));
        link_arq_rx #(.DW(64), .ACK_EVERY(ARQ_ACK_EVERY), .ACK_TO(ARQ_ACK_TO), .NAK_HOLD(ARQ_NAK_HOLD)) u_arq_rx (
            .clk(clk), .rst(rst), .enable(trained_i),
            .in_valid(dfv), .in_data(dfd), .in_cnt2(dfc2), .in_last(dfl), .in_hdr(dfh),
            .pkt_done(pkt_done), .pkt_ok(pkt_ok), .pkt_abort(pabort), .bnd_seen(pbnd), .pkt_hdr(phdr), .in_ready(in_rdy),
            .out_valid(rx_valid), .out_data(rx_data), .out_cnt2(rx_cnt2), .out_last(rx_last), .out_hdr(rx_hdr), .out_ready(rx_ready),
            .ack_stb(a_ack_stb), .ack_nak(a_ack_nak), .ack_seq(a_ack_seq),
            .ctl_stb(a_ctl_stb), .ctl_nak(a_ctl_nak), .ctl_seq(a_ctl_seq),
            .disc(disc_c), .naks(naks_c), .good_pkts());
    end
    endgenerate
    assign trained = trained_i;
    assign lock    = lock_i;
    assign disc    = {naks_c, disc_c};

    // ------------------------------------------------------------------ status in clk
    lc_status u_status (
        .clk(clk), .rst(rst), .rx_locked(rx_locked), .rx_up_raw(rx_up_raw), .xoff_r(xoff_r), .tx_training_l(tx_training_l),
        .rx_clk_ok(rx_clk_ok), .far_up(far_up), .training(training), .xoff_events(xoff_events));
    lc_dgsnap u_dgsnap (
        .clk(clk), .dg({dg[7], dg[6], dg[5], dg[4], dg[3], dg[2], dg[1], dg[0]}), .diag(diag));

    // ------------------------------------------------------------------ retrain monitor (clk)
    lc_retrain #(.RELOCK_CYCLES(RELOCK_CYCLES), .RELOCK_WORDS(RELOCK_WORDS),
                                              .RETRAIN_WINDOW(RETRAIN_WINDOW), .RETRAIN_DROPS(RETRAIN_DROPS)) u_retrain (
        .clk(clk), .rst(rst), .trained_i(trained_i), .err_drop(err_drop), .lock_i(lock_i), .rx_pop(rx_pop), .retrain(retrain));

    // ------------------------------------------------------------------ contention guard
    lc_guard #(.GUARD_CYCLES(GUARD_CYCLES), .GUARD_TOGGLES(GUARD_TOGGLES)) u_guard (
        .clk(clk), .rst(rst), .lclk_sense(lclk_sense), .guard_fail(guard_fail), .tx_enabled(tx_enabled));
endmodule
`default_nettype wire
