// br_live — the render engine's in-flight accounting: what is still on its way, per draw-state bank, band slot,
// fragment-core triangle slot and quad_setup slot.
// A quad is counted from its collection (QUAD item complete, ev_col) until it is dropped by early depth (ev_edrop
// ahead of quad_setup, ev_drop at the launch) or its last pixel went to the ROP (ev_fin); per quad_setup slot until
// its results left quad_setup (ev_qso); per FS triangle slot until it finished; per draw-state bank until the bank
// may be reloaded. The events are strobes, registered at their senders.
//   qz_s[i]: band slot i has no live quad and none in the QUAD pipeline (qp_sn[i]: a quad of slot i is in a pipe
//   stage in the NEXT cycle), as a register of the counter's next value. A QUAD taken at cycle t is pushed into the
//   early queue at t + 3 and counted from t + 5, while a BAND item right behind it announces the next band at t + 3
//   and a FRAME_END ends the frame at t + 3 — otherwise the band is flushed with its last quad in the pipe.
//   tsz[i]: FS triangle slot i has no live quad, a register of the next value as well.
//   qs_cnt: the quads in quad_setup per slot (6 bits each, slot i at [i*6 +: 6]).
//   bank_busy[b]: quads of bank b are alive, or its fragments are between the back end and the ROP (tail_b[b]) or in
//   the ROP's pipe (a pipe holds one bank: the ROP is on b and not idle). A bank is reloaded, and the other bank's
//   early-depth window opens, only when it is not busy. ("The ROP is on the active bank" is not enough: after draws
//   A B A the active bank is back on A while B's fragments wait behind a stalled ROP.)
`default_nettype none
module br_live #(
    parameter int NTS = 16,
    localparam int TSW = $clog2(NTS)
)(
    input  wire           clk, rst,
    input  wire           ev_col,   input wire [TSW-1:0] ev_col_ts,   input wire [1:0] ev_col_qs, ev_col_sl, input wire ev_col_bk,
    input  wire           ev_qso,   input wire [1:0] ev_qso_qs,
    input  wire           ev_fin,   input wire [TSW-1:0] ev_fin_ts,   input wire ev_fin_bk,   input wire [1:0] ev_fin_sl,
    input  wire           ev_drop,  input wire [TSW-1:0] ev_drop_ts,  input wire ev_drop_bk,  input wire [1:0] ev_drop_sl,
    input  wire           ev_edrop, input wire [TSW-1:0] ev_edrop_ts, input wire [1:0] ev_edrop_qs, ev_edrop_sl, input wire ev_edrop_bk,
    input  wire [3:0]     qp_sn,
    input  wire [1:0]     tail_b,                // per bank: a fragment of it in the back end's conversion steps or at the ROP's input
    input  wire           rop_bank, rmw_idle,
    output reg  [3:0]     qz_s,
    output reg  [NTS-1:0] tsz,
    output wire [4*6-1:0] qs_cnt_f,
    output wire [1:0]     bank_busy,
    // simulation checks only
    input  wire           chk_ds_wr,             // the state of bank ld_bank is written now
    input  wire           chk_ld_start,          // the load into bank ld_bank starts now
    input  wire           ld_bank,
    input  wire           pipe_empty,            // the ROP's pipe
    input  wire           bm_go_flush,           // the band of slot rs_slot starts its flush
    input  wire [1:0]     rs_slot,
    input  wire [3:0]     chk_qp_inp, chk_qp_take,   // per band slot: a quad of it in a QUAD-pipe stage / being taken
    input  wire [1:0]     chk_qp_bank                // per bank: a quad of it in a QUAD-pipe stage
);
    (* max_fanout = 64 *) reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;
    reg  [15:0] q_live, q_live_b [0:1], q_live_s [0:3]; reg [7:0] ts_cnt [0:NTS-1]; reg [5:0] qs_cnt [0:3];
    for (genvar i = 0; i < 4; i++) begin : QSF assign qs_cnt_f[i*6 +: 6] = qs_cnt[i]; end
    always @(posedge clk) begin
        if (rst_q) begin
            q_live <= 16'd0; q_live_b[0] <= 16'd0; q_live_b[1] <= 16'd0;
            for (int i = 0; i < 4; i++) q_live_s[i] <= 16'd0;
            qz_s <= 4'hF; tsz <= '1;
            for (int i = 0; i < NTS; i++) ts_cnt[i] <= 8'd0;
            for (int i = 0; i < 4; i++) qs_cnt[i] <= 6'd0;
        end else begin
            q_live <= q_live + 16'(ev_col) - 16'(ev_fin) - 16'(ev_drop) - 16'(ev_edrop);
            for (int i = 0; i < 2; i++)
                q_live_b[i] <= q_live_b[i] + 16'(ev_col && ev_col_bk == 1'(i)) - 16'(ev_fin && ev_fin_bk == 1'(i))
                                           - 16'(ev_drop && ev_drop_bk == 1'(i)) - 16'(ev_edrop && ev_edrop_bk == 1'(i));
            for (int i = 0; i < 4; i++) begin : QLS
                reg [15:0] nq;
                nq = q_live_s[i] + 16'(ev_col && ev_col_sl == 2'(i)) - 16'(ev_fin && ev_fin_sl == 2'(i))
                                 - 16'(ev_drop && ev_drop_sl == 2'(i)) - 16'(ev_edrop && ev_edrop_sl == 2'(i));
                q_live_s[i] <= nq;
                qz_s[i] <= (nq == 16'd0) && !qp_sn[i];
            end
            for (int i = 0; i < NTS; i++) begin : TSC             // tsz[i] = ts_cnt[i] == 0, a register of the next value (as qz_s:
                reg [7:0] nt;                                     //   the sequencer reads one flop instead of a 16 : 1 select + compare)
                nt = ts_cnt[i] + 8'(ev_col && ev_col_ts == TSW'(i)) - 8'(ev_fin && ev_fin_ts == TSW'(i))
                               - 8'(ev_drop && ev_drop_ts == TSW'(i)) - 8'(ev_edrop && ev_edrop_ts == TSW'(i));
                ts_cnt[i] <= nt; tsz[i] <= (nt == 8'd0);
            end
            for (int i = 0; i < 4; i++)
                qs_cnt[i] <= qs_cnt[i] + 6'(ev_col && ev_col_qs == 2'(i)) - 6'(ev_qso && ev_qso_qs == 2'(i))
                                       - 6'(ev_edrop && ev_edrop_qs == 2'(i));
        end
    end
    for (genvar b = 0; b < 2; b++) begin : BB
        assign bank_busy[b] = (q_live_b[b] != 16'd0) || tail_b[b] || ((rop_bank == 1'(b)) && !rmw_idle);
    end
    // synthesis translate_off
    always @(posedge clk) if (!rst_q) begin
        if (chk_ds_wr && (q_live_b[ld_bank] != 16'd0 || tail_b[ld_bank] || (rop_bank == ld_bank && !pipe_empty)))
            $fatal(1, "br_live: the state of bank %0d reloaded under its fragments", ld_bank);
        // the registered forms equal the direct ones: qz_s = no quad of the slot alive or in the QUAD pipe
        for (int i = 0; i < 4; i++)
            if (qz_s[i] != ((q_live_s[i] == 16'd0) && !chk_qp_inp[i]))
                $fatal(1, "br_live: qz_s[%0d] %b, q_live_s %0d, in the quad pipe %b", i, qz_s[i], q_live_s[i], chk_qp_inp[i]);
        for (int i = 0; i < NTS; i++)
            if (tsz[i] != (ts_cnt[i] == 8'd0)) $fatal(1, "br_live: tsz[%0d] %b, ts_cnt %0d", i, tsz[i], ts_cnt[i]);
        // a band starts its flush with none of its quads alive: not counted in q_live_s, none in the QUAD pipe, none being
        // taken (the race: the last quad in the pipe while a BAND / FRAME_END behind it lets the flush go)
        if (bm_go_flush) begin
            if (q_live_s[rs_slot] != 16'd0) $fatal(1, "br_live: band slot %0d flushes with %0d live quads", rs_slot, q_live_s[rs_slot]);
            if (chk_qp_take[rs_slot]) $fatal(1, "br_live: band slot %0d flushes while a quad of it is taken", rs_slot);
            if (chk_qp_inp[rs_slot]) $fatal(1, "br_live: band slot %0d flushes with a quad of it in the quad pipe", rs_slot);
        end
        // a draw-state bank is reloaded with no quad of it in the QUAD pipe either (the TRI between them takes >= 8 cycles,
        // the pipe 4: by construction, checked)
        if (chk_ld_start && chk_qp_bank[ld_bank]) $fatal(1, "br_live: bank %0d reloaded with a quad of it in the quad pipe", ld_bank);
    end
    // synthesis translate_on
endmodule
`default_nettype wire
