// lap_tx — link_a_port's TX packer: the forward lane's output register and the packets on it (64-bit beats {hi, lo},
// words in the order lo, hi), one at a time, in this priority at a packet boundary:
//   CURSOR {y, x} (the latest position, one beat), SYNC {id} {render beats sent, CMD words sent} (when the credit
//   sync asks for one), CMD (header + the dispatcher's word stream, when it fits the credit), RSTREAM (header beat, then
//   up to RS_PKT beats of the render queue, under the render credit), IDLE (header only, after IDLE_CYCLES without a
//   transmitted beat).
// Ports:
//   tx_*                 valid / ready to link_core; a beat is loaded when the register is free (out_free)
//   f_*                  valid / ready word stream from the dispatcher (f_len on the first word, f_last on the last);
//                        f_ready is combinational
//   cur_valid / cur_pos  strobe + data
//   ys, next_id, synced, room, rs_room   levels from the credit sync and the registered credit
//   sync_start           one cycle, combinational: a SYNC packet starts in this cycle (to the credit sync and the
//                        render queue); sync_go is the same strobe a cycle later, registered
//   rsf_v / rsf_d / rsf_cnt   the render packet FIFO's head (first word falls through) and fill; rs_take pops it:
//                        combinational, one beat slot of the RSTREAM packet goes out (a zero beat when the FIFO was
//                        emptied by an abort)
//   ra_take              strobe: a beat entered the packet FIFO (restarts the short-packet timer)
//   sent, rs_sent, c_*   counters (levels)
`default_nettype none
module lap_tx #(
    parameter int IDLE_CYCLES     = 100_000,
    parameter int RS_PKT          = 64,
    parameter int RS_FLUSH_CYCLES = 32
)(
    input  wire         clk, rst,
    output reg          tx_valid,
    output reg  [63:0]  tx_data,
    output reg          tx_cnt2,
    output reg          tx_last,
    input  wire         tx_ready,
    input  wire         f_valid,
    input  wire [31:0]  f_data,
    input  wire [15:0]  f_len,
    input  wire         f_last,
    output wire         f_ready,
    input  wire         rs_abort,
    input  wire         cur_valid,
    input  wire [31:0]  cur_pos,
    input  wire [2:0]   ys,
    input  wire [6:0]   next_id,
    input  wire         synced,
    input  wire [12:0]  room,
    input  wire [11:0]  rs_room,
    input  wire         rsf_v,
    input  wire [63:0]  rsf_d,
    input  wire [8:0]   rsf_cnt,
    input  wire         ra_take,
    output wire         sync_start,
    output wire         rs_take,
    output reg          sync_go,
    output reg  [31:0]  sent,
    output reg  [31:0]  c_cur_sent, c_credit_wait, c_sync,
    output reg  [31:0]  rs_sent,
    output reg  [31:0]  c_rs_pkts,
    output reg  [31:0]  c_rs_wait
);
    import fb_pkg::*;
    import lap_pkg::*;

    typedef enum logic [2:0] {T_IDLE, T_BODY, T_KEEP, T_SYNC, T_RS} tst_t;
    tst_t       ts;
    reg  [31:0] idle_t;
    reg         hold_v;                     // a lo word waiting for its hi partner
    reg  [31:0] hold_w;
    reg  [31:0] sync_w, sync_rs;            // SYNC w1 / w2: the CMD words / render beats sent before it
    reg         cur_pend;
    reg  [31:0] cur_w;
    wire        out_free = !tx_valid || tx_ready;
    reg         rs_pad;                         // aborted mid-packet: the remaining beats go out as NOPs
    assign      rs_take = (ts == T_RS) && out_free && (rsf_v || rs_pad);
    reg  [7:0]  rs_idle_t;                      // cycles since the last beat went into the packet FIFO
    reg  [6:0]  rs_n;                           // beats left in the packet being sent
    wire [8:0]  rs_avail = rsf_cnt;             // (a pop is seen by the count the next cycle; T_IDLE never pops)
    wire [6:0]  rs_fit   = (rs_room > RS_PKT) ? 7'(RS_PKT) : 7'(rs_room);
    wire [6:0]  rs_take_n = (rs_avail > {2'b00, rs_fit}) ? rs_fit : 7'(rs_avail);
    wire        rs_want  = (rs_avail != 0) && (rs_avail >= RS_PKT || rs_idle_t >= RS_FLUSH_CYCLES) && (rs_room != 0);   // never a packet of 0 beats
    wire        fits = synced && (f_len <= {3'h0, room});
    assign      sync_start = (ts == T_IDLE) && out_free && !cur_pend && (ys == Y_FLUSH || ys == Y_SYNC);
    // a packet starts (header + first word) when it fits B's buffer and no cursor update is waiting
    wire        start_ok = (ts == T_IDLE) && !cur_pend && fits;
    // a word is taken when the output register can take the beat it completes
    assign f_ready = out_free && (start_ok || (ts == T_BODY));

    always @(posedge clk) begin
        if (tx_valid && tx_ready) tx_valid <= 1'b0;
        if (rst) begin
            ts <= T_IDLE; tx_valid <= 1'b0; hold_v <= 1'b0; idle_t <= 0; cur_pend <= 1'b0; sent <= 0;
            rs_pad <= 1'b0; sync_go <= 1'b0;
            c_cur_sent <= 0; c_credit_wait <= 0; c_sync <= 0; rs_sent <= 0; c_rs_pkts <= 0; rs_idle_t <= 0; rs_n <= 0;
            c_rs_wait <= 0;
        end else begin
            sync_go <= sync_start;
            if (rs_avail != 0 && (rs_room == 0 || !synced)) c_rs_wait <= c_rs_wait + 1;   // render beats wait for B's credit
            if (rs_abort && ts == T_RS) rs_pad <= 1'b1;             // finish the announced packet with NOP beats
            if (tx_valid && tx_ready) idle_t <= 0;
            else if (idle_t != 32'hFFFFFFFF) idle_t <= idle_t + 1;
            if (ra_take) rs_idle_t <= 0;
            else if (rs_idle_t != 8'hFF) rs_idle_t <= rs_idle_t + 1;
            case (ts)
                T_IDLE: if (out_free) begin
                    if (cur_pend) begin                         // cursor position: one beat, header + {y, x}
                        tx_valid <= 1'b1; tx_data <= {cur_w, L_CURSOR, 8'h00, 16'd1}; tx_cnt2 <= 1'b1; tx_last <= 1'b1;
                        cur_pend <= 1'b0; c_cur_sent <= c_cur_sent + 1;
                    end else if (ys == Y_FLUSH || ys == Y_SYNC) begin     // credit sync: header + {id}, then {render beats sent, sent}
                        tx_valid <= 1'b1; tx_data <= {25'h0, (ys == Y_SYNC) ? next_id : 7'd0, L_SYNC, 8'h00, 16'd3};
                        tx_cnt2 <= 1'b1; tx_last <= 1'b0; sync_w <= sent; sync_rs <= rs_sent; ts <= T_SYNC; c_sync <= c_sync + 1;
                    end else if (f_valid && fits) begin         // header + first payload word
                        tx_valid <= 1'b1; tx_data <= {f_data, L_CMD, 8'h00, f_len}; tx_cnt2 <= 1'b1;
                        tx_last <= f_last; ts <= f_last ? T_IDLE : T_BODY;
                        sent <= sent + {16'h0, f_len};
                    end else if (synced && rs_want) begin       // a render packet: header beat {0, header}, then the beats
                        tx_valid <= 1'b1; tx_data <= {32'h0, L_RSTREAM, 8'h00, 16'd1 + 16'(rs_take_n) * 16'd2}; tx_cnt2 <= 1'b1;
                        tx_last <= 1'b0; rs_n <= rs_take_n; rs_sent <= rs_sent + 32'(rs_take_n); c_rs_pkts <= c_rs_pkts + 1;
                        ts <= T_RS;
                    end else if (f_valid) begin
                        c_credit_wait <= c_credit_wait + 1;     // cycles waiting for credit (or its sync)
                    end else if (idle_t >= IDLE_CYCLES) begin
                        tx_valid <= 1'b1; tx_data <= {32'h0, L_IDLE, 8'h00, 16'h0}; tx_cnt2 <= 1'b0; tx_last <= 1'b1;
                        idle_t <= 0;
                    end
                end
                T_BODY: if (out_free && f_valid) begin
                    if (!hold_v && !f_last) begin hold_v <= 1'b1; hold_w <= f_data; end
                    else if (!hold_v) begin                     // last word alone
                        tx_valid <= 1'b1; tx_data <= {32'h0, f_data}; tx_cnt2 <= 1'b0; tx_last <= 1'b1; ts <= T_IDLE;
                    end else begin
                        tx_valid <= 1'b1; tx_data <= {f_data, hold_w}; tx_cnt2 <= 1'b1; tx_last <= f_last;
                        hold_v <= 1'b0; if (f_last) ts <= T_IDLE;
                    end
                end
                T_SYNC: if (out_free) begin
                    tx_valid <= 1'b1; tx_data <= {sync_rs, sync_w}; tx_cnt2 <= 1'b1; tx_last <= 1'b1; ts <= T_IDLE;
                end
                T_RS: if (rs_take) begin                            // one beat per cycle (a NOP beat while padding after an abort)
                    tx_valid <= 1'b1; tx_data <= rsf_v ? rsf_d : 64'h0; tx_cnt2 <= 1'b1; tx_last <= (rs_n == 7'd1);
                    rs_n <= rs_n - 7'd1;
                    if (rs_n == 7'd1) begin ts <= T_IDLE; rs_pad <= 1'b0; end
                end
                default: ts <= T_IDLE;
            endcase
            if (cur_valid) begin cur_pend <= 1'b1; cur_w <= cur_pos; end     // newest position wins
        end
    end
endmodule
`default_nettype wire
