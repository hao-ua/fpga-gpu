// lbp_tx — link_b_port's TX (backward lane, one 32-bit word per beat), packets never interleave; priority CREDIT,
// RCREDIT, EVENT, STATUS when due, READ_DATA (so a long read cannot starve STATUS: board A declares B gone after 10 ms
// without one):
//   * CREDIT {restarted, sync id} {words taken by the command processor, cumulative} when CREDIT_EVERY words were
//     taken since the last report, CREDIT_DELAY cycles after any smaller change, after a SYNC, and once after
//     reset (restarted = 1 on that first one: board A then synchronises again);
//   * RCREDIT {restarted, sync id} {render beats taken by b_render} by the same rules, but only once a render stream
//     or a SYNC with render count has arrived since reset (board A without 3D never sees one);
//   * STATUS every STATUS_CYCLES: header {L_STATUS, 0, B_LSTAT_WORDS} + the words of `stat` (snapshot);
//   * EVENT {seq, code, a0, a1, a2} from the command processor (one-entry handshake: e_valid / e_ready);
//   * READ_DATA: while r_req, a packet {L_READ_DATA, 0, r_words} + r_words words pulled from r_valid / r_data
//     (the command processor supplies {seq, tag, offset, bytes, data...}; it drops r_req with the last word).
// Ports:
//   tx_*                 valid / ready to link_core; a beat is loaded when the register is free
//   consumed, rs_consumed, sync_id, rs_seen   levels from the accounting and the parser
//   sync_ev, rs_sync_ev  one cycle each from the parser: answer a SYNC with a CREDIT / an RCREDIT
//   e_valid / e_data / e_ready   the event (valid / ready, one entry kept here)
//   r_req, r_words, r_valid / r_data / r_ready   the READ_DATA source (r_ready is combinational)
//   stat                 level, copied when a STATUS packet starts
`default_nettype none
module lbp_tx #(
    parameter int STATUS_CYCLES = 100_000,
    parameter int CREDIT_EVERY  = 256,
    parameter int CREDIT_DELAY  = 200
)(
    input  wire         clk, rst,
    output reg          tx_valid,
    output reg  [63:0]  tx_data,
    output wire         tx_cnt2,
    output reg          tx_last,
    input  wire         tx_ready,
    input  wire [31:0]  consumed,
    input  wire [31:0]  rs_consumed,
    input  wire [6:0]   sync_id,
    input  wire         rs_seen,
    input  wire         sync_ev, rs_sync_ev,
    input  wire         e_valid,
    input  wire [159:0] e_data,                 // {a2, a1, a0, code, seq}
    output wire         e_ready,
    input  wire         r_req,
    input  wire [15:0]  r_words,
    input  wire         r_valid,
    input  wire [31:0]  r_data,
    output wire         r_ready,
    input  wire [fb_pkg::B_LSTAT_WORDS*32-1:0] stat
);
    import fb_pkg::*;
    assign tx_cnt2 = 1'b0;

    typedef enum logic [2:0] {X_IDLE, X_STAT, X_EV, X_RD, X_CRED, X_RCRED} xst_t;
    xst_t       xs;
    reg  [31:0] st_t;
    reg  [4:0]  xi;                             // payload word index (STATUS: B_LSTAT_WORDS <= 32)
    reg  [15:0] ri;
    reg  [B_LSTAT_WORDS*32-1:0] snap;
    reg  [159:0] ev;
    reg          ev_full;
    reg  [31:0] reported, cr_val;
    reg  [15:0] cr_t;
    reg         cr_force;                       // after reset (restarted) and after a SYNC
    reg         restarted;                      // no CREDIT sent since reset
    reg  [7:0]  cr_w0;                          // {restarted, sync id} of the CREDIT being sent
    wire [31:0] cr_diff = consumed - reported;
    wire        cr_due_c = cr_force || ((cr_diff != 0) && (cr_diff >= CREDIT_EVERY || cr_t >= CREDIT_DELAY));
    // render credit (RCREDIT): the same rules, only once a render stream was seen
    reg  [31:0] rs_reported, rs_val; reg [15:0] rs_t; reg rs_force, rs_restarted; reg [7:0] rs_w0;
    wire [31:0] rs_diff = rs_consumed - rs_reported;
    wire        rs_due_c = rs_seen && (rs_force || ((rs_diff != 0) && (rs_diff >= CREDIT_EVERY || rs_t >= CREDIT_DELAY)));
    // the due decisions are REGISTERS (timing at 120 MHz: the 32-bit difference -> compare would sit in the clock enable
    // of the status snapshot and every other X_IDLE branch), trusted only after
    // a full X_IDLE cycle (idle_d: `reported` moves in the last cycle of a credit, so the first idle cycle's value is stale);
    // a credit may thus go out one cycle later
    reg         cr_due_r, rs_due_r, idle_d;
    always @(posedge clk) begin cr_due_r <= cr_due_c; rs_due_r <= rs_due_c; idle_d <= (xs == X_IDLE); end
    wire        cr_due = cr_due_r & idle_d, rs_due = rs_due_r & idle_d;
    assign e_ready = !ev_full;
    wire        out_free = !tx_valid || tx_ready;
    assign r_ready = (xs == X_RD) && out_free && ri != 0;
    always @(posedge clk) begin
        if (tx_valid && tx_ready) tx_valid <= 1'b0;
        if (rst) begin
            xs <= X_IDLE; tx_valid <= 1'b0; st_t <= 0; ev_full <= 1'b0; ri <= 0; reported <= 0; cr_t <= 0;
            cr_force <= 1'b1; restarted <= 1'b1; rs_reported <= 0; rs_t <= 0; rs_force <= 1'b1; rs_restarted <= 1'b1;
        end else begin
            if (e_valid && !ev_full) begin ev <= e_data; ev_full <= 1'b1; end
            if (st_t != 32'hFFFFFFFF) st_t <= st_t + 1;
            if (cr_diff == 0) cr_t <= 0; else if (cr_t != 16'hFFFF) cr_t <= cr_t + 1;
            if (rs_diff == 0) rs_t <= 0; else if (rs_t != 16'hFFFF) rs_t <= rs_t + 1;
            case (xs)
                X_IDLE: if (out_free) begin
                    if (cr_due) begin                   // the id and the count of the same cycle
                        tx_valid <= 1'b1; tx_data <= {32'h0, L_CREDIT, 8'h00, 16'd2}; tx_last <= 1'b0;
                        cr_val <= consumed; cr_w0 <= {restarted, sync_id}; xi <= 0; xs <= X_CRED;
                        cr_force <= 1'b0; restarted <= 1'b0;
                    end else if (rs_due) begin
                        tx_valid <= 1'b1; tx_data <= {32'h0, L_RCREDIT, 8'h00, 16'd2}; tx_last <= 1'b0;
                        rs_val <= rs_consumed; rs_w0 <= {rs_restarted, sync_id}; xi <= 0; xs <= X_RCRED;
                        rs_force <= 1'b0; rs_restarted <= 1'b0;
                    end else if (ev_full) begin
                        tx_valid <= 1'b1; tx_data <= {32'h0, L_EVENT, 8'h00, 16'd5}; tx_last <= 1'b0; xi <= 0; xs <= X_EV;
                    end else if (st_t >= STATUS_CYCLES) begin
                        tx_valid <= 1'b1; tx_data <= {32'h0, L_STATUS, 8'h00, 16'(B_LSTAT_WORDS)}; tx_last <= 1'b0;
                        snap <= stat; xi <= 0; st_t <= 0; xs <= X_STAT;
                    end else if (r_req && r_words != 0) begin
                        tx_valid <= 1'b1; tx_data <= {32'h0, L_READ_DATA, 8'h00, r_words}; tx_last <= 1'b0;
                        ri <= r_words; xs <= X_RD;
                    end
                end
                X_CRED: if (out_free) begin
                    if (xi == 5'd0) begin
                        tx_valid <= 1'b1; tx_data <= {32'h0, 24'h0, cr_w0}; tx_last <= 1'b0; xi <= 5'd1;
                    end else begin
                        tx_valid <= 1'b1; tx_data <= {32'h0, cr_val}; tx_last <= 1'b1;
                        reported <= cr_val; cr_t <= 0; xs <= X_IDLE;
                    end
                end
                X_RCRED: if (out_free) begin
                    if (xi == 5'd0) begin
                        tx_valid <= 1'b1; tx_data <= {32'h0, 24'h0, rs_w0}; tx_last <= 1'b0; xi <= 5'd1;
                    end else begin
                        tx_valid <= 1'b1; tx_data <= {32'h0, rs_val}; tx_last <= 1'b1;
                        rs_reported <= rs_val; rs_t <= 0; xs <= X_IDLE;
                    end
                end
                X_RD: if (r_valid && r_ready) begin
                    tx_valid <= 1'b1; tx_data <= {32'h0, r_data}; tx_last <= (ri == 16'd1);
                    ri <= ri - 16'd1;
                    if (ri == 16'd1) xs <= X_IDLE;
                end
                X_STAT: if (out_free) begin
                    tx_valid <= 1'b1; tx_data <= {32'h0, snap[xi*32 +: 32]};
                    tx_last <= (xi == 5'(B_LSTAT_WORDS - 1)); xi <= xi + 5'd1;
                    if (xi == 5'(B_LSTAT_WORDS - 1)) xs <= X_IDLE;
                end
                X_EV: if (out_free) begin
                    tx_valid <= 1'b1; tx_data <= {32'h0, ev[xi*32 +: 32]};
                    tx_last <= (xi == 5'd4); xi <= xi + 5'd1;
                    if (xi == 5'd4) begin xs <= X_IDLE; ev_full <= 1'b0; end
                end
                default: xs <= X_IDLE;
            endcase
            if (sync_ev) cr_force <= 1'b1;              // after the case: a SYNC taken now is answered next
            if (rs_sync_ev) rs_force <= 1'b1;
        end
    end
endmodule
`default_nettype wire
