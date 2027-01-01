// cmd_b_event — the command processor's event sender: the EVENT output register, the outstanding present and the
// present-done report.
//   ev_go sends the finished command's event (ev_word) when the channel is free and no present-done report waits; the
//   controller asks only then (its event state waits for !e_valid && !pd_v).
//   pres_new records a present (the controller's PRESENT has passed its checks): a present still waiting to become
//   current is reported as dropped, the new one waits. When the display reports this processor's present current
//   (pres_done with cur_tag bit 31), the waiting present becomes a present-done report; a report goes out whenever the
//   channel is free.
`default_nettype none
module cmd_b_event
    import fb_pkg::*;
(
    input  wire          clk, rst,
    // the command's event
    input  wire          ev_go,
    input  wire [159:0]  ev_word,
    // PRESENT: a new present, its sequence number, sub-message index, frame id and hold flag
    input  wire          pres_new,
    input  wire [31:0]   pres_seq, pres_fid,
    input  wire [7:0]    pres_sub,
    input  wire          pres_hold,
    // the display: the frame counter, a present became current (and whose: cur_tag bit 31 = this processor's)
    input  wire [31:0]   frames,
    input  wire          pres_done,
    input  wire          cur_mine,
    // EVENT channel
    output reg           e_valid,
    output reg  [159:0]  e_data,
    input  wire          e_ready,
    // a present waits to become current / a present-done report waits for the channel
    output reg           op_v,
    output reg           pd_v
);
    reg rst_q = 1'b1;                                // the part's own reset register (rst = the processor's reset input)
    always @(posedge clk) rst_q <= rst;
    reg [31:0] op_seq, op_fid; reg op_hold; reg [7:0] op_sub;
    reg [31:0] pd_seq, pd_fid, pd_frames, pd_dropped; reg [7:0] pd_sub;
    always @(posedge clk) begin
        if (e_valid && e_ready) e_valid <= 1'b0;
        if (rst_q) begin
            e_valid <= 1'b0; op_v <= 1'b0; pd_v <= 1'b0;
        end else begin
            // present completion (the image became current)
            if (pres_done && cur_mine && op_v) begin
                pd_v <= 1'b1; pd_seq <= op_seq; pd_sub <= op_sub; pd_fid <= op_fid; pd_frames <= frames; pd_dropped <= 0; op_v <= 1'b0;
            end
            if (ev_go) e_valid <= 1'b1;
            if (ev_go) e_data <= ev_word;
            if (pres_new) begin
                // a present still waiting is replaced: report it as dropped
                if (op_v) begin pd_v <= 1'b1; pd_seq <= op_seq; pd_sub <= op_sub; pd_fid <= op_fid; pd_frames <= frames; pd_dropped <= 1; end
                op_v <= 1'b1; op_seq <= pres_seq; op_sub <= pres_sub; op_fid <= pres_fid; op_hold <= pres_hold;
            end
            // present-done reports go out whenever the channel is free (they may complete at any later vsync)
            if (pd_v && !e_valid) begin
                e_valid <= 1'b1; e_data <= {pd_dropped, pd_frames, pd_fid, {16'h0, pd_sub, EV_PRESENT}, pd_seq};
                pd_v <= 1'b0;
            end
        end
    end
    wire _unused = &{1'b0, op_hold};
endmodule
`default_nettype wire
