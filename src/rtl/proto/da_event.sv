// da_event — board A's dispatcher, the EVENT sender (fb_reply channel 3): one EVENT datagram of six words
// {hdr, seq, {sub-message index, code}, a0, a1, a2} per event the sequencer raises, and the error statistics.
//   s_event (level): the sequencer is in its event phase; e_* (levels, stable through it): the code, the error flag
//   and the three argument words; mseq / sub_idx: the command's.
//   On the phase's first cycle the words are latched and ev_pend rises (ev_req = ev_valid = ev_pend); the channel
//   takes them on ev_ready and ends the datagram with ev_done, which drops ev_pend (the sequencer leaves the phase).
`default_nettype none
module da_event (
    input  wire          clk, rst,
    input  wire          s_event,
    input  wire          e_is_err,
    input  wire [7:0]    e_code,
    input  wire [31:0]   e_a0, e_a1, e_a2,
    input  wire [31:0]   mseq,
    input  wire [7:0]    sub_idx,
    output reg           ev_pend,
    // reply channel: EVENT
    output wire          ev_req,
    output wire [15:0]   ev_len,
    output wire          ev_valid,
    output wire [31:0]   ev_data,
    input  wire          ev_ready, ev_done,
    // statistics
    output reg  [31:0]   c_errs, last_err, last_err_seq
);
    import fb_pkg::*;
    (* keep = "true" *) reg rst_q = 1'b1;                      // the part's own copy
    always @(posedge clk) rst_q <= rst;

    reg  [31:0] ev_w [0:5]; reg [2:0] ev_i;
    assign ev_req   = ev_pend;
    assign ev_len   = 16'd24;
    assign ev_valid = ev_pend;
    assign ev_data  = ev_w[ev_i];

    always @(posedge clk) begin
        if (rst_q) begin
            ev_pend <= 1'b0;
            c_errs <= 0; last_err <= 0; last_err_seq <= 0;
        end else begin
            if (s_event) begin
                if (!ev_pend) begin
                    ev_pend <= 1'b1; ev_i <= 0;
                    ev_w[0] <= hdr_w0(R_EVENT); ev_w[1] <= mseq; ev_w[2] <= {16'h0, sub_idx, e_code};
                    ev_w[3] <= e_a0; ev_w[4] <= e_a1; ev_w[5] <= e_a2;
                    if (e_is_err) begin
                        c_errs <= c_errs + 1; last_err <= {e_a0[7:0], e_a1[7:0], 16'h0}; last_err_seq <= mseq;
                    end
                end else begin
                    if (ev_valid && ev_ready) ev_i <= ev_i + 1'b1;
                    if (ev_done) begin ev_pend <= 1'b0; end
                end
            end
        end
    end
endmodule
`default_nettype wire
