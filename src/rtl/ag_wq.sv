// ag_wq — the geometry stage's write queue (a part of a_geom): the triangle records' bursts (a_setup's record writer)
// and the bin lists' lines (tri_binner2) in ONE FIFO in front of ONE mem_arb write port. Neither writer waits for the
// memory arbiter: a burst is taken as long as the queue has room and goes to the DDR in the order it was taken.
// Whoever reads that memory (the render side, a read-back) starts only once busy is low.
// Ports, by neighbour:
//   a_setup      rec_valid with rec_addr (app_addr units, burst aligned) and rec_data: one burst of a record; rec_ready
//                (level, a register: the queue has room). The record writer is given this one signal as its command
//                ready and its data ready, so its command and its data beat go in the same cycle: the pair is a burst
//                (rec_cmd, its command, is only compared with rec_valid in simulation);
//   tri_binner2  bin_valid with bin_addr, bin_data, bin_lanes (the lanes — 8-byte entries — of the line to write);
//                bin_ready: room and no record burst in this cycle (the record's goes first);
//   ag_ctl       busy (level, from registers): a burst is queued or on the port;
//   mem_arb      the write master w_*: one burst at a time on the port, its command never ahead of its data; w_req
//                while anything is queued, so the port keeps the write channel for a run of bursts.
`default_nettype none
module ag_wq #(
    parameter int AW = 9                        // the queue holds 2**AW bursts
)(
    input  wire         clk, rst,
    input  wire         rec_valid, rec_cmd,
    input  wire [28:0]  rec_addr,
    input  wire [255:0] rec_data,
    output wire         rec_ready,
    input  wire         bin_valid,
    input  wire [28:0]  bin_addr,
    input  wire [255:0] bin_data,
    input  wire [3:0]   bin_lanes,
    output wire         bin_ready,
    output wire         busy,
    output wire         w_req, w_en,
    output reg  [28:0]  w_addr,
    output reg  [255:0] w_data,
    output wire [31:0]  w_mask,
    output wire         w_wren, w_wend,
    input  wire         w_rdy, w_wdf_rdy
);
    // the part's own reset register: one cycle behind the input
    reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;

    // ---- the queue: {lanes, address without its three zero bits, data}
    localparam int FW = 4 + 26 + 256;
    wire          full, f_v; wire [AW+1:0] f_cnt; wire [FW-1:0] f_d;
    assign rec_ready = ~full;
    assign bin_ready = ~full & ~rec_valid;
    wire          f_wen = (rec_valid | bin_valid) & ~full;
    wire [FW-1:0] f_wd  = rec_valid ? {4'hF, rec_addr[28:3], rec_data} : {bin_lanes, bin_addr[28:3], bin_data};
    reg           o_v;                           // a burst is on the port
    wire          f_ren = f_v & ~o_v;
    sfifo #(.W(FW), .AW(AW), .RAM_STYLE("block")) u_f (.clk(clk), .rst(rst_q), .wen(f_wen), .wdata(f_wd), .full(full),
        .count(f_cnt), .ren(f_ren), .rdata(f_d), .rvalid(f_v));

    // ---- the port: the burst's command and its data beat, each until it is accepted
    reg       cmd_ack, wdf_ack; reg [3:0] o_lanes;
    assign w_wren = o_v & ~wdf_ack;
    assign w_wend = w_wren;
    assign w_en   = o_v & ~cmd_ack;              // (its data is offered in the same cycle or has gone)
    assign w_req  = o_v | f_v;
    assign w_mask = {{8{~o_lanes[3]}}, {8{~o_lanes[2]}}, {8{~o_lanes[1]}}, {8{~o_lanes[0]}}};
    assign busy   = o_v | (f_cnt != '0);
    wire c_go = w_en & w_rdy, d_go = w_wren & w_wdf_rdy;
    always @(posedge clk) begin
        if (f_ren) begin o_lanes <= f_d[FW-1 -: 4]; w_addr <= {f_d[256 +: 26], 3'd0}; w_data <= f_d[255:0]; end
        if (rst_q) begin o_v <= 1'b0; cmd_ack <= 1'b0; wdf_ack <= 1'b0; end
        else if (f_ren) begin o_v <= 1'b1; cmd_ack <= 1'b0; wdf_ack <= 1'b0; end
        else if (o_v) begin
            if (c_go) cmd_ack <= 1'b1;
            if (d_go) wdf_ack <= 1'b1;
            if ((cmd_ack | c_go) & (wdf_ack | d_go)) o_v <= 1'b0;
        end
    end
    // synthesis translate_off
    always @(posedge clk) if (!rst_q) begin
        if (rec_valid && rec_ready && !rec_cmd) $fatal(1, "ag_wq: a record's data beat without its command");
        if (rec_cmd && rec_ready && !rec_valid) $fatal(1, "ag_wq: a record's command without its data beat");
        if (rec_valid && rec_addr[2:0] != 3'd0) $fatal(1, "ag_wq: a record burst at address %h", rec_addr);
        if (bin_valid && bin_addr[2:0] != 3'd0) $fatal(1, "ag_wq: a bin line at address %h", bin_addr);
    end
    // synthesis translate_on
endmodule
`default_nettype wire
