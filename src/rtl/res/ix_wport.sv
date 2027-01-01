// ix_wport — img_xfer's destination write: the burst FIFO and the memory arbiter's write port. A burst's data beat goes
// first, then its command; a data beat may go up to two ahead of the commands (the command of one burst and the data
// of the next in one cycle: a burst a cycle).
//   run          level from ix_cmd: a command runs (the issue only moves then)
//   bf_wen / bf_wd   push port from stage F: {burst address, byte mask (1 = keep), data}
//   bf_cnt       level: the FIFO's fill (stage F holds the stages before it back)
//   w_req / w_en / w_addr / w_rdy, w_wren / w_wend / w_data / w_mask / w_wdf_rdy   the arbiter's write port
//   wp_idle      level: no burst is on its way into the FIFO or in it, and every data beat's command was accepted
`default_nettype none
module ix_wport (
    input  wire         clk, rst,
    input  wire         run,
    input  wire         bf_wen,
    input  wire [312:0] bf_wd,
    output wire [5:0]   bf_cnt,
    output wire         w_req, w_en,
    output wire [28:0]  w_addr,
    output wire [255:0] w_data,
    output wire [31:0]  w_mask,
    output wire         w_wren, w_wend,
    input  wire         w_rdy, w_wdf_rdy,
    output wire         wp_idle
);
    reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;

    wire         bf_v; wire [312:0] bf_d; wire bf_pop;
    sfifo #(.W(313), .AW(4), .RAM_STYLE("block")) u_bf (.clk(clk), .rst(rst_q), .wen(bf_wen), .wdata(bf_wd),      // block RAM (210 LUT as LUTRAM; same cycles)
        .full(), .count(bf_cnt), .ren(bf_pop), .rdata(bf_d), .rvalid(bf_v));
    // issue: a burst's data beat, then its command; a data beat may go up to two ahead of the commands (the command of
    // one burst and the data of the next in one cycle: a burst a cycle)
    reg          dat_i, cmd_i;                    // the queue place of the next data beat's burst / of the next command
    reg  [24:0]  cmd_q [0:1];                     // the bursts of data beats sent ahead of their commands
    reg          ah_nz, ah_2;                     // one or two data beats are ahead / two are
    assign w_wren = bf_v && !ah_2;
    assign w_wend = w_wren;
    assign w_data = bf_d[255:0];
    assign w_mask = bf_d[287:256];
    assign bf_pop = w_wren && w_wdf_rdy;
    assign w_en   = ah_nz;
    assign w_addr = {1'b0, cmd_q[cmd_i], 3'b000};
    assign w_req  = bf_v || ah_nz;
    assign wp_idle = bf_cnt == 6'd0 && !bf_wen && !ah_nz;
    wire         c_acc = w_en && w_rdy;

    always @(posedge clk) begin
        if (rst_q) begin dat_i <= 1'b0; cmd_i <= 1'b0; ah_nz <= 1'b0; ah_2 <= 1'b0; end
        else if (run) begin
            if (bf_pop) begin dat_i <= !dat_i; cmd_q[dat_i] <= bf_d[312:288]; end
            if (c_acc)  cmd_i <= !cmd_i;
            if (bf_pop && !c_acc)      begin ah_nz <= 1'b1; ah_2 <= ah_nz; end
            else if (c_acc && !bf_pop) begin ah_nz <= ah_2; ah_2 <= 1'b0; end
        end
    end
endmodule
`default_nettype wire
