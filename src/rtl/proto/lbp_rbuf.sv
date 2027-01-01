// lbp_rbuf — link_b_port's render buffer: 2048 beats in TWO interleaved banks (even / odd beats by arrival, 1024
// each — four RAMB36, as many as a single 2048-beat FIFO): the head bank's output is the oldest beat, the other
// bank's the one after it, so b_render sees two beats at once and may take one or both. wpar / rpar: the bank the next
// beat is written to / read from. A SYNC carrying the render count empties the buffer.
// Ports:
//   rs_take + rx_data    strobe + data: write a beat; rsf_full level (either bank full)
//   rs_sync              strobe: empty the buffer (resets both banks and the parities; wins over a write and a read)
//   rs_valid / rs_data, rs_valid2 / rs_data2   the head beat and the beat after it (first word falls through);
//                        rs_ready takes the head, rs_take2 both
//   rs_pop, rs_pop2      strobes: the head beat leaves; the beat after it too
`default_nettype none
module lbp_rbuf (
    input  wire         clk, rst,
    input  wire         rs_take,
    input  wire [63:0]  rx_data,
    input  wire         rs_sync,
    output wire         rsf_full,
    output wire         rs_valid, rs_valid2,
    output wire [63:0]  rs_data, rs_data2,
    input  wire         rs_ready, rs_take2,
    output wire         rs_pop, rs_pop2
);
    wire        rsf_full0, rsf_full1; wire [11:0] rsf_cnt0, rsf_cnt1;
    assign      rsf_full = rsf_full0 | rsf_full1;
    wire [12:0] rsf_cnt  = 13'(rsf_cnt0) + 13'(rsf_cnt1);
    reg         wpar, rpar;
    assign      rs_pop  = rs_valid && (rs_ready || rs_take2);           // the head beat leaves
    assign      rs_pop2 = rs_valid && rs_valid2 && rs_take2;            // the beat after it too
    wire        rsv0, rsv1; wire [63:0] rsd0, rsd1;
    sfifo #(.W(64), .AW(10), .RAM_STYLE("block")) u_rs0 (.clk(clk), .rst(rst | rs_sync), .wen(rs_take && !rs_sync && !wpar), .wdata(rx_data),
        .full(rsf_full0), .count(rsf_cnt0), .ren(!rs_sync && (rpar ? rs_pop2 : rs_pop)), .rdata(rsd0), .rvalid(rsv0));
    sfifo #(.W(64), .AW(10), .RAM_STYLE("block")) u_rs1 (.clk(clk), .rst(rst | rs_sync), .wen(rs_take && !rs_sync && wpar), .wdata(rx_data),
        .full(rsf_full1), .count(rsf_cnt1), .ren(!rs_sync && (rpar ? rs_pop : rs_pop2)), .rdata(rsd1), .rvalid(rsv1));
    assign rs_valid  = rpar ? rsv1 : rsv0;  assign rs_data  = rpar ? rsd1 : rsd0;
    assign rs_valid2 = rpar ? rsv0 : rsv1;  assign rs_data2 = rpar ? rsd0 : rsd1;
    always @(posedge clk) begin
        if (rst | rs_sync) begin wpar <= 1'b0; rpar <= 1'b0; end
        else begin
            if (rs_take) wpar <= ~wpar;
            if (rs_pop && !rs_pop2) rpar <= ~rpar;                      // two beats taken: the parity stays
        end
    end
    wire _unused = &{1'b0, rsf_cnt};
endmodule
`default_nettype wire
