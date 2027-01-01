// gc_rdata — the one-chip core's READ_DATA sender for the pixel side. The command processor offers each chunk as
// r_words words {seq, tag, offset, bytes, data...} while it holds r_req. The four prefix words are taken first, then
// the host datagram {header, seq, tag, offset, data...} goes out through an fb_reply source, its data words taken
// from the command processor as the reply writer takes them.
// Ports:
//   r_req, r_valid / r_data / r_ready   the chunk (r_req held to its last word)
//   rd_req / rd_len / rd_valid / rd_data / rd_ready / rd_done   the fb_reply source: request held until done
//   c_rd                 datagrams sent (level)
`default_nettype none
module gc_rdata (
    input  wire         clk, rst,
    input  wire         r_req,
    input  wire         r_valid,
    input  wire [31:0]  r_data,
    output wire         r_ready,
    output wire         rd_req,
    output wire [15:0]  rd_len,
    output wire         rd_valid,
    output wire [31:0]  rd_data,
    input  wire         rd_ready, rd_done,
    output reg  [31:0]  c_rd
);
    import fb_pkg::*;
    reg  [31:0] pw [0:3];                           // the prefix: seq, tag, offset, bytes
    reg  [2:0]  pi;                                 // prefix words taken
    reg         pend;                               // the datagram is being sent
    reg  [2:0]  oi;                                 // its word index, up to 4 = the data words
    reg  [15:0] left;                               // data words still to pass on
    reg  [15:0] len_r;                              // the datagram's body bytes: the three prefix words + the data
    wire        cap  = r_req && !pend && pi != 3'd4;
    wire        data = pend && oi == 3'd4 && left != 16'd0;
    assign r_ready  = cap || (data && rd_ready);
    assign rd_req   = pend;
    assign rd_len   = len_r;
    assign rd_valid = pend && (oi != 3'd4 || (left != 16'd0 && r_valid));
    assign rd_data  = (oi == 3'd0) ? hdr_w0(R_READ_DATA) : (oi != 3'd4) ? pw[oi[1:0] - 2'd1] : r_data;
    always @(posedge clk) begin
        if (rst) begin pend <= 1'b0; pi <= 0; oi <= 0; left <= 0; c_rd <= 0; end
        else begin
            if (cap && r_valid) begin
                pw[pi[1:0]] <= r_data; pi <= pi + 3'd1;
                if (pi == 3'd3) begin
                    pend <= 1'b1; oi <= 0; left <= (r_data[15:0] + 16'd3) >> 2; len_r <= 16'd16 + r_data[15:0];
                end
            end
            if (rd_valid && rd_ready) begin
                if (oi != 3'd4) oi <= oi + 3'd1;
                else left <= left - 16'd1;
            end
            if (rd_done) begin pend <= 1'b0; pi <= 0; c_rd <= c_rd + 1; end
        end
    end
endmodule
`default_nettype wire
