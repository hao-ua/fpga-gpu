// da_rdata — board A's dispatcher, the READ_DATA sender (fb_reply channel 4): returns what the transfer engine reads
// (MEM_READ, READ_BUFFER) in chunks of RD_CHUNK bytes, each a datagram {hdr, seq, tag, offset, data ...}.
//   rd_start (strobe, with x_len): the sequencer launched a read of x_len bytes; s_rdata (level): its read phase.
//   Per chunk: rd_req with rd_len up, the four header words then the engine's data words (x_rd_valid / x_rd_ready
//   passed through while r_pend), rd_done from the channel ends the chunk.
//   r_pend (level): a chunk is being sent; r_fin (level): every byte has gone out (the sequencer ends the command when
//   !r_pend && r_fin).
`default_nettype none
module da_rdata (
    input  wire          clk, rst,
    input  wire          s_rdata, rd_start,
    input  wire [29:0]   x_len,
    input  wire [31:0]   r_tag, mseq,
    output reg           r_pend,
    output wire          r_fin,
    // transfer engine read data
    input  wire          x_rd_valid,
    input  wire [31:0]   x_rd_data,
    output wire          x_rd_ready,
    // reply channel: READ_DATA
    output wire          rd_req,
    output wire [15:0]   rd_len,
    output wire          rd_valid,
    output wire [31:0]   rd_data,
    input  wire          rd_ready, rd_done
);
    import fb_pkg::*;
    (* keep = "true" *) reg rst_q = 1'b1;                      // the part's own copy
    always @(posedge clk) rst_q <= rst;

    reg  [29:0] r_total, r_off; reg [15:0] r_n; reg [15:0] r_i;
    assign r_fin    = (r_off >= r_total);
    assign rd_req   = r_pend;
    assign rd_len   = 16'd16 + r_n;
    assign rd_valid = r_pend && ((r_i < 4) || x_rd_valid);
    assign rd_data  = (r_i == 0) ? hdr_w0(R_READ_DATA) : (r_i == 1) ? mseq : (r_i == 2) ? r_tag :
                      (r_i == 3) ? {2'b00, r_off} : x_rd_data;
    assign x_rd_ready = r_pend && r_i >= 4 && rd_ready;

    always @(posedge clk) begin
        if (rst_q) begin
            r_pend <= 1'b0;
        end else begin
            if (rd_start) begin r_total <= x_len; r_off <= 0; end
            if (s_rdata) begin
                if (!r_pend) begin
                    if (r_fin) begin                        // (the sequencer ends the command)
                    end else begin
                        r_pend <= 1'b1; r_i <= 0;
                        r_n <= (r_total - r_off > RD_CHUNK) ? RD_CHUNK[15:0] : 16'(r_total - r_off);
                    end
                end else begin
                    if (rd_valid && rd_ready) r_i <= r_i + 1'b1;
                    if (rd_done) begin r_pend <= 1'b0; r_off <= r_off + r_n; end
                end
            end
        end
    end
endmodule
`default_nettype wire
