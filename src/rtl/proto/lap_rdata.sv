// lap_rdata — link_a_port's READ_DATA relay: the packet's prefix {seq, tag, offset, bytes} is kept, then the host
// datagram {header, seq, tag, offset, data...} goes out through an fb_reply source, its data words streamed from the
// link. rd_need = data words the datagram still needs from the link. A packet that ends early is padded with zero
// words (parser state R_RDP), the rest of a longer one is skipped, so a malformed packet can never stall the reply
// writer. The next prefix is only taken once the previous datagram is out (rd_w is still being sent).
// Ports:
//   rx_valid, rx_take, rx_hdr, rw with the parser's rs and ri as levels   the lane's word
//   rd_pend, rd_oi, rd_need   levels to the parser: a datagram is being sent, its word index, link words still needed
//   rd_req / rd_len / rd_valid / rd_data / rd_ready / rd_done   the fb_reply source: request held until done
//   c_brd                datagrams sent (level)
`default_nettype none
module lap_rdata (
    input  wire         clk, rst,
    input  wire         rx_valid, rx_take,
    input  wire         rx_hdr,
    input  wire [31:0]  rw,
    input  wire [3:0]   rs,
    input  wire [4:0]   ri,
    output reg          rd_pend,
    output reg  [15:0]  rd_oi,                  // datagram word index
    output reg  [15:0]  rd_need,
    output wire         rd_req,
    output wire [15:0]  rd_len,
    output wire         rd_valid,
    output wire [31:0]  rd_data,
    input  wire         rd_ready, rd_done,
    output reg  [31:0]  c_brd
);
    import fb_pkg::*;
    import lap_pkg::*;
    reg  [31:0] rd_w [0:3];
    wire [15:0] need_of = (rw[15:0] + 16'd3) >> 2;
    assign rd_req   = rd_pend;
    assign rd_len   = 16'd16 + rd_w[3][15:0];
    assign rd_valid = rd_pend && (rd_oi < 16'd4 || (rs == R_RDS && rx_valid) || rs == R_RDP);
    assign rd_data  = (rd_oi == 16'd0) ? hdr_w0(R_READ_DATA) : (rd_oi < 16'd4) ? rd_w[rd_oi[1:0] - 2'd1] :
                      (rs == R_RDP) ? 32'h0 : rw;
    always @(posedge clk) begin
        if (rst) begin
            rd_pend <= 1'b0; rd_oi <= 0; rd_need <= 0; c_brd <= 0;
        end else begin
            if (rd_valid && rd_ready) rd_oi <= rd_oi + 16'd1;
            if (rd_done) begin
                rd_pend <= 1'b0; c_brd <= c_brd + 1;
            end
            if (rx_take && !rx_hdr) begin
                case (rs)
                    R_RDH:  begin
                        rd_w[ri[1:0]] <= rw;
                        if (ri == 5'd3) begin
                            rd_pend <= 1'b1; rd_oi <= 0; rd_need <= need_of;
                        end
                    end
                    R_RDS:  begin
                        rd_need <= rd_need - 16'd1;
                    end
                    default: ;
                endcase
            end
        end
    end
endmodule
`default_nettype wire
