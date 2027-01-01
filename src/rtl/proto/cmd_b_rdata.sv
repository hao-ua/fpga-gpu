// cmd_b_rdata — the command processor's READ_DATA chunker: MEM_READ / READ_BUFFER data from xfer_lin, READ_IMAGE
// pixels from img_xfer, cut into READ_DATA packets of up to RD_CHUNK bytes {seq, tag, offset, bytes, data}.
//   ld takes a read's length, tag, base offset (the packets' offsets count from it) and source (1 = img_xfer); go starts
//   the packets. Each chunk: its size, then the request (r_req, r_words) until its words are out, then the next
//   offset. `done` (one cycle, combinational) when every byte has gone out: the controller goes on in that cycle.
`default_nettype none
module cmd_b_rdata
    import fb_pkg::*;
(
    input  wire          clk, rst,
    input  wire          ld,
    input  wire [29:0]   ld_len,
    input  wire [31:0]   ld_tag, ld_base,
    input  wire          ld_src,
    input  wire          go,
    output wire          done,
    input  wire [31:0]   seq,                        // the command's sequence number (the packets' first word)
    // READ_DATA packets
    output reg           r_req,
    output reg  [15:0]   r_words,
    output wire          r_valid,
    output wire [31:0]   r_data,
    input  wire          r_ready,
    // the sources
    input  wire          x_rd_valid,
    input  wire [31:0]   x_rd_data,
    output wire          x_rd_ready,
    input  wire          xo_valid,
    input  wire [31:0]   xo_data,
    output wire          xo_ready
);
    reg rst_q = 1'b1;                                // the part's own reset register (rst = the processor's reset input)
    always @(posedge clk) rst_q <= rst;
    reg  [29:0] r_len, r_off;
    reg  [31:0] r_tag, r_base;
    reg  [15:0] r_n, r_oi;
    reg         r_src;                               // 1: img_xfer
    localparam [1:0] P_IDLE = 2'd0, P_RCH = 2'd1, P_RW = 2'd2, P_RWAIT = 2'd3;
    reg  [1:0]  ps;
    wire        rd_v = r_src ? xo_valid : x_rd_valid;
    wire [31:0] rd_d = r_src ? xo_data : x_rd_data;
    assign r_valid    = r_req && (r_oi < 16'd4 || rd_v);
    assign r_data     = (r_oi == 16'd0) ? seq : (r_oi == 16'd1) ? r_tag : (r_oi == 16'd2) ? (r_base + {2'b00, r_off}) :
                        (r_oi == 16'd3) ? {16'h0, r_n} : rd_d;
    assign x_rd_ready = r_req && !r_src && r_oi >= 16'd4 && r_ready;
    assign xo_ready   = r_req && r_src && r_oi >= 16'd4 && r_ready;
    assign done       = (ps == P_RCH) && !r_req && (r_off >= r_len);
    always @(posedge clk) begin
        if (rst_q) begin
            r_req <= 1'b0; r_src <= 1'b0; ps <= P_IDLE;
        end else begin
            if (r_valid && r_ready) begin
                r_oi <= r_oi + 16'd1;
                if (r_oi + 16'd1 == r_words) r_req <= 1'b0;
            end
            if (ld) begin r_len <= ld_len; r_off <= 0; r_tag <= ld_tag; r_base <= ld_base; r_src <= ld_src; end
            case (ps)
                P_RCH: if (!r_req) begin
                    // next READ_DATA chunk, or the end
                    if (r_off >= r_len) ps <= P_IDLE;
                    else begin
                        r_n <= (r_len - r_off > 30'(RD_CHUNK)) ? 16'(RD_CHUNK) : 16'(r_len - r_off);
                        ps <= P_RW;
                    end
                end
                P_RW: begin                                 // r_off stays until the chunk is out (sent as its offset)
                    r_req <= 1'b1; r_words <= 16'd4 + ((r_n + 16'd3) >> 2); r_oi <= 0;
                    ps <= P_RWAIT;
                end
                P_RWAIT: if (!r_req) begin r_off <= r_off + {14'h0, r_n}; ps <= P_RCH; end
                default: ;
            endcase
            if (go) ps <= P_RCH;
        end
    end
endmodule
`default_nettype wire
