// ix_pix — img_xfer's pixel path, stages C, D, E: the row buffer's word registered (C); storage -> RGBA8 (RGB565 exact:
// round(c * 255 / 31), round(c * 255 / 63), alpha 255), COPY's channel swizzle and alpha = 255 (D); -> destination
// storage format (8 -> 5 / 6 bits rounded to nearest) with byte enables (a transparent pixel: none; FILL: the channel
// masks, or read-modify-write of RGB565 channels), or -> READ transfer format (E).
//   run, op ..   the running command (levels from ix_cmd)
//   go           level from stage F: the stages advance
//   b_v / b_addr / b_last   the pixel beside the buffer's read (from ix_wjob); rb_q = that read's {key, word}
//   e_v / e_addr / e_last / e_val / e_be   the pixel for stage F: destination byte address, value, byte enables
//   px_idle      level: no pixel in C, D or E
`default_nettype none
module ix_pix import ix_pkg::*; (
    input  wire         clk, rst,
    input  wire         run,
    input  wire [1:0]   op, sf, df,
    input  wire         swz, alpha1, rmw,
    input  wire [7:0]   swz_sel,
    input  wire [15:0]  m565,
    input  wire [31:0]  fill_raw,
    input  wire [3:0]   fill_be,
    input  wire [7:0]   tfmt,
    input  wire         go,
    input  wire         b_v, b_last,
    input  wire [29:0]  b_addr,
    input  wire [32:0]  rb_q,
    output reg          e_v, e_last,
    output reg  [29:0]  e_addr,
    output reg  [31:0]  e_val,
    output reg  [3:0]   e_be,
    output wire         px_idle
);
    reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;

    // COPY: the swizzle (destination channel c <- source channel swz_sel[2c +: 2], channel c at bits [31 - 8c -: 8]) and
    // alpha = 255, on the RGBA8 value
    function automatic [31:0] cmix(input [31:0] c);
        reg [31:0] s;
        for (int k = 0; k < 4; k++) s[31 - 8*k -: 8] = swz ? c[31 - 8*swz_sel[2*k +: 2] -: 8] : c[31 - 8*k -: 8];
        cmix = alpha1 ? {s[31:8], 8'hFF} : s;
    endfunction
    // ---------------- writer: stage C, D (decode), E (encode) ----------------
    reg         c_v, c_last, d_v, d_last;
    reg  [29:0] c_addr, d_addr;
    reg  [32:0] c_q;
    reg  [31:0] d_c, d_raw;
    reg         d_key;
    assign px_idle = !c_v && !d_v && !e_v;
    always @(posedge clk) begin
        if (rst_q || !run) begin
            c_v <= 1'b0; d_v <= 1'b0; e_v <= 1'b0;
        end else begin
            if (go) begin
                // B -> C (buffer data registered)
                c_v <= b_v; c_addr <= b_addr; c_last <= b_last; c_q <= rb_q;
                // C -> D: decode the stored value
                d_v <= c_v; d_addr <= c_addr; d_last <= c_last; d_raw <= c_q[31:0]; d_key <= c_q[32];
                d_c <= cmix(st_rgba((op == OP_FILL) ? df : sf, c_q[31:0]));
                // D -> E: encode
                e_v <= d_v; e_addr <= d_addr; e_last <= d_last;
                case (op)
                    OP_COPY: begin
                        e_val <= (df == 2'd2) ? {24'h0, d_raw[7:0]} : rgba_st(df, d_c);
                        e_be  <= d_key ? 4'h0 : (df == 2'd0) ? 4'hF : (df == 2'd1) ? 4'h3 : 4'h1;
                    end
                    OP_FILL: begin
                        e_val <= rmw ? ((d_raw & ~{16'h0, m565}) | (fill_raw & {16'h0, m565})) : fill_raw;
                        e_be  <= rmw ? 4'h3 : fill_be;
                    end
                    default: begin e_val <= rgba_tf(tfmt, d_c, d_raw); e_be <= 4'h0; end
                endcase
            end
        end
    end
endmodule
`default_nettype wire
