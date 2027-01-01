// cb_xcmd — board B command processor: the memory engine's command (xfer_lin). Holds the command MEM_WRITE / MEM_READ /
// MEMTEST, WRITE / READ_BUFFER and DRAW_STATE's bucket write give the engine, the ownership of the engine and the mark
// that the write in hand is a DRAW_STATE bucket.
// Ports:
//   from the sequencer, strobes: x_ld_ds (an accepted DRAW_STATE: the bucket write), x_ld_mem (an accepted MEM_WRITE /
//     MEM_READ / MEMTEST), x_ld_wb / x_ld_rb (an accepted WRITE / READ_BUFFER), x_go (the engine takes the command
//     this cycle), x_rel (the command in hand ends: the engine is given up), dw_clr (a new command's head word)
//   levels: the command's type, body length and fields f0..f4 (intake), the buffer's base and the write length (cb_buf)
//   out: xfer_lin's command port (x_cmd_valid is a one-cycle pulse beside the registered command), x_own, dw_mode
`default_nettype none
module cb_xcmd
    import fb_pkg::*;
    import cb_pkg::*;
#(
    parameter [29:0] DS_BYTE = 30'h0800_0000        // draw buckets (b_render DS_BASE * 4)
)(
    input  wire         clk, rst,
    input  wire         x_ld_ds, x_ld_mem, x_ld_wb, x_ld_rb, x_go, x_rel, dw_clr,
    input  wire [7:0]   mtype,
    input  wire [15:0]  blen,
    input  wire [31:0]  f0, f1, f2, f3, f4,
    input  wire [29:0]  bq_b,
    input  wire [15:0]  bl8,
    output reg          x_own,
    output reg          x_cmd_valid,
    output reg  [1:0]   x_op,
    output reg  [29:0]  x_addr, x_len,
    output reg  [31:0]  x_seed,
    output reg  [1:0]   x_flags,
    output reg          dw_mode                     // the command in hand is a DRAW_STATE (its xfer_lin write is the bucket)
);
    reg rst_q = 1'b1;                               // the part's own reset register
    always @(posedge clk) rst_q <= rst;

    always @(posedge clk) begin
        x_cmd_valid <= 1'b0;
        if (rst_q) begin
            x_own <= 1'b0;
            dw_mode <= 1'b0;
        end else begin
            if (dw_clr) dw_mode <= 1'b0;
            if (x_ld_ds) begin
                // 4 + 23 * 4 + n * 16 bytes, n <= 64 uniforms
                dw_mode <= 1'b1;
                x_own <= 1'b1; x_op <= OP_WRITE; x_addr <= DS_BYTE + {f0[12:0], 11'h0};
                x_len <= 30'((16'd48 + ((blen - 16'd96) >> 2)) << 2);
            end
            if (x_ld_mem) begin
                x_own <= 1'b1; x_addr <= f1[29:0]; x_seed <= f3; x_flags <= f4[1:0];
                if (mtype == T_MEM_WRITE) begin
                    x_op <= OP_WRITE; x_len <= {14'h0, blen - 16'd8};
                end else if (mtype == T_MEM_READ) begin
                    x_op <= OP_READ; x_len <= f2[29:0];
                end else begin x_op <= OP_MEMTEST; x_len <= f2[29:0]; end
            end
            if (x_ld_wb) begin
                x_own <= 1'b1; x_op <= OP_WRITE; x_addr <= bq_b + f1[29:0]; x_len <= {14'h0, bl8};
            end
            if (x_ld_rb) begin
                x_own <= 1'b1; x_op <= OP_READ; x_addr <= bq_b + f1[29:0]; x_len <= f2[29:0];
            end
            if (x_go) x_cmd_valid <= 1'b1;
            if (x_rel) x_own <= 1'b0;
        end
    end
    wire _unused = &{1'b0, f0[31:13], f1[31:30], f2[31:30], f4[31:2]};
endmodule
`default_nettype wire
