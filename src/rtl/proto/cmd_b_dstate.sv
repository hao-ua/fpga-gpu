// cmd_b_dstate — the command processor's DRAW_STATE builder: writes the draw's bucket for b_render through xfer_lin,
// in its order — words 0..10 passed through, the program's word address (its B buffer + byte offset, checked inside the
// buffer), {n, length}, the constant alpha word, two zeros, the 8 samplers resolved from the image table (4 words each)
// and the n uniforms passed through.
//   ld (the controller accepted the DRAW_STATE: its uniform count n) clears the command's error; go starts the bucket
//   once xfer_lin has taken its write command. The passed-through words go via the payload streamer (pass: its count
//   is set to 11 by the controller, to 4 n here before the uniforms); held words (hold) come straight from the command
//   stream; computed words (emit, emit_data) go out on the xfer_lin sink. A held word after the command's end reads as
//   0 and is padding (dpad_set). The table reads: the B buffer table (bt_ld, bt_idx; read two cycles later) and the
//   image table (it_ld, it_idx; two cycles). `fin` (combinational) when xfer_lin has written the bucket, with the
//   first error found (err, ecode, edet): the controller ends the command in that cycle.
`default_nettype none
module cmd_b_dstate
    import fb_pkg::*;
    import img_pkg::*;
(
    input  wire          clk, rst,
    input  wire          ld,
    input  wire [6:0]    ld_n,
    input  wire          go,
    output wire          fin,
    output reg           err,
    output reg  [7:0]    ecode,
    output reg  [31:0]   edet,
    // the command stream (held words), the payload streamer
    input  wire          c_valid,
    input  wire [31:0]   c_data,
    input  wire          got_last,
    input  wire          dleft_z, d_take, d_pad,
    output wire          pass, hold, emit,
    output wire [31:0]   emit_data,
    output wire          h_take,
    output wire          dpad_set,
    output wire          pl_ld,                      // the payload count for the uniforms
    output wire [15:0]   pl_n,
    // xfer_lin
    input  wire          x_wd_ready, x_busy, x_cmd_valid,
    // the B buffer table: read index load, the entry (two cycles after the load)
    output wire          bt_ld,
    output wire [9:0]    bt_idx,
    input  wire          bt_rv,
    input  wire [29:0]   bt_rb, bt_rs,
    // the image table: read index load, the descriptor (two cycles after the load)
    output wire          it_ld,
    output wire [9:0]    it_idx,
    input  wire          it_rvalid,
    input  img_desc_t    it_rdesc
);
    reg rst_q = 1'b1;                                // the part's own reset register (rst = the processor's reset input)
    always @(posedge clk) rst_q <= rst;
    // TMU format code (tmu24): 0 RGBA8, 1 RGBA4444, 2 RGBA5551, 3 RGB565
    function automatic [1:0] tmu_fmt(input [5:0] fmt);
        tmu_fmt = (fmt == FMT_RGBA4444) ? 2'd1 : (fmt == FMT_RGBA5551) ? 2'd2 : (fmt == FMT_RGB565) ? 2'd3 : 2'd0;
    endfunction
    typedef enum logic [4:0] {
        D_IDLE, D_DW0, D_DWH11, D_DWH12, D_DWL1, D_DWL2, D_DWL3, D_DWP, D_DWH13, D_DWH14, D_DWN, D_DWZ,
        D_DWS0, D_DWS1, D_DWS2, D_DWS3, D_DWU, D_DWE
    } ds_t;
    ds_t        ps;
    reg  [6:0]  dw_n; reg [31:0] dw_h11, dw_off, dw_sw, dw_h14; reg [28:0] dw_pw; reg [11:0] dw_plen; reg [2:0] dw_si;
    reg  [1:0]  dw_k; reg [31:0] dw_s [0:3];
    reg         dq_v; reg [29:0] dq_b, dq_s;          // the buffer table's entry, registered
    reg         it_w;                                // the image-table read's second wait cycle
    wire        d_src  = c_valid && !got_last;
    assign pass      = (ps == D_DW0) || (ps == D_DWU);
    assign emit      = (ps == D_DWP) || (ps == D_DWN) || (ps == D_DWZ) || (ps == D_DWS3);
    assign hold      = (ps == D_DWH11) || (ps == D_DWH12) || (ps == D_DWH13) || (ps == D_DWH14) || (ps == D_DWS0);
    assign h_take    = hold && d_src;                // a held word arrives (got_last: it reads as 0, ERR_LEN)
    wire        h_word = hold && (d_src || got_last);
    assign dpad_set  = h_word && got_last;
    assign emit_data = (ps == D_DWP) ? {3'b000, dw_pw} : (ps == D_DWN) ? {9'h0, dw_n, 4'h0, dw_plen} :
                       (ps == D_DWZ && dw_k == 2'd0) ? dw_h14 :              // bucket word 13: the constant alpha word
                       (ps == D_DWS3) ? dw_s[dw_k] : 32'h0;
    assign pl_ld     = (ps == D_DWS3) && x_wd_ready && dw_k == 2'd3 && dw_si == 3'd7 && dw_n != 7'd0;
    assign pl_n      = {7'h0, dw_n, 2'b00};
    assign bt_ld     = (ps == D_DWH12) && h_word;
    assign bt_idx    = dw_h11[9:0];
    assign it_ld     = (ps == D_DWS0) && h_word;
    assign it_idx    = c_data[9:0];
    assign fin       = (ps == D_DWE) && !x_busy && !x_cmd_valid;
    always @(posedge clk) begin
        if (rst_q) ps <= D_IDLE;
        else begin
            if (ld) begin dw_n <= ld_n; err <= 1'b0; end
            case (ps)
                D_DW0: if (dleft_z && !d_take && !d_pad) ps <= D_DWH11;            // words 0..10 passed through
                D_DWH11: if (h_word) begin dw_h11 <= got_last ? 32'h0 : c_data; ps <= D_DWH12; end
                D_DWH12: if (h_word) begin dw_off <= got_last ? 32'h0 : c_data; ps <= D_DWL1; end
                D_DWL1: ps <= D_DWL2;
                D_DWL2: begin dq_v <= bt_rv; dq_b <= bt_rb; dq_s <= bt_rs; ps <= D_DWL3; end   // the read registered
                D_DWL3: begin                            // program: a B buffer, word aligned, inside the buffer
                    dw_plen <= dw_h11[27:16]; dw_pw <= 29'((dq_b + dw_off[29:0]) >> 2);
                    if (!(dw_h11[15] && !dw_h11[14] && dw_h11[13:10] == 4'h0) || !dq_v) begin
                        err <= 1'b1; ecode <= ERR_HANDLE; edet <= dw_h11; dw_plen <= 12'd0; dw_pw <= 29'd0;
                    end else if (dw_off[2:0] != 3'd0 || dw_h11[31:28] != 4'h0 ||            // 8-byte instructions
                                 {2'b00, dw_off} + {17'h0, dw_h11[27:16], 3'b000} > {4'h0, dq_s}) begin
                        err <= 1'b1; ecode <= ERR_RANGE; edet <= dw_off; dw_plen <= 12'd0; dw_pw <= 29'd0;
                    end
                    ps <= D_DWP;
                end
                D_DWP: if (x_wd_ready) ps <= D_DWH13;
                D_DWH13: if (h_word) begin
                    if (!got_last && c_data != {25'h0, dw_n} && !err) begin
                        err <= 1'b1; ecode <= ERR_LEN; edet <= c_data;
                    end
                    ps <= D_DWH14;
                end
                D_DWH14: if (h_word) begin              // the constant alpha in the colour channels' units (bucket word 13)
                    dw_h14 <= got_last ? 32'h0 : c_data;
                    dw_k <= 2'd0; ps <= D_DWN;
                end
                D_DWN: if (x_wd_ready) begin dw_k <= 2'd0; ps <= D_DWZ; end
                D_DWZ: if (x_wd_ready) begin            // word 13 = the constant alpha word, 14..15 = 0
                    dw_k <= dw_k + 2'd1;
                    if (dw_k == 2'd2) begin dw_si <= 3'd0; ps <= D_DWS0; end
                end
                // samplers: {wrap_r[26:25], incomplete[24], wrap_t[23:22], wrap_s[21:20], filt[19:16], image handle} -> 4 words
                D_DWS0: if (h_word) begin
                    dw_sw <= got_last ? 32'h0 : c_data;
                    dw_k <= 2'd0;
                    if (got_last || c_data[15:0] == 16'h0) begin
                        dw_s[0] <= 32'h0; dw_s[1] <= 32'h0; dw_s[2] <= 32'h0; dw_s[3] <= 32'h0; ps <= D_DWS3;
                    end else ps <= D_DWS1;
                end
                D_DWS1: begin it_w <= ~it_w; if (it_w) ps <= D_DWS2; end       // table read latency (two cycles)
                D_DWS2: begin
                    dw_s[0] <= {3'b000, 29'(it_rdesc.base >> 2)};
                    dw_s[1] <= {4'h0, it_rdesc.height[11:0], 4'h0, it_rdesc.width[11:0]};
                    dw_s[2] <= {15'h0, !it_rdesc.vol && it_rdesc.layers == 8'd6, dw_sw[24], 1'b0, dw_sw[23:22], dw_sw[21:20], dw_sw[19:16],
                                it_rdesc.levels, tmu_fmt(it_rdesc.format)};
                    dw_s[3] <= {21'h0, it_rdesc.vol, dw_sw[26:25], it_rdesc.vol ? it_rdesc.layers : 8'd1};
                    if (!(dw_sw[15] && dw_sw[14] && dw_sw[13:10] == 4'h0) || !it_rvalid || it_rdesc.samples != 2'd0 ||
                        !(it_rdesc.format == FMT_RGBA8 || it_rdesc.format == FMT_RGB565 ||
                          it_rdesc.format == FMT_RGBA4444 || it_rdesc.format == FMT_RGBA5551) ||
                        it_rdesc.width > 13'd2048 || it_rdesc.height > 13'd2048 ||
                        !(it_rdesc.vol || it_rdesc.layers == 8'd1 || (it_rdesc.layers == 8'd6 && it_rdesc.width == it_rdesc.height))) begin
                        if (!err) begin err <= 1'b1; ecode <= ERR_HANDLE; edet <= dw_sw; end
                        dw_s[0] <= 32'h0; dw_s[1] <= 32'h0; dw_s[2] <= 32'h0; dw_s[3] <= 32'h0;
                    end
                    ps <= D_DWS3;
                end
                D_DWS3: begin
                    if (x_wd_ready) begin
                        dw_k <= dw_k + 2'd1;
                        if (dw_k == 2'd3) begin
                            dw_si <= dw_si + 3'd1;
                            if (dw_si == 3'd7) begin
                                if (dw_n == 7'd0) ps <= D_DWE; else ps <= D_DWU;
                            end else ps <= D_DWS0;
                        end
                    end
                end
                D_DWU: if (dleft_z && !d_take && !d_pad) ps <= D_DWE;             // uniforms passed through
                D_DWE: if (!x_busy && !x_cmd_valid) ps <= D_IDLE;
                default: ;
            endcase
            if (go) begin ps <= D_DW0; it_w <= 1'b0; end
        end
    end
    wire _unused = &{1'b0, it_rdesc.rsvd, dw_sw[31:27]};
endmodule
`default_nettype wire
