// ix_cmd — img_xfer's command part: takes a command when none runs, holds its fields for the other parts while it runs
// and ends it once every part is idle after the last pixel has left stage F.
//   cmd_valid / cmd_ready   the caller's handshake (cmd_ready = no command runs)
//   start    strobe: the cycle a command is taken; the frame's cmd_* inputs are its data (the sequencer reads them too)
//   fin      strobe: the command's last cycle (run falls at the next edge)
//   run      level; op .. tbpp are the running command's fields, levels that hold from the cycle after start to fin;
//            sbl / dbl = log2 of the source's / destination's bytes per pixel, rbl / rf = the size / format of the rows
//            the reader reads (the destination's for FILL)
//   sq_idle, rd_act, wj_idle, px_idle, p2_v, asm_idle, wp_idle   levels from the other parts: what still holds work
//   go, e_v, e_last / p2_v, p2_lrow   the last pixel leaves stage E / the last burst leaves stage P2
`default_nettype none
module ix_cmd import ix_pkg::*; #(
    parameter int RB_LOG2 = 11                    // row buffer half: 2**RB_LOG2 pixels
)(
    input  wire         clk, rst,
    input  wire         cmd_valid,
    output wire         cmd_ready,
    input  wire [1:0]   cmd_op,
    input  wire [29:0]  cmd_s_row0,
    input  wire [15:0]  cmd_s_pitch,
    input  wire [1:0]   cmd_s_fmt,
    input  wire [12:0]  cmd_s_x, cmd_s_y, cmd_s_w, cmd_s_h,
    input  wire [29:0]  cmd_d_row0,
    input  wire [15:0]  cmd_d_pitch,
    input  wire [1:0]   cmd_d_fmt,
    input  wire [12:0]  cmd_d_x, cmd_d_y, cmd_d_w, cmd_d_h,
    input  wire [12:0]  cmd_hq, cmd_hu0, cmd_vq,
    input  wire [13:0]  cmd_hr2, cmd_ha0, cmd_vr2,
    input  wire         cmd_mir_x, cmd_mir_y, cmd_bottom_up, cmd_key,
    input  wire [31:0]  cmd_key_lo, cmd_key_hi,
    input  wire         cmd_alpha1,
    input  wire         cmd_swz,
    input  wire [7:0]   cmd_swz_sel,
    input  wire         cmd_wrap,
    input  wire [12:0]  cmd_px,
    input  wire [31:0]  cmd_value,
    input  wire [3:0]   cmd_mask,
    input  wire         cmd_rmw,
    input  wire [7:0]   cmd_tfmt,
    input  wire [12:0]  cmd_j0, cmd_i0,
    output wire         busy,
    output reg  [31:0]  c_ops,
    // to the parts
    output reg          run,                      // a command is being executed
    output wire         start, fin,
    output reg  [1:0]   op, sf, df,
    output reg  [29:0]  s_row0, d_row0,
    output reg  [15:0]  s_pitch, d_pitch,
    output reg  [12:0]  sx, sy, sw, sh, dx, dy, dw, dh,
    output reg  [12:0]  hq, hu0, vq,
    output reg  [13:0]  hr2, ha0, vr2,
    output reg          mx, my, bup, key_en, rmw,
    output reg          alpha1, swz, wrap,        // COPY: alpha = 255, swizzle, a wrapped tile
    output reg  [7:0]   swz_sel,
    output reg  [12:0]  px,
    output reg          bm,                       // the command moves whole bursts
    output reg  [31:0]  klo, khi, fill_raw,
    output reg  [3:0]   fill_be,
    output reg  [15:0]  m565,
    output reg  [7:0]   tfmt,
    output reg  [2:0]   tbpp,
    output reg  [12:0]  j0, i0,
    output wire [1:0]   sbl, dbl, rbl, rf,
    // from the parts
    input  wire         sq_idle, rd_act, wj_idle, px_idle, asm_idle, wp_idle,
    input  wire         go, e_v, e_last,
    input  wire         p2_v, p2_lrow
);
    reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;

    assign sbl = bl_of(sf);
    assign dbl = bl_of(df);
    assign rbl = (op == OP_FILL) ? dbl : sbl;     // pixel size of the rows the reader reads
    assign rf  = (op == OP_FILL) ? df : sf;
    assign cmd_ready = !run;

    // ---------------- command intake and end ----------------
    reg  last_seen;                               // the last pixel has left stage F
    assign start = cmd_valid && !run;
    wire drained = sq_idle && !rd_act && wj_idle && px_idle && !p2_v && asm_idle && wp_idle && last_seen;
    assign fin = run && drained;
    assign busy = run;
    // the burst path: COPY of a format to the same (not P8), 1:1, no key, horizontal mirror, swizzle or tile, and a row that
    // fits a half after any alignment (a half holds 2**RB_LOG2 / 8 bursts: 8 RGBA8 pixels fewer than its pixels)
    wire bm_go = cmd_op == OP_COPY && cmd_s_fmt == cmd_d_fmt && cmd_s_fmt != 2'd2 && cmd_s_w == cmd_d_w && cmd_s_h == cmd_d_h &&
                 !cmd_mir_x && !cmd_key && !cmd_swz && !cmd_wrap && (cmd_s_fmt != 2'd0 || cmd_s_w <= 13'((1 << RB_LOG2) - 8));
    always @(posedge clk) begin
        if (rst_q) begin run <= 1'b0; c_ops <= 0; last_seen <= 1'b0; end
        else begin
            if (go && e_v && e_last) last_seen <= 1'b1;
            if (p2_v && p2_lrow) last_seen <= 1'b1;
            if (fin) begin run <= 1'b0; c_ops <= c_ops + 1; end
            if (start) begin
                run <= 1'b1; last_seen <= 1'b0;
                bm <= bm_go;
                alpha1 <= cmd_alpha1 && cmd_op == OP_COPY; swz <= cmd_swz && cmd_op == OP_COPY; swz_sel <= cmd_swz_sel;
                wrap <= cmd_wrap && cmd_op == OP_COPY; px <= cmd_px;
                op <= cmd_op; sf <= cmd_s_fmt; df <= cmd_d_fmt;
                s_row0 <= cmd_s_row0; s_pitch <= cmd_s_pitch; d_row0 <= cmd_d_row0; d_pitch <= cmd_d_pitch;
                sx <= cmd_s_x; sy <= cmd_s_y; sw <= cmd_s_w; sh <= cmd_s_h;
                dx <= cmd_d_x; dy <= cmd_d_y; dw <= cmd_d_w; dh <= cmd_d_h;
                hq <= cmd_hq; hu0 <= cmd_hu0; vq <= cmd_vq;
                hr2 <= cmd_hr2; ha0 <= cmd_ha0; vr2 <= cmd_vr2;
                mx <= cmd_mir_x && !cmd_wrap; my <= cmd_mir_y && !cmd_wrap; bup <= cmd_bottom_up && !cmd_wrap;   // (a tile: none)
                key_en <= cmd_key && cmd_op == OP_COPY;
                klo <= cmd_key_lo; khi <= cmd_key_hi; rmw <= cmd_rmw && cmd_op == OP_FILL;
                tfmt <= cmd_tfmt; j0 <= cmd_j0; i0 <= cmd_i0;
                case (cmd_tfmt)
                    TF_RAW:         tbpp <= (cmd_s_fmt == 2'd0) ? 3'd4 : (cmd_s_fmt == 2'd1) ? 3'd2 : 3'd1;
                    TF_565:         tbpp <= 3'd2;
                    TF_RGB, TF_BGR: tbpp <= 3'd3;
                    default:        tbpp <= 3'd4;
                endcase
                // FILL: the value in the destination's storage format, byte enables / RGB565 merge mask
                fill_raw <= (cmd_tfmt == TF_RAW) ? cmd_value : rgba_st(cmd_d_fmt, tf_rgba(cmd_tfmt, cmd_value));
                case (cmd_d_fmt)
                    2'd0:    fill_be <= {cmd_mask[0], cmd_mask[1], cmd_mask[2], cmd_mask[3]};   // bytes A, B, G, R
                    2'd1:    fill_be <= (cmd_mask[2:0] == 3'b111) ? 4'h3 : 4'h0;
                    default: fill_be <= (cmd_mask != 4'h0) ? 4'h1 : 4'h0;
                endcase
                m565 <= {{5{cmd_mask[0]}}, {6{cmd_mask[1]}}, {5{cmd_mask[2]}}};
            end
        end
    end
endmodule
`default_nettype wire
