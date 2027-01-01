// ix_seq — img_xfer's row sequencer: one row job after the other, COPY destination rows top-down (bottom-up for a 1:1
// copy with dy > sy), the source row from the vertical DDA and mirror (a tile: modulo its height); FILL rows; READ rows
// from the first pixel's row. Each row gives a read job and a write job in the two job FIFOs this part keeps; a row
// whose source row equals the previous one reuses its half, a plain FILL has no read job.
//   start    strobe with the frame's cmd_* inputs: the first row's state
//   fin      strobe: back to idle
//   op ..    the running command's fields (levels from ix_cmd)
//   rj_v / rj_d / rj_pop   the read jobs, first word fall through: {half, start byte address, pixels}
//   wj_v / wj_d / wj_pop   the write jobs: {last, nohalf, keep, half, row address incl. the rectangle's x, first buffer
//                          index, pixels}
//   sq_idle  level: every row has been pushed and both FIFOs are empty
`default_nettype none
module ix_seq import ix_pkg::*; (
    input  wire         clk, rst,
    input  wire         start, fin,
    input  wire [1:0]   cmd_op,
    input  wire [12:0]  cmd_s_h, cmd_d_h,
    input  wire [12:0]  cmd_vq, cmd_vu0,
    input  wire [13:0]  cmd_vr2, cmd_va0,
    input  wire         cmd_wrap,
    input  wire [12:0]  cmd_py,
    input  wire [23:0]  cmd_npix,
    input  wire [1:0]   op, sbl, dbl,
    input  wire [29:0]  s_row0, d_row0,
    input  wire [15:0]  s_pitch, d_pitch,
    input  wire [12:0]  sx, sy, sw, sh, dx, dy, dw, dh,
    input  wire [12:0]  vq,
    input  wire [13:0]  vr2,
    input  wire         my, bup, rmw, wrap,
    input  wire [12:0]  j0, i0,
    output wire         rj_v,
    output wire [43:0]  rj_d,
    input  wire         rj_pop,
    output wire         wj_v,
    output wire [59:0]  wj_d,
    input  wire         wj_pop,
    output wire         sq_idle
);
    reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;

    // ---------------- job FIFOs ----------------
    reg         rj_wen, wj_wen;
    reg  [43:0] rj_wd;
    reg  [59:0] wj_wd;
    wire [3:0]  rj_cnt, wj_cnt;
    sfifo #(.W(44), .AW(2), .RAM_STYLE("distributed")) u_rj (.clk(clk), .rst(rst_q), .wen(rj_wen), .wdata(rj_wd),
        .full(), .count(rj_cnt), .ren(rj_pop), .rdata(rj_d), .rvalid(rj_v));
    sfifo #(.W(60), .AW(2), .RAM_STYLE("distributed")) u_wj (.clk(clk), .rst(rst_q), .wen(wj_wen), .wdata(wj_wd),
        .full(), .count(wj_cnt), .ren(wj_pop), .rdata(wj_d), .rvalid(wj_v));

    // ---------------- sequencer ----------------
    typedef enum logic [2:0] {Q_IDLE, Q_ROW, Q_MUL, Q_ADD, Q_PUSH, Q_DONE} qst_t;
    qst_t       qs;
    reg  [12:0] k, nrows;
    reg  [12:0] vcur, vnxt, vprev;
    reg  [13:0] vacc;
    reg         have_prev, hsel;
    reg  [23:0] remain;
    reg  [12:0] q_srow, q_drow, q_start, q_cnt;
    reg         q_read, q_keep, q_last;
    reg  [28:0] q_ps, q_pd;
    reg  [29:0] q_raddr, q_waddr;
    wire [14:0] vsum = {1'b0, vacc} + {1'b0, vr2};
    wire        vcar = vsum >= {1'b0, dh, 1'b0};
    wire [12:0] v_eff = bup ? (dh - 13'd1 - k) : my ? (sh - 13'd1 - vcur) : vcur;   // source row offset of row k
    wire        room = (rj_cnt < 4'd3) && (wj_cnt < 4'd3);
    assign sq_idle = (qs == Q_DONE) && rj_cnt == 0 && wj_cnt == 0;

    always @(posedge clk) begin
        rj_wen <= 1'b0; wj_wen <= 1'b0;
        if (rst_q) qs <= Q_IDLE;
        else case (qs)
            Q_IDLE: ;                                               // started by the command intake below
            Q_ROW: begin
                q_last <= 1'b0; q_keep <= 1'b0; q_start <= 13'd0;
                case (op)
                    OP_COPY: begin
                        q_srow <= sy + v_eff; q_drow <= dy + (bup ? (dh - 13'd1 - k) : k);
                        q_read <= !have_prev || v_eff != vprev;
                        q_keep <= !bup && (k + 13'd1 < nrows) && (vnxt == vcur);
                        q_cnt <= dw; q_last <= (k + 13'd1 == nrows);
                    end
                    OP_FILL: begin
                        q_srow <= dy + k; q_drow <= dy + k; q_read <= rmw; q_cnt <= dw; q_last <= (k + 13'd1 == nrows);
                    end
                    default: begin                                  // READ
                        q_srow <= sy + j0 + k; q_drow <= 13'd0; q_read <= 1'b1;
                        q_start <= (k == 0) ? i0 : 13'd0;
                        if ({11'h0, sw - ((k == 0) ? i0 : 13'd0)} >= remain) begin
                            q_cnt <= remain[12:0]; q_last <= 1'b1;
                        end else q_cnt <= sw - ((k == 0) ? i0 : 13'd0);
                    end
                endcase
                qs <= Q_MUL;
            end
            Q_MUL: begin
                q_ps <= q_srow * ((op == OP_FILL) ? d_pitch : s_pitch);
                q_pd <= q_drow * d_pitch;
                qs <= Q_ADD;
            end
            Q_ADD: begin
                q_raddr <= ((op == OP_FILL) ? d_row0 + {1'b0, q_ps} + ({17'h0, dx} << dbl)
                                            : s_row0 + {1'b0, q_ps} + ({17'h0, sx} << sbl));
                q_waddr <= d_row0 + {1'b0, q_pd} + ({17'h0, dx} << dbl);
                qs <= Q_PUSH;
            end
            Q_PUSH: if (room) begin
                if (q_read) begin
                    rj_wen <= 1'b1; rj_wd <= {!hsel, q_raddr, (op == OP_FILL) ? dw : sw};
                    hsel <= !hsel;
                end
                wj_wen <= 1'b1;
                wj_wd <= {q_last, (op == OP_FILL && !rmw), q_keep, q_read ? !hsel : hsel, q_waddr, q_start, q_cnt};
                have_prev <= 1'b1; vprev <= v_eff;
                if (op == OP_READ) remain <= remain - {11'h0, q_cnt};
                // next row: advance the vertical DDA (vcur = v(k + 1), vnxt = v(k + 2)); a tile's rows modulo its height
                vcur <= vnxt;
                vnxt <= wrap ? ((vnxt == sh - 13'd1) ? 13'd0 : vnxt + 13'd1) : vnxt + vq + {12'h0, vcar};
                vacc <= vcar ? 14'(vsum - {1'b0, dh, 1'b0}) : vsum[13:0];
                k <= k + 13'd1;
                qs <= q_last ? Q_DONE : Q_ROW;
            end
            Q_DONE: ;                                               // left by the command end
            default: qs <= Q_IDLE;
        endcase
        if (start) begin
            k <= 13'd0; have_prev <= 1'b0; hsel <= 1'b1;               // the first read job takes half 0
            remain <= cmd_npix;
            nrows <= (cmd_op == OP_READ) ? 13'd0 : cmd_d_h;
            // v(0) = vu0 with accumulator va0; vnxt = v(1); a tile: py, then py + 1 modulo its height
            vcur <= cmd_vu0;
            begin : v1
                reg [14:0] s1; s1 = {1'b0, cmd_va0} + {1'b0, cmd_vr2};
                if (s1 >= {1'b0, cmd_d_h, 1'b0}) begin vnxt <= cmd_vu0 + cmd_vq + 13'd1; vacc <= 14'(s1 - {1'b0, cmd_d_h, 1'b0}); end
                else begin vnxt <= cmd_vu0 + cmd_vq; vacc <= s1[13:0]; end
            end
            if (cmd_wrap && cmd_op == OP_COPY) begin
                vcur <= cmd_py; vnxt <= (cmd_py == cmd_s_h - 13'd1) ? 13'd0 : cmd_py + 13'd1;
            end
            qs <= Q_ROW;
        end
        if (fin) qs <= Q_IDLE;
    end
endmodule
`default_nettype wire
