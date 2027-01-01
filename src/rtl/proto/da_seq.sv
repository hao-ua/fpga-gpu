// da_seq — board A's dispatcher, the command sequencer: one state machine takes a command through its phases (header,
// a batch's sub-header, the fixed fields, the decision, then the phase that runs it) and decides at D_EXEC / D_LOOK2
// what the command does: it checks the fields, then launches the transfer engine (MEM_* and A's buffers), writes or
// reads the buffer table, picks the geometry operation, starts the forward to board B, or raises the error event.
// Commands for board B are forwarded while link_ok; a command that finds the link down waits up to B_WAIT cycles for it
// (D_WAITB), then B is declared gone: that command and every further one fail at once with ERR_NO_B (a FENCE is
// answered here) until the link is up again.
// What it tells the other parts:
//   s_*          levels: the state machine is in that phase (the entry reader, the forward stream, the reply senders,
//                the geometry port and the render monitor act on their own registers in it)
//   in_batch     level: the entry is a batch and no error has ended it
//   e_*          levels, set before D_EVENT: the event the event sender latches (code, error flag, three argument words)
//   x_cmd_valid / x_op / x_addr / x_len / x_seed / x_flags   strobe + data: the transfer engine's command
//   rd_start     strobe with x_len: the command launched this cycle is a read (the READ_DATA sender starts its chunks)
//   r_tag        level: the read's tag
//   bt_*         the buffer table's write port (strobe + data) and read index; its read comes back two cycles later
//   g_op, g_base levels, set before D_GWAIT: the geometry operation (0 frame, 1 load, 2 uniforms, 3 attribute, 4 state,
//                5 draw) and the looked-up buffer's base
//   fw_i, fw_len levels: the forwarded command's word index and length (the forward stream composes the words)
// What it waits for: the entry reader's stream (take_*, wleft, bleft, load_body), the transfer engine, the geometry
// port's gw_ok and the stage's done strobes, the senders (ev_pend with ev_done, r_pend with r_fin), the forward
// stream (f_valid with f_ready, f_last), the render monitor (rerr_pend with rerr_rt, fl_dead).
`default_nettype none
module da_seq #(
    parameter [31:0] HEAP_LO = 32'h1800_0000,
    parameter [31:0] HEAP_HI = 32'h4000_0000,
    parameter int    B_WAIT  = 10_000_000
)(
    input  wire          clk, rst,
    // the queue's head: the header burst's word 0 {mark, type, body bytes}
    input  wire          q_valid,
    input  wire [31:0]   q_data,
    // the entry reader
    input  wire [31:0]   wcur,
    input  wire [15:0]   wleft, bleft, eleft,
    input  wire          w_nz,                      // wleft != 0, the entry reader's register
    input  wire          load_body,
    input  wire          take_field, take_wd, take_uni, take_sub, take_skip,
    input  wire [7:0]    mtype,
    input  wire [15:0]   blen,
    input  wire [3:0]    fi, nf,
    input  wire [479:0]  fld,
    // the phases
    output wire          s_hdr, s_subhdr, s_fields, s_wdata, s_fwd, s_guni, s_end, s_gwait, s_grwait, s_event, s_rdata,
    output reg           in_batch,
    // the event to send
    output reg           e_is_err,
    output reg  [7:0]    e_code,
    output reg  [31:0]   e_a0, e_a1, e_a2,
    input  wire          ev_pend, ev_done,
    // transfer engine
    output reg           x_cmd_valid,
    output reg  [1:0]    x_op,
    output reg  [29:0]   x_addr, x_len,
    output reg  [31:0]   x_seed,
    output reg  [1:0]    x_flags,
    input  wire          x_cmd_ready, x_busy,
    input  wire          x_mt_done,
    input  wire [31:0]   x_mt_errors,
    input  wire [29:0]   x_mt_first_bad,
    // the READ_DATA sender
    output wire          rd_start,
    output reg  [31:0]   r_tag,
    input  wire          r_pend, r_fin,
    // buffer table
    output reg           bt_we,
    output reg  [9:0]    bt_widx,
    output reg           bt_wv,
    output reg  [3:0]    bt_wu,
    output reg  [29:0]   bt_wb, bt_ws,
    output reg  [9:0]    bt_ridx,
    input  wire          bt_rv,
    input  wire [29:0]   bt_rb, bt_rs,
    // the geometry port and the stage
    output reg  [2:0]    g_op,
    output reg  [29:0]   g_base,                    // the looked-up buffer base (bytes)
    input  wire          gw_ok,
    input  wire          g_busy, g_rbusy, g_frame_done, g_ld_done,
    output wire          g_fin,                     // level: a FLUSH or a FENCE waits here for the geometry's memory
    input  wire          g_mem_ok,                  // level: the geometry's records and bin lists are all in the DDR
    // the render monitor
    input  wire          rerr_pend,
    input  wire [31:0]   rerr_rt,
    input  wire          fl_dead,
    input  wire          sync_go,
    // the forward to board B
    input  wire          link_ok,
    output reg  [15:0]   fw_i, fw_len,
    input  wire          f_valid, f_last, f_ready,
    // statistics
    output reg  [31:0]   c_cmds, c_fwd, mt_last_errors
);
    import fb_pkg::*;

    typedef enum logic [4:0] {D_HDR, D_FIELDS, D_EXEC, D_LOOK1, D_LOOK2, D_XCMD, D_WDATA, D_RDATA,
                              D_MTWAIT, D_FENCE, D_EVENT, D_FWD, D_END, D_WAITB,
                              D_GWAIT, D_GFRAME, D_GLOAD, D_GUNI, D_GRWAIT, D_SUBHDR, D_LOOK1B} dst_t;
    dst_t        st;
    assign s_hdr    = (st == D_HDR);
    assign s_subhdr = (st == D_SUBHDR);
    assign s_fields = (st == D_FIELDS);
    assign s_wdata  = (st == D_WDATA);
    assign s_fwd    = (st == D_FWD);
    assign s_guni   = (st == D_GUNI);
    assign s_end    = (st == D_END);
    assign s_gwait  = (st == D_GWAIT);
    assign s_grwait = (st == D_GRWAIT);
    assign g_fin    = (st == D_GRWAIT) | (st == D_FENCE);
    assign s_event  = (st == D_EVENT);
    assign s_rdata  = (st == D_RDATA);

    wire [31:0]  f [0:14];                          // the command's fixed fields
    generate for (genvar gk = 0; gk < 15; gk = gk + 1) begin : FI
        assign f[gk] = fld[gk*32 +: 32];
    end endgenerate

    // the buffer table's read, registered once more before the range checks (timing at 120 MHz: the block RAM's latch ->
    // the tag compare -> the 32-bit add and compare -> the error fields is 13 levels); a lookup takes one cycle more (a
    // handful per command)
    reg          bl_v; reg [29:0] bl_b, bl_s;
    // where the command's range ends, per kind of command, formed ahead of the lookup: the fields and blen stand from
    // the fields phase on and the lookup takes three cycles, so D_LOOK2 only compares a registered sum with the
    // buffer's size (WRITE_BUFFER: offset + data bytes; VS_PROGRAM: offset + 8 bytes an instruction; READ_BUFFER:
    // offset + length)
    reg  [32:0]  end_wb, end_vp, end_rb;
    always @(posedge clk) begin
        end_wb <= {1'b0, f[1]} + {17'h0, blen - 16'd8};
        end_vp <= {1'b0, f[1]} + {1'b0, f[2][28:0], 3'd0};
        end_rb <= {1'b0, f[1]} + {1'b0, f[2]};
    end
    wire [16:0]  sub_words = ({1'b0, wcur[31:16]} + 17'd3) >> 2;             // the sub-header's body in words

    reg [1:0]  pend_op;                             // xfer op launched in D_XCMD
    localparam [1:0] OP_WRITE = 2'd0, OP_READ = 2'd1, OP_MEMTEST = 2'd2;
    // a write into A's memory (MEM_WRITE / WRITE_BUFFER / MEMTEST) waits for the geometry to drain: a draw in
    // flight (draws overlap) may still be fetching the buffer, and the feed's burst cache is invalidated only
    // at a draw's start (else: stale bursts of a rewritten buffer)
    wire x_fire = (st == D_XCMD) && x_cmd_ready && !x_cmd_valid && (pend_op == OP_READ || !g_busy);
    assign rd_start = x_fire && (pend_op == OP_READ);

    // forward the command to board B: w0, seq, the fields read so far, then the rest of the body
    reg  [31:0]  bw_t;                              // D_WAITB timer
    reg          b_gone;                            // a wait timed out: fail B commands at once until link_ok
    task automatic forward();
        begin
            if (link_ok) begin fw_i <= 0; fw_len <= 16'd2 + {12'h0, fi} + wleft; st <= D_FWD; end
            else if (b_gone) raise_err(ERR_NO_B, 32'h0);
            else begin bw_t <= 0; st <= D_WAITB; end
        end
    endtask
    task automatic raise_err(input [7:0] code, input [31:0] detail);
        begin
            e_is_err <= 1'b1; e_code <= EV_ERROR; e_a0 <= {24'h0, code}; e_a1 <= {24'h0, mtype}; e_a2 <= detail;
            in_batch <= 1'b0;                       // an error ends a batch: the rest of the entry is dropped at D_END
            st <= D_EVENT;
        end
    endtask

    always @(posedge clk) begin
        bt_we <= 1'b0; x_cmd_valid <= 1'b0;
        if (rst) begin
            st <= D_HDR;
            c_cmds <= 0; mt_last_errors <= 0; c_fwd <= 0; b_gone <= 1'b0;
            in_batch <= 1'b0;
        end else begin
            case (st)
                D_HDR: if (rerr_pend) begin                 // an aborted frame's error, under its FLUSH's seq / sub index
                    raise_err(ERR_RENDER, rerr_rt);
                    e_a1 <= {24'h0, T_FLUSH};               // raise_err reads the previous command's type
                end else if (q_valid) begin
                    in_batch <= 1'b0;
                    if (q_data[31:24] != Q_MARK) begin
                        // corrupted queue entry: report and skip this burst
                        e_is_err <= 1'b1; e_code <= EV_ERROR; e_a0 <= {24'h0, ERR_LEN}; e_a1 <= 32'hFFFF_FFFF;
                        e_a2 <= q_data[31:0]; st <= D_EVENT;
                    end else if (q_data[23:16] == T_BATCH) begin   // the body = sub-messages
                        in_batch <= 1'b1;
                        st <= (q_data[15:0] < 16'd4) ? D_END : D_SUBHDR;
                    end else st <= D_FIELDS;
                end
                D_SUBHDR: if (take_sub) begin               // {u8 type, u8 flags, u16 body bytes}: the next sub-message
                    if (sub_words > {1'b0, eleft - 16'd1}) begin   // claims more than the entry holds: ERR_LEN ends the batch
                        in_batch <= 1'b0;
                        e_is_err <= 1'b1; e_code <= EV_ERROR; e_a0 <= {24'h0, ERR_LEN}; e_a1 <= {24'h0, wcur[7:0]};
                        e_a2 <= {16'h0, wcur[31:16]}; st <= D_EVENT;
                    end else begin
                        st <= D_FIELDS;
                    end
                end
                D_FIELDS: begin
                    if (fi == nf || (!w_nz && !take_field)) st <= D_EXEC;
                end
                D_EXEC: begin
                    if (fi < nf) raise_err(ERR_LEN, {16'h0, blen});
                    else case (mtype)
                        T_MEM_WRITE, T_MEM_READ, T_MEMTEST: begin
                            if (f[0][7:0] == 8'd1) forward();
                            else if (f[0][7:0] != 8'd0) raise_err(ERR_BOARD, f[0]);
                            else if (mtype == T_MEMTEST && (f[1][4:0] != 0 || f[2][4:0] != 0)) raise_err(ERR_LEN, f[2]);
                            else begin
                                x_addr <= f[1][29:0];
                                x_seed <= f[3]; x_flags <= f[4][1:0];
                                if (mtype == T_MEM_WRITE)    begin pend_op <= OP_WRITE;   x_len <= blen - 16'd8; end
                                else if (mtype == T_MEM_READ) begin pend_op <= OP_READ;   x_len <= f[2][29:0]; r_tag <= f[3]; end
                                else                          begin pend_op <= OP_MEMTEST; x_len <= f[2][29:0]; end
                                st <= D_XCMD;
                            end
                        end
                        T_CREATE_BUFFER: begin
                            if (f[0][15]) forward();
                            else if (f[0][14]) raise_err(ERR_HANDLE, f[0]);
                            else if (f[1][4:0] != 0 || f[1] < HEAP_LO || f[2] == 0 || {1'b0, f[1]} + {1'b0, f[2]} > {1'b0, HEAP_HI})
                                raise_err(ERR_HEAP, f[1]);
                            else begin
                                bt_we <= 1'b1; bt_widx <= f[0][9:0]; bt_wv <= 1'b1; bt_wu <= f[0][19:16];
                                bt_wb <= f[1][29:0]; bt_ws <= f[2][29:0];
                                c_cmds <= c_cmds + 1; st <= D_END;
                            end
                        end
                        T_DESTROY: begin
                            if (f[0][15]) forward();
                            else if (f[0][14]) raise_err(ERR_HANDLE, f[0]);
                            else begin bt_we <= 1'b1; bt_widx <= f[0][9:0]; bt_wv <= 1'b0; c_cmds <= c_cmds + 1; st <= D_END; end
                        end
                        T_WRITE_BUFFER, T_READ_BUFFER: begin
                            if (f[0][15]) forward();
                            else if (f[0][14]) raise_err(ERR_HANDLE, f[0]);
                            else begin bt_ridx <= f[0][9:0]; st <= D_LOOK1; end
                        end
                        T_FENCE: st <= D_FENCE;
                        T_SET_MODE, T_PRESENT, T_COPY_BUFFER, T_CURSOR, T_CURSOR_POS, T_SET_PALETTE, T_FLUSH, T_DRAW_STATE: forward();
                        // ---- the geometry stage (A-local 3D)
                        T_FRAME_BEGIN: begin g_op <= 3'd0; st <= D_GWAIT; end
                        T_VS_PROGRAM: begin
                            if (f[0][15] || f[0][14]) raise_err(ERR_HANDLE, f[0]);
                            else if (f[1][4:0] != 0 || f[2] == 0 || f[2] > 32'd4096) raise_err(ERR_RANGE, f[2]);
                            else begin bt_ridx <= f[0][9:0]; st <= D_LOOK1; end
                        end
                        T_VS_UNIFORMS: begin
                            if (f[0][15:0] + f[0][31:16] > 32'd256 || f[0][31:16] == 0 || blen != 16'd4 + (f[0][31:16] << 4)) raise_err(ERR_RANGE, f[0]);
                            else begin g_op <= 3'd2; st <= D_GWAIT; end
                        end
                        T_VERTEX_ATTR: begin                    // size 1..4, type 0..6 (attr_conv: BYTE .. FLOAT, FP24)
                            if (f[0][18:16] == 0 || f[0][18:16] > 4 || f[0][22:20] == 3'd7) raise_err(ERR_RANGE, f[0]);
                            else if (f[0][8] && (f[2][31:30] != 0 || f[3][31:30] != 0)) raise_err(ERR_RANGE, f[2]);   // byte stride / offset inside a 1 GB space
                            else if (f[0][8] && (f[1][15] || f[1][14])) raise_err(ERR_HANDLE, f[1]);
                            else if (f[0][8]) begin bt_ridx <= f[1][9:0]; st <= D_LOOK1; end
                            else begin g_op <= 3'd3; st <= D_GWAIT; end            // a disabled attribute: no buffer
                        end
                        T_VS_STATE: begin                       // the target: 1..2048 pixels each way (A's bins: 512 bands of 4 rows)
                            if (f[5][15:0] == 0 || f[5][15:0] > 16'd2048 || f[5][31:16] == 0 || f[5][31:16] > 16'd2048) raise_err(ERR_RANGE, f[5]);
                            else begin g_op <= 3'd4; st <= D_GWAIT; end
                        end
                        T_DRAW: begin                           // first / count: 32 bits (ES 2.0 sets no limit on a draw's size)
                            if (f[0][2:0] > 3'd6) raise_err(ERR_RANGE, f[0]);     // triangles, strip, fan, points, lines, line strip, line loop
                            else if (f[0][8] && (f[1][15] || f[1][14])) raise_err(ERR_HANDLE, f[1]);
                            else if (f[0][8]) begin bt_ridx <= f[1][9:0]; st <= D_LOOK1; end
                            else begin g_op <= 3'd5; st <= D_GWAIT; end
                        end
                        T_CREATE_IMAGE, T_WRITE_IMAGE, T_READ_IMAGE, T_FILL_IMAGE, T_COPY_IMAGE, T_GEN_MIPMAP: begin
                            if (!f[0][15]) raise_err(ERR_HANDLE, f[0]);      // images exist on board B only
                            else forward();
                        end
                        default: raise_err(ERR_TYPE, 32'h0);
                    endcase
                end
                D_LOOK1: st <= D_LOOK1B;                     // table read latency
                D_LOOK1B: begin bl_v <= bt_rv; bl_b <= bt_rb; bl_s <= bt_rs; st <= D_LOOK2; end   // the read registered (bl_*)
                D_LOOK2: begin
                    if (!bl_v) raise_err(ERR_HANDLE, (mtype == T_VERTEX_ATTR || mtype == T_DRAW) ? f[1] : f[0]);
                    else if (mtype == T_VS_PROGRAM) begin   // offset + 8 bytes per instruction inside the buffer
                        if (end_vp > {3'b000, bl_s}) raise_err(ERR_RANGE, f[1]);
                        else begin g_base <= bl_b; g_op <= 3'd1; st <= D_GWAIT; end
                    end else if (mtype == T_VERTEX_ATTR || mtype == T_DRAW) begin
                        if (mtype == T_DRAW && {1'b0, f[2]} > {2'b00, bl_s}) raise_err(ERR_RANGE, f[2]);
                        else begin g_base <= bl_b; g_op <= (mtype == T_DRAW) ? 3'd5 : 3'd3; st <= D_GWAIT; end
                    end else if (mtype == T_WRITE_BUFFER) begin
                        if (end_wb > {3'b000, bl_s}) raise_err(ERR_RANGE, f[1]);
                        else begin x_addr <= bl_b + f[1][29:0]; x_len <= blen - 16'd8; pend_op <= OP_WRITE; st <= D_XCMD; end
                    end else begin
                        if (end_rb > {3'b000, bl_s}) raise_err(ERR_RANGE, f[1]);
                        else begin x_addr <= bl_b + f[1][29:0]; x_len <= f[2][29:0]; r_tag <= f[3]; pend_op <= OP_READ; st <= D_XCMD; end
                    end
                end
                D_XCMD: if (x_fire) begin                    // (the wait: see x_fire)
                    x_cmd_valid <= 1'b1; x_op <= pend_op;
                    case (pend_op)
                        OP_WRITE:   st <= D_WDATA;
                        OP_READ:    st <= D_RDATA;           // (the READ_DATA sender takes the length: rd_start)
                        default:    st <= D_MTWAIT;
                    endcase
                end
                D_WDATA: if (!w_nz && !take_wd) begin c_cmds <= c_cmds + 1; st <= D_END; end
                D_RDATA: begin
                    if (!r_pend) begin
                        if (r_fin) begin c_cmds <= c_cmds + 1; st <= D_END; end
                    end
                end
                D_MTWAIT: if (x_mt_done) begin
                    mt_last_errors <= x_mt_errors;
                    e_is_err <= 1'b0; e_code <= EV_MEMTEST; e_a0 <= x_mt_errors; e_a1 <= {2'b00, x_mt_first_bad};
                    e_a2 <= {2'b00, x_len};
                    c_cmds <= c_cmds + 1; st <= D_EVENT;
                end
                // ---- geometry commands: wait for what each needs (the geometry port's gw_ok), then the port applies the
                //      operation (FRAME / load wait for their completion)
                D_GWAIT: if (gw_ok) begin
                    case (g_op)
                        3'd0: begin st <= D_GFRAME; end
                        3'd1: begin st <= D_GLOAD; end
                        3'd2: begin st <= D_GUNI; end
                        3'd3: begin
                            c_cmds <= c_cmds + 1; st <= D_END;
                        end
                        3'd4: begin
                            c_cmds <= c_cmds + 1; st <= D_END;
                        end
                        default: begin
                            c_cmds <= c_cmds + 1; st <= D_END;
                        end
                    endcase
                end
                D_GFRAME: if (g_frame_done) begin c_cmds <= c_cmds + 1; st <= D_END; end
                D_GLOAD:  if (g_ld_done) begin c_cmds <= c_cmds + 1; st <= D_END; end
                // a forwarded FLUSH: B runs the frame from the render stream, which A's render side now produces from the
                // frame's bank once the geometry has drained and the previous stream has ended (the geometry port starts
                // it); the sequencer goes on (the next frame's geometry overlaps the stream), the render monitor watches
                // the stream
                // a FLUSH forwarded before a SYNC has no frame on B any more: it is not streamed (ERR_RENDER, detail 0)
                // (an error of A's, not of the command: a batch carries on)
                D_GRWAIT: if (fl_dead || sync_go) begin raise_err(ERR_RENDER, 32'h0); in_batch <= in_batch; end
                          else if (!g_busy && !g_rbusy && g_mem_ok) begin
                              st <= D_END;
                          end
                D_GUNI: begin                                   // 4 body words per uniform (the geometry port packs them)
                    if (!w_nz && !take_uni) begin c_cmds <= c_cmds + 1; st <= D_END; end
                end
                D_FENCE: if (!x_busy && !x_cmd_valid && !g_busy && !g_rbusy && g_mem_ok) begin   // A's whole work: the geometry's writes and the render stream included
                    if (link_ok) begin fw_i <= 0; fw_len <= 16'd2 + {12'h0, fi} + wleft; st <= D_FWD; end
                    else if (!b_gone) begin bw_t <= 0; st <= D_WAITB; end
                    else begin
                        e_is_err <= 1'b0; e_code <= EV_FENCE; e_a0 <= f[0]; e_a1 <= 0; e_a2 <= 0;
                        c_cmds <= c_cmds + 1; st <= D_EVENT;
                    end
                end
                D_FWD: if (f_valid && f_ready) begin
                    fw_i <= fw_i + 16'd1;
                    if (f_last) begin c_cmds <= c_cmds + 1; c_fwd <= c_fwd + 1; st <= (mtype == T_FLUSH) ? D_GRWAIT : D_END; end
                end
                D_EVENT: begin
                    if (!ev_pend) begin                     // (the event sender latches the words)
                    end else begin
                        if (ev_done) begin st <= D_END; end
                    end
                end
                D_END: if (in_batch) begin                   // a sub-message is done: drop what it did not read, then the next one
                    if (!w_nz && !take_skip) begin
                        if (eleft == 0) in_batch <= 1'b0;    // the batch's last: the entry ends as any other (below, next cycle)
                        else st <= D_SUBHDR;
                    end
                end else begin                               // discard the rest of the entry
                    if (bleft == 0 && !load_body) st <= D_HDR;
                end
                D_WAITB: begin                              // the board link is down: wait for it (retrain) or give up
                    if (link_ok) begin fw_i <= 0; fw_len <= 16'd2 + {12'h0, fi} + wleft; st <= D_FWD; end
                    else if (bw_t == B_WAIT) begin
                        b_gone <= 1'b1;
                        if (mtype == T_FENCE) begin
                            e_is_err <= 1'b0; e_code <= EV_FENCE; e_a0 <= f[0]; e_a1 <= 0; e_a2 <= 0;
                            c_cmds <= c_cmds + 1; st <= D_EVENT;
                        end else raise_err(ERR_NO_B, 32'h0);
                    end else bw_t <= bw_t + 1;
                end
                default: st <= D_HDR;
            endcase
            if (link_ok) b_gone <= 1'b0;
        end
    end
endmodule
`default_nettype wire
