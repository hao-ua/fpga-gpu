// asu_rec — the record store and the record writer of a_setup (board A's triangle setup).
//   The record (110 words at most: 30 + 10 per read varying; 14 bursts) in BLOCK RAM: 256 bits x 32 rows = two
//   buffers x 16 bursts (the stream lands its blocks in the buffer its primitive was started in; the header rows are
//   those of the back's buffer), eight 32-bit columns with write enables of their own. ONE write port, shared by a
//   scheduler: a varying block (10 words at 30 + 10 k: two rows) goes first, the header (rows 0 .. 3 of the back's
//   buffer; row 3's columns 6 / 7 are block 0's first words and stay) follows a row per cycle as its words become
//   known. The read port feeds w_data a row per beat.
//   The record write, started at the hand-off, puts the record at the bank's base + id * 128 words through a
//   mem_arb write port: the varying-block bursts 4 .. nb-1 as soon as the difference stream has landed them, then
//   the header bursts; the i-th burst written is wseq(i): 4, 5, .., nb-1, then the header rows 0, 1, 3, 2 (row 3,
//   the depth bound, is usually ready before row 2, the slopes). A header burst goes out as soon as ITS row has
//   landed (written two cycles ago, so w_data has read it).
//   asu_front   hand (strobe: a new record — its four header rows are pending, the write starts with tid, nv, bank)
//   asu_diff    blk_we + blk_buf / blk_k / blk_d (strobe + data: a varying block; one block is queued, two rows),
//               strm_ok (levels, per buffer: every block has landed)
//   asu_back    bbuf (level: its buffer), hw_ok (levels: header row r can be written), hr -> hdr_row (read port:
//               the lowest header row that is pending and ready, address out, data in, same cycle); hw_pend1, w_run,
//               nb (levels)
//   mem_arb     the write master w_*: the bursts of a record pipelined, the command never ahead of its data
`default_nettype none
module asu_rec #(
    parameter int IDX_W = 20,
    parameter [28:0] REC_BASE = 29'h1000000,    // word address of bank 0's record 0
    parameter [28:0] REC_BANK_W = 29'h2000000   // words per record bank; bank 1 follows bank 0
)(
    input  wire        clk, rst,
    input  wire        bank,                    // the record bank of the frame being built
    // the hand-off
    input  wire        hand,
    input  wire [IDX_W-1:0] tid,
    input  wire [3:0]  nv,
    // the varying blocks
    input  wire        blk_we, blk_buf,
    input  wire [3:0]  blk_k,
    input  wire [319:0] blk_d,
    input  wire [1:0]  strm_ok,
    // the header rows
    input  wire        bbuf,
    input  wire [3:0]  hw_ok,
    output wire [1:0]  hr,
    input  wire [255:0] hdr_row,
    output wire        hw_pend1,
    output reg         w_run,
    output reg  [4:0]  nb,                      // bursts to write
    // record write master (mem_arb write port)
    output wire        w_req,                   // (only while a burst can go or a command is owed: the binner writes in between)
    output wire        w_en,
    output reg  [28:0] w_addr,                  // (per burst: the record's base + the burst's offset, registered)
    output reg  [255:0] w_data,
    output wire [31:0] w_mask,
    output wire        w_wren, w_wend,
    input  wire        w_rdy, w_wdf_rdy,
    output reg         prof_w                   // profile tap, registered: the writer refused by the arbiter
);
    // the part's own reset register: one cycle behind the input
    reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;
    assign w_mask = 32'd0;
    (* ram_style = "block" *) reg [255:0] rmem [0:31];
    reg blkq_v = 1'b0, blkq_ph = 1'b0, blkq_buf = 1'b0; reg [3:0] blkq_k = 4'd0; reg [319:0] blkq_d;   // the block queue: one block, two rows
    reg [3:0] hw_pend = 4'd0;                                                                         // the header writer: rows still to write
    assign hw_pend1 = hw_pend[1];
    reg [4:0] bc, bd;                                        // commands accepted, data beats accepted
    reg w_arm, blk_ok; reg [3:0] hrow_ok; reg [28:0] w_base;   // w_arm: w_run a cycle old — w_data has loaded the first burst, blk_ok is the new buffer's
    function automatic [3:0] wseq(input [4:0] i, input [4:0] n);
        reg [4:0] k; k = i - (n - 5'd4);
        wseq = (i < n - 5'd4) ? 4'(i + 5'd4) : (k == 5'd2) ? 4'd3 : (k == 5'd3) ? 4'd2 : 4'(k);
    endfunction
    wire [3:0] w_bd_b = wseq(bd, nb);
    wire w_bd_ok = w_arm && ((w_bd_b >= 4'd4) ? blk_ok : hrow_ok[w_bd_b[1:0]]);   // the next data beat's burst has landed (and is in w_data)
    always @(posedge clk) prof_w <= (w_en && !w_rdy) || (w_wren && !w_wdf_rdy);
    assign w_en   = w_run && (bc < nb) && ((bc < bd) || (bc == bd && w_wren));   // a command only once its data is in (or goes now)
    assign w_wren = w_run && (bd < nb) && (bd <= bc + 5'd2) && w_bd_ok;   // data at most two bursts ahead of the commands
    assign w_wend = w_wren;
    // The write port is requested only while a beat can go or a command is owed (held from the hand-off to the record's
    // last burst, it would make the binner's writes of the primitive before wait for the whole record). mem_arb changes
    // the owner at a clock edge where the owner's request is low: in such a cycle w_wren and w_en are low as well (no
    // beat ready, commands and data level), so no transfer is cut in two.
    assign w_req  = w_run && (((bd < nb) && w_bd_ok) || (bc != bd));
    // ---- the record memory's writes and read, in a block of their own without the reset term (timing at 120 MHz:
    //      a reset term in every buffer flop's clock enable is a long route from the reset replica; the rows are
    //      rewritten in full before every record, so a stray write after a reset is harmless; the queue / writer flags
    //      power up clear).
    wire [3:0] hw_can = hw_pend & hw_ok;
    assign hr = hw_can[0] ? 2'd0 : hw_can[1] ? 2'd1 : hw_can[2] ? 2'd2 : 2'd3;   // the lowest header row that is pending and ready
    wire [6:0] blk_o = 7'd30 + 7'(blkq_k) * 7'd10;                      // the queued block's first word; its two rows: blk_o >> 3, + 1
    wire [4:0] rd_addr = {bbuf, (w_wren && w_wdf_rdy) ? wseq(bd + 5'd1, nb) : wseq(bd, nb)};   // the beat's row (the next one as a beat goes)
    always @(posedge clk) begin : RECMEM
        reg [4:0] a; reg [7:0] we; reg [255:0] d;
        we = 8'h00; a = 5'd0; d = '0;
        if (blkq_v) begin                                           // a block's row (the first: columns from blk_o & 7 up; the second: the rest)
            a = {blkq_buf, 4'(blk_o[6:3] + 7'(blkq_ph))};
            for (int c = 0; c < 8; c++) begin : BC
                int j; j = blkq_ph ? (8 + c - int'(blk_o[2:0])) : (c - int'(blk_o[2:0]));
                if (j >= 0 && j <= 9) begin we[c] = 1'b1; d[c*32 +: 32] = blkq_d[j*32 +: 32]; end
            end
            if (blkq_ph) blkq_v <= 1'b0; else blkq_ph <= 1'b1;
        end else if (hw_can != 4'd0) begin                          // a header row (row 3: columns 0 .. 5 only)
            a = {bbuf, 2'b00, hr}; we = (hr == 2'd3) ? 8'h3F : 8'hFF;
            d = hdr_row;
            hw_pend[hr] <= 1'b0;
        end
        for (int c = 0; c < 8; c++) if (we[c]) rmem[a][c*32 +: 32] <= d[c*32 +: 32];
        w_data <= rmem[rd_addr];
        if (hand) hw_pend <= 4'hF;                                  // a new back primitive: its four header rows (row 0 is written two
                                                                    // cycles on, from the words derived from the hand-off's snapshot)
        if (blk_we) begin                                           // (after the writer: a block landing as the previous one's last row goes out wins)
            blkq_v <= 1'b1; blkq_ph <= 1'b0; blkq_buf <= blk_buf; blkq_k <= blk_k;
            blkq_d <= blk_d;
        end
    end
    // ---- the record write (its sequence and gating: wseq / w_bd_ok above)
    always @(posedge clk) begin
        if (rst_q) begin
            w_run <= 1'b0; w_arm <= 1'b0; blk_ok <= 1'b0; hrow_ok <= 4'd0;
        end else begin
            blk_ok <= strm_ok[bbuf] && !blkq_v;                          // the back's varying blocks landed and are written (a cycle after)
            hrow_ok <= hand ? 4'd0 : ~hw_pend;                           // header row r was written (hw_pend[r] low since last cycle): w_data can hold it now
            w_arm <= w_run;
            if (w_run) begin                                             // (w_data: the record memory's read, RECMEM above)
                if (w_en && w_rdy) begin bc <= bc + 5'd1; w_addr <= w_base + {20'd0, wseq(bc + 5'd1, nb), 3'd0}; end
                if (w_wren && w_wdf_rdy) bd <= bd + 5'd1;
                if (bc == nb && bd == nb) w_run <= 1'b0;
            end
            if (hand) begin                                              // a record's write starts
                nb <= 5'((30 + 10*nv + 7) / 8); bc <= 5'd0; bd <= 5'd0; w_run <= 1'b1;
                w_base <= REC_BASE + (bank ? REC_BANK_W : 29'd0) + {tid, 7'd0};
                w_addr <= REC_BASE + (bank ? REC_BANK_W : 29'd0) + {tid, 7'd0} + {20'd0, wseq(5'd0, 5'((30 + 10*nv + 7) / 8)), 3'd0};
            end
        end
    end
    // synthesis translate_off
`ifdef A_SETUP_DBG
    int dbg_c = 0;
    always @(posedge clk) begin
        dbg_c <= dbg_c + 1;
        if (!rst && (dbg_c % 20000 == 19999))
            $display("a_setup dbg rec: w_run %b bc %0d bd %0d nb %0d hw_pend %b hrow_ok %b blk_ok %b", w_run, bc, bd, nb, hw_pend, hrow_ok, blk_ok);
    end
`endif
    // synthesis translate_on
endmodule
`default_nettype wire
