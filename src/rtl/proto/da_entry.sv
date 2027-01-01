// da_entry — board A's dispatcher, the entry reader: pops an ingress-queue entry burst by burst (fb_pkg entry format) and
// holds the command being executed — its type, body bytes and seq, its fixed fields, a batch's position — and the body
// as a word stream the other parts take words from.
// The sequencer's phase arrives as levels (s_*), one per state this part acts in:
//   s_hdr     the header burst is taken (load_hdr), or the render monitor's deferred error takes the cycle: the command
//             is then the FLUSH's (type, seq r_seq, sub index r_idx) and the queue does NOT pop
//   s_subhdr  a batch's sub-header {u8 type, u8 flags, u16 body bytes} is taken from the stream (take_sub)
//   s_fields  the fixed fields f[0 .. nf-1] are taken (take_field)
//   s_wdata, s_fwd (with fw_body), s_guni   the transfer engine, the link port, the uniform packer take body words
//   s_end     a sub-body's unread words are dropped (take_skip, in a batch) or the rest of the entry (bursts popped unread)
// Word stream: wcur is the current word, valid while bvalid && wleft != 0; a take_* strobe says which reader takes it
// this cycle (each is this part's decision from the phase and the reader's ready). wleft = body words not consumed,
// bleft = body bursts not loaded, eleft = a batch's words after the current sub-message.
// The command (levels, stable from the fields phase on): mtype, blen, mseq, fi / nf (fields read / expected), the fields
// (fld = f[14] .. f[0]), sub_idx (0 outside a batch).
`default_nettype none
module da_entry (
    input  wire          clk, rst,
    // ingress queue pop side
    input  wire          q_valid,
    input  wire [255:0]  q_data,
    output wire          q_ready,
    // the sequencer's phase and its batch flag
    input  wire          s_hdr, s_subhdr, s_fields, s_wdata, s_fwd, s_guni, s_end,
    input  wire          in_batch,
    // the render monitor's deferred error
    input  wire          rerr_pend,
    input  wire [31:0]   r_seq,
    input  wire [7:0]    r_idx,
    // the readers' side: the transfer engine's write data, the forward stream (its body phase)
    input  wire          x_wd_ready,
    output wire          x_wd_valid,
    output wire [31:0]   x_wd_data,
    input  wire          f_ready, fw_body,
    // the word stream
    output reg  [31:0]   wcur,                      // = bw[bwi], a REGISTER (its block below)
    output reg           bvalid,
    output reg  [15:0]   wleft, bleft,              // body words not consumed, body bursts not loaded
    output reg           w_nz,                      // wleft != 0, a REGISTER written with wleft
    output wire          load_body,
    output wire          take_field, take_wd, take_fwd, take_uni, take_sub, take_skip,
    // the command
    output reg  [7:0]    mtype,
    output reg  [15:0]   blen,
    output reg  [31:0]   mseq,
    output reg  [3:0]    fi, nf,
    output wire [479:0]  fld,
    output reg  [15:0]   eleft,
    output reg  [7:0]    sub_idx,
    // profile: cycles idle with no command queued
    output reg  [31:0]   c_hdr_wait
);
    import fb_pkg::*;

    reg  [7:0]   sub_n;                             // BATCH: the count of sub-messages taken
    reg  [255:0] bw;
    reg  [2:0]   bwi;
    reg  [31:0]  f [0:14];                          // fixed fields (VS_STATE has 13, or 15 with its rectangle)
    generate for (genvar gk = 0; gk < 15; gk = gk + 1) begin : FO
        assign fld[gk*32 +: 32] = f[gk];
    end endgenerate

    // field counts per type. VS_STATE's are 13, or 15 when its body has the two rectangle words (60 bytes):
    // the longer form is the same type, so a host that sends it to a board A that reads 13 loses nothing but the rectangle
    // (the two words are a sub-body's unread tail there), and one that sends 13 words here gets the whole target
    function automatic [3:0] nfields(input [7:0] t, input [15:0] len);
        case (t)
            T_MEM_WRITE, T_WRITE_BUFFER:  nfields = 4'd2;
            T_MEM_READ, T_READ_BUFFER:    nfields = 4'd4;
            T_MEMTEST:                    nfields = 4'd5;
            T_CREATE_BUFFER:              nfields = 4'd3;
            T_DESTROY, T_FENCE, T_CREATE_IMAGE, T_WRITE_IMAGE, T_READ_IMAGE, T_FILL_IMAGE, T_COPY_IMAGE,
            T_GEN_MIPMAP:                 nfields = 4'd1;
            T_VS_PROGRAM:                 nfields = 4'd3;     // {0, handle}, byte offset, instructions
            T_VS_UNIFORMS:                nfields = 4'd1;     // {count, first}, then count x 4 words
            T_VERTEX_ATTR:                nfields = 4'd8;     // {normalized[24], type[22:20], size[18:16], enabled[8], index[3:0]}, {0, handle}, stride (bytes), offset (bytes), const x y z w
            T_VS_STATE:                   nfields = (len >= 16'd60) ? 4'd15 : 4'd13;    // sxs sxo sys syo (x16), {0, fsmask, line width[15:9], front_cw, cull}, {height, width}, draw id, zs, zo (depth range), gxlo gxhi gylo gyhi (guard band) [, {y0, x0}, {y1, x1}: the rectangle]
            T_DRAW:                       nfields = 4'd5;     // {0, u8, indexed, mode}, {0, handle}, byte offset, first (32 bits), count (32 bits)
            T_FRAME_BEGIN:                nfields = 4'd1;
            T_FLUSH:                      nfields = 4'd7;     // forwarded as read; the clear and the depth format: the frame's starting depth
            default:                      nfields = 4'd0;
        endcase
    endfunction

    // an entry's body in words, (bytes + 3) >> 2 in 16 bits, is zero for no bytes and for the three lengths whose sum
    // wraps: its "not zero" without the adder
    function automatic bit words_nz(input [15:0] len);
        words_nz = (len != 16'd0) && !(&len[15:2] && len[1:0] != 2'd0);
    endfunction

    assign take_field = s_fields && bvalid && fi < nf && w_nz;
    assign take_wd    = s_wdata && bvalid && w_nz && x_wd_ready;
    assign take_fwd   = s_fwd && fw_body && bvalid && w_nz && f_ready;
    assign take_uni   = s_guni && bvalid && w_nz;
    assign take_sub   = s_subhdr && bvalid;                                   // a sub-header word (eleft != 0 here)
    assign take_skip  = s_end && in_batch && bvalid && w_nz;                  // a sub-body's unread words
    wire want_words = (s_fields && fi < nf && w_nz) || (s_wdata && w_nz) ||
                      (s_fwd && fw_body && w_nz) || (s_guni && w_nz) ||
                      (s_subhdr) || (s_end && in_batch && w_nz);
    wire [16:0]  sub_words = ({1'b0, wcur[31:16]} + 17'd3) >> 2;             // the sub-header's body in words
    assign load_body  = !bvalid && bleft != 0 && q_valid && (want_words || (s_end && !in_batch));
    // the deferred ERR_RENDER takes the D_HDR cycle without reading a header: the queue must NOT pop then (a pop would drop
    // the next entry's header burst, and the dispatcher would read that entry's body as a header)
    wire load_hdr   = s_hdr && q_valid && !rerr_pend;
    assign q_ready  = load_body || load_hdr;
    // the current body word as a register: loaded with word 0 of a burst, stepped with bwi (timing at 120 MHz: keeps the
    // 8 : 1 word select out of the path into the unpacker's decode). Same priority as bw / bwi
    wire bw_adv = take_field || take_wd || take_fwd || take_uni || take_skip || take_sub;
    // (a word is taken only while bvalid, a burst loaded only while not: the two never share a cycle)
    always @(posedge clk) begin
        if (load_body) wcur <= q_data[31:0];
        if (bw_adv)    wcur <= bw[(bwi + 3'd1)*32 +: 32];
    end
    assign x_wd_valid = s_wdata && bvalid && w_nz;
    assign x_wd_data  = wcur;

    always @(posedge clk) begin
        if (rst) begin
            bvalid <= 1'b0; bleft <= 0; wleft <= 0; w_nz <= 1'b0;
            c_hdr_wait <= 0;
            sub_idx <= 0; sub_n <= 0; eleft <= 0;
        end else begin
            // ---- word unpacker ----
            if (load_body) begin bw <= q_data; bwi <= 0; bvalid <= !(s_end && !in_batch); bleft <= bleft - 1'b1; end
            if (take_field || take_wd || take_fwd || take_uni || take_skip || take_sub) begin
                bwi <= bwi + 1'b1;
                if (!take_sub) begin                        // a sub-header is an entry word, not a sub-body word
                    wleft <= wleft - 1'b1; w_nz <= (wleft != 16'd1);
                end
                if (bwi == 3'd7) bvalid <= 1'b0;
            end
            if (s_hdr && !q_valid && !rerr_pend) c_hdr_wait <= c_hdr_wait + 1;   // nothing to do: the host has not sent the next command

            if (s_hdr) begin
                if (rerr_pend) begin                        // an aborted frame's error, under its FLUSH's seq / sub index
                    mseq <= r_seq; mtype <= T_FLUSH; sub_idx <= r_idx; bleft <= 0; wleft <= 0; w_nz <= 1'b0; bvalid <= 1'b0;
                end else if (q_valid) begin
                    mtype <= q_data[23:16]; blen <= q_data[15:0]; mseq <= q_data[63:32];
                    bleft <= (q_data[15:0] + 16'd31) >> 5; wleft <= (q_data[15:0] + 16'd3) >> 2;
                    w_nz <= words_nz(q_data[15:0]);
                    bvalid <= 1'b0; fi <= 0; nf <= nfields(q_data[23:16], q_data[15:0]);
                    for (int k = 0; k < 13; k++) f[k] <= 0;
                    sub_idx <= 0; sub_n <= 0;
                    if (q_data[31:24] != Q_MARK) begin
                        // corrupted queue entry: this burst is skipped
                        bleft <= 0;
                    end else if (q_data[23:16] == T_BATCH) begin   // the body = sub-messages: the entry's words, none of a sub-body yet
                        eleft <= (q_data[15:0] + 16'd3) >> 2; wleft <= 0; w_nz <= 1'b0;
                    end
                end
            end
            if (s_subhdr) begin
                if (take_sub) begin                         // {u8 type, u8 flags, u16 body bytes}: the next sub-message
                    mtype <= wcur[7:0]; blen <= wcur[31:16]; sub_idx <= sub_n; sub_n <= sub_n + 1'b1;
                    fi <= 0; nf <= nfields(wcur[7:0], wcur[31:16]);
                    for (int k = 0; k < 13; k++) f[k] <= 0;
                    if (sub_words > {1'b0, eleft - 16'd1}) begin   // claims more than the entry holds: the batch ends
                        wleft <= 0; w_nz <= 1'b0; eleft <= 0;
                    end else begin                              // (sub_words is zero only for a body of no bytes)
                        wleft <= sub_words[15:0]; w_nz <= (wcur[31:16] != 16'd0); eleft <= eleft - 16'd1 - sub_words[15:0];
                    end
                end
            end
            if (s_fields) begin
                if (take_field) begin f[fi] <= wcur; fi <= fi + 1'b1; end
            end
            if (s_end) begin
                if (!in_batch) bvalid <= 1'b0;              // the rest of the entry is discarded
            end
        end
    end
endmodule
`default_nettype wire
