// asu_diff — the shared adder of a_setup (board A's triangle setup) and the difference stream that runs on it.
//   The stream (from the primitive's first window position, beside the vertex setup): the varyings' D1 = f1 - f0 and
//   D2 = f2 - f0 per read component — issue phase 2 = D1 of the current varying (components 0..3), 3 = D2, then the
//   next varying; 4 = all issued — and dz1 = z1 - z0, dz2 = z2 - z0, which go as soon as the window z exists (zw_ok),
//   AHEAD of the varyings still to come. The collect side takes each result by its kind; a varying block {0, D2, D1,
//   f0} is handed to the record when D2.w lands. A primitive rejected after its vertex setup leaves results in
//   flight: drop_n counts them, the collector drops them (s_fly: issued, not yet collected).
//   The adder's results come out in issue order (as_kind rides with as_in): 0 = the stream's varying differences or
//   a point's plane compare (which runs with the back idle), 1 = the back's subtraction, 2 = the stream's dz1 / dz2.
//   asu_front   pt_req + pt_op / pt_a / pt_b (strobe + data: a point's plane compare), s_start (strobe: a new stream,
//               with fsmask), sx_last (strobe: the window z is valid next cycle), s_kill (strobe: stop, drop what is in
//               flight), hand (strobe: the next stream takes the other record buffer); read ports of the front's
//               vertex registers: vsel -> vd0 / vd1 / vd2, c_i -> f0v (address out, data in, same cycle); zw_f (levels)
//   asu_back    b_sub2_iss + b_as_a / b_as_b (strobe + data: its subtraction goes first, the stream waits a cycle);
//               as_v + as_r + ak_head (strobe + data + kind: every result of the adder); dz_we + s_buf + as_r (write
//               port of the back's dz1 / dz2 pair); dz_ok (levels, per record buffer: dz1 / dz2 have landed)
//   asu_rec     blk_we + s_buf / blk_k / blk_d (strobe + data: a varying block for slot blk_k of buffer s_buf);
//               strm_ok (levels, per record buffer: every block has landed); nv (level: the read varyings' count)
`default_nettype none
module asu_diff #(
    parameter int EXP_W = 7, MAN_W = 16,
    parameter bit ADD3 = 1'b1                   // the adder in 3 stages instead of 5 (float_addsub TWO_PATH); every user
                                                // waits for its out_valid, so the stage count is free
)(
    input  wire        clk, rst,
    // the front
    input  wire        pt_req, pt_op,
    input  wire [EXP_W+MAN_W:0] pt_a, pt_b,
    input  wire        s_start,
    input  wire [7:0]  fsmask,
    input  wire        sx_last, s_kill, hand,
    output wire [4:0]  vsel,
    input  wire [EXP_W+MAN_W:0] vd0, vd1, vd2,
    output wire [2:0]  c_i,
    input  wire [4*(EXP_W+MAN_W+1)-1:0] f0v,
    input  wire [3*(EXP_W+MAN_W+1)-1:0] zw_f,
    output wire        s_done,                  // the stream has collected everything (or none runs)
    output wire        drop_idle,               // no dropped result is in flight
    // the back
    input  wire        b_sub2_iss,
    input  wire [EXP_W+MAN_W:0] b_as_a, b_as_b,
    output wire        as_v,
    output wire [EXP_W+MAN_W:0] as_r,
    output wire [1:0]  ak_head,
    output wire [1:0]  dz_we,                   // as_r is dz1 (bit 0) / dz2 (bit 1) of record buffer s_buf
    output reg  [1:0]  dz_ok,
    // the record
    output reg         s_buf,                   // the record buffer of the stream
    output wire        blk_we,
    output wire [3:0]  blk_k,
    output wire [319:0] blk_d,
    output reg  [1:0]  strm_ok,
    output reg  [3:0]  nv
);
    localparam int W = 1 + EXP_W + MAN_W;
    // the part's own reset register: one cycle behind the input
    reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;
    wire [W-1:0] ZW [0:2];
    genvar gk;
    generate for (gk = 0; gk < 3; gk++) begin : PV
        assign ZW[gk] = zw_f[gk*W +: W];
    end endgenerate
    // ---- the adder
    reg as_in, as_op; reg [W-1:0] as_a, as_b;
    float_addsub #(.EXP_W(EXP_W), .MAN_W(MAN_W), .TWO_PATH(ADD3)) u_as (.clk, .rst(rst_q), .in_valid(as_in), .a(as_a), .b(as_b), .op(as_op), .out_valid(as_v), .result(as_r));
    // its results' kinds in issue order: pushed as the adder takes an operation, popped as its result comes out
    reg [1:0] as_kind; reg [1:0] akq [0:7]; reg [2:0] akq_wp, akq_rp;
    assign ak_head = akq[akq_rp];
    // ---- the stream. sbuf = the record buffer the next stream takes; strm_ok[b] / dz_ok[b]: buffer b's stream has
    //      landed every varying block / its dz pair
    reg sbuf;
    reg [7:0] srem, crem; reg [2:0] sph, cph; reg [1:0] sc, cc; reg [3:0] cblk, sblk;   // issue / collect walks
    reg [1:0] dz_i, dzc;                                    // dz1 / dz2 issued / collected (2 = both)
    reg [W-1:0] d1 [0:3], d2 [0:3];
    function automatic [2:0] lsb8(input [7:0] m); lsb8 = 3'd7; for (int k = 7; k >= 0; k--) if (m[k]) lsb8 = 3'(k); endfunction
    wire [2:0] s_i = lsb8(srem);
    assign c_i  = lsb8(crem);
    assign vsel = {s_i, sc};
    reg s_run, zw_ok; reg [5:0] s_fly, drop_n;
    wire s_dz   = s_run && zw_ok && (dz_i != 2'd2);         // a dz difference is next
    wire s_var  = s_run && (sph == 3'd2 || sph == 3'd3) && !s_dz;
    wire s_iss  = (s_dz || s_var) && !b_sub2_iss;
    wire s_drop = as_v && (ak_head != 2'd1) && (drop_n != 6'd0);
    wire s_col  = as_v && (ak_head == 2'd0) && (drop_n == 6'd0) && (cph != 3'd4);   // a varying difference lands
    wire s_cdz  = as_v && (ak_head == 2'd2) && (drop_n == 6'd0) && (dzc != 2'd2);   // dz1 / dz2 lands (dzc: only while two are
                                                                                    // owed, as s_col's cph: nothing after a reset counts)
    wire [5:0] s_fly_n = s_fly + 6'(s_iss) - 6'(s_col | s_cdz);
    assign s_done    = (cph == 3'd4) && (dzc == 2'd2);
    assign drop_idle = (drop_n == 6'd0);
    assign dz_we  = {s_cdz && dzc[0], s_cdz && !dzc[0]};
    // the collector lands a block {0, D2, D1, f0} (slot cblk, buffer s_buf)
    assign blk_we = s_col && (cph == 3'd3) && (cc == 2'd3);
    assign blk_k  = cblk;
    assign blk_d  = {32'd0, as_r, d2[2], d2[1], d2[0], d1[3], d1[2], d1[1], d1[0], f0v};
    always @(posedge clk) begin
        if (rst_q) begin
            as_in <= 1'b0;
            s_buf <= 1'b0; sbuf <= 1'b0; strm_ok <= 2'b00; dz_ok <= 2'b00; as_kind <= 2'd0; akq_wp <= 3'd0; akq_rp <= 3'd0;
            cph <= 3'd4; dzc <= 2'd2;                        // the collector idle (without the reset: X in sim / 0 in hardware)
            sph <= 3'd4; dz_i <= 2'd2; s_run <= 1'b0; zw_ok <= 1'b0; s_fly <= 6'd0; drop_n <= 6'd0;
        end else begin
            as_in <= 1'b0;
            as_kind <= 2'd0;                                             // (the back's subtraction and the stream's dz set as_kind with their as_in)
            if (as_in) begin akq[akq_wp] <= as_kind; akq_wp <= akq_wp + 3'd1; end
            if (as_v) akq_rp <= akq_rp + 3'd1;
            // ---- the stream's issue (one per cycle while it runs) and its collector (results arrive in issue order); a
            //      rejected primitive's results in flight are dropped first
            s_fly <= s_fly_n;
            if (s_drop) drop_n <= drop_n - 6'd1;
            if (s_iss) begin
                as_in <= 1'b1; as_op <= 1'b1;
                if (s_dz) begin                                          // dz1 = z1 - z0, dz2 = z2 - z0
                    as_kind <= 2'd2; as_a <= dz_i[0] ? ZW[2] : ZW[1]; as_b <= ZW[0]; dz_i <= dz_i + 2'd1;
                    if (dz_i == 2'd1 && sph == 3'd4) s_run <= 1'b0;
                end else if (sph == 3'd2) begin
                    as_a <= vd1; as_b <= vd0;
                    sc <= sc + 1'b1; if (sc == 2'd3) sph <= 3'd3;
                end else begin
                    as_a <= vd2; as_b <= vd0;
                    sc <= sc + 1'b1;
                    if (sc == 2'd3) begin
                        srem <= srem & ~(8'd1 << s_i);
                        if ((srem & ~(8'd1 << s_i)) == 8'd0) begin sph <= 3'd4; if (dz_i == 2'd2) s_run <= 1'b0; end
                        else sph <= 3'd2;
                    end
                end
            end
            if (s_cdz) begin                                             // (the back keeps the pair: dz_we)
                if (dzc[0]) dz_ok[s_buf] <= 1'b1;
                dzc <= dzc + 2'd1;
            end
            if (s_col) begin
                if (cph == 3'd2) begin d1[cc] <= as_r; cc <= cc + 1'b1; if (cc == 2'd3) cph <= 3'd3; end
                else begin
                    d2[cc] <= as_r; cc <= cc + 1'b1;
                    if (cc == 2'd3) begin                           // the block {0, D2, D1, f0} into slot cblk: words 30 + 10 cblk .. (blk_we)
                        cblk <= cblk + 1'b1; crem <= crem & ~(8'd1 << c_i);
                        if ((crem & ~(8'd1 << c_i)) == 8'd0) begin cph <= 3'd4; strm_ok[s_buf] <= 1'b1; end   // the last block: the buffer's varyings are complete
                        else cph <= 3'd2;
                    end
                end
            end
            // ---- the front: a point's plane compare (the back idle, nothing of a rejected primitive in flight)
            if (pt_req) begin as_in <= 1'b1; as_op <= pt_op; as_a <= pt_a; as_b <= pt_b; end
            // a new stream: the varyings' D1 / D2 at once (the vertices are in the front's registers), dz1 / dz2 once the
            // window z exists (zw_ok); it lands in the buffer the back is not reading
            if (s_start) begin
                srem <= fsmask; crem <= fsmask; sc <= 2'd0; cc <= 2'd0; sblk <= 4'd0; cblk <= 4'd0;
                sph <= (fsmask == 8'd0) ? 3'd4 : 3'd2; cph <= (fsmask == 8'd0) ? 3'd4 : 3'd2; dz_i <= 2'd0; dzc <= 2'd0;
                s_run <= 1'b1; zw_ok <= 1'b0;
                s_buf <= sbuf; strm_ok[sbuf] <= (fsmask == 8'd0); dz_ok[sbuf] <= 1'b0;
                nv <= 4'(fsmask[0]) + 4'(fsmask[1]) + 4'(fsmask[2]) + 4'(fsmask[3]) + 4'(fsmask[4]) + 4'(fsmask[5]) + 4'(fsmask[6]) + 4'(fsmask[7]);
            end
            if (sx_last) zw_ok <= 1'b1;
            // a rejected primitive: the stream stops; its results in flight are dropped
            if (s_kill) begin
                s_run <= 1'b0; sph <= 3'd4; cph <= 3'd4; dz_i <= 2'd2; dzc <= 2'd2; s_fly <= 6'd0; drop_n <= drop_n - 6'(s_drop) + s_fly_n;
            end
            if (hand) sbuf <= ~s_buf;                                    // the back takes this stream's buffer, the next stream the other
            // ---- the back's subtraction (kind 1; the stream yields)
            if (b_sub2_iss) begin as_in <= 1'b1; as_op <= 1'b1; as_kind <= 2'd1; as_a <= b_as_a; as_b <= b_as_b; end
        end
    end
    // synthesis translate_off
`ifdef A_SETUP_DBG
    int dbg_c = 0;
    always @(posedge clk) begin
        dbg_c <= dbg_c + 1;
        if (!rst && (dbg_c % 20000 == 19999))
            $display("a_setup dbg diff: s_run %b sph %0d cph %0d dz_i %0d dzc %0d zw_ok %b dz_ok %b strm_ok %b sbuf %b%b | drop_n %0d s_fly %0d | akq %0d/%0d",
                     s_run, sph, cph, dz_i, dzc, zw_ok, dz_ok, strm_ok, s_buf, sbuf, drop_n, s_fly, akq_wp, akq_rp);
    end
`endif
    // synthesis translate_on
    wire _unused = &{1'b0, sblk};
endmodule
`default_nettype wire
