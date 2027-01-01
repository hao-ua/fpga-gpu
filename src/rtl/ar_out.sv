// ar_out — the stream emitter of board A's render side (a part of a_render): it takes the output queue's head entry
// once the coarse depth has decided it and sends the render stream's beats. A visit's entry closes the visit before
// it (a TRI item held and never sent: its bursts dropped) and decides its own TRI item: sent now, held for the first
// quad sent (lazy), or not needed (the primitive is B's current one: its bursts dropped). A culled quad leaves without
// a beat; any other quad sends a held TRI item first. BAND / FRAME_END: one beat; FRAME_END ends the frame. The TRI
// item streams from the burst FIFO: the record's beats, the two reference beats after the 11th; bursts to drop go in
// the background, one a cycle as they land (a TRI item starts only after them: the FIFO is in visit order).
// Ports, by neighbour:
//   the frame   go and the lazy switch taken with it, abort (a level: everything is dropped, done pulses if a frame was
//               open), done (a strobe: FRAME_END sent or the frame aborted); the render stream rs_valid / rs_data /
//               rs_ready (valid / ready, 64-bit beats in order);
//   ar_walk     fr_start (a strobe: the frame starts, the burst FIFO's read side resets); the output queue: the entry
//               write port in the push's cycle (oq_we, the entry oq_wa, its type oq_wt) and the push record one cycle
//               later (the strobe oq_pv, the entry oq_pa, the two beats): the part keeps its own copy of what it reads of
//               an entry; the read pointer oq_rp and o_idle back (levels);
//   ar_cz       the decide pointer oq_dp, the entries in E and D1 (e_v + e_i, d1_v + d1_i) and D1's result (the strobe
//               d1_v, the entry d1_i, d1_cut: an entry's cut bit, kept here);
//   ar_fetch    the burst FIFO's write port (the strobe bq_we, the address bq_w; the data is rd_data: the memory is here)
//               and the read pointer bq_r back (a level).
`default_nettype none
module ar_out import ar_pkg::*; #(
    parameter int IDX_W = 20
)(
    input  wire        clk, rst,
    input  wire        go,                       // start a frame
    input  wire        abort,                    // give the frame up for good (a credit re-sync): idle, the queue dropped, done pulses
    input  wire        lazy,                     // with go: TRI items only in front of a visit's first quad sent
    output reg         done,                     // FRAME_END sent (or the frame aborted)
    input  wire        fr_start,
    // the output queue: the entry write port (in the push's cycle), the push record (one cycle later)
    input  wire        oq_we,
    input  wire [3:0]  oq_wa,
    input  wire [1:0]  oq_wt,
    input  wire        oq_pv,
    input  wire [3:0]  oq_pa,
    input  wire [63:0] oq_pb0, oq_pb1,
    // the coarse depth: the decide pointer, the entries in E and D1, D1's result
    input  wire [4:0]  oq_dp,
    input  wire        e_v,
    input  wire [3:0]  e_i,
    input  wire        d1_v,
    input  wire [3:0]  d1_i,
    input  wire        d1_cut,
    output reg  [4:0]  oq_rp,
    output wire        o_idle,                   // no TRI item on its way, no burst to drop
    // the burst FIFO: the fetcher's write port, the read pointer
    input  wire        bq_we,
    input  wire [5:0]  bq_w,
    input  wire [255:0] rd_data,
    output reg  [5:0]  bq_r,
    // the render stream (64-bit beats {w1, w0}, in order)
    output reg         rs_valid,
    output reg  [63:0] rs_data,
    input  wire        rs_ready,
    // cumulative: quads sent, TRI items sent, TRI items held back and dropped (no quad followed), TRI items sent for a
    // visit that then sent no quad
    output reg  [31:0] c_qsent, c_trisent, c_trihold, c_trinq
);
    // the part's own reset register: one cycle behind the input
    reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;

    wire out_free = !rs_valid || rs_ready;
    // the part's own copy of the frame's lazy switch (taken with go)
    reg         f_lazy;
    always @(posedge clk) if (go) begin
        f_lazy <= lazy;
    end

    // the burst FIFO (TRI bursts, in visit order): 32 lines, written by the fetcher as the bursts land
    // (block RAM rather than 8 192 bits of LUTRAM; the one read is registered into tb, so the RAM's output
    // register is tb itself. bq_cnt != 0 keeps the read address off the write address.) The output owns the read side:
    // it streams a visit's bursts as the TRI item or drops them.
    (* ram_style = "block" *) reg [255:0] bq [0:31];
    wire [5:0]  bq_cnt = bq_w - bq_r;
    always @(posedge clk) if (bq_we) bq[bq_w[4:0]] <= rd_data;

    // the part's copy of the output queue's entries: the type (written in the push's cycle), the beats (in LUTRAM:
    // written from the registered push, one cycle after it, in a block of their own, one write port), the cut (D1's)
    (* ram_style = "distributed" *) reg [63:0] oq_b0 [0:OQD-1];
    (* ram_style = "distributed" *) reg [63:0] oq_b1 [0:OQD-1];
    reg  [1:0]  oq_t [0:OQD-1]; reg oq_cut [0:OQD-1];
    always @(posedge clk) if (oq_we) begin oq_t[oq_wa] <= oq_wt; end
    always @(posedge clk) if (oq_pv) begin oq_b0[oq_pa] <= oq_pb0; oq_b1[oq_pa] <= oq_pb1; end

    // ---- out: the head entry once decided. A visit's entry closes the visit before it (a TRI item held and never sent:
    // its bursts dropped) and decides its own TRI item: sent now, held for the first quad sent (lazy), or not needed (the
    // primitive is B's current one: its bursts dropped). A culled quad leaves without a beat; any other quad sends a held
    // TRI item first. BAND / FRAME_END: one beat; FRAME_END ends the frame. The TRI item streams from the burst FIFO: the
    // record's beats, the two reference beats after the 11th; bursts to drop go in the background, one a cycle as they land
    // (a TRI item starts only after them: the FIFO is in visit order)
    typedef enum logic [2:0] {O_RUN, O_TW, O_TE, O_TR1, O_TR2} os_t;
    os_t o_st;
    reg         fr_act;
    wire [3:0]  rq = oq_rp[3:0];
    wire        out_ok = (oq_rp != oq_dp) && !(e_v && e_i == rq) && !(d1_v && d1_i == rq);    // the head is decided
    wire [1:0]  ht = oq_t[rq];
    wire [63:0] hb0 = oq_b0[rq], hb1 = oq_b1[rq];
    wire [IDX_W-1:0] h_tid = hb1[32 +: IDX_W];
    wire [6:0]  h_beats = hb1[62:56];
    wire [3:0]  h_nb = 4'((h_beats + 7'd3) >> 2);               // the visit's TRI bursts
    reg  [5:0]  odrop;                                          // bursts to drop
    reg         ov_act, ov_need, ov_sent, ov_q;                 // the open visit: its TRI item needed and not sent yet, sent, a quad sent
    reg  [IDX_W-1:0] ov_tid; reg [6:0] ov_beats; reg [3:0] ov_nb; reg [31:0] ov_er0, ov_er1, ov_er2;
    reg  [IDX_W-1:0] o_cur; reg o_cur_ok;                       // B's current primitive (the last TRI item sent)
    reg  [1:0]  o_k; reg [6:0] o_i;                             // the TRI item: the beat in the burst, the record beat
    reg  [255:0] tb;                                            // the burst being sent (the burst FIFO's read register)
    wire        drop_now = (odrop != 6'd0) && (bq_cnt != 6'd0);
    // the head's decision this cycle (the visit's close / open and the drops in one assignment below)
    wire        h_go   = (o_st == O_RUN) && out_ok;
    wire        h_vis  = h_go && (ht == Q_VIS);
    wire        h_bf   = h_go && (ht == Q_BAND || ht == Q_FEND) && out_free;
    wire        h_close = (h_vis || h_bf) && ov_act;            // the open visit ends
    wire        h_need = hb1[63] || !o_cur_ok || (h_tid != o_cur);
    wire [5:0]  drop_add = ((h_close && ov_need) ? 6'(ov_nb) : 6'd0) + ((h_vis && !h_need) ? 6'(h_nb) : 6'd0);
    wire        tb_ld  = ((o_st == O_TW) && odrop == 6'd0 && bq_cnt != 6'd0) ||
                         ((o_st == O_TE) && out_free && o_k == 2'd3 && o_i != ov_beats - 7'd1 && bq_cnt != 6'd0);
    always @(posedge clk) if (tb_ld) tb <= bq[bq_r[4:0]];
    assign o_idle = (o_st == O_RUN) && (odrop == 6'd0);
    always @(posedge clk) begin
        if (rs_valid && rs_ready) rs_valid <= 1'b0;
        done <= 1'b0;
        if (rst_q) begin
            oq_rp <= 5'd0; rs_valid <= 1'b0; fr_act <= 1'b0;
            o_st <= O_RUN; odrop <= 6'd0; ov_act <= 1'b0; ov_need <= 1'b0; o_cur_ok <= 1'b0;
            bq_r <= 6'd0;
            c_qsent <= 0; c_trisent <= 0; c_trihold <= 0; c_trinq <= 0;
        end else if (abort) begin
            oq_rp <= 5'd0; rs_valid <= 1'b0;
            o_st <= O_RUN; odrop <= 6'd0; ov_act <= 1'b0; ov_need <= 1'b0; bq_r <= 6'd0;
            if (fr_act) begin done <= 1'b1; fr_act <= 1'b0; end
        end else begin
            if (go && !fr_act) fr_act <= 1'b1;
            // a frame: B has no current primitive (the burst FIFO's read side starts with the fetcher's write side)
            if (fr_start) begin
                bq_r <= 6'd0; odrop <= 6'd0; o_st <= O_RUN; ov_act <= 1'b0; ov_need <= 1'b0; o_cur_ok <= 1'b0;
            end
            // D1's result: the entry's cut
            if (d1_v) begin
                oq_cut[d1_i] <= d1_cut;
            end
            // the bursts to drop (one a cycle as they land) and the ones added by this cycle's head
            odrop <= odrop + drop_add - 6'(drop_now);
            if (drop_now) bq_r <= bq_r + 6'd1;
            if (h_close) begin
                ov_act <= 1'b0; ov_need <= 1'b0;
                if (ov_need) c_trihold <= c_trihold + 1;
                if (ov_sent && !ov_q) c_trinq <= c_trinq + 1;
            end
            case (o_st)
                O_RUN: if (out_ok) begin
                    case (ht)
                        Q_QUAD: if (oq_cut[rq]) oq_rp <= oq_rp + 5'd1;             // culled: no beat
                                else if (ov_need) begin o_st <= O_TW; o_i <= 7'd0; end   // the held TRI item first
                                else if (out_free) begin
                                    rs_valid <= 1'b1; rs_data <= hb0; oq_rp <= oq_rp + 5'd1; ov_q <= 1'b1; c_qsent <= c_qsent + 1;
                                end
                        Q_VIS: begin                                                // (the visit before: closed above)
                                   ov_act <= 1'b1; ov_tid <= h_tid; ov_beats <= h_beats; ov_nb <= h_nb; ov_q <= 1'b0; ov_sent <= 1'b0;
                                   ov_er0 <= hb0[31:0]; ov_er1 <= hb0[63:32]; ov_er2 <= hb1[31:0];
                                   ov_need <= h_need;
                                   if (h_need && !f_lazy) begin o_st <= O_TW; o_i <= 7'd0; end
                                   oq_rp <= oq_rp + 5'd1;
                               end
                        default: if (out_free) begin                                // BAND, FRAME_END
                                     rs_valid <= 1'b1; rs_data <= hb0; oq_rp <= oq_rp + 5'd1;
                                     if (ht == Q_FEND) begin done <= 1'b1; fr_act <= 1'b0; end
                                 end
                    endcase
                end
                // the TRI item: a burst that has landed (after the drops before it), its beats, the next burst read with the
                // 4th beat when it has landed
                O_TW: if (odrop == 6'd0 && bq_cnt != 6'd0) begin bq_r <= bq_r + 6'd1; o_k <= 2'd0; o_st <= O_TE; end   // (tb loads)
                O_TE: if (out_free) begin
                          rs_valid <= 1'b1; rs_data <= tb[o_k*64 +: 64]; o_k <= o_k + 2'd1; o_i <= o_i + 7'd1;
                          if (o_i == 7'd10) o_st <= O_TR1;                          // the record's 11th beat went: the references
                          else if (o_i == ov_beats - 7'd1) begin
                              o_st <= O_RUN; ov_need <= 1'b0; ov_sent <= 1'b1; o_cur <= ov_tid; o_cur_ok <= 1'b1; c_trisent <= c_trisent + 1;
                          end else if (o_k == 2'd3) begin
                              if (bq_cnt != 6'd0) bq_r <= bq_r + 6'd1;             // the next burst read with this beat (tb_ld)
                              else o_st <= O_TW;                                    // not landed yet: wait for it
                          end
                      end
                O_TR1: if (out_free) begin rs_valid <= 1'b1; rs_data <= {ov_er1, ov_er0}; o_st <= O_TR2; end
                O_TR2: if (out_free) begin
                           rs_valid <= 1'b1; rs_data <= {32'd0, ov_er2};
                           if (ov_beats == 7'd11) begin
                               o_st <= O_RUN; ov_need <= 1'b0; ov_sent <= 1'b1; o_cur <= ov_tid; o_cur_ok <= 1'b1; c_trisent <= c_trisent + 1;
                           end else o_st <= O_TE;                                   // k = 3: the rest of burst 3
                       end
                default: o_st <= O_RUN;
            endcase
        end
    end
    // synthesis translate_off
    always @(posedge clk) if (!rst_q && !abort && odrop > 6'd40) $fatal(1, "ar_out: %0d bursts to drop", odrop);
    // synthesis translate_on
endmodule
`default_nettype wire
