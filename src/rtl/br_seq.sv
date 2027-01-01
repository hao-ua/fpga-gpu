// br_seq — the render engine's item sequencer: after `go` (FLUSH) it consumes one frame of the render stream, item by
// item, and drives the other parts with what the items say; `done` once the frame's FRAME_END is written.
// Items (64-bit beats {w1, w0}); integer edge values instead of barycentrics;
// a QUAD is ONE beat and B forms its edge values itself:
//   QUAD      1 beat: w0 {1, cov[27:24], qy[23:12], qx[11:0]}, w1 0. Handed to the quad front (q_in) with the current
//             triangle's slots, facing, the active bank; it forms the edge values from the current TRI's reference
//             values and steps (cur_er_f, cur_st_f)
//   TRI       13 + 5 nv beats: w0 {2, prim[27:26], front[25], varying mask[15:8]}, w1 triangle id[19:0], w2 draw id[12:0],
//             w3 R = RCP(i2f(a2 >> s)) (FP24), w4..w11 z0 dz1 dz2 q0 q1 q2 dz/dx dz/dy (FP24), w12..w17 the per-pixel
//             edge steps A0 B0 A1 B1 A2 B2 (signed 32-bit, x and y per edge), w18..w21 the depth-bound words (zq_tri:
//             {ok, k, m1}, m2, Clo, Chi), w22..w24 the reference edge values er0 er1 er2 (signed
//             32-bit), w25 0, per set mask bit (ascending) 10 words: f0, D1, D2 (vec4, 96 bits each), 0. Made
//             current. Parsed TWO beats per cycle when the render buffer holds them (the header's 12 beats
//             after the first are 6 pairs, a varying's 5 beats are taken in pairs across varying boundaries). Board A
//             sends the TRI item again in every band where the triangle is not current; B keeps no record store.
//   TRISEL    1 beat: w0 {3, ..}, w1 triangle id: a no-op when it names the current triangle; any other is counted in
//             c_errs and skipped (board A resends the TRI item instead)
//   BAND      1 beat: w0 {4, np[27], nv[26], ny0[25:15], 0, y0[10:0]}: announces band y0 to the band manager (bq_push;
//             the sequencer waits only while all 4 slots are announced). np: the item names the band that follows it,
//             ny0 (nv: there is one; board A may leave bands out)
//   FRAME_END 1 beat: w0 {5, .., aborted[0]}: the bands finish and flush (fend), then done (aborted: board A gave
//             the frame up after RENDER_TIMEOUT and ended it in-band, so the pairing of FLUSHes and frames holds)
//   NOP / other kinds: 1 beat, skipped (other kinds counted in c_errs)
// Per draw: when a triangle of another draw becomes current, the draw's bucket (DS_BASE + draw id * 512 words,
// written by the command processor) is read into the bank that is not active, as soon as that bank is not busy: no
// drain — the active draw's quads keep flowing. Bursts 0-5 = state and samplers (br_dstate unpacks them: ds_ld),
// bursts 6.. = uniforms (2 vec4 per burst, 4 words each); the program (B buffer word address + length from the state)
// is reloaded only when it differs from the bank's loaded one, in 64-bit instructions (4 per DDR burst; the bucket's
// length counts instructions). Per bank: the draw whose state it holds, loaded in THIS frame: a draw that returns
// while the other bank still holds its state (two states alternating: A B A B ...) switches banks without a reload.
// Ports:
//   rs_*: the render stream's head beat and the one after it; rs_ready takes the head, rs_take2 both.
//   go / discard / abort / done / busy: the frame (command processor). discard, with go: the FLUSH was rejected —
//   its frame is consumed to FRAME_END and dropped. abort: A gave the frame up; the frame ends as if FRAME_END came.
//   fe_* / rf_*: the fetch engine. ds_* / db / ld_bank: the draw-state store. tk_*: the program scan.
//   ld_* / fs_tri_*: the fragment core's program, uniforms and triangle store (strobes + data, registered).
//   qs_* / t_*: quad_setup's triangle write. q_* / cur_*: the quad front.
//   tsz, qs_cnt_f, bank_busy: in flight (br_live). bq_push / nb_* / fend / bands_q / bm_idle: the band manager.
`default_nettype none
module br_seq import br_pkg::*; #(
    parameter int NTS = 16,
    parameter [28:0] DS_BASE = 29'h0200_0000,
    localparam int TSW = $clog2(NTS)
)(
    input  wire           clk, rst,
    input  wire           rs_valid, rs_valid2,
    input  wire [63:0]    rs_data, rs_data2,
    output wire           rs_ready, rs_take2,
    input  wire           go, discard, abort,
    output reg            done,
    output wire           busy,
    output reg            fe_go,
    output reg  [28:0]    fe_a,
    output reg  [9:0]     fe_n,
    output reg            rf_pop,
    input  wire           rf_nonempty,
    input  wire [255:0]   rf_head,
    input  wire           fe_done,
    output wire           ds_ld,
    output reg  [2:0]     ds_i,
    output wire           ld_bank,               // the bank being loaded
    output reg            db,                    // the active draw's bank
    input  wire [DSW-1:0] ds0, ds1,
    output reg            tk_start,
    input  wire           tk_rdy, tk_badn, tk_bad,
    output reg            ld_iram_we,
    output reg  [11:0]    ld_iram_addr,
    output reg  [63:0]    ld_iram_data,
    output reg            ld_par_we,
    output reg  [5:0]     ld_par_idx,
    output reg  [TW-1:0]  ld_par_data,
    output reg            fs_tri_we,
    output reg  [TSW-1:0] fs_tri_slot,
    output reg  [2:0]     fs_tri_vidx,
    output reg  [3*TW-1:0] fs_tri_data,
    input  wire           fs_tri_ready,
    output reg            tex_inval,             // a frame starts: the texture cache is stale
    output reg  [1:0]     wfd, ubi,              // per bank: its program writes gl_FragDepth / reads a built-in
    output reg  [1:0]     tsk,                   // per bank: its program may leave uncovered pixels unsampled
    output reg            qs_we,
    output reg  [1:0]     qs_slot,
    output wire [8*W-1:0] t_sc_f,                // the TRI's scalars z0 dz1 dz2 q0 q1 q2 dz/dx dz/dy
    output reg  [W-1:0]   t_R,
    output wire [6*32-1:0] t_st_f,               // the TRI's edge steps A0 B0 A1 B1 A2 B2
    output wire           q_in,
    output wire [3:0]     q_cov,
    output wire [11:0]    q_qx, q_qy,
    output reg  [TSW-1:0] cur_ts,
    output reg  [1:0]     cur_qs,
    output reg            cur_front,
    output wire [6*32-1:0] cur_st_f,
    output wire [3*32-1:0] cur_er_f,
    output reg  [127:0]   cur_zq,
    input  wire           eq_full, qp_busy, zl_busy,
    input  wire [NTS-1:0] tsz,
    input  wire [4*6-1:0] qs_cnt_f,
    input  wire [1:0]     bank_busy,
    output wire           bq_push,
    output reg  [10:0]    nb_y0, nb_ny0,
    output reg            nb_np, nb_nv,
    output reg            fend,
    input  wire [2:0]     bands_q,
    input  wire           bm_idle,
    input  wire           flush_busy,
    output reg  [31:0]    c_tris, c_frames, c_errs,
    // (launch, counters) what the sequencer is doing
    output wire           seq_wait,              // it waits for quads to finish (a slot, a bank, a band, the frame end)
    output wire           st_band, st_load, st_item, st_fdone,
    output wire           st_dsw, st_dsgo,       // of st_load: it waits for the bank of the draw before / a load begins
    output wire           quad_blk,              // a QUAD waits for room in the early queue
    // simulation checks only
    output wire           chk_triqs, chk_ld_start, chk_ds_wr
);
    (* max_fanout = 64 *) reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;
    dst_t ds [0:1];
    assign ds[0] = ds0; assign ds[1] = ds1;
    assign      ld_bank = ~db;
    dst_t       dsl;                             // the bank being loaded (read back by the loader)
    assign dsl = ds[ld_bank];
    wire [5:0]  qs_cnt [0:3];
    for (genvar i = 0; i < 4; i++) begin : QSF assign qs_cnt[i] = qs_cnt_f[i*6 +: 6]; end
    // per bank: the loaded program
    reg  [28:0] ld_prog [0:1]; reg [11:0] ld_plen [0:1]; reg [1:0] prog_ok;
    reg  [12:0] active_draw; reg draw_ok;
    // per bank: the draw whose state (bucket, uniforms, program) it holds, loaded in THIS frame
    reg  [1:0]  bk_ok; reg [12:0] bk_draw [0:1];
    wire        bk_swap;
    reg         ld_wfd, ld_ubi;                  // the program being loaded writes gl_FragDepth / reads a built-in
    wire        bank_free = !bank_busy[ld_bank]; // the bank ~db may be reloaded

    // ================================================================ beat source: the render buffer
    wire         sb_valid = rs_valid, sb2_valid = rs_valid2;
    wire [63:0]  sb_data  = rs_data,  sb2_data  = rs_data2;
    reg          sb_take, sb_take2;               // take the head beat / both beats
    assign rs_ready = sb_take | sb_take2;
    assign rs_take2 = sb_take2;
    wire [31:0]  w0 = sb_data[31:0], w1 = sb_data[63:32], w2 = sb2_data[31:0], w3 = sb2_data[63:32];

    reg  [W-1:0] t_sc [0:7]; reg signed [31:0] t_st [0:5];      // the TRI's scalars, edge steps
    for (genvar k = 0; k < 8; k++) begin : TSF assign t_sc_f[k*W +: W] = t_sc[k]; end
    for (genvar k = 0; k < 6; k++) begin : TTF assign t_st_f[k*32 +: 32] = t_st[k]; end

    // ================================================================ item sequencer
    typedef enum logic [4:0] {M_IDLE, M_ITEM, M_TRI, M_TSWAIT, M_TRIVAR, M_TRIEND, M_DSWAIT,
                              M_DSREAD, M_UNI, M_PROG, M_TRIQS, M_BAND, M_FEND,
                              M_FDONE, M_DISC, M_DSKIP} ms_t;
    ms_t ms;
    reg [7:0] dsk_n;                             // beats left to skip in a discarded item
    assign busy = (ms != M_IDLE);
    // an abort with `go` in the same cycle ends that frame at once (the command processor decided to start it in the cycle
    // before the wiping SYNC arrived, so its stream is gone); outside a frame an abort has nothing to end — the command
    // processor drops every FLUSH older than the SYNC. The strobe is taken from a register of this module (it reaches
    // the enables of the whole sequencer); the render buffer is empty from the SYNC on, so the frame takes no beat
    // between the SYNC and its end here.
    reg  abort_q = 1'b0;
    always @(posedge clk) abort_q <= abort & ~rst_q;
    wire abort_take = abort_q && (ms != M_IDLE || go) && ms != M_FEND && ms != M_FDONE;
    assign bq_push = (ms == M_BAND) && (bands_q != 3'd4) && !abort_take;       // a band announced
    reg signed [31:0] cur_st [0:5], cur_er [0:2]; reg signed [31:0] t_er [0:2];   // the current TRI's steps / references; the one being parsed
    for (genvar k = 0; k < 6; k++) begin : CSF assign cur_st_f[k*32 +: 32] = cur_st[k]; end
    for (genvar k = 0; k < 3; k++) begin : CEF assign cur_er_f[k*32 +: 32] = cur_er[k]; end
    // the triangle being parsed / the current one
    reg  [5:0]  tb; reg [7:0] t_mask, t_rem; reg [2:0] t_vb; reg [255:0] t_vbuf; reg [19:0] t_id; reg [12:0] t_draw;
    wire        t_lastv = ((t_rem & (t_rem - 8'd1)) == 8'd0);   // the varying being taken is the TRI's last
    reg  [127:0] t_zq;                            // the TRI's words w18..w21
    assign bk_swap = draw_ok && (t_draw != active_draw) && bk_ok[~db] && (bk_draw[~db] == t_draw);
    reg         t_front; reg [TSW-1:0] t_ts;
    reg  [19:0] cur_tri; reg cur_ok;
    // bucket / program load
    reg  [6:0]  un_i; reg un_h; reg [11:0] pg_n; reg [1:0] pg_w;
    wire [2:0]  t_lsb = t_rem[0]?3'd0:t_rem[1]?3'd1:t_rem[2]?3'd2:t_rem[3]?3'd3:t_rem[4]?3'd4:t_rem[5]?3'd5:t_rem[6]?3'd6:3'd7;
    assign      quad_blk = eq_full && (w0[31:28] == 4'd1);   // a QUAD waits for room in the early queue (the pipe counted)
    // TRI varyings in pairs: with the two head beats both valid, a pair is taken unless the second beat would be the
    // next item's (t_vb == 4 of the last varying: the item ends with this beat); a pair that completes a varying (t_vb 3 or
    // 4) needs the core's writer, as a single completing beat does
    wire        tv_pair = sb_valid && sb2_valid && !(t_vb == 3'd4 && t_lastv);
    wire        tv_ok  = tv_pair ? (t_vb < 3'd3 || fs_tri_ready) : (sb_valid && (t_vb != 3'd4 || fs_tri_ready));
    always @* begin
        sb_take2 = 1'b0;
        case (ms)
            M_ITEM:   sb_take = sb_valid && !quad_blk;
            M_TRI:    begin sb_take = 1'b0; sb_take2 = sb_valid && sb2_valid; end      // the header's 6 pairs
            M_TRIVAR: begin sb_take = tv_ok && !tv_pair; sb_take2 = tv_ok && tv_pair; end
            M_DISC, M_DSKIP: sb_take = sb_valid;             // a discarded frame: every beat taken, nothing done
            default:  sb_take = 1'b0;
        endcase
    end
    // a QUAD item goes into the quad front's pipeline; the parser goes on meanwhile
    assign q_in  = (ms == M_ITEM) && sb_valid && !quad_blk && (w0[31:28] == 4'd1);
    assign q_cov = w0[27:24];
    assign q_qy  = w0[23:12];
    assign q_qx  = w0[11:0];
    // a burst of the bucket's state / samplers goes to the draw-state store
    assign ds_ld = (ms == M_DSREAD) && rf_nonempty && !fe_go && !abort_take;

    always @(posedge clk) begin
        if (rst_q) begin
            ms <= M_IDLE; done <= 1'b0;
            qs_we <= 1'b0; fs_tri_we <= 1'b0; fe_go <= 1'b0;
            cur_ok <= 1'b0; draw_ok <= 1'b0;
            prog_ok <= 2'b00; wfd <= 2'b00; ubi <= 2'b00; db <= 1'b0; cur_ts <= '0; cur_qs <= 2'd0; ld_iram_we <= 1'b0; ld_par_we <= 1'b0; tex_inval <= 1'b0;
            ld_wfd <= 1'b0; ld_ubi <= 1'b0; tsk <= 2'b00; tk_start <= 1'b0;
            bk_ok <= 2'b00;
            c_tris <= 0; c_frames <= 0; c_errs <= 0;
            fend <= 1'b0;
        end else begin
            done <= 1'b0; qs_we <= 1'b0; fs_tri_we <= 1'b0; ld_iram_we <= 1'b0; ld_par_we <= 1'b0;
            tex_inval <= 1'b0; fe_go <= 1'b0; tk_start <= 1'b0;
            if (abort_take) begin
                ms <= M_FEND;                                    // the frame ends here: the bands finish and flush, done
            end else
            case (ms)
                // a new frame: the host may have rewritten any bucket, program buffer or image since the last FLUSH
                // (DRAW_STATE / WRITE_BUFFER / WRITE_IMAGE are serialized with it), so the cached draw / program are
                // forgotten and the texture cache invalidated once here (otherwise a frame whose first
                // draw id equals the previous frame's active one keeps the stale state)
                M_IDLE: if (go) begin ms <= discard ? M_DISC : M_ITEM; draw_ok <= 1'b0; prog_ok <= 2'b00; bk_ok <= 2'b00; tex_inval <= 1'b1; fend <= 1'b0; end
                // ---------------------------------------------------------------- a discarded frame (the FLUSH was rejected):
                // every FLUSH has exactly one frame in the render stream, so it is consumed up to its FRAME_END and dropped
                // — otherwise its beats would sit in the render buffer in front of the next frame's
                M_DISC: if (sb_valid) begin
                    case (w0[31:28])
                        4'd2: begin dsk_n <= 8'd12 + 8'd5 * 8'($countones(w0[15:8])); ms <= M_DSKIP; end  // TRI: 12 + 5 nv more (a QUAD: none)
                        4'd5: ms <= M_FDONE;                                                          // FRAME_END
                        default: ;                                                                    // TRISEL, BAND, NOP
                    endcase
                end
                M_DSKIP: if (sb_valid) begin dsk_n <= dsk_n - 8'd1; if (dsk_n == 8'd1) ms <= M_DISC; end
                // ---------------------------------------------------------------- dispatch on the item's first beat
                M_ITEM: if (sb_valid && !quad_blk) begin
                    case (w0[31:28])
                        4'd1: ;                                                          // QUAD: into the quad pipeline, no state
                        4'd2: begin t_mask <= w0[15:8]; t_rem <= w0[15:8]; t_front <= w0[25]; t_id <= w1[19:0];
                                    tb <= 6'd1; t_ts <= cur_ts + 1'b1;
                                    ms <= M_TRI; end
                        4'd3: if (!(cur_ok && w1[19:0] == cur_tri)) c_errs <= c_errs + 1;   // no record store: only the current one
                        4'd4: begin nb_y0 <= w0[10:0]; nb_np <= w0[27]; nb_nv <= w0[26]; nb_ny0 <= w0[25:15]; ms <= M_BAND; end
                        4'd5: ms <= M_FEND;
                        4'd0: ;
                        default: c_errs <= c_errs + 1;
                    endcase
                end
                // ---------------------------------------------------------------- TRI: beats 1..12 in pairs (draw, R, scalars,
                // steps, depth bounds, the reference edge values); tb = the pair's first beat (1, 3, .., 11)
                M_TRI: if (sb_valid && sb2_valid) begin
                    case (tb)
                        6'd1: begin t_draw <= w0[12:0]; t_R <= w1[23:0]; t_sc[0] <= w2[23:0]; t_sc[1] <= w3[23:0]; end
                        6'd3: begin t_sc[2] <= w0[23:0]; t_sc[3] <= w1[23:0]; t_sc[4] <= w2[23:0]; t_sc[5] <= w3[23:0]; end
                        6'd5: begin t_sc[6] <= w0[23:0]; t_sc[7] <= w1[23:0]; t_st[0] <= w2; t_st[1] <= w3; end
                        6'd7: begin t_st[2] <= w0; t_st[3] <= w1; t_st[4] <= w2; t_st[5] <= w3; end
                        6'd9: t_zq <= {sb2_data, sb_data};                                   // w18 .. w21
                        default: begin t_er[0] <= w0; t_er[1] <= w1; t_er[2] <= w2; end     // w22 .. w24 (w25 = 0)
                    endcase
                    tb <= tb + 6'd2;
                    if (tb == 6'd11) begin t_vb <= 3'd0; ms <= (t_mask == 8'd0) ? M_TRIEND : M_TSWAIT; end
                end
                M_TSWAIT: if (tsz[t_ts]) ms <= M_TRIVAR;                   // the triangle slot is free (no live quad of its last triangle)
                // ---------------------------------------------------------------- TRI: varyings, 5 beats each, one or two beats a cycle
                M_TRIVAR: if (tv_ok) begin
                    if (!tv_pair) begin                                              // one beat
                        if (t_vb != 3'd4) t_vbuf[t_vb*64 +: 64] <= sb_data;
                        t_vb <= t_vb + 3'd1;
                        if (t_vb == 3'd4) begin
                            fs_tri_we <= 1'b1; fs_tri_slot <= t_ts; fs_tri_vidx <= t_lsb;
                            fs_tri_data <= {sb_data[31:0], t_vbuf};
                            t_rem <= t_rem & (t_rem - 8'd1); t_vb <= 3'd0;
                            if (t_lastv) ms <= M_TRIEND;
                        end
                    end else if (t_vb < 3'd3) begin                                   // beats vb, vb + 1 into the buffer
                        t_vbuf[t_vb*64 +: 64] <= sb_data; t_vbuf[(t_vb+3'd1)*64 +: 64] <= sb2_data;
                        t_vb <= t_vb + 3'd2;
                    end else if (t_vb == 3'd3) begin                                  // beat 3 and the varying's last beat
                        fs_tri_we <= 1'b1; fs_tri_slot <= t_ts; fs_tri_vidx <= t_lsb;
                        fs_tri_data <= {sb2_data[31:0], sb_data, t_vbuf[191:0]};
                        t_rem <= t_rem & (t_rem - 8'd1); t_vb <= 3'd0;
                        if (t_lastv) ms <= M_TRIEND;
                    end else begin                                                    // the last beat, and the next varying's first
                        fs_tri_we <= 1'b1; fs_tri_slot <= t_ts; fs_tri_vidx <= t_lsb;
                        fs_tri_data <= {sb_data[31:0], t_vbuf};
                        t_rem <= t_rem & (t_rem - 8'd1);
                        t_vbuf[63:0] <= sb2_data; t_vb <= 3'd1;                       // (never the last varying: tv_pair excludes it)
                    end
                end
                // ---------------------------------------------------------------- TRI end
                M_TRIEND: begin
                    c_tris <= c_tris + 1;
                    ms <= ((draw_ok && t_draw == active_draw) || bk_swap) ? M_TRIQS : M_DSWAIT;
                    if (bk_swap) begin active_draw <= t_draw; db <= ~db; end   // the other bank holds this draw: no load
                end
                // ---------------------------------------------------------------- per-draw load into the other bank:
                // no drain — the active draw's quads keep flowing; only the bank's previous draw must be gone
                M_DSWAIT: if (bank_free) begin
                    fe_go <= 1'b1; fe_a <= DS_BASE + {t_draw, 9'd0}; fe_n <= 10'd6; ds_i <= 3'd0; ms <= M_DSREAD;
                end
                // the bucket's state and sampler bursts: unpacked by the draw-state store (ds_ld); after the last one
                // the uniforms' bursts are asked for (the state's uniform count is stored by then)
                M_DSREAD: if (rf_nonempty && !fe_go) begin
                    ds_i <= ds_i + 3'd1;
                    if (ds_i == 3'd5) begin
                        fe_go <= 1'b1; fe_a <= DS_BASE + {t_draw, 9'd0} + 29'd48;
                        fe_n <= 10'((dsl.nuni + 7'd1) >> 1); un_i <= 7'd0; un_h <= 1'b0; ms <= M_UNI;
                    end
                end
                // uniforms: one per cycle, two per burst
                M_UNI: if (!fe_go) begin
                    if (un_i == dsl.nuni) begin
                        if (fe_done) begin
                            if (prog_ok[ld_bank] && ld_prog[ld_bank] == dsl.prog && ld_plen[ld_bank] == dsl.plen) begin
                                draw_ok <= 1'b1; active_draw <= t_draw; db <= ld_bank; ms <= M_TRIQS;
                                bk_ok[ld_bank] <= 1'b1; bk_draw[ld_bank] <= t_draw;
                            end else begin                                 // 64-bit instructions, 4 per burst
                                fe_go <= 1'b1; fe_a <= dsl.prog; fe_n <= 10'((dsl.plen + 12'd3) >> 2);
                                pg_n <= 12'd0; pg_w <= 2'd0; ld_wfd <= 1'b0; ld_ubi <= 1'b0; tk_start <= 1'b1; ms <= M_PROG;
                            end
                        end
                    end else if (rf_nonempty) begin
                        ld_par_we <= 1'b1; ld_par_idx <= un_i[5:0];
                        ld_par_data <= {rf_head[un_h*128+96 +: 24], rf_head[un_h*128+64 +: 24],
                                        rf_head[un_h*128+32 +: 24], rf_head[un_h*128 +: 24]};
                        un_i <= un_i + 7'd1; un_h <= ~un_h;
                    end
                end
                // program: four 64-bit instructions per burst; STOZ (op 21) anywhere -> the program writes gl_FragDepth, LDV
                // (op 17) of a built-in (word bit 3) anywhere -> its warps load all 4 launch rows. The words also pass the
                // TEX_SKIP scan one cycle after they are taken (tk_rdy: its table is clear; tk_badn: the last word's verdict)
                M_PROG: if (!fe_go) begin
                    if (pg_n == dsl.plen) begin
                        if (fe_done) begin
                            prog_ok[ld_bank] <= 1'b1; ld_prog[ld_bank] <= dsl.prog; ld_plen[ld_bank] <= dsl.plen; wfd[ld_bank] <= ld_wfd; ubi[ld_bank] <= ld_ubi;
                            tsk[ld_bank] <= ~(tk_bad | tk_badn);
                            draw_ok <= 1'b1; active_draw <= t_draw; db <= ld_bank; ms <= M_TRIQS;
                            bk_ok[ld_bank] <= 1'b1; bk_draw[ld_bank] <= t_draw;
                        end
                    end else if (rf_nonempty && tk_rdy) begin
                        ld_iram_we <= 1'b1; ld_iram_addr <= pg_n; ld_iram_data <= rf_head[pg_w*64 +: 64];
                        if (rf_head[pg_w*64 + 57 +: 7] == 7'd21) ld_wfd <= 1'b1;
                        if (rf_head[pg_w*64 + 57 +: 7] == 7'd17 && rf_head[pg_w*64 + 3]) ld_ubi <= 1'b1;
                        pg_n <= pg_n + 12'd1; pg_w <= pg_w + 2'd1;
                    end
                end
                // ---------------------------------------------------------------- the triangle becomes current
                M_TRIQS: if (qs_cnt[cur_qs + 2'd1] == 6'd0 && !zl_busy && !qp_busy) begin   // (the quad pipe too: it reads cur_st / cur_er)
                    qs_we <= 1'b1; qs_slot <= cur_qs + 2'd1; cur_qs <= cur_qs + 2'd1;
                    cur_ts <= t_ts; cur_tri <= t_id; cur_ok <= 1'b1; cur_front <= t_front;
                    cur_zq <= {t_zq[127:32], t_zq[31] & ~ds[db].po, t_zq[30:0]};
                    for (int k = 0; k < 6; k++) cur_st[k] <= t_st[k];
                    for (int k = 0; k < 3; k++) cur_er[k] <= t_er[k];
                    ms <= M_ITEM;
                end
                // ---------------------------------------------------------------- BAND / FRAME_END
                // a BAND item only announces the band; the band manager renders the slots in order,
                // the sequencer waits only while all 4 slots are announced
                M_BAND: if (bq_push) ms <= M_ITEM;
                M_FEND: begin fend <= 1'b1; if (bands_q == 3'd0 && bm_idle) ms <= M_FDONE; end   // every band flushed
                M_FDONE: if (!flush_busy) begin done <= 1'b1; c_frames <= c_frames + 1; ms <= M_IDLE; end
                default: ms <= M_IDLE;
            endcase
        end
    end

    // pops of the fetch FIFO: bucket bursts, uniforms (2 per burst), program words
    always @* begin
        rf_pop = 1'b0;
        if (ms == M_DSREAD && rf_nonempty && !fe_go) rf_pop = 1'b1;
        else if (ms == M_UNI && !fe_go && un_i != dsl.nuni && rf_nonempty && un_h) rf_pop = 1'b1;
        else if (ms == M_UNI && !fe_go && un_i == dsl.nuni && rf_nonempty) rf_pop = 1'b1;   // an odd count's unused half
        else if (ms == M_PROG && !fe_go && pg_n != dsl.plen && rf_nonempty && tk_rdy && (pg_w == 2'd3 || pg_n + 12'd1 == dsl.plen))
            rf_pop = 1'b1;
        else if (ms == M_PROG && !fe_go && pg_n == dsl.plen && rf_nonempty) rf_pop = 1'b1;
    end

    assign seq_wait = (ms == M_TSWAIT) || (ms == M_TRIQS) || (ms == M_DSWAIT) || (ms == M_BAND) || (ms == M_FEND);
    assign st_band  = (ms == M_BAND);
    assign st_load  = (ms == M_DSWAIT || ms == M_DSREAD || ms == M_UNI || ms == M_PROG);
    assign st_dsw   = (ms == M_DSWAIT) && !bank_free;
    assign st_dsgo  = (ms == M_DSWAIT) && bank_free;
    assign st_item  = (ms == M_ITEM);
    assign st_fdone = (ms == M_FDONE);
    assign chk_triqs    = (ms == M_TRIQS);
    assign chk_ld_start = (ms == M_DSWAIT) && bank_free;
    assign chk_ds_wr    = (ms == M_DSREAD) && (ds_i == 3'd1) && rf_nonempty && !fe_go;
endmodule
`default_nettype wire
