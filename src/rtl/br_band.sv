// br_band — the render engine's band queue and band manager.
// The sequencer announces bands (BAND items: bq_push with the band's y0 and the band its item names as the next one)
// into 4 slots without waiting for anything; quads carry their slot (nq_slot = the slot of the band announced last).
// The band manager renders the slots in order — a band is started in the ROP (band_start, band_y0), and flushed
// (band_flush_req .. band_flush_done) once the next one is announced or the frame ends (fend), none of its quads is
// alive (qz_s) and none of its fragments is behind the core (tail_s); fragments of a later band wait at the ROP input.
// Also here, because they follow the bands alone:
//   nl: the band height of this frame's target: NLMAX lines up to BAND8_MAXW wide, else NLINES — board A's rule too.
//   rb_tab: the cell base of each line of a band (line x cells per line), for the cell addresses the launch, the
//   early queue and the back end form; bq_y0_f: the y0 of every slot's band (slot i at [i*11 +: 11]).
//   pl_nok / pl_ny0: the band the ROP preloads in advance — the band that follows the one rendering, as its BAND item
//   names it (board A walks the bands in order and may leave out bands it has nothing for), else the band below it;
//   the announced band takes over once its BAND item is parsed (the same y0); none after the last band A sends, none
//   below the target's last band. Registered (the ROP multiplies the preload's y0 in its start cycle).
//   nx_ok: the next band is announced; nx_peek: depth peeks of the next band can be served (from the preload bank:
//   its initial depth is the clear depth under the fast clear, else the preloaded cell once the preload holds that
//   band); pk_block: no peek while the banks are about to rotate (the read and its bank select must not straddle
//   the rotation).
`default_nettype none
module br_band #(
    parameter int NLINES = 4,
    parameter int NLMAX  = 8,
    parameter int BAND8_MAXW = 1024,
    parameter int CELLS  = 4096,
    parameter int MAXW   = 2048,
    localparam int RB_AW = $clog2(CELLS)
)(
    input  wire        clk, rst,
    // the frame's target and clear (levels, constant within a frame)
    input  wire [10:0] rt_width,
    input  wire [11:0] rt_height,
    input  wire        ds_en, clear_color_en, clear_sc_en, clear_depth_en, clear_stencil_en,
    input  wire [3:0]  clear_cmask,
    input  wire [7:0]  clear_smask,
    // the sequencer: a band announced (bq_push, in the cycle the queue has room: bands_q != 4), the frame's end
    input  wire        bq_push,
    input  wire [10:0] nb_y0, nb_ny0,
    input  wire        nb_np, nb_nv,
    input  wire        fend,
    output reg  [2:0]  bands_q,
    output wire        bm_idle,
    output reg  [1:0]  nq_slot,
    // in flight (br_live, br_backend)
    input  wire [3:0]  qz_s,
    input  wire [3:0]  tail_s,                   // per band slot: a fragment of it in the back end's conversion steps or at the ROP's input
    // the ROP
    output wire [3:0]  nl,
    output reg  [10:0] band_y0,
    output reg         band_on, band_start, band_flush_req,
    input  wire        band_flush_done, band_busy, band_run,
    output wire        pl_nok,
    output wire [10:0] pl_ny0,
    input  wire        pl_rdy,
    input  wire [10:0] pl_rdy_y0,
    // the bands' places (levels)
    output reg  [1:0]  rs_slot,
    output wire [1:0]  nx_slot,
    output wire        nx_ok, pk_block,
    output reg         nx_peek,
    output wire        bm_go_flush,
    output wire [4*11-1:0]       bq_y0_f,
    output wire [NLMAX*RB_AW-1:0] rb_tab_f,
    // simulation checks only: a quad enters the early queue with band slot chk_zl_slot
    input  wire        chk_zl_in,
    input  wire [1:0]  chk_zl_slot
);
    (* max_fanout = 64 *) reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;
    assign nl = (rt_width <= 11'(BAND8_MAXW)) ? 4'(NLMAX) : 4'(NLINES);
    if (NLMAX * ((BAND8_MAXW + 1) / 2) > CELLS)
        $error("br_band: NLMAX lines of a BAND8_MAXW-wide target do not fit the band buffer (CELLS)");
    if (NLINES * ((MAXW + 1) / 2) > CELLS)
        $error("br_band: NLINES lines of a MAXW-wide target do not fit the band buffer (CELLS)");
    reg  [10:0] bq_y0 [0:3];
    reg  [10:0] bq_ny0 [0:3]; reg [3:0] bq_np, bq_nv;    // per slot: the band its BAND item names as the next one (np: named, nv: one follows)
    for (genvar i = 0; i < 4; i++) begin : BQF assign bq_y0_f[i*11 +: 11] = bq_y0[i]; end
    // the table has NLMAX lines: a fragment's line within its band is y - y0 mod NLMAX, 0..3 for 4-line bands, 0..7 for 8
    reg  [RB_AW-1:0] rb_tab [0:NLMAX-1];
    always @(posedge clk) for (int ri = 0; ri < NLMAX; ri++) rb_tab[ri] <= RB_AW'(ri * ((rt_width + 11'd1) >> 1));
    for (genvar i = 0; i < NLMAX; i++) begin : RBF assign rb_tab_f[i*RB_AW +: RB_AW] = rb_tab[i]; end
    typedef enum logic [1:0] {BM_IDLE, BM_RUN, BM_FLUSH} bm_t; bm_t bm;
    assign bm_idle = (bm == BM_IDLE);
    assign nx_slot = rs_slot + 2'd1;
    assign nx_ok = (bands_q > 3'd1);                               // the next band is announced
    wire        fast_frame = clear_color_en & ~clear_sc_en & (clear_cmask == 4'hf) &
                             (~ds_en | (clear_depth_en & clear_stencil_en & (clear_smask == 8'hFF)));   // as b_rop's fast
    reg  [11:0] spn_y0; reg spn_ok;
    always @(posedge clk) begin
        spn_y0 <= bq_np[rs_slot] ? 12'(bq_ny0[rs_slot]) : 12'(band_y0) + 12'(nl);
        spn_ok <= band_on && (bq_np[rs_slot] ? bq_nv[rs_slot] : (12'(band_y0) + 12'(nl) < rt_height));
    end
    assign pl_nok = nx_ok || spn_ok;
    assign pl_ny0 = nx_ok ? bq_y0[nx_slot] : spn_y0[10:0];
    // the current band may be flushed: none of its quads alive, none of its fragments behind the core (b_rop itself waits
    // for its RMW pipe)
    wire tail_cur = tail_s[rs_slot];
    // and the ROP has run the band for a cycle: it starts the next band's preload in the first cycle the band runs with no
    // flush asked for, so a band with no quad (its flush could be asked for while it is still being loaded) does not leave
    // the next band to load one burst group at a time
    reg  bm_run_ok;
    always @(posedge clk) bm_run_ok <= (bm == BM_RUN) && band_run;
    assign bm_go_flush = (bm == BM_RUN) && bm_run_ok && (nx_ok || fend) && qz_s[rs_slot] && !tail_cur;
    wire bq_pop  = (bm == BM_FLUSH) && band_flush_done;                     // a band flushed
    assign pk_block = bm_go_flush || (bm == BM_FLUSH);
    // a REGISTER (it heads the peeks' request and address): low through a flush and in the cycle after it, so it never
    // speaks of the slot or the bank of before the rotation; between flushes the condition only comes true
    always @(posedge clk)
        nx_peek <= !rst_q && !pk_block && nx_ok && (fast_frame || (pl_rdy && pl_rdy_y0 == bq_y0[nx_slot]));
    always @(posedge clk) begin
        if (rst_q) begin
            band_y0 <= 11'd0;
            band_on <= 1'b0; band_start <= 1'b0; band_flush_req <= 1'b0;
            bands_q <= 3'd0; nq_slot <= 2'd3; rs_slot <= 2'd0; bm <= BM_IDLE;
        end else begin
            band_start <= 1'b0;
            bands_q <= bands_q + 3'(bq_push) - 3'(bq_pop);
            // ---- band manager: the announced bands in order; the sequencer never waits for a band ----
            case (bm)
                BM_IDLE: if (bands_q != 3'd0 && !band_busy && !band_on && !band_flush_req) begin
                    band_y0 <= bq_y0[rs_slot]; band_start <= 1'b1; band_on <= 1'b1; bm <= BM_RUN;
                end
                BM_RUN: if (bm_go_flush) begin band_flush_req <= 1'b1; bm <= BM_FLUSH; end
                BM_FLUSH: if (band_flush_done) begin band_flush_req <= 1'b0; band_on <= 1'b0; rs_slot <= rs_slot + 2'd1; bm <= BM_IDLE; end
                default: bm <= BM_IDLE;
            endcase
            // a BAND item only announces the band (slot nq_slot + 1)
            if (bq_push) begin
                bq_y0[nq_slot + 2'd1] <= nb_y0; bq_ny0[nq_slot + 2'd1] <= nb_ny0;
                bq_np[nq_slot + 2'd1] <= nb_np; bq_nv[nq_slot + 2'd1] <= nb_nv;
                nq_slot <= nq_slot + 2'd1;
            end
        end
    end
    // synthesis translate_off
    // a quad enters the early queue only for a band that is announced and not flushed (slot rs_slot .. rs_slot +
    // bands_q - 1; the current one not while it flushes)
    always @(posedge clk) if (!rst_q) begin : ZLC
        reg [1:0] d;
        d = chk_zl_slot - rs_slot;                           // the quad's band, counted from the current one (mod 4)
        if (chk_zl_in && ({1'b0, d} >= bands_q || (d == 2'd0 && bm == BM_FLUSH)))
            $fatal(1, "br_band: a quad of band slot %0d entered the early queue, band manager at slot %0d (bm %0d, %0d bands)",
                   chk_zl_slot, rs_slot, bm, bands_q);
    end
    // synthesis translate_on
endmodule
`default_nettype wire
