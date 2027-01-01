// a_render — board A's render side (model tools/a_raster_ref.py): after `go` (the host's FLUSH)
// it walks the frame's bands in order and emits the render stream for board B:
//   for band b = 0 .. ceil(scr_h / nl) - 1:  BAND {4, 1, nv, ny0, y0 = nl b}   (nl = 8 rows for targets up to BAND8_MAXW =
//                                                                    1024 wide, else NL = 4: B's band buffer holds 8 lines
//                                                                    of such a target; ny0 = the first row of the next band
//                                                                    the walk sends, nv = there is one: B preloads that band
//                                                                    while this one renders)
//     with `skip`, a band is left out (no BAND item, B neither loads nor writes it) when its bin list is empty and the
//     frame's clear does not reach it: nothing changes its pixels, depth or stencil in B's DDR
//     for every entry of band b's bin list (tri_binner: BIN_HEADS[b] -> BINLIST head .. next, oldest first):
//       the primitive's record is read from A's DDR (REC_BASE + id * 128 words): the raster header burst gives the
//       kind (triangle / line / point), the shift s, the area's sign, the window positions (1/16 pixel), a point's
//       size, a line's width, the first band the primitive touches and the draw's coarse-depth flags; its TRI item
//       (words 8.., 11 + 5 nv record beats, plus two beats inserted after the 11th: the reference edge values er0 er1 er2
//       at the centre of pixel (0, 0) >> s and a 0) is sent when the primitive is not B's current one (its first band, or
//       another primitive came between) — with `lazy`, only in front of the visit's first quad that is sent, so a visit
//       that sends no quad sends no TRI and B's current primitive stays; then the rasterizer sends a ONE-beat QUAD
//       {cov, qy, qx} for every 2 x 2 quad with a covered pixel — B forms the quad's edge values from the references and
//       the TRI's steps:
//         triangle — the bounding box ∩ the band ∩ the target, a pixel centre (16 px + 8, 16 py + 8) covered iff every
//                    edge value normalised to the orientation is > 0, or == 0 on the edge that owns its boundary
//                    (normalised x step > 0, or 0 with the y step > 0: ES 2.0 §3.5.1); e = the three edges;
//         point    — the square [xl, xl + ps) x [yb, yb + ps) (xl = x - ps/2 ..): covered iff 0 <= cx - xl < ps and
//                    0 < yt - cy <= ps (§3.3; t runs top to bottom); e = (ps, cx - xl, yt - cy);
//         line     — §3.4.1 / §3.4.2 in Bresenham form: x-major (|dx| >= |dy|) one fragment per column whose centre lies
//                    in [xa, xb) (dx > 0) or (xb, xa] (dx < 0), in the row floor((y(cx) - 8 (lw - 1)) / 16) with
//                    y(cx) = ya + (cx - xa) dy / dx exact (one division per line and band, then one adjust per column),
//                    replicated over lw rows; y-major with x and y exchanged; the quads of a column pair (x-major) /
//                    row pair (y-major) merged; e = (len2 - e1, e1, 0) with e1 = (c - a) . (b - a).
//   FRAME_END {5}
// COARSE DEPTH: quads that B would drop by its depth test anyway are not sent. For the band being walked A keeps a
// conservative upper bound of the depth B holds in every block of 4 x 2 pixels (two quads side by side in one quad
// row; 1024 blocks a band: 4 quad rows x 256 up to 1024 wide, 2 x 512 above), from each draw's flags (the host's
// promise about its depth state, VS_STATE word 4 [28:25], the record header word 2 [15:13]):
//   CULL  its fragments that fail the depth test change nothing (LESS / LEQUAL / EQUAL, no stencil, gl_FragDepth or
//         polygon offset): a quad whose lower depth bound is >= (LESS) or > (STRICT: LEQUAL / EQUAL) its block's bound
//         fails at every pixel, it is not sent;
//   OCC   (with CULL) every pixel it covers ends with a depth <= its own (writes on, no discard): two consecutive fully
//         covered quads of one visit at qx even / odd make a block, bound := min(bound, the larger of their upper bounds);
//   INV   its depth writes may raise the stored depth: no culling for the rest of the band.
// A block not written in this band holds the frame's starting depth (cz_init). The quad bounds come from zq_lane on the
// edge values B itself forms (the references plus the shifted steps at 2 qx, 2 qy, modulo 2^32), so they are the bounds
// B's own early depth test uses. Order is what makes it safe: a band's items are walked in draw order, so a bound only
// reflects earlier draws.
// Triangles / points: one quad position per cycle — the coverage decision of a position is registered (EVAL) while the
// position before it is pushed; a row ends as soon as both its pixel rows are past the triangle (an edge outside that
// does not grow with x). gl_FrontFacing of points / lines is true (the record's front bit).
// DDR reads: a FETCHER runs ahead of the rasterizer. It never waits for a read it has issued (two serial DDR round trips
// per primitive visit would cost the walk about half its time in a game): a band's list lines (four
// entries per 32-byte burst, chunked by the binner) are read one ahead — the next line's pointer is in the last entry of
// the line before; per entry the primitive's header read is issued at once (the entry's flags say whether this is the
// primitive's first band and how many TRI bursts its record has, so nothing waits for the header), and its TRI bursts
// follow BACK TO BACK (the arbiter returns a port's reads in order) into a 32-line burst FIFO the output streams the TRI
// item from (or drops it from). Visits (band markers, primitives, the end) queue 16 deep; a primitive's header and its
// depth-bound words (TRI burst 3) land in its slot of the queue when they return, and the rasterizer takes a visit once
// both have. Up to 30 reads are in flight.
// The walk's items go into an output queue: push -> the bound lane (zq_lane) -> decide (D0 reads the quad's block, D1
// culls and updates) -> out, where a culled quad leaves without a beat, a visit's entry decides its TRI item (sent now,
// held for the first quad sent, or dropped) and the TRI item streams from the burst FIFO.
// Structure: four parts, each with its own reset register and its own copy of what it needs of the frame's values (taken
// with go), joined at the two queues: ar_fetch (the bin scan, the list lines, the reads in flight; it allocates the
// visit queue's slots and fills the burst FIFO), ar_walk (the rasterizer and its setup sequencer; it keeps the visit
// queue's fields, headers and depth-bound words, takes the visits and pushes the output queue's entries), ar_cz (the
// bound lane and the coarse depth: D0, E, D1 and the blocks), ar_out (the stream emitter; it keeps the burst FIFO and
// the entries' beats). An entry of the output queue is kept by the part that reads it: the type and the visit's flags
// leave the walk in the push's cycle, the beats and the lane's inputs one cycle later. This module only wires the parts.
`default_nettype none
module a_render #(
    parameter int NL = 4, BANDW = 10, IDX_W = 20, DID_W = 12, PTR_W = 23, COUNT_W = 16,
    parameter int BAND8_MAXW = 1024,             // targets up to this wide: 8-line bands (board B's b_render BAND8_MAXW)
    parameter [28:0] REC_BASE = 29'h1000000, BINLIST_BASE = 29'h1800000,
    parameter [28:0] REC_BANK_W = 29'h2000000, POOL_W = 29'h800000   // bank 1's records / bin lists follow bank 0's
)(
    input  wire        clk, rst,
    input  wire        go,                       // start a frame (the bins are complete)
    input  wire        go_bank,                  // the record / bin-list bank of that frame
    input  wire        abort,                    // give the frame up for good (a credit re-sync): idle, the queue dropped, done pulses
    input  wire        abort_soft,               // end the frame IN-BAND at the next primitive visit: FRAME_END with its abort bit,
                                                 // nothing dropped (B's parser stays in step and pairs it with its FLUSH); done follows
    output wire        done,                     // FRAME_END sent (or the frame aborted)
    output wire        busy,
    input  wire [11:0] scr_w, scr_h,             // the render target (pixels)
    input  wire        cz_d16,                   // with go: the depth attachment has 16 bits
    input  wire [23:0] cz_init,                  // with go: the depth every pixel starts the frame with (the largest when unknown)
    input  wire        lazy,                     // with go: TRI items only in front of a visit's first quad sent
    // with go: bands with an empty bin list that the frame's clear does not reach are not walked (skip); the clear reaches a
    // band when it writes something B keeps in its DDR (cl_any: colour with a non-zero mask, or depth / stencil into a
    // depth-stencil image) in one of its rows — every row, or with cl_sc the rows cl_y0 <= y < cl_y1 of its scissor box
    input  wire        skip,
    input  wire        cl_any, cl_sc,
    input  wire signed [12:0] cl_y0, cl_y1,
    output wire [31:0] c_bskip,                  // bands not walked, cumulative
    output wire [31:0] c_vis,                    // primitive-band visits, cumulative (STATUS word 100: the walk's per-visit cost)
    // cumulative: quads culled, quads sent, TRI items sent, TRI items held back and dropped (no quad followed), TRI items
    // sent for a visit that then sent no quad, blocks whose bound an occluder pair lowered
    output wire [31:0] c_cull, c_qsent, c_trisent, c_trihold, c_trinq, c_occ,
    // bin heads (tri_binner's query port: q_* valid the cycle after q_band)
    output wire        q_bank,
    output wire [BANDW-1:0] q_band,
    input  wire [PTR_W-1:0] q_head,
    input  wire [COUNT_W-1:0] q_count,
    // DDR read port (mem_arb)
    output wire        r_en,
    output wire [28:0] r_addr,
    input  wire        r_rdy, r_valid,
    input  wire [255:0] rd_data,
    // the render stream (64-bit beats {w1, w0}, in order)
    output wire        rs_valid,
    output wire [63:0] rs_data,
    input  wire        rs_ready,
    // statistics
    output wire [31:0] c_quads, c_tris           // quads walked (before culling), primitive-band visits
);
    // ================================================================ the parts
    // fetch <-> walk: the frame's start and early end; the visit queue (the pointers, the ready levels, the write port of
    // a slot's fields, the returns into a slot)
    wire        f_idle, f_start_ok, go_pend, f_stop;
    wire [4:0]  v_w, v_r; wire [ar_pkg::VQ-1:0] v_rdy;
    wire        vq_we; wire [3:0] vq_wa; wire [1:0] vq_wkind; wire [BANDW-1:0] vq_wband, vq_wnb; wire vq_wnv, vq_wfirst;
    wire [IDX_W-1:0] vq_wtid;
    wire        rt_hdr, rt_z; wire [3:0] rt_slot;
    // walk -> coarse depth, output: the frame's start; the output queue (the write pointer, the entry write port, the
    // push record)
    wire        fr_start;
    wire [4:0]  oq_wp;
    wire        oq_we; wire [3:0] oq_wa; wire [1:0] oq_wt; wire [2:0] oq_wzc; wire oq_wvis;
    wire        oq_pv; wire [3:0] oq_pa; wire [63:0] oq_pb0, oq_pb1; wire [127:0] oq_pzq;
    // coarse depth -> walk: the scrub runs; coarse depth -> output: the decide pointer, the entries in E and D1, D1's result
    wire        scrub;
    wire [4:0]  oq_dp; wire e_v, d1_v, d1_cut; wire [3:0] e_i, d1_i;
    // output -> walk: the read pointer, idle; fetch <-> output: the burst FIFO's write port and read pointer
    wire [4:0]  oq_rp; wire o_idle;
    wire        bq_we; wire [5:0] bq_w, bq_r;

    ar_fetch #(.NL(NL), .BANDW(BANDW), .IDX_W(IDX_W), .PTR_W(PTR_W), .COUNT_W(COUNT_W), .BAND8_MAXW(BAND8_MAXW),
               .REC_BASE(REC_BASE), .BINLIST_BASE(BINLIST_BASE), .REC_BANK_W(REC_BANK_W), .POOL_W(POOL_W)) u_fetch (
        .clk, .rst, .go, .go_bank, .abort, .scr_w, .scr_h, .skip, .cl_any, .cl_sc, .cl_y0, .cl_y1, .c_bskip,
        .q_bank, .q_band, .q_head, .q_count, .r_en, .r_addr, .r_rdy, .r_valid, .rd_data,
        .go_pend, .f_stop, .f_idle, .f_start_ok,
        .v_w, .v_r, .v_rdy, .vq_we, .vq_wa, .vq_wkind, .vq_wband, .vq_wnb, .vq_wnv, .vq_wfirst, .vq_wtid,
        .rt_hdr, .rt_z, .rt_slot,
        .bq_we, .bq_w, .bq_r);
    ar_walk #(.NL(NL), .BANDW(BANDW), .IDX_W(IDX_W), .BAND8_MAXW(BAND8_MAXW)) u_walk (
        .clk, .rst, .go, .abort, .abort_soft, .busy, .scr_w, .c_vis, .c_quads, .c_tris,
        .f_idle, .f_start_ok, .go_pend, .f_stop, .fr_start,
        .v_w, .v_r, .v_rdy, .vq_we, .vq_wa, .vq_wkind, .vq_wband, .vq_wnb, .vq_wnv, .vq_wfirst, .vq_wtid,
        .rt_hdr, .rt_z, .rt_slot, .rd_data,
        .oq_wp, .oq_rp, .oq_we, .oq_wa, .oq_wt, .oq_wzc, .oq_wvis, .oq_pv, .oq_pa, .oq_pb0, .oq_pb1, .oq_pzq,
        .o_idle, .scrub);
    ar_cz #(.BAND8_MAXW(BAND8_MAXW)) u_cz (
        .clk, .rst, .go, .abort, .scr_w, .cz_d16, .cz_init, .fr_start,
        .oq_we, .oq_wa, .oq_wt, .oq_wzc, .oq_wvis, .oq_pv, .oq_pa, .oq_pb0, .oq_pb1, .oq_pzq, .oq_wp,
        .scrub, .oq_dp, .e_v, .e_i, .d1_v, .d1_i, .d1_cut, .c_cull, .c_occ);
    ar_out #(.IDX_W(IDX_W)) u_out (
        .clk, .rst, .go, .abort, .lazy, .done, .fr_start,
        .oq_we, .oq_wa, .oq_wt, .oq_pv, .oq_pa, .oq_pb0, .oq_pb1,
        .oq_dp, .e_v, .e_i, .d1_v, .d1_i, .d1_cut, .oq_rp, .o_idle,
        .bq_we, .bq_w, .rd_data, .bq_r,
        .rs_valid, .rs_data, .rs_ready, .c_qsent, .c_trisent, .c_trihold, .c_trinq);
endmodule
`default_nettype wire
