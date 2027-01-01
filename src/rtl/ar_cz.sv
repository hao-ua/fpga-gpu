// ar_cz — the bound lane and the coarse depth of board A's render side (a part of a_render): quads that B would drop
// by its depth test anyway are marked as cut. Every entry of the output queue passes the lane (zq_lane: a quad's bounds
// from B's edges 1 and 2 and its visit's depth-bound words; the others' results are not used); its result in push
// order is D0: a quad's block is read, a BAND starts the next band's blocks; E: the read in the RAM's output register;
// D1: the cut and the occluder update. For the band being walked the part keeps a conservative upper bound of the
// depth B holds in every block of 4 x 2 pixels (1024 blocks a band), scrubbed once per frame.
// Ports, by neighbour:
//   the frame   go and the values taken with it (the target's width, the depth's width and starting value), abort (a
//               level: everything is dropped);
//   ar_walk     fr_start (a strobe: the frame starts, the scrub begins); the output queue: the entry write port in the
//               push's cycle (oq_we, the entry oq_wa, its type oq_wt and its visit's flags oq_wzc / oq_wvis: the part
//               keeps its own copy of what it reads of an entry) and the push record one cycle later (the strobe oq_pv, the
//               entry oq_pa, the beats, the depth-bound words: the lane's inputs); scrub back (a level: no visit is taken
//               while it runs); oq_wp only for the simulation's check;
//   ar_out      the decide pointer oq_dp (a level: the entries before it have passed D0), the entries in E and D1 (e_v +
//               e_i, d1_v + d1_i: not decided yet) and D1's result (the strobe d1_v, the entry d1_i, d1_cut).
`default_nettype none
module ar_cz import ar_pkg::*; #(
    parameter int BAND8_MAXW = 1024              // targets up to this wide: 8-line bands (board B's b_render BAND8_MAXW)
)(
    input  wire        clk, rst,
    input  wire        go,                       // start a frame
    input  wire        abort,                    // give the frame up for good: the lane and the stages emptied
    input  wire [11:0] scr_w,                    // with go: the render target's width (pixels)
    input  wire        cz_d16,                   // with go: the depth attachment has 16 bits
    input  wire [23:0] cz_init,                  // with go: the depth every pixel starts the frame with (the largest when unknown)
    input  wire        fr_start,
    // the output queue: the entry write port (in the push's cycle), the push record (one cycle later), the write pointer
    input  wire        oq_we,
    input  wire [3:0]  oq_wa,
    input  wire [1:0]  oq_wt,
    input  wire [2:0]  oq_wzc,
    input  wire        oq_wvis,
    input  wire        oq_pv,
    input  wire [3:0]  oq_pa,
    input  wire [63:0] oq_pb0, oq_pb1,
    input  wire [127:0] oq_pzq,
    input  wire [4:0]  oq_wp,
    output reg         scrub,                    // the frame's scrub of the blocks runs (1024 cycles)
    // the decide pointer, the entries in E and D1, D1's result
    output reg  [4:0]  oq_dp,
    output reg         e_v,
    output reg  [3:0]  e_i,
    output reg         d1_v,
    output reg  [3:0]  d1_i,
    output wire        d1_cut,
    // cumulative: quads culled, blocks whose bound an occluder pair lowered
    output reg  [31:0] c_cull, c_occ
);
    // the part's own reset register: one cycle behind the input
    reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;

    // the part's own copy of the frame's width and depth (taken with go)
    reg  [11:0] f_w; reg czf_d16; reg [23:0] czf_init;
    always @(posedge clk) if (go) begin
        f_w <= scr_w; czf_d16 <= cz_d16; czf_init <= cz_init;
    end
    wire        nl8  = (f_w <= 12'(BAND8_MAXW));

    // the part's copy of the output queue's entries: the type and the visit's flags (written in the push's cycle), beat 0
    // (in LUTRAM, written from the registered push, one cycle after it)
    (* ram_style = "distributed" *) reg [63:0] oq_b0 [0:OQD-1];
    reg  [1:0]  oq_t [0:OQD-1]; reg [2:0] oq_zc [0:OQD-1]; reg oq_vis [0:OQD-1];
    always @(posedge clk) if (oq_we) begin oq_t[oq_wa] <= oq_wt; oq_zc[oq_wa] <= oq_wzc; oq_vis[oq_wa] <= oq_wvis; end
    always @(posedge clk) if (oq_pv) begin oq_b0[oq_pa] <= oq_pb0; end

    // ================================================================ the bound lane, the coarse depth
    // Every entry passes the lane (a quad's bounds from B's edges 1 and 2 and its visit's depth-bound words; the others'
    // results are not used); its result in order is D0: a quad's block is read, a BAND starts the next band's blocks; E: the
    // read in the RAM's output register; D1: the cut and the occluder update. The output takes an entry once it is decided.
    wire        cl_v, cl_ok; wire [23:0] cl_lo, cl_hi; wire [3:0] cl_tag;
    zq_lane #(.TAGW(4)) u_lane (.clk, .rst(rst_q | abort), .in_valid(oq_pv), .in_e1(oq_pb1[31:0]), .in_e2(oq_pb1[63:32]), .in_zq(oq_pzq),
        .in_d16(czf_d16), .in_tag(oq_pa), .out_valid(cl_v), .out_ok(cl_ok), .out_dlo(cl_lo), .out_dhi(cl_hi), .out_tag(cl_tag));
    // the blocks: {in use, band epoch[9:0], depth[23:0]}, one RAMB36 (1024 blocks a band; the epoch advances at each BAND, so
    // nothing is cleared between bands: the memory is scrubbed once per frame, 1024 cycles before the walk's first visit)
    (* ram_style = "block" *) reg [34:0] cz_mem [0:1023];
    reg  [34:0] cz_rd0;                                      // the read (D0)
    // D1's last two updates (u1: a cycle before, u2: two): the read two cycles before D1 cannot have seen them (the one two
    // cycles back wrote in the read's own cycle). Every decision then sees every earlier update. E resolves what D1 takes,
    // from registers and the RAM's latch: rd_val = the read block's bound (its depth if written in this band, else the
    // frame's start), r_s1 / r_s2 = u1 / u2 is the same block of the same band (a write of another band's block is
    // none of this quad's business: its block is still the start value here)
    reg         u1_v, u2_v; reg [9:0] u1_a, u2_a, u1_e; reg [34:0] u1_d, u2_d;
    reg  [23:0] rd_val; reg r_s1, r_s2;
    reg  [9:0]  sc_i; reg [9:0] cz_ep; reg inv_band; reg cut_q, occ_q;
    // E and D1: the quad whose block is being read
    reg         e_ok, e_inv, e_vis, e_band, d1_band; reg [3:0] e_cov; reg [2:0] e_zc; reg [23:0] e_lo, e_hi; reg [10:0] e_qx, e_qy; reg [9:0] e_ep, e_wa;
    reg         d1_ok, d1_inv, d1_vis; reg [3:0] d1_cov; reg [2:0] d1_zc; reg [23:0] d1_lo, d1_hi;
    reg  [10:0] d1_qx, d1_qy; reg [9:0] d1_ep, d1_wa;
    // an occluder quad at an even qx waiting for its pair
    reg         pd_v, pd_vis; reg [10:0] pd_qx, pd_qy; reg [23:0] pd_hi; reg [9:0] pd_ep;   // (pd_ep: the simulation's check)
    wire [3:0]  dq = cl_tag;
    wire [63:0] db0 = oq_b0[dq];
    wire        d0_quad = cl_v && (oq_t[dq] == Q_QUAD);
    // the quad's block: {its quad row in the band, qx >> 1}
    wire [9:0]  d0_ra = nl8 ? {db0[13:12], db0[8:1]} : {db0[12], db0[9:1]};
    wire [23:0] d1_val = r_s1 ? u1_d[23:0] : r_s2 ? u2_d[23:0] : rd_val;              // the block's bound as D1 sees it
    // the flags: [0] cull, [1] with [0] occluder / without it INV, [2] strict
    assign      d1_cut  = d1_zc[0] && d1_ok && !d1_inv && (d1_zc[2] ? (d1_lo > d1_val) : (d1_lo >= d1_val));
    wire        d1_full = d1_zc[0] && d1_zc[1] && d1_ok && (d1_cov == 4'hF);
    wire [23:0] pair_hi = (pd_hi > d1_hi) ? pd_hi : d1_hi;
    // D1's update (with the bypass above, the culled stream depends on the stream alone: tools/a_raster_ref.py models it
    // decision for decision)
    wire        d1_we = d1_v && d1_full && d1_qx[0] && pd_v && pd_vis == d1_vis && pd_qy == d1_qy && pd_qx == d1_qx - 11'd1;
    wire [34:0] d1_wd = {1'b1, d1_ep, (pair_hi < d1_val) ? pair_hi : d1_val};
    // the block memory on its own: ONE write port (the frame's scrub, else D1's update; they never meet, the scrub ends
    // before the frame's first entry) and a read every cycle (D0), whose result E checks into rd_val, so it maps on a
    // RAMB36 — written in the control block with two write ports it would not (flip-flops and LUTs by the ten thousand).
    wire        cz_we = !rst_q && !abort && (scrub || d1_we);
    wire [9:0]  cz_wa = scrub ? sc_i : d1_wa;
    wire [34:0] cz_wd = scrub ? 35'd0 : d1_wd;
    always @(posedge clk) begin
        if (cz_we) cz_mem[cz_wa] <= cz_wd;
        cz_rd0 <= cz_mem[d0_ra];                                // block (qy's row in the band, qx >> 1)
        // E: the quad in e_* (its read in cz_rd0); D1 holds the quad ahead, whose update (d1_we) becomes u1, u1 becomes u2
        rd_val <= (cz_rd0[34] && cz_rd0[33:24] == e_ep) ? cz_rd0[23:0] : czf_init;
        r_s1 <= d1_we && d1_wa == e_wa && d1_ep == e_ep;
        r_s2 <= u1_v && u1_a == e_wa && u1_e == e_ep;
        u1_v <= d1_we && !rst_q && !abort; u1_a <= d1_wa; u1_e <= d1_ep; u1_d <= d1_wd;
        u2_v <= u1_v && !rst_q && !abort; u2_a <= u1_a; u2_d <= u1_d;
    end
    always @(posedge clk) begin
        if (rst_q) begin
            oq_dp <= 5'd0; scrub <= 1'b0; e_v <= 1'b0; d1_v <= 1'b0; pd_v <= 1'b0;
            e_band <= 1'b0; d1_band <= 1'b0;
            inv_band <= 1'b0; cz_ep <= 10'd0;
            cut_q <= 1'b0; occ_q <= 1'b0;
            c_cull <= 0; c_occ <= 0;
        end else if (abort) begin
            oq_dp <= 5'd0; e_v <= 1'b0; d1_v <= 1'b0; pd_v <= 1'b0; scrub <= 1'b0; cut_q <= 1'b0; occ_q <= 1'b0;
            e_band <= 1'b0; d1_band <= 1'b0;
        end else begin
            // a frame: every block out of use (the scrub: 1024 cycles, the walk waits for it)
            if (fr_start) begin
                scrub <= 1'b1; sc_i <= 10'd0; cz_ep <= 10'd0; inv_band <= 1'b0; pd_v <= 1'b0;
            end
            if (scrub) begin sc_i <= sc_i + 10'd1; if (sc_i == 10'd1023) scrub <= 1'b0; end      // (the write: cz_we)
            // D0: an entry's lane result (in push order); a quad's block is read, a BAND starts the next band's blocks
            e_v <= 1'b0;
            if (cl_v) begin
                oq_dp <= oq_dp + 5'd1;
                if (d0_quad) begin
                    e_v <= 1'b1; e_i <= dq; e_ok <= cl_ok; e_lo <= cl_lo; e_hi <= cl_hi; e_zc <= oq_zc[dq];
                    e_cov <= db0[27:24]; e_qx <= db0[10:0]; e_qy <= db0[22:12]; e_vis <= oq_vis[dq]; e_ep <= cz_ep; e_wa <= d0_ra;
                    e_inv <= inv_band;
                    if (oq_zc[dq][1:0] == 2'b10) inv_band <= 1'b1;            // an INV quad: no culling for the rest of the band
                end else if (oq_t[dq] == Q_BAND) begin cz_ep <= cz_ep + 10'd1; inv_band <= 1'b0; end
            end
            // a BAND ends the waiting occluder at D1, after the quads ahead of it (cleared at D0, a quad of the band before
            // still in E / D1 would set it again and pair with the next band's quad of the same block index)
            e_band <= cl_v && !d0_quad && (oq_t[dq] == Q_BAND); d1_band <= e_band;
            if (d1_band) pd_v <= 1'b0;
            // E: the read in the RAM's output register
            d1_v <= e_v;
            if (e_v) begin
                d1_i <= e_i; d1_ok <= e_ok; d1_lo <= e_lo; d1_hi <= e_hi; d1_zc <= e_zc; d1_cov <= e_cov; d1_qx <= e_qx; d1_qy <= e_qy;
                d1_vis <= e_vis; d1_ep <= e_ep; d1_wa <= e_wa; d1_inv <= e_inv;
            end
            // D1: the cut, and the occluders' update (the two counters a cycle later: off the block read's path)
            cut_q <= d1_v && d1_cut; occ_q <= d1_we;
            if (cut_q) c_cull <= c_cull + 1;
            if (occ_q) c_occ <= c_occ + 1;
            if (d1_v) begin                                     // (the entry's cut: the output's write)
                if (d1_full && !d1_qx[0]) begin pd_v <= 1'b1; pd_qx <= d1_qx; pd_qy <= d1_qy; pd_vis <= d1_vis; pd_hi <= d1_hi; pd_ep <= d1_ep; end
                else pd_v <= 1'b0;
            end
        end
    end
    // synthesis translate_off
    always @(posedge clk) if (!rst_q && !abort && cl_v && oq_dp == oq_wp) $fatal(1, "ar_cz: a lane result without its queue entry");
    always @(posedge clk) if (!rst_q && !abort && d1_we && pd_ep != d1_ep) $fatal(1, "ar_cz: an occluder pair across bands (epochs %0d / %0d)", pd_ep, d1_ep);
    // synthesis translate_on
    wire _unused = &{1'b0, oq_wp, db0[63:28], db0[23], db0[11]};
endmodule
`default_nettype wire
