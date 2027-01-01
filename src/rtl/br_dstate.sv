// br_dstate — the render engine's draw-state store: the two banks of state, the sampler table, and what follows from
// the stored state alone.
// A bucket's bursts come from the fetch FIFO's head as the loader (br_seq) steps through them: bursts 0-1 = state
// words 0..15 (unpacked into bank ld_bank with burst 1), bursts 2-5 = 8 samplers (4 words each, two per burst).
//   state words: 0 flags {cmask[19:16], po[9], scissor[8], dither[7], blend[6], stencil[5], depth func[4:2], depth
//   mask[1], depth test[0]}; 1 / 2 stencil front / back {func[26:24], wmask[23:16], vmask[15:8], ref[7:0]}; 3 ops
//   {back dppass[24:22] dpfail[21:19] sfail[18:16], front dppass[8:6] dpfail[5:3] sfail[2:0]}; 4 blend {op_a[22:20],
//   op[18:16], dst_a[15:12], src_a[11:8], dst[7:4], src[3:0]}; 5 / 6 blend constant {G[25:13], R[12:0]} / {A, B}
//   in the target's channel units (round(c * 16 (2^n - 1))); 7 / 8 scissor {y0[28:16], x0[12:0]} / {y1, x1};
//   9 polygon-offset factor (FP24); 10 units (s24); 11 program word address; 12 {uniform count[22:16], program
//   length[11:0]}; 13 the constant alpha in the units of the colour channels {in G's units[25:13], in R and B's[12:0]}.
//   sampler: base word address; {h[27:16], w[11:0]}; {cube[16], incomplete[15], wrap_t[13:12], wrap_s[11:10],
//   filt[9:6], levels[5:2], fmt[1:0]}; 0.
// Ports:
//   ds_ld (level, with ds_i, ld_bank, rf_head): burst ds_i of the bucket loading into bank ld_bank is on rf_head now.
//   ds0 / ds1 (levels): both banks' state (a br_pkg dst_t each).
//   db -> po_*: the active draw's polygon offset (quad_setup reads it at a TRI's write).
//   rop_bank -> dsr: the state of the bank at the ROP's input.
//   dsel -> s_sel: the sampler table's word for {bank, sampler}, read asynchronously (tmu24's F1 latches it):
//   {vol, wrap r[1:0], depth[7:0], cube, inc, wrap t, wrap s, filt[3:0], levels[3:0], fmt[1:0], h[11:0], w[11:0],
//   base[28:0]}. inc is set for a sampler of zero size and for k >= 8.
//   wfd, bank_busy -> elig_b: per bank, its quads may be depth-tested early now.
`default_nettype none
module br_dstate import br_pkg::*; (
    input  wire         clk, rst,
    input  wire         ds_ld,
    input  wire [2:0]   ds_i,
    input  wire         ld_bank,
    input  wire [255:0] rf_head,
    output wire [DSW-1:0] ds0, ds1,
    input  wire         db,
    output wire         po_en,
    output wire [W-1:0] po_factor,
    output wire [23:0]  po_units,
    input  wire         rop_bank,
    output wire [DSW-1:0] dsr,
    input  wire [4:0]   dsel,
    output wire [79:0]  s_sel,
    input  wire [1:0]   wfd,                     // per bank: the loaded program writes gl_FragDepth
    input  wire [1:0]   bank_busy,               // per bank: quads or fragments of it are in flight (br_live)
    output wire [1:0]   elig_b
);
    (* max_fanout = 64 *) reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;
    dst_t       ds [0:1];
    assign ds0 = ds[0]; assign ds1 = ds[1];
    assign dsr = ds[rop_bank];
    assign po_en = ds[db].po; assign po_factor = ds[db].pofac; assign po_units = ds[db].pounits;
    // samplers {bank, k[3:0]} (the bucket loads k < 8), one 80-bit word each, in two LUTRAM banks by k[0] (the bucket
    // loads samplers 2j and 2j + 1 in one cycle: one write per bank), read by dsel = {bank, k}
    (* ram_style = "distributed" *) reg [79:0] s_even [0:15], s_odd [0:15];
    // the bucket's 128-bit sampler record -> the stored word. A width or height of zero (an unused sampler) is stored as
    // 1 with the incomplete flag set: the texture unit takes the word as it is
    function automatic [79:0] samp_word(input [127:0] r);
        reg w0, h0; w0 = (r[32 +: 12] == 12'd0); h0 = (r[48 +: 12] == 12'd0);
        samp_word = {r[106], r[104 +: 2], r[96 +: 8], r[80], r[79] | w0 | h0, r[76 +: 2], r[74 +: 2], r[70 +: 4], r[66 +: 4], r[64 +: 2],
                     r[49 +: 11], r[48] | h0, r[33 +: 11], r[32] | w0, r[0 +: 29]};
    endfunction
    // the sampler table's word for dsel = {bank, k}. The entries k >= 8 are never written: their words read incomplete
    wire [79:0] s_tab = dsel[0] ? s_odd[dsel[4:1]] : s_even[dsel[4:1]];
    assign s_sel = {s_tab[79:68], s_tab[67] | dsel[3], s_tab[66:0]};
    reg  [255:0] ds_b0;
    always @(posedge clk) begin
        if (rst_q) begin
            ds[0] <= '0; ds[1] <= '0; ds[0].cmask <= 4'hF; ds[1].cmask <= 4'hF;
        end else if (ds_ld) begin
            if (ds_i == 3'd0) ds_b0 <= rf_head;
            else if (ds_i == 3'd1) begin : UNPACK
                reg [511:0] s; dst_t n; s = {rf_head, ds_b0};
                n.depth_test = s[0]; n.depth_mask = s[1]; n.depth_func = s[4:2]; n.stencil = s[5];
                n.blend = s[6]; n.dither = s[7]; n.scissor = s[8]; n.po = s[9]; n.cmask = s[19:16];
                n.sref[1] = s[32 +: 8]; n.svm[1] = s[40 +: 8]; n.swm[1] = s[48 +: 8]; n.sfn[1] = s[56 +: 3];
                n.sref[0] = s[64 +: 8]; n.svm[0] = s[72 +: 8]; n.swm[0] = s[80 +: 8]; n.sfn[0] = s[88 +: 3];
                n.osf[1] = s[96 +: 3]; n.odf[1] = s[99 +: 3]; n.odp[1] = s[102 +: 3];
                n.osf[0] = s[112 +: 3]; n.odf[0] = s[115 +: 3]; n.odp[0] = s[118 +: 3];
                n.bsf = s[128 +: 4]; n.bdf = s[132 +: 4]; n.bsfa = s[136 +: 4]; n.bdfa = s[140 +: 4];
                n.bop = s[144 +: 3]; n.bopa = s[148 +: 3];
                n.bcc = {s[160 +: 13], s[173 +: 13], s[192 +: 13], s[205 +: 13]};
                n.sx0 = s[224 +: 13]; n.sy0 = s[240 +: 13]; n.sx1 = s[256 +: 13]; n.sy1 = s[272 +: 13];
                n.pofac = s[288 +: 24]; n.pounits = s[320 +: 24];
                n.prog = s[352 +: 29]; n.plen = s[384 +: 12]; n.nuni = s[400 +: 7];
                n.bca = {s[429 +: 13], s[416 +: 13]};                    // word 13: {Ca in G units, Ca in R/B units}
                ds[ld_bank] <= n;
            end else begin
                // samplers 2 (ds_i - 2) and 2 (ds_i - 2) + 1: the even one into s_even, the odd one into s_odd, at {bank, k[3:1]}
                s_even[{ld_bank, 3'(int'(ds_i) - 2)}] <= samp_word(rf_head[0 +: 128]);
                s_odd [{ld_bank, 3'(int'(ds_i) - 2)}] <= samp_word(rf_head[128 +: 128]);
            end
        end
    end
    // Early-depth eligibility of a quad, with the state of its bank. Its own draw: depth test on, stencil off (a depth-failing
    // fragment still runs the stencil ops), gl_FragDepth not written, and its own depth writes may only make a stale stored
    // depth pass MORE (func not NOTEQUAL unless writes are off). The OTHER bank's draw, when
    // any of its quads or fragments is still in flight (they may write depth after the peek), must write in a direction
    // that keeps the stale depth conservative for this quad's function: lowering writes (LESS / LEQUAL with writes on) for
    // LESS / LEQUAL, raising ones for GREATER / GEQUAL, none at all for EQUAL / NOTEQUAL. (Otherwise a LESS draw's quad
    // peeked while an ALWAYS or GREATER draw's writes are in flight could be dropped although the depth it should be
    // tested against is farther; the early peek, ahead of quad_setup, widens that window.)
    // (A draw with the depth test OFF and the mask ON writes every fragment's depth in b_rop — "the test
    // passes" — so its writes go either way (wdir 3), or a LESS quad of the other bank peeked while
    // such fragments are in flight could be dropped against the depth they are about to raise. The host libraries
    // never send that state (they send the mask only with the test: ES 2.0 writes no depth without the test); the
    // bench's random states do: BR_SKIPTEST frames, seed 23.)
    // the other bank's quads / fragments in flight: in the quad path (the early queue included), between the back end
    // and the ROP, or in the ROP's pipe
    wire o_busy0 = bank_busy[1];
    wire o_busy1 = bank_busy[0];
    assign elig_b[0] = ds[0].depth_test & ~ds[0].stencil & ~wfd[0] & (~ds[0].depth_mask | (ds[0].depth_func != 3'd5)) &
                       (~o_busy0 | dcompat(ds[0].depth_func, wdir(ds[1])));
    assign elig_b[1] = ds[1].depth_test & ~ds[1].stencil & ~wfd[1] & (~ds[1].depth_mask | (ds[1].depth_func != 3'd5)) &
                       (~o_busy1 | dcompat(ds[1].depth_func, wdir(ds[0])));
endmodule
`default_nettype wire
