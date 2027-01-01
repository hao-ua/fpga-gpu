// fsc_slots — the fragment core's warp slots (a part of shader_core_fs2's frame): which slot the next launch takes and
// which warp retires next (ap, rp), the warps' program banks, the output latch the oldest finished warp retires into
// (its slot, kill mask, depth-written and error flags) with the read of its rows out of the lane modules' output
// stores, the sticky stack error, and what the launcher's own signals become for the lane modules (a quad's built-in
// row write).
//   Protocols. launch, retire: strobes, with ap / rp of that cycle. pre_start: strobe, the fetch ahead of a launch
//   (the idle slot's bank is named early). bank, ol_v, ol_w, ol_own, ap, rp: levels. busy_v, fin_v, err_v, kill_f: the warps' levels (fsc_warp). x_valid,
//   x_w, x_ins: the micro-op in X (a STOZ marks its warp's depth as written). orow_f / orow2_f: the latched warp's
//   rows per quad, combinational reads in the lane modules; out_row / out_row2 pick the quad of out_sel / out_sel2
//   (combinational from the lane modules to the core's ports). vw_we_q: the built-in row write decoded per quad
//   (combinational from the core's ports to the lane modules' registers).
`default_nettype none
module fsc_slots import fsc_pkg::*; #(
    parameter int W = 24,                       // a scalar
    parameter int NL = 16,
    parameter int NWARP = 4, WW = 2,            // warps; a warp index
    parameter int NQ = 4, QSW = 2, QXW = 2,     // lane modules; a quad index at the ports / inside
    parameter bit STO2 = 1'b1
)(
    input  wire clk, rst,
    input  wire        in_start, in_bank,
    input  wire        pre_start, pre_bank,
    output wire        in_ready, in_ready_nx,
    output wire [1:0]  in_warp,
    output wire        launch,
    (* max_fanout = 16 *) output reg [WW-1:0] ap,   // allocate pointer
    output reg  [WW-1:0] rp,                    // retire pointer
    output reg  [NWARP-1:0] bank,               // the warps' banks
    input  wire        vw_we,
    input  wire [QSW-1:0] vw_quad,
    output wire [NQ-1:0] vw_we_q,
    input  wire [NWARP-1:0] busy_v, fin_v, err_v,
    input  wire [NWARP*NL-1:0] kill_f,
    output wire        retire,
    input  wire        out_ack,
    output wire        out_valid,
    output wire        idle,
    output reg         ol_v,
    output reg  [WW-1:0] ol_w,
    output reg  [NWARP-1:0] ol_own,
    output wire        out_depthw,
    output wire [NL-1:0] out_kill,
    output wire        out_err,
    output reg         err_stack,
    input  wire        x_valid,
    input  wire [WW-1:0] x_w,
    input  wire [63:0] x_ins,
    input  wire [QSW+2:0] out_sel, out_sel2,
    input  wire [NQ*4*W-1:0] orow_f, orow2_f,
    output wire [4*W-1:0] out_row, out_row2
);
    (* keep = "true" *) reg rst_b = 1'b1;                              // this part's own reset register
    always @(posedge clk) rst_b <= rst;
    wire [NL-1:0] kill_v [0:NWARP-1];
    wire [4*W-1:0] orow [0:NQ-1], orow2 [0:NQ-1];
    genvar gi;
    generate
        for (gi = 0; gi < NWARP; gi = gi + 1) begin : KV assign kill_v[gi] = kill_f[gi*NL +: NL]; end
        for (gi = 0; gi < NQ; gi = gi + 1) begin : ORW assign orow[gi] = orow_f[gi*4*W +: 4*W]; assign orow2[gi] = orow2_f[gi*4*W +: 4*W]; end
        // the built-in rows of the warp being launched are written one quad per write
        for (gi = 0; gi < NQ; gi = gi + 1) begin : VQ assign vw_we_q[gi] = vw_we && vw_quad == QSW'(gi); end
    endgenerate
    reg  [NWARP-1:0] odw;                          // the warp wrote gl_FragDepth (the output store itself: W stage)
    // ================================================================ warp bookkeeping
    assign launch = in_start & ~busy_v[ap];
    assign in_ready = ~busy_v[ap];
    assign in_ready_nx = ~busy_v[nxt(ap)];                          // the slot after ap is free (it becomes ap at a launch)
    assign in_warp  = 2'(ap);
    // output latch: the oldest finished warp leaves its slot when the latch is free or being freed (a warp's short life
    // would otherwise include the back end's 3 cycles per quad); ol_w = the slot whose output store the latch reads,
    // ol_own the same one-hot (the slot's next warp stalls at STO / STOZ)
    reg [NL-1:0] ol_kill; reg ol_dw, ol_err;
    assign retire = busy_v[rp] & fin_v[rp] & (~ol_v | out_ack);
    assign out_valid = ol_v;
    assign idle = ~|busy_v & ~ol_v;
    always @(posedge clk) begin
        if (rst_b) begin ol_v <= 1'b0; ol_own <= '0; end
        else if (retire) begin ol_v <= 1'b1; ol_own <= NWARP'(1) << rp; end
        else if (out_ack) begin ol_v <= 1'b0; ol_own <= '0; end
        if (retire) begin ol_w <= rp; ol_kill <= kill_v[rp]; ol_dw <= odw[rp]; ol_err <= err_v[rp]; end
    end
    function automatic [WW-1:0] nxt(input [WW-1:0] p); nxt = (p == WW'(NWARP-1)) ? '0 : p + 1'b1; endfunction
    always @(posedge clk) begin
        if (rst_b) begin ap <= '0; rp <= '0; err_stack <= 1'b0; bank <= '0; end
        else begin
            if (pre_start & ~busy_v[ap]) bank[ap] <= pre_bank;      // the program fetch ahead of the launch reads this bank
            if (launch) begin ap <= nxt(ap); bank[ap] <= in_bank; end   // (the texel-use masks: fsc_tex; the quads' slots and gl_FrontFacing: the lane modules)
            if (retire) rp <= nxt(rp);
            if (|err_v) err_stack <= 1'b1;
        end
    end
    // STO / STOZ: colour and depth of the active, unkilled lanes into the output store (the lane modules) = one LUTRAM
    // per lane, rows {warp, idx} (idx 0..3 the colour component, 4 gl_FragDepth); read for the latched warp at {ol_w,
    // out_sel[2:0]}, the quad out_sel[4:3] picked from the 16 lanes. A warp's last STO can be in X2 when the warp
    // retires (its END two cycles behind), and the store is first read two cycles after that, so its row is complete;
    // odw is set in X because the latch samples it AT the retire
    // STO2: a STO micro-op stores two components — x2_wc = 0 / 2 through read copy 0, x2_wc + 1 through read copy 1
    // (the same register) — so the store is two LUTRAMs per lane with one write and one read port each: the
    // even half, rows {warp, 0 = x, 1 = z, 2 = depth}, read by out_sel (idx 0 / 2 / 4), and the odd half, rows {warp,
    // 0 = y, 1 = w}, read by out_sel2 (idx 1 / 3). The back end reads exactly that pair per cycle (b_render B_ROW).
    // synthesis translate_off
    always @(posedge clk) if (STO2 && !rst_b && ol_v && (out_sel[0] === 1'b1))
        $fatal(1, "shader_core_fs2: out_sel reads an odd row (STO2: idx 1 / 3 are out_sel2's)");
    // synthesis translate_on
    assign out_row  = orow[QXW'(out_sel[QSW+2:3])];
    assign out_row2 = orow2[QXW'(out_sel2[QSW+2:3])];
    assign out_depthw = ol_dw;
    assign out_kill   = ol_kill;
    assign out_err    = ol_err;
    wire [6:0] x_op = f_op(x_ins);
    always @(posedge clk)
        for (int w = 0; w < NWARP; w++)
            if (launch && ap == WW'(w)) odw[w] <= 1'b0;
            else if (x_valid && (x_op == STOZ) && x_w == WW'(w)) odw[w] <= 1'b1;
endmodule
`default_nettype wire
