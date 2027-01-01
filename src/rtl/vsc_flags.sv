// vsc_flags — the vertex core's per-warp flags that an issue takes down and a landing result puts back (a part of
// shader_core_vs2's frame): the predicate of each warp (a lane mask, loaded from the compare's result) with its
// "pending" bit, and the readiness of the chain accumulators acc1 and acc2 per warp.
//   Protocols. grant with the warps' bundles (cls_f, mk_f): the issue, combinational. cdl_v with cdl_setp, cdl_w and
//   cmp_nz: a compare lands (strobe; cmp_nz from the lane modules that cycle). acc1_land / acc2_land with
//   acc_land_w: a chain step lands (strobes, vsc_x2). pred_f, pred_pend, acc1_rdy, acc2_rdy: levels (registers) the
//   warps' ready logic reads.
`default_nettype none
module vsc_flags import vsc_pkg::*; #(
    parameter int NL = 16,
    parameter int NWARP = 4, WW = 2             // warps; a warp index
)(
    input  wire clk, rst,
    input  wire [NWARP-1:0] grant,
    input  wire [NWARP*CLS_W-1:0] cls_f,
    input  wire [NWARP*3-1:0] mk_f,
    input  wire        cdl_v, cdl_setp,
    input  wire [WW-1:0] cdl_w,
    input  wire [NL-1:0] cmp_nz,                // a lane's compare result is not zero (the cycle after its X2)
    input  wire        acc1_land, acc2_land,
    input  wire [WW-1:0] acc_land_w,
    output wire [NWARP*NL-1:0] pred_f,
    output reg  [NWARP-1:0] pred_pend,
    output reg  [NWARP-1:0] acc1_rdy, acc2_rdy
);
    (* keep = "true" *) reg rst_s = 1'b1;                              // this part's own reset register
    always @(posedge clk) rst_s <= rst;
    wire [CLS_W-1:0] cls_v [0:NWARP-1];
    wire [2:0]    mk_v [0:NWARP-1];
    reg  [NL-1:0] pred [0:NWARP-1];
    genvar gg;
    generate for (gg = 0; gg < NWARP; gg = gg + 1) begin : UF
        assign cls_v[gg] = cls_f[gg*CLS_W +: CLS_W]; assign mk_v[gg] = mk_f[gg*3 +: 3];
        assign pred_f[gg*NL +: NL] = pred[gg];
    end endgenerate
    // chain accumulators per warp in LUTRAM (the lane modules; read in X for the X2 operand network, written at a chain
    // step's landing)
    always @(posedge clk) begin
        if (rst_s) begin pred_pend <= '0; acc1_rdy <= '0; acc2_rdy <= '0; end
        else begin
            // predicate: pending from the SETP's issue until its compare lands. The per-warp flags are keyed on the
            // warp's own grant and fields (no select mux in front of them)
            for (int w = 0; w < NWARP; w++) begin
                if (grant[w] && cls_v[w][C_SETP]) pred_pend[w] <= 1'b1;
                else if (cdl_v && cdl_setp && cdl_w == WW'(w)) pred_pend[w] <= 1'b0;
                if (cdl_v && cdl_setp && cdl_w == WW'(w))
                    for (int l = 0; l < NL; l++) pred[w][l] <= cmp_nz[l];
                // accumulators: not ready from the producing step's issue until it lands
                if (grant[w] && (mk_v[w] == MK_P1 || mk_v[w] == MK_A1)) acc1_rdy[w] <= 1'b0;
                else if (acc1_land && acc_land_w == WW'(w)) acc1_rdy[w] <= 1'b1;
                if (grant[w] && (mk_v[w] == MK_P2 || mk_v[w] == MK_A2)) acc2_rdy[w] <= 1'b0;
                else if (acc2_land && acc_land_w == WW'(w)) acc2_rdy[w] <= 1'b1;
            end
        end
    end
endmodule
`default_nettype wire
