// fsc_usel — the operand select of a quarter-rate unit that serves several lane modules (a part of shader_core_fs2's
// frame, present only for a kind with fewer units than lane modules): unit GU of NU takes the operands of lane
// module g * NU + GU, g = the group the kind's feed is in (the feed cycle's index above its two lane bits).
//   Combinational, no state: qi is the feed cycle the unit's own lane module shows, a / b the lane modules' operands.
`default_nettype none
module fsc_usel #(
    parameter int W = 24,                       // a scalar
    parameter int NQ = 4,                       // lane modules
    parameter int NU = 1, GU = 0,               // the kind's units; this unit
    parameter int R = 4,                        // lane modules per unit (> 1)
    parameter int FIW = 4                       // a feed cycle's index
)(
    input  wire [FIW-1:0] qi,
    input  wire [NQ*W-1:0] a, b,
    output wire [W-1:0] x, x2
);
    wire [W-1:0] ua [0:NQ-1], ub [0:NQ-1];
    genvar gi;
    generate for (gi = 0; gi < NQ; gi = gi + 1) begin : UF
        assign ua[gi] = a[gi*W +: W]; assign ub[gi] = b[gi*W +: W];
    end endgenerate
    wire [$clog2(R)-1:0] g = qi[2 +: $clog2(R)];
    assign x = ua[g*NU + GU]; assign x2 = ub[g*NU + GU];
endmodule
`default_nettype wire
