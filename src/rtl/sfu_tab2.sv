// sfu_tab2 — the function tables of two special-function units (float_sfu with EXT_TAB): the RCP and RSQRT seeds and the
//   LOG2 and EXP2 lookup tables. Every table is a block-RAM ROM with two read ports, port 0 for one unit and port 1 for
//   the other, so a pair of units holds one copy.
//   a0 / a1: a unit's addresses {EXP2's even half, EXP2 index, LOG2 index, RSQRT, RCP}, combinational from its input
//   register. q0 / q1: the words {EXP2 at index + 1, at index, LOG2 at index + 1, at index, RSQRT seed, RCP seed}, valid
//   the cycle after the addresses: the RAMs' read registers, for LOG2 / EXP2 with a 2 : 1 select behind them — the cycle
//   in which a unit's own tables answer. The ports are independent; a port without a unit has a constant address.
//   LOG2 / EXP2 are read at index and index + 1 at once (the two ends of the interpolation). The entries lie in two
//   halves of 2^(KLOG-1), the even ones 0, 2, .. and the odd ones 1, 3, ..: the two reads always fall in different
//   halves, so each half is read once per unit and cycle. The entry behind the last index, 2^KLOG, is 2^24: its 24
//   stored bits are those of entry 0 (checked below), where the even half's address wraps to. That address is
//   (index + 1) >> 1, formed here for LOG2 (its index is mantissa bits) and by the unit for EXP2 (its index is the end of
//   a carry chain, and the unit has the sum in one: checked below).
`default_nettype none
module sfu_tab2 #(
    parameter int MAN_W = 16,
    parameter int K     = 12,                   // RCP / RSQRT seeds: 2^K
    parameter int KLOG  = 11,                   // LOG2 / EXP2: 2^KLOG intervals
    parameter     RCP_MEM = "", RSQRT_MEM = "", LOG2_MEM = "", EXP2_MEM = ""
)(
    input  wire clk,
    input  wire [3*KLOG-1+2*K-1:0]     a0, a1,
    output wire [4*24+2*(MAN_W+2)-1:0] q0, q1
);
    localparam int SW = MAN_W + 2, LFW = 24, H = 1 << (KLOG-1);
    (* rom_style = "block" *) reg [SW-1:0]  rcp_seed   [0:(1<<K)-1];
    (* rom_style = "block" *) reg [SW-1:0]  rsqrt_seed [0:(1<<K)-1];
    (* rom_style = "block" *) reg [LFW-1:0] log2_e [0:H-1];
    (* rom_style = "block" *) reg [LFW-1:0] log2_o [0:H-1];
    (* rom_style = "block" *) reg [LFW-1:0] exp2_e [0:H-1];
    (* rom_style = "block" *) reg [LFW-1:0] exp2_o [0:H-1];
    reg [LFW-1:0] log2_f [0:(1<<KLOG)];                             // the files' tables, whole (load time only)
    reg [LFW-1:0] exp2_f [0:(1<<KLOG)];
    initial begin
        if (RCP_MEM != "")   $readmemh(RCP_MEM, rcp_seed);
        if (RSQRT_MEM != "") $readmemh(RSQRT_MEM, rsqrt_seed);
        if (LOG2_MEM != "")  $readmemh(LOG2_MEM, log2_f);
        if (EXP2_MEM != "")  $readmemh(EXP2_MEM, exp2_f);
        for (int i = 0; i < H; i++) begin
            log2_e[i] = log2_f[2*i]; log2_o[i] = log2_f[2*i+1];
            exp2_e[i] = exp2_f[2*i]; exp2_o[i] = exp2_f[2*i+1];
        end
        // synthesis translate_off
        if (log2_f[1<<KLOG] !== log2_f[0] || exp2_f[1<<KLOG] !== exp2_f[0])
            $fatal(1, "sfu_tab2: the entry behind the last index does not wrap to entry 0");
        // synthesis translate_on
    end
    // index i: entries i and i + 1 = odd [i >> 1] and even [(i >> 1) + i[0]]
    function automatic [KLOG-2:0] even_a(input [KLOG-1:0] i); even_a = i[KLOG-1:1] + (KLOG-1)'(i[0]); endfunction

    wire [K-1:0]    rc0 = a0[0 +: K], rc1 = a1[0 +: K], rs0 = a0[K +: K], rs1 = a1[K +: K];
    wire [KLOG-1:0] lg0 = a0[2*K +: KLOG], lg1 = a1[2*K +: KLOG], ex0 = a0[2*K+KLOG +: KLOG], ex1 = a1[2*K+KLOG +: KLOG];
    wire [KLOG-2:0] xe0 = a0[2*K+2*KLOG +: KLOG-1], xe1 = a1[2*K+2*KLOG +: KLOG-1];
    reg  [SW-1:0]   rcp0, rcp1, rsq0, rsq1;
    reg  [LFW-1:0]  le0, le1, lo0, lo1, ee0, ee1, eo0, eo1;
    reg             lodd0, lodd1, eodd0, eodd1;                     // the index was odd
    always @(posedge clk) begin
        rcp0 <= rcp_seed[rc0];         rcp1 <= rcp_seed[rc1];
        rsq0 <= rsqrt_seed[rs0];       rsq1 <= rsqrt_seed[rs1];
        le0  <= log2_e[even_a(lg0)];   le1  <= log2_e[even_a(lg1)];
        lo0  <= log2_o[lg0[KLOG-1:1]]; lo1  <= log2_o[lg1[KLOG-1:1]];
        ee0  <= exp2_e[xe0];           ee1  <= exp2_e[xe1];
        eo0  <= exp2_o[ex0[KLOG-1:1]]; eo1  <= exp2_o[ex1[KLOG-1:1]];
        lodd0 <= lg0[0]; lodd1 <= lg1[0]; eodd0 <= ex0[0]; eodd1 <= ex1[0];
    end
    assign q0 = {eodd0 ? ee0 : eo0, eodd0 ? eo0 : ee0, lodd0 ? le0 : lo0, lodd0 ? lo0 : le0, rsq0, rcp0};
    assign q1 = {eodd1 ? ee1 : eo1, eodd1 ? eo1 : ee1, lodd1 ? le1 : lo1, lodd1 ? lo1 : le1, rsq1, rcp1};
    // synthesis translate_off
    always @(posedge clk)
        if ((^ex0 !== 1'bx && xe0 !== even_a(ex0)) || (^ex1 !== 1'bx && xe1 !== even_a(ex1)))
            $fatal(1, "sfu_tab2: EXP2's even address is not (index + 1) >> 1 (%h %h, %h %h)", ex0, xe0, ex1, xe1);
    // synthesis translate_on
endmodule
`default_nettype wire
