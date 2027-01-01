// fs_xdec — the fragment core's X -> X2 pre-decode: the micro-op in X (its instruction word and fields) as the control
// registers of X2. The frame has one copy (for its delay lines, queues and TEX control) and every lane module has its
// own (for its lanes), so each copy drives only loads beside it; what a copy's owner does not read is trimmed.
//   The lanes' masks (x2_am / x2_sm) and the uniform read stay with the owner: they are as wide as its lanes.
`default_nettype none
module fs_xdec #(
    parameter int EXP_W = 7,
    parameter int MAN_W = 16,
    parameter int NWARP = 4,
    parameter bit XSFU = 1'b1,
    parameter bit XCLAMP = 1'b0,
    parameter int WR_LATE = 1
)(
    input  wire clk, rst,
    // the micro-op in X
    input  wire                         x_valid,
    input  wire [((NWARP > 1) ? $clog2(NWARP) : 1)-1:0] x_w,
    input  wire [63:0]                  x_ins,
    input  wire [1:0]                   x_rc, x_wc,
    input  wire [2:0]                   x_mk,
    input  wire                         x_two,                    // a two-component micro-op (STO2's STO, TEX2's TEX)
    input  wire [1:0]                   x_c2,                     // ... a TEX's second coordinate
    input  wire                         x_first, x_last,
    input  wire                         x_late,                   // WR_LATE: the one-cycle micro-op took the late write cycle
    // LDV_MODE 1: a waiting second step starts next cycle and reads lambda2 of its warp
    input  wire                         fire_n,
    input  wire [((NWARP > 1) ? $clog2(NWARP) : 1)-1:0] fire_w,
    // X2
    output reg                          x2_valid,
    output reg  [((NWARP > 1) ? $clog2(NWARP) : 1)-1:0] x2_w,
    output reg  [1:0]                   x2_wc,
    output reg  [4:0]                   x2_rd,
    output reg  [2:0]                   x2_mk,
    output reg                          x2_ll,                    // an LDV's lambda1 step is its instruction's last
    output reg                          x2_madd, x2_cmp, x2_setp, x2_one, x2_sto, x2_stoz, x2_int, x2_sel, x2_ldp, x2_ldv, x2_movi,
    output reg                          x2_sub, x2_ddx, x2_ddy,
    output reg                          x2_qr, x2_sfu, x2_sc, x2_cvt, x2_imul, x2_idiv,
    output reg                          x2_late,
    output reg                          x2_sfum, x2_sqrt,         // XSFU: the unit's result times an operand / times its own argument
    output reg  [1:0]                   x2_cmpop, x2_m0, x2_m1, x2_m2, x2_sc_c, x2_madm, x2_sfuop, x2_divmode,
    output reg  [1:0]                   x2_tgt,                   // 0 register, 1 acc1 entry 0, 2 acc2, 3 a lambda1 step
    output reg  [2:0]                   x2_intop, x2_cvtop,
    output reg                          x2_cos,
    output reg  [EXP_W+MAN_W:0]         x2_imm,
    output reg  [2:0]                   x2_cc,
    output reg                          x2_tex, x2_tfirst, x2_tlast,
    output reg  [1:0]                   x2_tc, x2_tc2, x2_mode,
    output reg  [3:0]                   x2_samp,
    output reg  [((NWARP > 1) ? $clog2(NWARP) : 1)+1:0] x2_va,     // built-in row {warp, row}
    output reg                          x2_vh,                    // ... its component half
    output reg  [1:0]                   x2_vk                     // ... kind: 0 memory 1 zero 2 one 3 front
);
    localparam int W = 1 + EXP_W + MAN_W;
    localparam NOP=0,MOV=1,MOVI=2,ADD=3,SUB=4,MUL=5,MAD=6,MIN=7,MAX=8,DP3=9,DP4=10,RCP=11,RSQRT=12,LOG2=13,EXP2=14,
               SETP=15,LDP=16,LDV=17,STV=18,STO=19,BRA=20,STOZ=21,LOOP=22,ENDL=23,IFOP=24,ELSEOP=25,ENDIFOP=26,
               BREAKOP=27,CONTOP=28,DISCARD=29,FTOI=30,ITOF=31,DDX=32,DDY=33,TEX=34,SET=35,IADD=36,ISUB=37,ISLT=38,
               ISGE=39,SIN=40,COS=41,TRUNC=42,FLR=43,CEIL=44,RNDE=45,SEL=46,IMUL=47,IDIV=48,ISEQ=49,ISNE=50,IOP=51,
               IMOD=52,UDIV=53,UMOD=54,FTOU=55,UTOF=56,SQRT=58,RCPM=59,RSQM=60,CLAMP=61,ENDOP=63;
    localparam [2:0] MK_N = 0, MK_P1 = 1, MK_P2 = 2, MK_A1 = 3, MK_A2 = 4, MK_F = 5, MK_L0 = 6, MK_L1 = 7;
    function automatic [6:0] f_op (input [63:0] w); f_op  = w[63:57]; endfunction
    function automatic [4:0] f_rd (input [63:0] w); f_rd  = w[52:48]; endfunction
    function automatic [7:0] f_swz(input [63:0] w, input [1:0] k);
        case (k) 2'd0: f_swz = w[42:35]; 2'd1: f_swz = w[27:20]; default: f_swz = w[12:5]; endcase
    endfunction
    function automatic [1:0] f_mod(input [63:0] w, input [1:0] k);
        case (k) 2'd0: f_mod = w[34:33]; 2'd1: f_mod = w[19:18]; default: f_mod = w[4:3]; endcase
    endfunction
    function automatic [1:0] swz_c(input [7:0] swz, input [1:0] c); swz_c = swz[2*c +: 2]; endfunction
    function automatic is_madd(input [6:0] op); is_madd = (op==ADD)||(op==SUB)||(op==MUL)||(op==MAD)||(op==DDX)||(op==DDY); endfunction
    function automatic is_cmp (input [6:0] op); is_cmp  = (op==MIN)||(op==MAX)||(op==SET)||(XCLAMP && (op==CLAMP)); endfunction
    function automatic is_xsf (input [6:0] op); is_xsf  = XSFU && ((op==SQRT)||(op==RCPM)||(op==RSQM)); endfunction
    function automatic is_int (input [6:0] op); is_int  = (op==IADD)||(op==ISUB)||(op==ISLT)||(op==ISGE)||(op==ISEQ)||(op==ISNE); endfunction
    function automatic is_one (input [6:0] op, input [63:0] w);  // the 1-cycle path (LDV: built-ins only)
        is_one = (op==MOV)||(op==MOVI)||(op==LDP)||((op==LDV) && w[3])||(op==SEL)||is_int(op);
    endfunction
    function automatic is_sfu (input [6:0] op); is_sfu  = (op==RCP)||(op==RSQRT)||(op==LOG2)||(op==EXP2)||is_xsf(op); endfunction
    function automatic is_sc  (input [6:0] op); is_sc   = (op==SIN)||(op==COS); endfunction
    function automatic is_cvt (input [6:0] op); is_cvt  = (op==FTOI)||(op==ITOF)||(op==FTOU)||(op==UTOF)||(op==TRUNC)||(op==FLR)||(op==CEIL)||(op==RNDE); endfunction
    function automatic is_idiv(input [6:0] op); is_idiv = (op==IDIV)||(op==IMOD)||(op==UDIV)||(op==UMOD); endfunction

    wire [6:0] x_op = f_op(x_ins);
    wire       x_ldvi = (x_op == LDV) & ~x_ins[3];
    // copy 2 reads rs2 (MAD, SEL) — or rs1 for ADD / SUB, whose addend then arrives on the c operand without a mux
    wire       x_addsub = (x_op == ADD) || (x_op == SUB);
    wire [1:0] x_k2 = x_addsub ? 2'd1 : 2'd2;
    always @(posedge clk) begin
        x2_valid <= x_valid & ~rst;
        x2_w <= x_w; x2_wc <= x_wc; x2_mk <= x_mk; x2_rd <= f_rd(x_ins);
        x2_late <= (WR_LATE != 0) & x_late;
        x2_madd <= is_madd(x_op) | (x_op == DP3) | (x_op == DP4) | x_ldvi;
        // the target: 0 register, 1 acc1 entry 0, 2 acc2, 3 a lambda1 step: acc1 entry = its component; x2_ll = it is the LDV's last
        x2_tgt <= (x_mk == MK_P1 || x_mk == MK_A1) ? 2'd1 : (x_mk == MK_P2 || x_mk == MK_A2) ? 2'd2 : (x_mk == MK_L0) ? 2'd3 : 2'd0;
        x2_ll <= (x_wc == (x_ins[56] ? 2'd3 : x_ins[55] ? 2'd2 : x_ins[54] ? 2'd1 : 2'd0));
        x2_cmp <= is_cmp(x_op); x2_setp <= (x_op == SETP); x2_one <= is_one(x_op, x_ins);
        x2_sto <= (x_op == STO); x2_stoz <= (x_op == STOZ);
        x2_int <= is_int(x_op); x2_sel <= (x_op == SEL); x2_ldp <= (x_op == LDP); x2_ldv <= (x_op == LDV) & x_ins[3];
        x2_movi <= (x_op == MOVI); x2_ddx <= (x_op == DDX); x2_ddy <= (x_op == DDY);
        x2_sub <= (x_op == SUB) || (x_op == DDX) || (x_op == DDY);
        x2_madm <= (x_op == ADD || x_op == SUB || x_op == DDX || x_op == DDY) ? 2'd1 : (x_op == MUL) ? 2'd3 : 2'd0;
        x2_cmpop <= (x_op == MIN) ? 2'd0 : (x_op == MAX) ? 2'd1 : (XCLAMP && x_op == CLAMP) ? 2'd3 : 2'd2;
        x2_cc <= x_ins[15:13];                                      // SET / SETP cc [16:13]: 2 SLT 3 SGE 4 SEQ 5 SNE
        x2_intop <= (x_op==IADD) ? 3'd0 : (x_op==ISUB) ? 3'd1 : (x_op==ISLT) ? 3'd2 : (x_op==ISGE) ? 3'd3 : (x_op==ISEQ) ? 3'd4 : 3'd5;
        x2_m0 <= f_mod(x_ins, 2'd0); x2_m1 <= f_mod(x_ins, x_two ? 2'd0 : 2'd1); x2_m2 <= f_mod(x_ins, x_k2);
        x2_imm <= x_ins[4 +: W];
        // the params component: LDP the swizzled one
        x2_sc_c <= swz_c(f_swz(x_ins, 2'd0), x_rc);
        // the built-in read: LDV 8 -> row sc[1], half sc[0]; LDV 9 -> front / 0; LDV 10 -> row 2 (mu1, mu2), 0, 1.0;
        // LDV 11..15 -> 0; lambda1 / lambda2 (MK_L0 / MK_L1) -> row 3, half mk[0]
        begin : VSEL
            reg [1:0] sc; sc = swz_c(f_swz(x_ins, 2'd0), x_rc);
            x2_vk <= 2'd0; x2_vh <= sc[0]; x2_va <= {x_w, 1'b0, sc[1]};
            if (x_ldvi) begin x2_va <= {x_w, 2'd3}; x2_vh <= x_mk[0]; end
            else if (x_ins[2:0] == 3'd1) x2_vk <= (sc == 2'd0) ? 2'd3 : 2'd1;
            else if (x_ins[2:0] == 3'd2) begin x2_va <= {x_w, 2'd2}; if (sc[1]) x2_vk <= sc[0] ? 2'd2 : 2'd1; end
            else if (x_ins[2:0] != 3'd0) x2_vk <= 2'd1;
            // LDV_MODE 1: a second step starting next cycle reads lambda2 of its warp (the micro-op in X is no LDV then)
            if (fire_n) begin x2_va <= {fire_w, 2'd3}; x2_vh <= 1'b1; x2_vk <= 2'd0; end
        end
        // quarter-rate classes, IMUL, divider
        x2_sfu <= is_sfu(x_op); x2_sc <= is_sc(x_op); x2_cvt <= is_cvt(x_op);
        x2_qr <= is_sfu(x_op) | is_sc(x_op) | is_cvt(x_op) | (x_op == IMUL) | is_idiv(x_op);
        x2_imul <= (x_op == IMUL); x2_idiv <= is_idiv(x_op);
        x2_sfuop <= (x_op == RCP || x_op == RCPM) ? 2'd0 : (x_op == RSQRT || x_op == SQRT || x_op == RSQM) ? 2'd1 : (x_op == LOG2) ? 2'd2 : 2'd3;
        x2_sfum <= is_xsf(x_op); x2_sqrt <= XSFU && (x_op == SQRT);
        x2_cos <= (x_op == COS);
        x2_cvtop <= (x_op == ITOF) ? 3'd1 : (x_op == FTOU) ? 3'd2 : (x_op == UTOF) ? 3'd3 :
                    (x_op >= TRUNC && x_op <= RNDE) ? 3'(3'd4 + 3'(x_op - TRUNC)) : 3'd0;   // 4..7 = float_round modes
        x2_divmode <= (x_op == IMOD) ? 2'd1 : (x_op == UDIV) ? 2'd2 : (x_op == UMOD) ? 2'd3 : 2'd0;
        x2_tex <= (x_op == TEX); x2_tc <= x_rc; x2_tc2 <= x_two ? x_c2 : x_rc; x2_samp <= x_ins[3:0]; x2_mode <= x_ins[5:4];
        x2_tfirst <= x_first; x2_tlast <= x_last;
    end
endmodule
`default_nettype wire
