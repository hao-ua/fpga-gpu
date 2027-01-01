// vs_xdec — the vertex core's X -> X2 pre-decode: the micro-op in X (its instruction word and fields) as the control
// registers of X2. The frame has one copy (for its delay lines and queues) and every lane module has its own (for its
// lanes), so each copy drives only loads beside it; what a copy's owner does not read is trimmed.
//   The lanes' mask (x2_am) and the uniform read stay with the owner.
`default_nettype none
module vs_xdec #(
    parameter int EXP_W = 7,
    parameter int MAN_W = 16,
    parameter int NWARP = 4,
    parameter int NPARAM = 256
)(
    input  wire clk, rst,
    // the micro-op in X
    input  wire                         x_valid,
    input  wire [((NWARP > 1) ? $clog2(NWARP) : 1)-1:0] x_w,
    input  wire [63:0]                  x_ins,
    input  wire [1:0]                   x_rc, x_wc,
    input  wire [2:0]                   x_mk,
    // X2
    output reg                          x2_valid,
    output reg  [((NWARP > 1) ? $clog2(NWARP) : 1)-1:0] x2_w,
    output reg  [1:0]                   x2_wc,
    output reg  [4:0]                   x2_rd,
    output reg  [2:0]                   x2_mk,
    output reg                          x2_madd, x2_cmp, x2_setp, x2_one, x2_sto, x2_int, x2_sel, x2_ldp, x2_ldv, x2_movi, x2_sub, x2_ldpx,
    output reg  [$clog2(NPARAM)-1:0]    x2_pidx,                  // LDPX: the immediate part of the slot
    output reg                          x2_qr, x2_sfu, x2_sc, x2_cvt, x2_imul, x2_idiv,
    output reg  [1:0]                   x2_cmpop, x2_m0, x2_m1, x2_m2, x2_sc_c, x2_madm, x2_sfuop, x2_divmode,
    output reg  [1:0]                   x2_tgt,                   // 0 register, 1 acc1, 2 acc2
    output reg  [2:0]                   x2_intop, x2_cvtop,
    output reg                          x2_cos,
    output reg  [EXP_W+MAN_W:0]         x2_imm,
    output reg  [2:0]                   x2_cc,
    output reg  [4:0]                   x2_slot                   // the output store's slot
);
    localparam int W = 1 + EXP_W + MAN_W, PAW = $clog2(NPARAM);
    localparam NOP=0,MOV=1,MOVI=2,ADD=3,SUB=4,MUL=5,MAD=6,MIN=7,MAX=8,DP3=9,DP4=10,RCP=11,RSQRT=12,LOG2=13,EXP2=14,
               SETP=15,LDP=16,LDV=17,STV=18,STO=19,BRA=20,STOZ=21,LOOP=22,ENDL=23,IFOP=24,ELSEOP=25,ENDIFOP=26,
               BREAKOP=27,CONTOP=28,DISCARD=29,FTOI=30,ITOF=31,DDX=32,DDY=33,TEX=34,SET=35,IADD=36,ISUB=37,ISLT=38,
               ISGE=39,SIN=40,COS=41,TRUNC=42,FLR=43,CEIL=44,RNDE=45,SEL=46,IMUL=47,IDIV=48,ISEQ=49,ISNE=50,IOP=51,
               IMOD=52,UDIV=53,UMOD=54,FTOU=55,UTOF=56,LDPX=57,ENDOP=63;
    localparam [2:0] MK_N = 0, MK_P1 = 1, MK_P2 = 2, MK_A1 = 3, MK_A2 = 4, MK_F = 5;
    function automatic [6:0] f_op (input [63:0] w); f_op  = w[63:57]; endfunction
    function automatic [4:0] f_rd (input [63:0] w); f_rd  = w[52:48]; endfunction
    function automatic [7:0] f_swz(input [63:0] w, input [1:0] k);
        case (k) 2'd0: f_swz = w[42:35]; 2'd1: f_swz = w[27:20]; default: f_swz = w[12:5]; endcase
    endfunction
    function automatic [1:0] f_mod(input [63:0] w, input [1:0] k);
        case (k) 2'd0: f_mod = w[34:33]; 2'd1: f_mod = w[19:18]; default: f_mod = w[4:3]; endcase
    endfunction
    function automatic [1:0] swz_c(input [7:0] swz, input [1:0] c); swz_c = swz[2*c +: 2]; endfunction
    function automatic is_madd(input [6:0] op); is_madd = (op==ADD)||(op==SUB)||(op==MUL)||(op==MAD); endfunction
    function automatic is_cmp (input [6:0] op); is_cmp  = (op==MIN)||(op==MAX)||(op==SET); endfunction
    function automatic is_int (input [6:0] op); is_int  = (op==IADD)||(op==ISUB)||(op==ISLT)||(op==ISGE)||(op==ISEQ)||(op==ISNE); endfunction
    function automatic is_one (input [6:0] op); is_one  = (op==MOV)||(op==MOVI)||(op==LDP)||(op==LDV)||(op==SEL)||is_int(op); endfunction
    function automatic is_out (input [6:0] op); is_out  = (op==STV)||(op==STO); endfunction
    function automatic is_sfu (input [6:0] op); is_sfu  = (op==RCP)||(op==RSQRT)||(op==LOG2)||(op==EXP2); endfunction
    function automatic is_sc  (input [6:0] op); is_sc   = (op==SIN)||(op==COS); endfunction
    function automatic is_cvt (input [6:0] op); is_cvt  = (op==FTOI)||(op==ITOF)||(op==FTOU)||(op==UTOF)||(op==TRUNC)||(op==FLR)||(op==CEIL)||(op==RNDE); endfunction
    function automatic is_idiv(input [6:0] op); is_idiv = (op==IDIV)||(op==IMOD)||(op==UDIV)||(op==UMOD); endfunction

    wire [6:0] x_op = f_op(x_ins);
    // copy 2 reads rs2 (MAD, SEL) — or rs1 for ADD / SUB, whose addend then arrives on the c operand without a mux
    wire [1:0] x_k2 = ((x_op == ADD) || (x_op == SUB)) ? 2'd1 : 2'd2;
    always @(posedge clk) begin
        x2_valid <= x_valid & ~rst;
        x2_w <= x_w; x2_wc <= x_wc; x2_mk <= x_mk; x2_rd <= f_rd(x_ins);
        x2_madd <= is_madd(x_op) | (x_op == DP3) | (x_op == DP4);
        x2_tgt <= (x_mk == MK_P1 || x_mk == MK_A1) ? 2'd1 : (x_mk == MK_P2 || x_mk == MK_A2) ? 2'd2 : 2'd0;
        x2_cmp <= is_cmp(x_op); x2_setp <= (x_op == SETP); x2_one <= is_one(x_op);
        x2_sto <= is_out(x_op);
        x2_slot <= (x_op == STV) ? {1'b0, x_ins[3:0]} : {4'b1000, x_ins[0]};   // STV i -> slot i; STO 0 / 1 -> 16 / 17
        x2_int <= is_int(x_op); x2_sel <= (x_op == SEL); x2_ldp <= (x_op == LDP); x2_ldv <= (x_op == LDV);
        x2_movi <= (x_op == MOVI); x2_ldpx <= (x_op == LDPX); x2_pidx <= x_ins[PAW-1:0];
        x2_sub <= (x_op == SUB);
        x2_madm <= (x_op == ADD || x_op == SUB) ? 2'd1 : (x_op == MUL) ? 2'd3 : 2'd0;
        x2_cmpop <= (x_op == MIN) ? 2'd0 : (x_op == MAX) ? 2'd1 : 2'd2;
        x2_cc <= x_ins[15:13];                                      // SET / SETP cc [16:13]: 2 SLT 3 SGE 4 SEQ 5 SNE
        x2_intop <= (x_op==IADD) ? 3'd0 : (x_op==ISUB) ? 3'd1 : (x_op==ISLT) ? 3'd2 : (x_op==ISGE) ? 3'd3 : (x_op==ISEQ) ? 3'd4 : 3'd5;
        x2_m0 <= f_mod(x_ins, 2'd0); x2_m1 <= f_mod(x_ins, 2'd1); x2_m2 <= f_mod(x_ins, x_k2);
        x2_imm <= x_ins[4 +: W];
        // the params / attribute component: LDP / LDV read the swizzled one
        x2_sc_c <= swz_c(f_swz(x_ins, 2'd0), x_rc);
        // quarter-rate classes, IMUL, divider
        x2_sfu <= is_sfu(x_op); x2_sc <= is_sc(x_op); x2_cvt <= is_cvt(x_op);
        x2_qr <= is_sfu(x_op) | is_sc(x_op) | is_cvt(x_op) | (x_op == IMUL) | is_idiv(x_op);
        x2_imul <= (x_op == IMUL); x2_idiv <= is_idiv(x_op);
        x2_sfuop <= (x_op == RCP) ? 2'd0 : (x_op == RSQRT) ? 2'd1 : (x_op == LOG2) ? 2'd2 : 2'd3;
        x2_cos <= (x_op == COS);
        x2_cvtop <= (x_op == ITOF) ? 3'd1 : (x_op == FTOU) ? 3'd2 : (x_op == UTOF) ? 3'd3 :
                    (x_op >= TRUNC && x_op <= RNDE) ? 3'(3'd4 + 3'(x_op - TRUNC)) : 3'd0;   // 4..7 = float_round modes
        x2_divmode <= (x_op == IMOD) ? 2'd1 : (x_op == UDIV) ? 2'd2 : (x_op == UMOD) ? 2'd3 : 2'd0;
    end
endmodule
`default_nettype wire
