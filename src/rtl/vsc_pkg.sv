// vsc_pkg — what the parts of the vertex core's frame (shader_core_vs2) share and no module parameter changes: the
// opcodes, the instruction word's fields, the multiply-add micro-op kinds, the instruction classes' bit numbers, the
// width of a micro-op's fields, and two helpers for the frame's parameter arithmetic.
// (vs_lane4 and vs_xdec keep their own copies of the opcodes and field functions.)
package vsc_pkg;
    // opcodes; op 21 (BRP / STOZ), TEX, DDX, DDY and DISCARD are not instructions of this core
    localparam NOP=0,MOV=1,MOVI=2,ADD=3,SUB=4,MUL=5,MAD=6,MIN=7,MAX=8,DP3=9,DP4=10,RCP=11,RSQRT=12,LOG2=13,EXP2=14,
               SETP=15,LDP=16,LDV=17,STV=18,STO=19,BRA=20,OP21=21,LOOP=22,ENDL=23,IFOP=24,ELSEOP=25,ENDIFOP=26,
               BREAKOP=27,CONTOP=28,DISCARD=29,FTOI=30,ITOF=31,DDX=32,DDY=33,TEX=34,SET=35,IADD=36,ISUB=37,ISLT=38,
               ISGE=39,SIN=40,COS=41,TRUNC=42,FLR=43,CEIL=44,RNDE=45,SEL=46,IMUL=47,IDIV=48,ISEQ=49,ISNE=50,IOP=51,
               IMOD=52,UDIV=53,UMOD=54,FTOU=55,UTOF=56,LDPX=57,ENDOP=63;
    // madd micro-op kinds (the chain steps route the madd's operands and target)
    localparam [2:0] MK_N = 0, MK_P1 = 1, MK_P2 = 2, MK_A1 = 3, MK_A2 = 4, MK_F = 5;
    // ================================================================ instruction word fields, classes, helpers
    function automatic [6:0] f_op (input [63:0] w); f_op  = w[63:57]; endfunction
    function automatic [3:0] f_wm (input [63:0] w); f_wm  = w[56:53]; endfunction
    function automatic [4:0] f_rd (input [63:0] w); f_rd  = w[52:48]; endfunction
    function automatic [4:0] f_rs (input [63:0] w, input [1:0] k);
        case (k) 2'd0: f_rs = w[47:43]; 2'd1: f_rs = w[32:28]; default: f_rs = w[17:13]; endcase
    endfunction
    function automatic [7:0] f_swz(input [63:0] w, input [1:0] k);
        case (k) 2'd0: f_swz = w[42:35]; 2'd1: f_swz = w[27:20]; default: f_swz = w[12:5]; endcase
    endfunction
    function automatic [1:0] f_mod(input [63:0] w, input [1:0] k);
        case (k) 2'd0: f_mod = w[34:33]; 2'd1: f_mod = w[19:18]; default: f_mod = w[4:3]; endcase
    endfunction
    function automatic [1:0] swz_c(input [7:0] swz, input [1:0] c); swz_c = swz[2*c +: 2]; endfunction
    // the cur-th set bit of wm (cur counts the micro-ops already issued)
    function automatic [1:0] comp_of(input [3:0] wm, input [1:0] cur);
        reg [2:0] n; n = 0; comp_of = 2'd0;
        for (int c = 0; c < 4; c++) if (wm[c]) begin if (n == 3'(cur)) comp_of = 2'(c); n = n + 1; end
    endfunction
    function automatic [2:0] popc(input [3:0] wm); popc = 3'(wm[0]) + 3'(wm[1]) + 3'(wm[2]) + 3'(wm[3]); endfunction
    function automatic is_madd(input [6:0] op); is_madd = (op==ADD)||(op==SUB)||(op==MUL)||(op==MAD); endfunction
    function automatic is_cmp (input [6:0] op); is_cmp  = (op==MIN)||(op==MAX)||(op==SET); endfunction
    function automatic is_int (input [6:0] op); is_int  = (op==IADD)||(op==ISUB)||(op==ISLT)||(op==ISGE)||(op==ISEQ)||(op==ISNE); endfunction
    function automatic is_one (input [6:0] op);                  // the 1-cycle path (LDV: every attribute)
        is_one = (op==MOV)||(op==MOVI)||(op==LDP)||(op==LDV)||(op==SEL)||is_int(op);
    endfunction
    function automatic is_sfu (input [6:0] op); is_sfu  = (op==RCP)||(op==RSQRT)||(op==LOG2)||(op==EXP2); endfunction
    function automatic is_sc  (input [6:0] op); is_sc   = (op==SIN)||(op==COS); endfunction
    function automatic is_cvt (input [6:0] op); is_cvt  = (op==FTOI)||(op==ITOF)||(op==FTOU)||(op==UTOF)||(op==TRUNC)||(op==FLR)||(op==CEIL)||(op==RNDE); endfunction
    function automatic is_idiv(input [6:0] op); is_idiv = (op==IDIV)||(op==IMOD)||(op==UDIV)||(op==UMOD); endfunction
    function automatic is_ctl (input [6:0] op);
        is_ctl = (op==IFOP)||(op==ELSEOP)||(op==ENDIFOP)||(op==LOOP)||(op==ENDL)||(op==BREAKOP)||(op==CONTOP)||(op==BRA);
    endfunction
    function automatic is_fso (input [6:0] op);                  // fragment-only / foreign opcodes: NOPs here
        is_fso = (op==OP21)||(op==TEX)||(op==DDX)||(op==DDY)||(op==DISCARD);
    endfunction
    function automatic is_out (input [6:0] op); is_out = (op==STO)||(op==STV); endfunction
    // instruction classes, decoded once when a word enters a prefetch queue (the S stage reads registered bits)
    localparam int CLS_W = 29;
    localparam int C_MADD = 0, C_CMP = 1, C_ONE = 2, C_WR = 3, C_STO = 4, C_END = 5, C_N0 = 6, C_N1 = 7, C_N3 = 8,
                   C_SFU = 9, C_SC = 10, C_CVT = 11, C_BAD = 12, C_IMUL = 13, C_IDIV = 14, C_QR = 15,
                   C_DP = 16, C_DP4 = 17, C_SETP = 18, C_CTL = 19, C_LDPX = 20,
                   // the control ops one bit each (registered head bits like the rest: the 7-bit opcode read out of the
                   // queue's LUTRAM would sit on the S stage's ready path)
                   C_IF = 21, C_ELSE = 22, C_ENDIF = 23, C_LOOP = 24, C_ENDL = 25, C_BRK = 26, C_CONT = 27, C_BRA = 28;
    // the fields of micro-op ui of an instruction, computed one cycle ahead and registered per warp (S starts its
    // hazard lookups from registers): {first, last, dpfin, mk[2:0], rc[1:0], wc[1:0], s0a, s1a, s2a, rda (7 bits each)}
    localparam int UW = 38;
    function automatic int imax(input int a, input int b); imax = (a > b) ? a : b; endfunction
    // a kind's unit count n fits nq lane modules
    function automatic bit unit_ok(input int n, input int nq); unit_ok = (n == 1 || n == 2 || n == 4 || n == 8) && (n <= nq) && (nq % n == 0); endfunction
endpackage
