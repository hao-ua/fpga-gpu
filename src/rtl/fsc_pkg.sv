// fsc_pkg — what the parts of the fragment core's frame (shader_core_fs2) share and no module parameter changes: the
// opcodes, the instruction word's fields, the multiply-add micro-op kinds, the instruction classes' bit numbers, the
// sizes that follow from the instruction format, and two helpers for the frame's parameter arithmetic.
// (fs_lane4 and fs_xdec keep their own copies of the opcodes and field functions.)
package fsc_pkg;
    // opcodes
    localparam NOP=0,MOV=1,MOVI=2,ADD=3,SUB=4,MUL=5,MAD=6,MIN=7,MAX=8,DP3=9,DP4=10,RCP=11,RSQRT=12,LOG2=13,EXP2=14,
               SETP=15,LDP=16,LDV=17,STV=18,STO=19,BRA=20,STOZ=21,LOOP=22,ENDL=23,IFOP=24,ELSEOP=25,ENDIFOP=26,
               BREAKOP=27,CONTOP=28,DISCARD=29,FTOI=30,ITOF=31,DDX=32,DDY=33,TEX=34,SET=35,IADD=36,ISUB=37,ISLT=38,
               ISGE=39,SIN=40,COS=41,TRUNC=42,FLR=43,CEIL=44,RNDE=45,SEL=46,IMUL=47,IDIV=48,ISEQ=49,ISNE=50,IOP=51,
               IMOD=52,UDIV=53,UMOD=54,FTOU=55,UTOF=56,SQRT=58,RCPM=59,RSQM=60,CLAMP=61,ENDOP=63;
    // madd micro-op kinds (the chain steps route the madd's operands and target)
    localparam [2:0] MK_N = 0, MK_P1 = 1, MK_P2 = 2, MK_A1 = 3, MK_A2 = 4, MK_F = 5, MK_L0 = 6, MK_L1 = 7;
    // ================================================================ instruction word fields, classes, helpers
    function automatic [6:0] f_op (input [63:0] w); f_op  = w[63:57]; endfunction
    function automatic [3:0] f_wm (input [63:0] w); f_wm  = w[56:53]; endfunction
    function automatic [3:0] f_cm (input [63:0] w); f_cm  = w[9:6]; endfunction      // TEX: the coordinate set (0 = all four)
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
    function automatic is_madd(input [6:0] op); is_madd = (op==ADD)||(op==SUB)||(op==MUL)||(op==MAD)||(op==DDX)||(op==DDY); endfunction
    function automatic is_int (input [6:0] op); is_int  = (op==IADD)||(op==ISUB)||(op==ISLT)||(op==ISGE)||(op==ISEQ)||(op==ISNE); endfunction
    function automatic is_one (input [6:0] op, input [63:0] w);  // the 1-cycle path (LDV: built-ins only)
        is_one = (op==MOV)||(op==MOVI)||(op==LDP)||((op==LDV) && w[3])||(op==SEL)||is_int(op);
    endfunction
    function automatic is_sc  (input [6:0] op); is_sc   = (op==SIN)||(op==COS); endfunction
    function automatic is_cvt (input [6:0] op); is_cvt  = (op==FTOI)||(op==ITOF)||(op==FTOU)||(op==UTOF)||(op==TRUNC)||(op==FLR)||(op==CEIL)||(op==RNDE); endfunction
    function automatic is_idiv(input [6:0] op); is_idiv = (op==IDIV)||(op==IMOD)||(op==UDIV)||(op==UMOD); endfunction
    function automatic is_ctl (input [6:0] op);
        is_ctl = (op==IFOP)||(op==ELSEOP)||(op==ENDIFOP)||(op==LOOP)||(op==ENDL)||(op==BREAKOP)||(op==CONTOP)||(op==BRA)||(op==DISCARD);
    endfunction
    // instruction classes, decoded once when a word enters a prefetch queue (the S stage reads registered bits)
    localparam int CLS_W = 32;
    localparam int C_MADD = 0, C_CMP = 1, C_ONE = 2, C_WR = 3, C_STO = 4, C_END = 5, C_N0 = 6, C_N1 = 7, C_N3 = 8, C_TEX = 9,
                   C_SFU = 10, C_SC = 11, C_CVT = 12, C_BAD = 13, C_IMUL = 14, C_IDIV = 15, C_QR = 16,
                   C_DP = 17, C_DP4 = 18, C_LDVI = 19, C_SETP = 20, C_STOZ = 21, C_CTL = 22,
                   // the control ops one bit each (registered head bits like the rest: decoding them in the S stage
                   // from the 7-bit opcode read out of the queue's LUTRAM would sit on the ready path)
                   C_IF = 23, C_ELSE = 24, C_ENDIF = 25, C_LOOP = 26, C_ENDL = 27, C_BRK = 28, C_CONT = 29, C_BRA = 30,
                   C_DISC = 31;
    // the three components other than c, ascending: {o2, o1, o0}
    function automatic [5:0] rd_others(input [1:0] c);
        case (c) 2'd0: rd_others = {2'd3, 2'd2, 2'd1}; 2'd1: rd_others = {2'd3, 2'd2, 2'd0};
                 2'd2: rd_others = {2'd3, 2'd1, 2'd0}; default: rd_others = {2'd2, 2'd1, 2'd0}; endcase
    endfunction
    // the fields of micro-op ui of an instruction, computed one cycle ahead and registered per warp (S starts its
    // hazard lookups from registers): {first, last, dpfin, mk[2:0], rc[1:0], wc[1:0], s0a, s1a, s2a, rda (7 bits each)}
    localparam int UW = 38;
    localparam int WBW = 16;                        // write slots ahead
    localparam int RN = 24;                         // LDV_MODE 1: the ring of waiting second steps
    function automatic int imax(input int a, input int b); imax = (a > b) ? a : b; endfunction
    // a kind's unit count n fits nq lane modules
    function automatic bit unit_ok(input int n, input int nq); unit_ok = (n == 1 || n == 2 || n == 4 || n == 8) && (n <= nq) && (nq % n == 0); endfunction
endpackage
