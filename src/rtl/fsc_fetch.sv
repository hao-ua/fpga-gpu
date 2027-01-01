// fsc_fetch — the fragment core's program memory and prefetch (a part of shader_core_fs2's frame): the instruction RAM
// (two banks), the grant among the warps' fetch requests (a warp with fewer than two words present or in flight
// first, round-robin within each class), the read and its output register, and the instruction classes decoded
// from the fetched word.
//   Protocols. iram_*: the program load, a memory write port. qreq_v / qlow_v with qfpc_f / qep_f: the warps' requests
//   (levels) with their next address and epoch. fgo_r / fsel_r: the registered grant — the RAM is read for warp
//   fsel_r this cycle (that warp counts the read). fq_v with fq_w, fq_ep, fq_ins, fq_cls: the fetched word,
//   a strobe two cycles after its read; the warp takes it when the epoch is still its own. bank: levels (fsc_slots).
`default_nettype none
module fsc_fetch import fsc_pkg::*; #(
    parameter int NWARP = 4, WW = 2,            // warps; a warp index
    parameter int IRAM_DEPTH = 4096, AW = 12,   // instructions per bank; a program address
    parameter bit XSFU = 1'b1,
    parameter bit XCLAMP = 1'b0,
    parameter bit HAS_SC = 1'b1, HAS_INT = 1'b1, HAS_DIV = 1'b1,   // the kinds of unit attached
    parameter bit STO2 = 1'b1
)(
    input  wire clk, rst,
    input  wire        iram_we,
    input  wire [AW:0] iram_waddr,
    input  wire [63:0] iram_wdata,
    input  wire [NWARP-1:0] bank,
    input  wire [NWARP-1:0] qreq_v, qlow_v,
    input  wire [NWARP*AW-1:0] qfpc_f,
    input  wire [NWARP*2-1:0] qep_f,
    output reg         fgo_r,
    output reg  [WW-1:0] fsel_r,
    output reg         fq_v,
    output reg  [WW-1:0] fq_w,
    output reg  [1:0]  fq_ep,
    output reg  [63:0] fq_ins,
    output wire [CLS_W-1:0] fq_cls
);
    function automatic is_cmp (input [6:0] op); is_cmp  = (op==MIN)||(op==MAX)||(op==SET)||(XCLAMP && (op==CLAMP)); endfunction
    function automatic is_xsf (input [6:0] op); is_xsf  = XSFU && ((op==SQRT)||(op==RCPM)||(op==RSQM)); endfunction   // the unit's result times an operand
    function automatic is_xbad(input [6:0] op);        // the additions' opcodes in a core built without them
        is_xbad = (!XSFU && ((op==SQRT)||(op==RCPM)||(op==RSQM))) || (!XCLAMP && (op==CLAMP)) ||
                  (!HAS_SC && ((op==SIN)||(op==COS))) || (!HAS_INT && (op==IMUL)) ||
                  (!HAS_DIV && ((op==IDIV)||(op==IMOD)||(op==UDIV)||(op==UMOD)));   // a kind of unit that is not attached
    endfunction
    function automatic is_sfu (input [6:0] op); is_sfu  = (op==RCP)||(op==RSQRT)||(op==LOG2)||(op==EXP2)||is_xsf(op); endfunction
    function automatic [CLS_W-1:0] decode_cls(input [63:0] w);
        reg [6:0] op; reg ldvi; op = f_op(w); ldvi = (op == LDV) && !w[3];
        decode_cls = '0;
        decode_cls[C_MADD] = is_madd(op); decode_cls[C_CMP] = is_cmp(op); decode_cls[C_ONE] = is_one(op, w);
        decode_cls[C_STO] = (op == STO); decode_cls[C_END] = (op == ENDOP);
        decode_cls[C_SFU] = is_sfu(op); decode_cls[C_SC] = is_sc(op); decode_cls[C_CVT] = is_cvt(op);
        // IOP (the bit operations, shifts, integer min / max / abs / sign, unsigned compares): no language of the GL <= 2.0
        // era can express them and no compiler emits them — not in board B's hardware;
        // an IOP at the head kills its warp like a stack violation (C_BAD)
        decode_cls[C_BAD] = (op == IOP) || is_xbad(op); decode_cls[C_IMUL] = (op == IMUL); decode_cls[C_IDIV] = is_idiv(op);
        // IMUL and the divider are quarter-rate classes (4 lanes x 4 cycles on the 4-lane integer unit)
        decode_cls[C_QR] = is_sfu(op)||is_sc(op)||is_cvt(op)||(op == IMUL)||is_idiv(op);
        decode_cls[C_IF] = (op == IFOP); decode_cls[C_ELSE] = (op == ELSEOP); decode_cls[C_ENDIF] = (op == ENDIFOP);
        decode_cls[C_LOOP] = (op == LOOP); decode_cls[C_ENDL] = (op == ENDL); decode_cls[C_BRK] = (op == BREAKOP);
        decode_cls[C_CONT] = (op == CONTOP); decode_cls[C_BRA] = (op == BRA); decode_cls[C_DISC] = (op == DISCARD);
        decode_cls[C_DP] = (op == DP3)||(op == DP4); decode_cls[C_DP4] = (op == DP4); decode_cls[C_LDVI] = ldvi;
        decode_cls[C_SETP] = (op == SETP); decode_cls[C_STOZ] = (op == STOZ); decode_cls[C_CTL] = is_ctl(op);
        decode_cls[C_WR] = is_madd(op)||is_cmp(op)||is_one(op, w)||is_sfu(op)||is_sc(op)||is_cvt(op)||
                           (op==IMUL)||is_idiv(op)||(op==DP3)||(op==DP4)||ldvi;
        decode_cls[C_N0] = (op==MOVI)||(op==LDP)||(op==LDV)||(op==NOP)||(op==ENDOP)||is_ctl(op);
        // (STO2: a STO micro-op reads two components of rs0, the second one through source 1's address and hazard bit)
        // (RCPM / RSQM read two registers — the unit's argument and the operand its result is multiplied by; SQRT one)
        decode_cls[C_N1] = (op==MOV)||(op==DDX)||(op==DDY)||((op==STO) && !STO2)||(op==STOZ)||
                           (is_sfu(op) && !(XSFU && ((op==RCPM)||(op==RSQM))))||is_sc(op)||is_cvt(op);
        decode_cls[C_N3] = (op==MAD)||(op==SEL)||(XCLAMP && (op==CLAMP));
        decode_cls[C_TEX] = (op == TEX);
    endfunction
    (* keep = "true" *) reg rst_f = 1'b1;                              // this part's own reset register
    always @(posedge clk) rst_f <= rst;
    // ================================================================ the program memory
    (* ram_style="block" *) reg [63:0] iram [0:2*IRAM_DEPTH-1];      // two banks, {bank, pc}
    // the load's word, registered here: the RAMs lie across the core (a program runs many cycles after its last word)
    reg ilw_v; reg [AW:0] ilw_a; reg [63:0] ilw_d;
    always @(posedge clk) begin ilw_v <= iram_we; ilw_a <= iram_waddr; ilw_d <= iram_wdata; end
    always @(posedge clk) if (ilw_v) iram[ilw_a] <= ilw_d;
    wire [AW-1:0] qfpc_v [0:NWARP-1];
    wire [1:0]    qep_v  [0:NWARP-1];
    genvar gi;
    generate for (gi = 0; gi < NWARP; gi = gi + 1) begin : QV
        assign qfpc_v[gi] = qfpc_f[gi*AW +: AW]; assign qep_v[gi] = qep_f[gi*2 +: 2];
    end endgenerate
    // prefetch (FETCH 2 of shader_core_fs): grant fgo / fsel, the RAM's read fr_*, its output register fq_*. fq_ins is the
    // block RAM's output register, 1.4 ns faster out of the RAM (on the path iram -> fq_cls -> uop_dec -> hz): one more
    // fetch cycle, seen after a taken branch and at a launch, otherwise hidden by the queue
    reg           fgo; reg [WW-1:0] fsel, f_rr;
    // (fgo_r / fsel_r: the grant registered: the read happens then)
    reg  [63:0]   fr_ins; reg fr_v; reg [WW-1:0] fr_w; reg [1:0] fr_ep;
    assign fq_cls = decode_cls(fq_ins);
    function automatic [WW-1:0] nxt(input [WW-1:0] p); nxt = (p == WW'(NWARP-1)) ? '0 : p + 1'b1; endfunction
    // ---- prefetch grant: warps with fewer than 2 words present or in flight first, round-robin within each class
    always @* begin
        fgo = 1'b0; fsel = f_rr;
        for (int k = NWARP-1; k >= 0; k--)
            if (qreq_v[(f_rr + k) % NWARP]) begin fgo = 1'b1; fsel = WW'((f_rr + k) % NWARP); end
        for (int k = NWARP-1; k >= 0; k--)
            if (qreq_v[(f_rr + k) % NWARP] && qlow_v[(f_rr + k) % NWARP]) begin fgo = 1'b1; fsel = WW'((f_rr + k) % NWARP); end
    end
    // the grant is a REGISTER (the queue counters of 8 warps -> the two priority loops -> the 8 : 1 address select ->
    // the instruction RAM's address pins is too long for one cycle, most of it route): the RAM is read the cycle after the decision, from the warp's then current q_fpc (the warp counts the read
    // into q_alloc / q_fpc that cycle, and its request excludes it: q_alloc_n). One more cycle of fetch latency, seen
    // after a taken branch (every loop iteration) and at a launch; hidden by the queue otherwise.
    always @(posedge clk) begin if (fgo_r) fr_ins <= iram[{bank[fsel_r], qfpc_v[fsel_r]}]; fq_ins <= fr_ins; end
    always @(posedge clk) begin
        if (rst_f) begin fgo_r <= 1'b0; fr_v <= 1'b0; fq_v <= 1'b0; f_rr <= '0; end
        else begin
            fgo_r <= fgo; fsel_r <= fsel;
            fr_v <= fgo_r; fr_w <= fsel_r; fr_ep <= qep_v[fsel_r];
            fq_v <= fr_v; fq_w <= fr_w; fq_ep <= fr_ep;
            if (fgo) f_rr <= nxt(fsel);
        end
    end
endmodule
`default_nettype wire
