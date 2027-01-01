// vsc_fetch — the vertex core's program memory and prefetch (a part of shader_core_vs2's frame): the instruction RAM,
// the grant among the warps' fetch requests (a warp with fewer than two words present or in flight first, round-robin
// within each class), the read and its output register, and the instruction classes decoded from the fetched word.
//   Protocols. iram_*: the program load, a memory write port. qreq_v, and qlow_v for a request of a warp with fewer than
//   two words, with qfpc_f / qep_f: the warps' requests (levels) with their next address and epoch. fgo / fsel: the grant, combinational from the requests — the RAM is
//   read for warp fsel this cycle (that warp counts the read). fq_v with fq_w, fq_ep, fq_pc, fq_ins, fq_cls: the
//   fetched word, a strobe two cycles after its read; the warp takes it when the epoch is still its own.
`default_nettype none
module vsc_fetch import vsc_pkg::*; #(
    parameter int NWARP = 4, WW = 2,            // warps; a warp index
    parameter int IRAM_DEPTH = 4096, AW = 12,   // instructions; a program address
    parameter bit HAS_SC = 1'b1, HAS_INT = 1'b1, HAS_DIV = 1'b1   // the kinds of unit attached
)(
    input  wire clk, rst,
    input  wire        iram_we,
    input  wire [AW-1:0] iram_waddr,
    input  wire [63:0] iram_wdata,
    input  wire [NWARP-1:0] qreq_v, qlow_v,
    input  wire [NWARP*AW-1:0] qfpc_f,
    input  wire [NWARP*2-1:0] qep_f,
    output reg         fgo,
    output reg  [WW-1:0] fsel,
    output reg         fq_v,
    output reg  [WW-1:0] fq_w,
    output reg  [1:0]  fq_ep,
    output reg  [AW-1:0] fq_pc,
    output reg  [63:0] fq_ins,
    output wire [CLS_W-1:0] fq_cls
);
    function automatic [CLS_W-1:0] decode_cls(input [63:0] w);
        reg [6:0] op; op = f_op(w);
        decode_cls = '0;
        decode_cls[C_MADD] = is_madd(op); decode_cls[C_CMP] = is_cmp(op); decode_cls[C_ONE] = is_one(op);
        decode_cls[C_STO] = is_out(op); decode_cls[C_END] = (op == ENDOP);
        decode_cls[C_SFU] = is_sfu(op); decode_cls[C_SC] = is_sc(op); decode_cls[C_CVT] = is_cvt(op);
        // IOP (bit operations, shifts, integer min / max / abs / sign, unsigned compares): not in the hardware (no
        // language of the GL <= 2.0 era can express them, glslc never emits them); an
        // IOP at the head kills its warp like a stack violation (C_BAD)
        // (so does an operation of a kind of unit that is not attached)
        decode_cls[C_BAD] = (op == IOP) || (!HAS_SC && is_sc(op)) || (!HAS_INT && (op == IMUL)) || (!HAS_DIV && is_idiv(op));
        decode_cls[C_IMUL] = (op == IMUL); decode_cls[C_IDIV] = is_idiv(op);
        // IMUL and the divider are quarter-rate classes (4 lanes x 4 cycles on the 4-lane integer unit)
        decode_cls[C_QR] = is_sfu(op)||is_sc(op)||is_cvt(op)||(op == IMUL)||is_idiv(op);
        decode_cls[C_IF] = (op == IFOP); decode_cls[C_ELSE] = (op == ELSEOP); decode_cls[C_ENDIF] = (op == ENDIFOP);
        decode_cls[C_LOOP] = (op == LOOP); decode_cls[C_ENDL] = (op == ENDL); decode_cls[C_BRK] = (op == BREAKOP);
        decode_cls[C_CONT] = (op == CONTOP); decode_cls[C_BRA] = (op == BRA);
        decode_cls[C_DP] = (op == DP3)||(op == DP4); decode_cls[C_DP4] = (op == DP4);
        decode_cls[C_SETP] = (op == SETP); decode_cls[C_CTL] = is_ctl(op);
        decode_cls[C_LDPX] = (op == LDPX);                          // the 2-cycle path: reads rs1 (the index), not rs0
        decode_cls[C_WR] = is_madd(op)||is_cmp(op)||is_one(op)||is_sfu(op)||is_sc(op)||is_cvt(op)||
                           (op==IMUL)||is_idiv(op)||(op==DP3)||(op==DP4)||(op==LDPX);
        decode_cls[C_N0] = (op==MOVI)||(op==LDP)||(op==LDV)||(op==LDPX)||(op==NOP)||(op==ENDOP)||is_ctl(op)||is_fso(op);
        decode_cls[C_N1] = (op==MOV)||is_out(op)||is_sfu(op)||is_sc(op)||is_cvt(op);
        decode_cls[C_N3] = (op==MAD)||(op==SEL);
    endfunction
    (* keep = "true" *) reg rst_f = 1'b1;                              // this part's own reset register
    always @(posedge clk) rst_f <= rst;
    // ================================================================ the program memory
    (* ram_style="block" *) reg [63:0] iram [0:IRAM_DEPTH-1];
    always @(posedge clk) if (iram_we) iram[iram_waddr] <= iram_wdata;
    wire [AW-1:0] qfpc_v [0:NWARP-1];
    wire [1:0]    qep_v  [0:NWARP-1];
    genvar gi;
    generate for (gi = 0; gi < NWARP; gi = gi + 1) begin : QV
        assign qfpc_v[gi] = qfpc_f[gi*AW +: AW]; assign qep_v[gi] = qep_f[gi*2 +: 2];
    end endgenerate
    // prefetch (FETCH 2 of shader_core_fs): grant fgo / fsel, the word read in the previous cycle fq_*
    reg  [WW-1:0] f_rr;
    // the RAM's read fr_*, its output register fq_* (the fragment core's two-stage fetch; timing at 120 MHz: the block
    // RAM's latch -> class decode -> the next micro-op -> the 128 : 1 pending lookup -> hz is far too long for one
    // cycle). A word is in the queue a cycle later; q_alloc already counts it from the grant.
    reg  [63:0]   fr_ins; reg fr_v; reg [WW-1:0] fr_w; reg [1:0] fr_ep; reg [AW-1:0] fr_pc;
    assign fq_cls = decode_cls(fq_ins);
    function automatic [WW-1:0] nxt(input [WW-1:0] p); nxt = (p == WW'(NWARP-1)) ? '0 : p + 1'b1; endfunction
    // ---- prefetch grant: warps with fewer than 2 words present or in flight first, round-robin within each class
    always @* begin
        fgo = 1'b0; fsel = f_rr;
        for (int k = NWARP-1; k >= 0; k--)
            if (qreq_v[(f_rr + k) % NWARP]) begin fgo = 1'b1; fsel = WW'((f_rr + k) % NWARP); end
        for (int k = NWARP-1; k >= 0; k--)
            if (qlow_v[(f_rr + k) % NWARP]) begin fgo = 1'b1; fsel = WW'((f_rr + k) % NWARP); end
    end
    always @(posedge clk) begin if (fgo) fr_ins <= iram[qfpc_v[fsel]]; fq_ins <= fr_ins; end
    always @(posedge clk) begin
        if (rst_f) begin fr_v <= 1'b0; fq_v <= 1'b0; f_rr <= '0; end
        else begin
            fr_v <= fgo; fr_w <= fsel; fr_ep <= qep_v[fsel]; fr_pc <= qfpc_v[fsel];
            fq_v <= fr_v; fq_w <= fr_w; fq_ep <= fr_ep; fq_pc <= fr_pc;
            if (fgo) f_rr <= nxt(fsel);
        end
    end
endmodule
`default_nettype wire
