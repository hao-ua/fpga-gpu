// br_tscan — the render engine's TEX_SKIP scan: may a program leave uncovered pixels unsampled?
// A quad's uncovered pixels run the program too (their values feed DDX / DDY and the texture unit's level of detail),
// and their own results are thrown away. With the verdict "allowed", the texture unit returns zeros instead of texels
// for them (tmu24 req_mask) — which a covered pixel must not be able to see. The scan follows, per register
// component, "this value may differ in an uncovered lane" (tk_t; set by a TEX, inherited through every operation,
// cleared by an unconditional write from clean sources) over the program's words in order, and refuses the program
// (tk_bad) when such a value reaches another lane: DDX / DDY of it, a TEX's coordinates, or anything this scan does
// not follow (loops, BRA, an unknown opcode). IF / ELSE / ENDIF are followed: under an IF whose predicate may
// differ (tk_ct) every write is marked, and a conditional write never clears a mark. DISCARD only kills its lane.
//   tk_start (strobe): a program load begins; the table is cleared (32 cycles), tk_rdy = the scan takes words.
//   iram_we / iram_data: the program's words in order, as the loader writes them into the core.
//   tk_bad: a word so far refused the program; tk_badn: the word on iram_data does (the loader reads both with the
//   last word).
`default_nettype none
module br_tscan (
    input  wire        clk, rst,
    input  wire        tk_start,
    input  wire        iram_we,
    input  wire [63:0] iram_data,
    output wire        tk_rdy,
    output wire        tk_badn,
    output reg         tk_bad
);
    (* max_fanout = 64 *) reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;
    wire        ld_iram_we = iram_we;
    wire [63:0] ld_iram_data = iram_data;
    localparam [63:0] TK_N0 = 64'h8000_0000_3FD3_0005,       // no register source: NOP MOVI LDP LDV END, the control ops
                      TK_N1 = 64'h0180_3F07_C028_7802,       // one: MOV STO STOZ RCP RSQRT LOG2 EXP2 FTOI ITOF DDX DDY TEX SIN COS TRUNC FLR CEIL RNDE FTOU UTOF
                      TK_N3 = 64'h0000_4000_0000_0040,       // three: MAD SEL (every other operation: two)
                      TK_WR = 64'h01F7_FFFF_C003_7FFE,       // writes rd.wm
                      TK_NG = 64'h7E08_0000_18D4_0000;       // not followed: STV BRA LOOP ENDL BREAK CONT IOP, 57..62
    (* ram_style = "distributed" *) reg [3:0] tk_t [0:31];
    reg  tk_clr, tk_ct, tk_tp; reg [4:0] tk_cc; reg [3:0] tk_ifd;
    assign tk_rdy = ~tk_clr & ~tk_start;
    wire [63:0] tw = ld_iram_data;
    wire [5:0]  tw_op = tw[62:57]; wire [3:0] tw_wm = tw[56:53]; wire [4:0] tw_rd = tw[52:48];
    wire        tw_tex = (tw[63:57] == 7'd34), tw_setp = (tw[63:57] == 7'd15), tw_if = (tw[63:57] == 7'd24), tw_endif = (tw[63:57] == 7'd26);
    wire        tw_dd = (tw[63:57] == 7'd32) | (tw[63:57] == 7'd33);
    // three read ports (the sources) and the write port, whose own read gives rd's marks (one RAM32M per 2 bits: the
    // fourth read must be AT the write address, so it follows the clear's address too — unused then)
    wire [4:0]  tk_wa = tk_clr ? tk_cc : tw_rd;
    wire [3:0]  tk_o0 = tk_t[tw[47:43]], tk_o1 = tk_t[tw[32:28]], tk_o2 = tk_t[tw[17:13]], tk_od = tk_t[tk_wa];
    // the components an operation reads of each source: by the written component's swizzle, except DP3 / DP4 (positions
    // 0..2 / 0..3), TEX (its coordinate set, bits [9:6]; 0 = all four) and SETP (one micro-op: wm's first component)
    reg  [3:0]  tw_rs;
    always @* begin
        tw_rs = tw_wm;
        if (tw[63:57] == 7'd9) tw_rs = 4'b0111;
        else if (tw[63:57] == 7'd10) tw_rs = 4'b1111;
        else if (tw_tex) tw_rs = (tw[9:6] == 4'd0) ? 4'hF : tw[9:6];
        else if (tw_setp) tw_rs = tw_wm[0] ? 4'b0001 : tw_wm[1] ? 4'b0010 : tw_wm[2] ? 4'b0100 : tw_wm[3] ? 4'b1000 : 4'b0001;
    end
    function automatic tk_rd(input [3:0] t, input [7:0] swz, input [3:0] rs);
        tk_rd = (rs[0] & t[swz[1:0]]) | (rs[1] & t[swz[3:2]]) | (rs[2] & t[swz[5:4]]) | (rs[3] & t[swz[7:6]]);
    endfunction
    wire        tk_s0 = ~TK_N0[tw_op] & tk_rd(tk_o0, tw[42:35], tw_rs);
    wire        tk_src = tk_s0 | (~TK_N0[tw_op] & ~TK_N1[tw_op] & tk_rd(tk_o1, tw[27:20], tw_rs)) | (TK_N3[tw_op] & tk_rd(tk_o2, tw[12:5], tw_rs));
    wire        tk_cond = (tk_ifd != 4'd0);                  // the word runs under an IF: a lane may not execute it
    assign      tk_badn = ld_iram_we & (tw[63] | TK_NG[tw_op] | ((tw_dd | tw_tex) & tk_s0) |
                                        (tw_if & (tk_ifd == 4'd15)) | (tw_endif & ~tk_cond));
    wire        tk_new = tk_src | tw_tex | tk_ct;
    wire        tk_we = tk_clr | (ld_iram_we & ~tw[63] & TK_WR[tw_op]);
    reg  [3:0]  tk_wd;
    always @* for (int c = 0; c < 4; c++) tk_wd[c] = ~tk_clr & (tw_wm[c] ? (tk_new | (tk_cond & tk_od[c])) : tk_od[c]);
    always @(posedge clk) if (tk_we) tk_t[tk_wa] <= tk_wd;
    always @(posedge clk) begin
        if (rst_q) begin tk_clr <= 1'b0; tk_bad <= 1'b0; tk_ct <= 1'b0; tk_tp <= 1'b0; tk_ifd <= 4'd0; end
        else if (tk_start) begin tk_clr <= 1'b1; tk_cc <= 5'd0; tk_bad <= 1'b0; tk_ct <= 1'b0; tk_tp <= 1'b0; tk_ifd <= 4'd0; end
        else begin
            if (tk_clr) begin tk_cc <= tk_cc + 5'd1; if (tk_cc == 5'd31) tk_clr <= 1'b0; end
            if (ld_iram_we) begin
                if (tk_badn) tk_bad <= 1'b1;
                if (tw_setp) tk_tp <= tk_src | tk_ct | (tk_cond & tk_tp);
                if (tw_if) begin tk_ifd <= tk_ifd + 4'd1; if (tk_tp) tk_ct <= 1'b1; end
                if (tw_endif) begin tk_ifd <= tk_ifd - 4'd1; if (tk_ifd == 4'd1) tk_ct <= 1'b0; end
            end
        end
    end
    // synthesis translate_off
    always @(posedge clk) if (!rst_q && ld_iram_we && tk_clr) $fatal(1, "br_tscan: a program word reached the scan while its table is being cleared");
    // synthesis translate_on
endmodule
`default_nettype wire
