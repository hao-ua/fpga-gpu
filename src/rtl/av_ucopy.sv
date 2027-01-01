// av_ucopy — the uniform shadow of board A's vertex stage and its copy into the vertex core (a part of a_vertex).
// The uniforms the host writes go to a shadow (NPARAM vec4 in block RAM, 0 until set) with a dirty bit per group of 4
// (a mat4's worth). When a draw is taken, the groups with an entry changed since the draw's bank was last filled (dirty
// since this draw, or since the previous one) are copied into the core, one entry per cycle, lowest index first; all of
// them after reset. (An unchanged entry of a group is copied too: the bank holds the same value already.) The read
// is issued in one cycle and the core's write lands three cycles later (the RAM's latch, its output register, one
// more register). When the last write has landed the feed's start pulses.
// Ports, by neighbour:
//   the caller      param_we (a strobe) with param_idx / param_data: the shadow's write port, any time no copy starts
//                   or runs;
//   av_draw         take (a strobe, combinational there: a draw is taken in this cycle; the copy starts); cp_run (a
//                   level, the register: a copy runs), f_start (a registered strobe) back;
//   the core        its uniform write port cp_rd3 / cp_idx3 / cp_q3 (registered: a strobe with index and data; the
//                   bank is av_draw's);
//   vtx_feed        f_start (a registered strobe, one cycle: the copy is done, the draw starts);
//   av_stat         cp_run, f_start.
`default_nettype none
module av_ucopy #(
    parameter int EXP_W = 7, MAN_W = 16,
    parameter int NPARAM = 256
)(
    input  wire        clk, rst,
    input  wire        param_we,
    input  wire [$clog2(NPARAM)-1:0] param_idx,
    input  wire [4*(EXP_W+MAN_W+1)-1:0] param_data,
    input  wire        take,
    output reg         cp_rd3,
    output reg  [$clog2(NPARAM)-1:0] cp_idx3,
    output reg  [4*(EXP_W+MAN_W+1)-1:0] cp_q3,
    output reg         cp_run,
    output reg         f_start
);
    localparam int W = 1 + EXP_W + MAN_W, TW = 4*W, PAW = $clog2(NPARAM);
    // the part's own reset register: one cycle behind the input
    (* keep = "true" *) reg rst_q = 1'b1;                      // the part's own copy
    always @(posedge clk) rst_q <= rst;

    // ---- the uniform shadow and its copy into the core's banks
    (* ram_style = "block" *) reg [TW-1:0] ushadow [0:NPARAM-1];
    initial for (int k = 0; k < NPARAM; k++) ushadow[k] = '0;      // ES 2.0: uniforms are 0 until set
    localparam int NG = NPARAM/4, GAW = PAW-2;                    // groups of 4 entries
    reg [NG-1:0] dirty_cur, dirty_prev, cmask;
    reg  cp_rd; reg [PAW-1:0] cp_idx; reg [TW-1:0] cp_q;
    // the copy's second stage (timing: the BRAM's latch straight to the 16 lane banks' DI is too slow): cp_q2 is the
    // BRAM's output register; a third, fabric stage cp_q3 (timing at 120 MHz: the 16 lanes' uniform copies are spread
    // over the die, the route alone from the BRAM's output register fills the cycle): the write lands two cycles after
    // the read
    reg  cp_rd2; reg [PAW-1:0] cp_idx2; reg [TW-1:0] cp_q2;
    // the walk: the lowest group still to copy, its entries counted by cm_e
    reg  [GAW-1:0] cm_g; reg cm_any; reg [1:0] cm_e;
    always @* begin cm_any = 1'b0; cm_g = '0; for (int k = NG-1; k >= 0; k--) if (cmask[k]) begin cm_any = 1'b1; cm_g = GAW'(k); end end
    wire [PAW-1:0] cm_idx = {cm_g, cm_e};
    always @(posedge clk) begin
        if (param_we) ushadow[param_idx] <= param_data;
        cp_q <= ushadow[cm_idx];
        cp_q2 <= cp_q;
        cp_q3 <= cp_q2;
    end
    always @(posedge clk) begin
        if (rst_q) begin
            dirty_cur <= '1; dirty_prev <= '0; cmask <= '0; cm_e <= 2'd0; cp_run <= 1'b0; cp_rd <= 1'b0; cp_rd2 <= 1'b0; cp_rd3 <= 1'b0; f_start <= 1'b0;
        end else begin
            f_start <= 1'b0;
            cp_rd2 <= cp_rd; cp_idx2 <= cp_idx; cp_rd3 <= cp_rd2; cp_idx3 <= cp_idx2;
            if (param_we) dirty_cur[param_idx[PAW-1:2]] <= 1'b1;
            if (take) begin                                          // the draw is taken: its uniforms into the bank of its parity
                cmask <= dirty_cur | dirty_prev; dirty_prev <= dirty_cur; dirty_cur <= param_we ? (NG'(1) << param_idx[PAW-1:2]) : '0;
                cp_run <= 1'b1; cp_rd <= 1'b0;
            end else if (cp_run) begin
                // one entry per cycle: the read is issued this cycle (cp_q lands with cp_rd / cp_idx next cycle, cp_q2 with
                // cp_rd2 / cp_idx2 the cycle after, cp_q3 with cp_rd3 / cp_idx3 one more = the core's write)
                cp_rd <= cm_any; cp_idx <= cm_idx;
                if (cm_any) begin cm_e <= cm_e + 2'd1; if (cm_e == 2'd3) cmask[cm_g] <= 1'b0; end
                else if (!cp_rd && !cp_rd2 && !cp_rd3) begin cp_run <= 1'b0; f_start <= 1'b1; end   // the last write has landed: start the feed
            end
        end
    end
    // synthesis translate_off
    // a write beside a copy could reach the bank of the draw before the one it is for
    always @(posedge clk) if (!rst && !rst_q && param_we && (take || cp_run)) $fatal(1, "av_ucopy: a uniform write (entry %0d) while a copy starts or runs", param_idx);
    // synthesis translate_on
endmodule
`default_nettype wire
