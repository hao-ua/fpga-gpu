// ag_prof — the geometry side's profile of board A (a part of a_geom): cumulative cycle counters, one per stage
// condition, and two event counts. The host takes deltas and divides by the geometry-busy cycles. Each counter counts
// the cycles its condition holds, so the stages overlap and the shares do not add up to 100 %:
//        0 program loader running            1 uniform / descriptor shadow copy      2 vertex feed busy (fetch + launch)
//        3 feed's DDR read request refused   4 vertex core not idle                  5 assembler busy
//        6 a vertex waits for the setup      7 setup busy                            8 setup's push waits for the binner
//        9 binner busy                      10 the frame's bin clear                11 {program loads[31:16], draws[15:0]}
//       12 vertices handed to the setup (vo handshakes: 3, 2 or 1 a primitive)
// Ports: every input is a level or a strobe sampled at the clock edge, nothing is answered:
//   ag_loader     ld_run;                         ag_ctl        clearing;
//   a_vertex      copy_busy, prof_feed, prof_core, prof_asm, vo_valid (levels), fr_en (the feed's DDR read request);
//   mem_arb       fr_rdy (the request's ready);   a_setup       vo_ready, s_busy, push_valid;
//   tri_binner2   push_ready, b_busy;             the command port   g_ld_start, g_dr_start (strobes);
//   STATUS        prof (levels, the counters: NPROF words of 32 bits, counter 0 in the low word).
`default_nettype none
module ag_prof #(
    parameter int NPROF = 13
)(
    input  wire        clk, rst,
    input  wire        ld_run,
    input  wire        copy_busy,
    input  wire        prof_feed, prof_core, prof_asm,
    input  wire        fr_en, fr_rdy,
    input  wire        vo_valid, vo_ready,
    input  wire        s_busy,
    input  wire        push_valid, push_ready,
    input  wire        b_busy,
    input  wire        clearing,
    input  wire        g_ld_start, g_dr_start,
    output wire [NPROF*32-1:0] prof
);
    // the part's own reset register: one cycle behind the input
    reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;

    reg [31:0] pc [0:NPROF-1];
    reg [15:0] pn_ld, pn_dr;
    reg [NPROF-1:0] ev;                          // the conditions, registered: the counters count a cycle late
    always @(posedge clk) begin
        if (rst_q) begin
            for (int i = 0; i < NPROF; i++) pc[i] <= 32'd0;
            pn_ld <= 16'd0; pn_dr <= 16'd0; ev <= '0;
        end else begin
            ev <= '0;
            ev[0]  <= ld_run;
            ev[1]  <= copy_busy;
            ev[2]  <= prof_feed;
            ev[3]  <= fr_en && !fr_rdy;
            ev[4]  <= prof_core;
            ev[5]  <= prof_asm;
            ev[6]  <= vo_valid && !vo_ready;
            ev[7]  <= s_busy;
            ev[8]  <= push_valid && !push_ready;
            ev[9]  <= b_busy;
            ev[10] <= clearing;
            ev[12] <= vo_valid && vo_ready;
            for (int i = 0; i < NPROF; i++) if (i != 11 && ev[i]) pc[i] <= pc[i] + 1;
            if (g_ld_start)             pn_ld <= pn_ld + 1;
            if (g_dr_start)             pn_dr <= pn_dr + 1;
            pc[11] <= {pn_ld, pn_dr};
        end
    end
    generate for (genvar pi = 0; pi < NPROF; pi++) begin : g_prof
        assign prof[pi*32 +: 32] = pc[pi];
    end endgenerate
endmodule
`default_nettype wire
