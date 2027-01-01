// av_draw — draw admission of board A's vertex stage (a part of a_vertex). Draws do not wait for each other: a draw
// is taken when the feed's issue side is idle, the assembler's draw queue has room, no warp of the draw's parity (it
// alternates per draw) is still in the core, and no copy runs. The taken draw's parity is the bank its uniforms and
// descriptors are copied into; its parameters are held for the feed, which starts when the uniform copy is done. The
// part keeps each core warp slot's parity, written when the feed starts a warp.
// Ports, by neighbour:
//   the caller      dr_start (a strobe, with the draw's parameters dr_* as levels in its cycle); dr_ok (combinational
//                   from registered levels of the neighbours: a draw may start now), copy_busy (combinational: a shadow
//                   is being copied);
//   av_ucopy        cp_run (a level), f_start (a strobe) in; take (combinational: dr_start while dr_ok) out;
//   vtx_asm         a_dq_full (a level) in; take out (the assembler's draw start);
//   vtx_feed        f_issue_idle, f_dcopy_busy (levels) in; the taken draw, held (the registers): cbank (its bank) and
//                   f_ps, f_indexed, f_u8, f_idx_base, f_first, f_count, f_vm;
//   the core        busy_warps (a level per warp slot) in; cbank (the uniform write port's bank); the warp start the
//                   feed gives it, seen here: in_start while in_ready, with the slot in_warp and its bank in_bank.
`default_nettype none
module av_draw #(
    parameter int NWARP = 4
)(
    input  wire        clk, rst,
    input  wire        dr_start,
    input  wire [2:0]  dr_mode,
    input  wire        dr_indexed, dr_u8,
    input  wire [29:0] dr_idx_base,
    input  wire [31:0] dr_first, dr_count,
    input  wire [7:0]  dr_varmask,
    output wire        dr_ok,
    output wire        copy_busy,
    output wire        take,
    input  wire        cp_run, f_start,
    input  wire        f_issue_idle, f_dcopy_busy,
    input  wire        a_dq_full,
    input  wire [NWARP-1:0] busy_warps,
    input  wire        in_start, in_ready,
    input  wire [1:0]  in_warp,
    input  wire        in_bank,
    output reg         cbank,
    output reg         f_ps, f_indexed, f_u8,
    output reg  [29:0] f_idx_base,
    output reg  [31:0] f_first, f_count,
    output reg  [7:0]  f_vm
);
    // the part's own reset register: one cycle behind the input
    (* keep = "true" *) reg rst_q = 1'b1;                      // the part's own copy
    always @(posedge clk) rst_q <= rst;

    reg  dpar;                                   // the parity the next draw gets
    reg [NWARP-1:0] wpar;                        // each core warp slot's draw parity
    wire par_busy = |(busy_warps & ~(wpar ^ {NWARP{dpar}}));   // a warp of the next draw's parity still runs
    assign copy_busy = cp_run | f_dcopy_busy;
    assign dr_ok = f_issue_idle & ~a_dq_full & ~par_busy & ~cp_run & ~f_dcopy_busy & ~f_start;
    assign take = dr_start & dr_ok;
    always @(posedge clk) begin
        if (rst_q) begin
            dpar <= 1'b0; wpar <= '0;
        end else begin
            if (dr_start && dr_ok) begin                             // the draw is taken: its uniforms into bank dpar
                cbank <= dpar; dpar <= ~dpar;
                f_ps <= (dr_mode == 3'd3); f_indexed <= dr_indexed; f_u8 <= dr_u8; f_idx_base <= dr_idx_base; f_first <= dr_first; f_count <= dr_count; f_vm <= dr_varmask;
            end
            if (in_start && in_ready) wpar[in_warp] <= in_bank;
        end
    end
endmodule
`default_nettype wire
