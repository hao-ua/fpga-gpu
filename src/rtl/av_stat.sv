// av_stat — the combinational lines of board A's vertex stage that are taken from its sub-modules' handshakes and
// status (a part of a_vertex): the reference taken (the result buffer counts it), the stage's busy line, the profile
// taps. No clock, no state: every output is combinational from the inputs.
// Ports, by neighbour:
//   vtx_feed, vtx_asm   ref_valid, ref_ready (the reference stream's valid / ready) in; f_busy, a_busy (levels) in;
//   vtx_rbuf        ref_inc (the reference handshake completes in this cycle) out; lq_empty (a level) in;
//   the core        c_idle, c_out_valid (levels) in;
//   av_ucopy        cp_run (a level), f_start (a strobe) in;
//   the caller      dr_busy (anything of any draw still in flight), prof_feed, prof_core, prof_asm (the feed busy, the
//                   core not idle, the assembler busy), prof_vx (0 the feed alone is busy, 1 the core computes and no
//                   warp of it is finished, 2 a finished warp is being copied out).
`default_nettype none
module av_stat (
    input  wire        ref_valid, ref_ready,
    output wire        ref_inc,
    input  wire        f_busy, a_busy,
    input  wire        lq_empty,
    input  wire        c_idle, c_out_valid,
    input  wire        cp_run, f_start,
    output wire        dr_busy,
    output wire        prof_feed, prof_core, prof_asm,
    output wire [2:0]  prof_vx
);
    assign ref_inc = ref_valid & ref_ready;
    assign dr_busy = f_busy | a_busy | ~lq_empty | ~c_idle | cp_run | f_start;
    assign prof_feed = f_busy; assign prof_core = ~c_idle; assign prof_asm = a_busy;
    assign prof_vx = {c_out_valid, ~c_idle & ~c_out_valid, f_busy & c_idle};
endmodule
`default_nettype wire
