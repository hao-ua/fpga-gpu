// tmu_stat — the texture unit's cumulative counters and profile events.
// st_jobs: tap jobs taken; st_astall: cycles an A stage's head job could not go on (bursts missing / the job FIFO
// full), summed over the back halves; both since reset, for the STATUS words. The events are registered first: an A
// stage's stall is the end of its decision chain, and a 32-bit increment behind it would be the unit's worst path.
// st_ev: {a filter's head job waits for its bursts' data, some quad is inside the unit} (profiling / benches).
// All inputs are levels of the other parts, read as they are.
`default_nettype none
module tmu_stat #(
    parameter int NB = 1,                     // back halves
    parameter int NP = 5                      // parts reporting "busy"
)(
    input  wire        clk, rst,
    input  wire [NB-1:0] t_take,                 // a tap job is taken (per back half)
    input  wire [NB-1:0] a_stall,                // the A stage's head job cannot go on
    input  wire [NB-1:0] fl_wait,                // the filter's head job waits for its bursts' data
    input  wire [NP-1:0] busy,                   // a part holds work
    output reg  [31:0] st_jobs, st_astall,
    output wire [1:0]  st_ev
);
    (* max_fanout = 64 *) reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;
    reg [NB-1:0] st_job_q, st_ast_q;
    function automatic [31:0] cnt(input [NB-1:0] v);
        cnt = 32'd0; for (int k = 0; k < NB; k++) cnt = cnt + 32'(v[k]);
    endfunction
    always @(posedge clk) begin
        st_job_q <= t_take; st_ast_q <= a_stall;
        if (rst_q) begin st_jobs <= 32'd0; st_astall <= 32'd0; end
        else begin st_jobs <= st_jobs + cnt(st_job_q); st_astall <= st_astall + cnt(st_ast_q); end
    end
    assign st_ev = {|fl_wait, |busy};
endmodule
`default_nettype wire
