// fsc_triw — the fragment core's triangle store writer (a part of shader_core_fs2's frame): a {D2, D1, f0} entry of
// one varying arrives as three vec4s and is written over 4 cycles, one component each, into every lane module's copy
// of the store (block RAM, entry {slot, vidx, comp}).
//   Protocols. tri_we / tri_ready: valid / ready at the core's port (accepted when not running). tw_run with
//   tw_slot, tw_vidx, tw_c and tw_entry: the lane modules' write port, a strobe per component.
`default_nettype none
module fsc_triw #(
    parameter int W = 24,                       // a scalar
    parameter int NTS = 8                       // triangle slots
)(
    input  wire clk, rst,
    input  wire        tri_we,
    output wire        tri_ready,
    input  wire [$clog2(NTS)-1:0] tri_slot,
    input  wire [2:0]  tri_vidx,
    input  wire [12*W-1:0] tri_data,
    output reg         tw_run,
    output reg  [1:0]  tw_c,
    output reg  [$clog2(NTS)-1:0] tw_slot,
    output reg  [2:0]  tw_vidx,
    output wire [3*W-1:0] tw_entry
);
    localparam int TW = 4*W, TSW = $clog2(NTS);
    (* keep = "true" *) reg rst_b = 1'b1;                              // this part's own reset register
    always @(posedge clk) rst_b <= rst;
    // triangle store: entry {slot, vidx, comp} = {D2.c, D1.c, f0.c}; a block-RAM copy per quad (the lane modules, with
    // the quads' slots per warp), written by a 4-cycle component writer, read in X at the quad's slot
    reg [3*TW-1:0] tw_data;
    assign tri_ready = ~tw_run;
    always @(posedge clk) begin
        if (rst_b) begin tw_run <= 1'b0; tw_c <= 2'd0; end
        else if (tri_we & ~tw_run) begin tw_run <= 1'b1; tw_c <= 2'd0; tw_slot <= tri_slot; tw_vidx <= tri_vidx; tw_data <= tri_data; end
        else if (tw_run) begin tw_c <= tw_c + 2'd1; if (tw_c == 2'd3) tw_run <= 1'b0; end
    end
    assign tw_entry = {tw_data[2*TW + tw_c*W +: W], tw_data[TW + tw_c*W +: W], tw_data[tw_c*W +: W]};
endmodule
`default_nettype wire
