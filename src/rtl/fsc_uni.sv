// fsc_uni — the fragment core's uniforms (a part of shader_core_fs2's frame): both banks' vec4 values in ONE block
// RAM, written by the load port and read in X at the micro-op's index in its warp's bank; the component the micro-op
// names goes to every lane module. One copy for the whole core: a copy per lane module costs a block RAM and a half
// each, and the device's block-RAM columns next to the lanes are what the lanes' register files need.
//   Protocols. param_*: the load port — strobe, {bank, index}, the vec4. x_w, x_ins, x_rc: the micro-op in X
//   (registers, fsc_issue). bank: levels (fsc_slots). pq_c: the component, valid in the micro-op's X2 cycle (the
//   memory's output register through one select); a lane module takes it into its one-cycle result's register.
`default_nettype none
module fsc_uni import fsc_pkg::*; #(
    parameter int W = 24,                       // a scalar
    parameter int NPARAM = 64,                  // uniforms (vec4) per bank
    parameter int NWARP = 4, WW = 2             // warps; a warp index
)(
    input  wire clk,
    input  wire        param_we,
    input  wire [$clog2(NPARAM):0] param_idx,
    input  wire [4*W-1:0] param_data,
    input  wire [NWARP-1:0] bank,
    input  wire [WW-1:0] x_w,
    input  wire [63:0] x_ins,
    input  wire [1:0]  x_rc,
    output wire [W-1:0] pq_c
);
    localparam int PAW = $clog2(NPARAM);
    (* ram_style="block" *) reg [4*W-1:0] params [0:2*NPARAM-1];
    reg [4*W-1:0] x2_pq;
    reg [1:0] x2_sc_c;                                              // the component: the first source's swizzle at the micro-op's
    always @(posedge clk) if (param_we) params[param_idx] <= param_data;
    always @(posedge clk) begin
        x2_pq <= params[{bank[x_w], x_ins[PAW-1:0]}];
        x2_sc_c <= swz_c(f_swz(x_ins, 2'd0), x_rc);
    end
    assign pq_c = x2_pq[x2_sc_c*W +: W];
    wire _unused = &{1'b0, x_ins};
endmodule
`default_nettype wire
