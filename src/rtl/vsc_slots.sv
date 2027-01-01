// vsc_slots — the vertex core's warp slots (a part of shader_core_vs2's frame): which slot the next launch takes and
// which warp retires next (ap, rp), "a result is ready" for the oldest finished warp with its error flag, the sticky
// stack error, and the attribute write decoded per lane module, its components turned to the lane modules' banks.
//   Protocols. launch, retire: strobes, with ap / rp of that cycle. ap, rp: levels (registers). busy_v, fin_v, err_v:
//   the warps' levels (vsc_warp). in_ready, in_warp, out_valid, out_err, idle, busy_warps: levels, combinational
//   from the warps' levels and the pointers. va_we_q: the attribute write of the core's port decoded per lane module;
//   va_bank: its vec4 with component c at place (va_lane + c) mod 4, the bank of a lane module's attribute store that
//   holds it (both combinational from the core's ports to the lane modules' registers).
`default_nettype none
module vsc_slots #(
    parameter int W = 24,                       // a scalar
    parameter int NWARP = 4, WW = 2,            // warps; a warp index
    parameter int NQ = 4,                       // lane modules
    parameter int LNW = 4                       // a lane index
)(
    input  wire clk, rst,
    input  wire        in_start,
    output wire        in_ready,
    output wire [1:0]  in_warp,
    output wire        launch,
    output reg  [WW-1:0] ap, rp,                // allocate / retire pointers
    input  wire        va_we,
    input  wire [LNW-1:0] va_lane,
    input  wire [4*W-1:0] va_data,
    output wire [NQ-1:0] va_we_q,
    output reg  [4*W-1:0] va_bank,
    input  wire [NWARP-1:0] busy_v, fin_v, err_v,
    output wire [NWARP-1:0] busy_warps,
    output wire        retire,
    input  wire        out_ack,
    output wire        out_valid,
    output wire        out_err,
    output reg         err_stack,
    output wire        idle
);
    (* keep = "true" *) reg rst_b = 1'b1;                              // this part's own reset register
    always @(posedge clk) rst_b <= rst;
    // an attribute write for one of a lane module's lanes
    genvar gm;
    generate for (gm = 0; gm < NQ; gm = gm + 1) begin : VQ
        if (NQ == 1) begin : A1
            assign va_we_q[gm] = va_we;
        end else begin : AN
            assign va_we_q[gm] = va_we && (va_lane[LNW-1:2] == (LNW-2)'(gm));
        end
    end endgenerate
    always @*
        case (va_lane[1:0])
            2'd0:    va_bank = va_data;
            2'd1:    va_bank = {va_data[0 +: 3*W], va_data[3*W +: W]};
            2'd2:    va_bank = {va_data[0 +: 2*W], va_data[2*W +: 2*W]};
            default: va_bank = {va_data[0 +: W], va_data[W +: 3*W]};
        endcase
    // ================================================================ warp bookkeeping
    assign launch = in_start & ~busy_v[ap];
    assign in_ready = ~busy_v[ap];
    assign in_warp  = 2'(ap);
    assign out_valid = busy_v[rp] & fin_v[rp];
    assign retire = out_valid & out_ack;
    assign idle = ~|busy_v;
    assign busy_warps = busy_v;
    function automatic [WW-1:0] nxt(input [WW-1:0] p); nxt = (p == WW'(NWARP-1)) ? '0 : p + 1'b1; endfunction
    always @(posedge clk) begin
        if (rst_b) begin ap <= '0; rp <= '0; err_stack <= 1'b0; end
        else begin
            if (launch) ap <= nxt(ap);                             // (the warp's uniform bank: the lane modules)
            if (retire) rp <= nxt(rp);
            if (|err_v) err_stack <= 1'b1;
        end
    end
    // ================================================================ outputs of the oldest warp
    assign out_err = err_v[rp];
endmodule
`default_nettype wire
