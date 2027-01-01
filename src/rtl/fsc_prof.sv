// fsc_prof — the fragment core's profile events (a part of shader_core_fs2's frame; PROF): per cycle, two cycles
// behind the cycle they describe, {an issue, warps waiting with a texture lookup outstanding, warps waiting
// otherwise, warps whose head micro-op is not loaded, busy warps, live TEXes}. Without PROF the events are zero.
//   Protocols. Everything read is a level or a strobe of the cycle; prof_ev: registers.
`default_nettype none
module fsc_prof #(
    parameter int NWARP = 4, WW = 2,            // warps; a warp index
    parameter int TLW = 4,                      // the live TEX count
    parameter int TMW = 27,                     // TEX meta {warp, rd, wm, lanes}
    parameter bit PROF = 1'b0
)(
    input  wire clk, rst,
    input  wire        x_valid,
    input  wire [WW-1:0] x_w,
    input  wire [NWARP-1:0] pa_v, ph_v, busy_v,
    input  wire        tmw_v,
    input  wire [TMW-1:0] tmw_d,
    input  wire        bw_tex, tex_last,
    input  wire [WW-1:0] tm_w,
    input  wire [TLW-1:0] tex_live,
    output reg  [21:0] prof_ev
);
    // ================================================================ profile events (PROF)
    // tlw[w] = the warp's TEXes issued and not yet fully written (from the registered meta write and the registered last
    // drain, so a cycle late on both sides). The per-warp state of cycle t is registered, the issuing warp of t is known
    // a cycle later (x_valid / x_w), and the counts leave it out.
    function automatic [3:0] popw(input [NWARP-1:0] v); popw = 4'd0; for (int i = 0; i < NWARP; i++) popw = popw + 4'(v[i]); endfunction
    generate if (PROF) begin : PRF
        (* keep = "true" *) reg rst_p = 1'b1;
        always @(posedge clk) rst_p <= rst;
        reg [3:0] tlw [0:NWARP-1];
        reg       bwl_d; reg [WW-1:0] bwl_w;
        reg [NWARP-1:0] pa_r, ph_r, tz_r, bz_r; reg [4:0] tl_r;
        reg [NWARP-1:0] tl_nz;
        always @* for (int w = 0; w < NWARP; w++) tl_nz[w] = (tlw[w] != 4'd0);
        wire [NWARP-1:0] isw = x_valid ? (NWARP'(1) << x_w) : '0;
        always @(posedge clk) begin
            if (rst_p) begin for (int w = 0; w < NWARP; w++) tlw[w] <= 4'd0; bwl_d <= 1'b0; prof_ev <= '0; end
            else begin
                bwl_d <= bw_tex & tex_last;
                for (int w = 0; w < NWARP; w++)
                    tlw[w] <= tlw[w] + 4'(tmw_v && tmw_d[TMW-1 -: WW] == WW'(w)) - 4'(bwl_d && bwl_w == WW'(w));
                prof_ev <= {x_valid, popw(pa_r & ph_r & tz_r & ~isw), popw(pa_r & ph_r & ~tz_r & ~isw), popw(pa_r & ~ph_r), popw(bz_r), tl_r};
            end
            bwl_w <= tm_w;
            pa_r <= pa_v; ph_r <= ph_v; tz_r <= tl_nz; bz_r <= busy_v; tl_r <= 5'(tex_live);
        end
    end else begin : NPRF
        always @(posedge clk) prof_ev <= '0;
    end endgenerate
endmodule
`default_nettype wire
