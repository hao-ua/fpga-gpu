// rop_ldcell — the band cell of one loaded pixel (combinational; used by the band load in rop_band and by the
// preload in rop_preload, twice each: a cell is a pixel pair): colour = the clear colour, through the clear's colour
// mask, over the loaded colour inside the clear's scissor box, else the loaded colour; depth and stencil = the loaded
// depth-stencil word, or the clear values where cleared / when no depth-stencil image is attached. Every sample of
// the pixel gets the same value.
`default_nettype none
module rop_ldcell #(
    parameter int CW      = 13,
    parameter int SAMPLES = 1
)(
    input  wire signed [CW-1:0] x, y,            // the pixel
    input  wire [31:0] c,                         // its loaded colour as the cell keeps it ({R, G, B, A} bytes)
    input  wire [31:0] dsw,                       // its loaded depth-stencil word {stencil, depth}
    input  wire        ds_en,                     // a depth-stencil image is attached
    // the clear of the pass
    input  wire [51:0] clear_c16,
    input  wire        clear_dither,
    input  wire [3:0]  clear_cmask,
    input  wire [23:0] clear_depth,
    input  wire [7:0]  clear_stencil,
    input  wire        clear_color_en, clear_scissor_en,
    input  wire        clear_depth_en, clear_stencil_en,
    input  wire [7:0]  clear_smask,
    input  wire signed [CW-1:0] clear_sc_x0, clear_sc_y0, clear_sc_x1, clear_sc_y1,
    output wire [SAMPLES*rop_pkg::CELLW-1:0] px   // the pixel's half of the cell: SAMPLES x {stencil, depth, colour}
);
    import rop_pkg::*;
    localparam int NS = SAMPLES;
    // inside the clear's scissor box (or no box)
    wire        ib    = ~clear_scissor_en | (x >= clear_sc_x0 && x < clear_sc_x1 && y >= clear_sc_y0 && y < clear_sc_y1);
    wire [31:0] ccm32 = {{8{clear_cmask[3]}},{8{clear_cmask[2]}},{8{clear_cmask[1]}},{8{clear_cmask[0]}}};
    wire [31:0] dcl   = dclear_px(x[1:0], y[1:0], clear_dither, clear_c16);   // the clear colour at the pixel
    wire [31:0] col   = (clear_color_en & ib) ? ((dcl & ccm32) | (c & ~ccm32)) : c;
    wire [23:0] dep   = ds_en ? ((clear_depth_en & ib) ? clear_depth : dsw[23:0]) : clear_depth;
    wire [7:0]  st    = ds_en ? ((clear_stencil_en & ib) ? ((clear_stencil & clear_smask) | (dsw[31:24] & ~clear_smask)) : dsw[31:24])
                              : clear_stencil;
    assign px = {NS{ {st, dep, col} }};
endmodule
`default_nettype wire
