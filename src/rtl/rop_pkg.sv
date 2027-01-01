// rop_pkg — what the parts of b_rop share: the band cell's field widths and the pure functions of the render target's
// formats (the burst addresses of a pixel group, a loaded pixel's unpacking and a flushed one's packing, the dither
// threshold, the clear colour of a pixel).
`ifndef ROP_PKG_SV
`define ROP_PKG_SV
package rop_pkg;
    localparam int DW     = 24;                     // depth bits (unorm24)
    localparam int CELLW  = 8 + DW + 32;            // one sample of a cell: {stencil, depth, colour}
    localparam int EPOCHW = 8;                      // the lazy clear's epoch, one per cell
    localparam [EPOCHW-1:0] EPOCH_MAX = {EPOCHW{1'b1}};

    // burst addresses from a row product (row = y x bursts per line, < 2^22): the colour burst of group g in the row,
    // and its i-th depth-stencil burst (two per group when the colour is 16 bits per pixel)
    function automatic [28:0] cbaddr(input [28:0] color_base, input [21:0] row, input [10:0] g);
        cbaddr = color_base + 29'(({7'd0, row} + {18'd0, g}) << 3);
    endfunction
    function automatic [28:0] dbaddr(input [28:0] ds_base, input bpp16, input [21:0] row, input [10:0] g, input [1:0] i);
        dbaddr = ds_base + 29'(({7'd0, row} + (bpp16 ? {17'd0, g, 1'b0} : {18'd0, g}) + {27'd0, i}) << 3);
    endfunction
    // loaded colour of pixel k of a burst -> the cell's {R, G, B, A} bytes (n-bit values right-aligned)
    function automatic [31:0] unpack(input [255:0] b, input [3:0] k, input [1:0] f);
        reg [15:0] h; h = b[k*16 +: 16];
        case (f)
            2'd0:    unpack = b[k[2:0]*32 +: 32];
            2'd1:    unpack = {4'd0, h[15:12], 4'd0, h[11:8], 4'd0, h[7:4], 4'd0, h[3:0]};
            2'd2:    unpack = {3'd0, h[15:11], 3'd0, h[10:6], 3'd0, h[5:1], 7'd0, h[0]};
            default: unpack = {3'd0, h[15:11], 2'd0, h[10:5], 3'd0, h[4:0], 8'd0};
        endcase
    endfunction
    function automatic [15:0] pack16(input [31:0] c, input [1:0] f);
        case (f)
            2'd1:    pack16 = {c[27:24], c[19:16], c[11:8], c[3:0]};
            2'd2:    pack16 = {c[28:24], c[20:16], c[12:8], c[0]};
            default: pack16 = {c[28:24], c[21:16], c[12:8]};
        endcase
    endfunction
    function automatic [3:0] bayer(input [1:0] yy, xx);
        case ({yy,xx})
            4'h0:bayer=0;  4'h1:bayer=8;  4'h2:bayer=2;  4'h3:bayer=10;
            4'h4:bayer=12; 4'h5:bayer=4;  4'h6:bayer=14; 4'h7:bayer=6;
            4'h8:bayer=3;  4'h9:bayer=11; 4'ha:bayer=1;  4'hb:bayer=9;
            4'hc:bayer=15; 4'hd:bayer=7;  4'he:bayer=13; default:bayer=5;
        endcase
    endfunction
    // the clear colour c16 (channel units) at a pixel whose coordinates end in x, y: floor((c + t) / 16) per channel,
    // t = the Bayer threshold when the clear dithers
    function automatic [31:0] dclear_px(input [1:0] x, input [1:0] y, input dither, input [51:0] c16);
        reg [3:0] t; reg [13:0] u;
        t = dither ? bayer(y, x) : 4'd0;
        for (int c = 0; c < 4; c++) begin
            u = {1'b0, c16[(3-c)*13 +: 13]} + {10'd0, t};
            dclear_px[(3-c)*8 +: 8] = u[11:4];
        end
    endfunction
endpackage
`endif
