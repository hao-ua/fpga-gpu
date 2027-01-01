// cb_pkg — board B command processor (fb_cmd_b): the codes and pure helpers its parts share.
`ifndef CB_PKG_SV
`define CB_PKG_SV
package cb_pkg;
    import img_pkg::*;
    import fb_pkg::*;
    localparam [1:0] OP_WRITE = 2'd0, OP_READ = 2'd1, OP_MEMTEST = 2'd2;          // xfer_lin operations
    localparam [1:0] XF_COPY = 2'd0, XF_FILL = 2'd1, XF_READ = 2'd2;              // img_xfer operations
    // transfer formats of WRITE / READ / FILL_IMAGE
    localparam [7:0] TF_RAW = 8'h00, TF_RGBA = 8'h01, TF_BGRA = 8'h02, TF_BGRX = 8'h03, TF_565 = 8'h04,
                     TF_RGB = 8'h0A, TF_BGR = 8'h0B;

    // the number of body words a command's checks need before it executes
    function automatic [3:0] nfields(input [7:0] t);
        case (t)
            T_SET_MODE, T_FENCE, T_DESTROY, T_SET_PALETTE, T_CURSOR, T_CURSOR_POS, T_DRAW_STATE: nfields = 4'd1;
            T_PRESENT, T_MEM_WRITE, T_WRITE_BUFFER: nfields = 4'd2;
            T_CREATE_BUFFER:                        nfields = 4'd3;
            T_MEM_READ, T_READ_BUFFER:              nfields = 4'd4;
            T_MEMTEST, T_CREATE_IMAGE, T_FILL_IMAGE: nfields = 4'd5;
            T_WRITE_IMAGE:                          nfields = 4'd6;
            T_READ_IMAGE, T_FLUSH:                  nfields = 4'd7;
            T_COPY_IMAGE:                           nfields = 4'd9;
            default:                                nfields = 4'd0;
        endcase
    endfunction
    // CURSOR: the field count depends on the op in its first field
    function automatic [3:0] cur_nf(input [7:0] op);
        case (op)
            CUR_SHAPE, CUR_MOVE: cur_nf = 4'd2;
            CUR_SHOW:            cur_nf = 4'd3;
            default:             cur_nf = 4'd1;
        endcase
    endfunction
    // floor(log2(m)) for m = 1 .. 8191
    function automatic [3:0] flog2(input [12:0] m);
        flog2 = 0;
        for (int i = 0; i < 13; i++) if (m[i]) flog2 = 4'(i);
    endfunction
    // descriptor storage format -> engine code (0 RGBA8, 1 RGB565, 2 P8) and log2 bytes per pixel
    // (RGBA4444 / RGBA5551: 2 bytes per pixel, moved as RGB565 by the engines — RAW transfers only)
    function automatic bit raw_only(input [5:0] fmt);
        raw_only = (fmt == FMT_P8) || (fmt == FMT_RGBA4444) || (fmt == FMT_RGBA5551) || (fmt == FMT_D24S8);
    endfunction
    function automatic bit rt_fmt_ok(input [5:0] fmt);           // colour-renderable (FLUSH targets)
        rt_fmt_ok = (fmt == FMT_RGBA8) || (fmt == FMT_RGB565) || (fmt == FMT_RGBA4444) || (fmt == FMT_RGBA5551);
    endfunction
    function automatic [1:0] sf_of(input [5:0] fmt);
        sf_of = (fmt == FMT_RGB565 || fmt == FMT_RGBA4444 || fmt == FMT_RGBA5551) ? 2'd1 : (fmt == FMT_P8) ? 2'd2 : 2'd0;
    endfunction
    function automatic [1:0] bl_of(input [5:0] fmt);
        bl_of = (fmt == FMT_RGB565 || fmt == FMT_RGBA4444 || fmt == FMT_RGBA5551) ? 2'd1 : (fmt == FMT_P8) ? 2'd0 : 2'd2;
    endfunction
    // TMU format code (tmu24): 0 RGBA8, 1 RGBA4444, 2 RGBA5551, 3 RGB565
    function automatic [1:0] tmu_fmt(input [5:0] fmt);
        tmu_fmt = (fmt == FMT_RGBA4444) ? 2'd1 : (fmt == FMT_RGBA5551) ? 2'd2 : (fmt == FMT_RGB565) ? 2'd3 : 2'd0;
    endfunction
    function automatic bit tf_known(input [7:0] t);
        tf_known = (t == TF_RAW) || (t == TF_RGBA) || (t == TF_BGRA) || (t == TF_BGRX) || (t == TF_565) ||
                   (t == TF_RGB) || (t == TF_BGR);
    endfunction
    // v * bytes per pixel (1..4) by shifts and one add (no wide multiplier in one cycle)
    function automatic [31:0] mul_bpp(input [31:0] v, input [2:0] n);
        case (n)
            3'd1:    mul_bpp = v;
            3'd2:    mul_bpp = v << 1;
            3'd3:    mul_bpp = (v << 1) + v;
            default: mul_bpp = v << 2;
        endcase
    endfunction
    function automatic [2:0] tbpp_of(input [7:0] t, input [5:0] fmt);
        case (t)
            TF_RAW:         tbpp_of = 3'd1 << bl_of(fmt);
            TF_565:         tbpp_of = 3'd2;
            TF_RGB, TF_BGR: tbpp_of = 3'd3;
            default:        tbpp_of = 3'd4;
        endcase
    endfunction
endpackage
`endif
