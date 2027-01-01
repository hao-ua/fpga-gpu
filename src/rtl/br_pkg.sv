// br_pkg — what the parts of board B's render engine (b_render) share: the draw state of a bank and the depth / scissor
// rules that more than one part applies.
package br_pkg;
    localparam int W = 24, TW = 96, VW = 384, CW = 13;
    // the draw state of one bank (a bucket's state words 0..13, unpacked by br_dstate)
    typedef struct packed {
        logic        depth_test, depth_mask, stencil, blend, dither, scissor, po;
        logic [2:0]  depth_func;
        logic [3:0]  cmask;
        logic [1:0][7:0] sref, svm, swm;         // [1] front, [0] back
        logic [1:0][2:0] sfn, osf, odf, odp;
        logic [3:0]  bsf, bdf, bsfa, bdfa;
        logic [2:0]  bop, bopa;
        logic [51:0] bcc;                        // blend constant {R, G, B, A} in channel units
        logic [25:0] bca;                        // constant alpha in G's units [25:13], in R / B's units [12:0]
        logic [12:0] sx0, sy0, sx1, sy1;
        logic [W-1:0] pofac; logic [23:0] pounits;
        logic [28:0] prog; logic [11:0] plen; logic [6:0] nuni;
    } dst_t;
    localparam int DSW = $bits(dst_t);           // a bank's state as a port vector
    function automatic dcmp(input [2:0] f, input [23:0] a, b);     // depth test pass (as b_rop)
        case (f) 3'd0: dcmp = 0; 3'd1: dcmp = (a < b); 3'd2: dcmp = (a == b); 3'd3: dcmp = (a <= b);
                 3'd4: dcmp = (a > b); 3'd5: dcmp = (a != b); 3'd6: dcmp = (a >= b); default: dcmp = 1; endcase
    endfunction
    // the scissor test of a pixel pair (x, x + 1) at row y: the ROP's compares (signed CW-bit, as its ports read the
    // 13-bit box)
    function automatic [1:0] sc_mask(input dst_t s, input [CW-1:0] x, input [CW-1:0] y);
        reg signed [CW-1:0] xs, x1s, ys, bx0, bx1, by0, by1; reg in_y;
        xs = x; x1s = x + 1'b1; ys = y; bx0 = s.sx0; bx1 = s.sx1; by0 = s.sy0; by1 = s.sy1;
        in_y = (ys >= by0) && (ys < by1);
        sc_mask = {~s.scissor | ((x1s >= bx0) && (x1s < bx1) && in_y), ~s.scissor | ((xs >= bx0) && (xs < bx1) && in_y)};
    endfunction
    function automatic [1:0] wdir(input dst_t s);        // the depth writes of a draw: 0 none, 1 lower, 2 raise, 3 either way
        if (!s.depth_mask) wdir = 2'd0;
        else if (!s.depth_test) wdir = 2'd3;
        else case (s.depth_func) 3'd1, 3'd3: wdir = 2'd1; 3'd4, 3'd6: wdir = 2'd2; 3'd0, 3'd2: wdir = 2'd0; default: wdir = 2'd3; endcase
    endfunction
    function automatic dcompat(input [2:0] f, input [1:0] d);
        case (d) 2'd0: dcompat = 1'b1; 2'd1: dcompat = (f == 3'd0 || f == 3'd1 || f == 3'd3);
                 2'd2: dcompat = (f == 3'd0 || f == 3'd4 || f == 3'd6); default: dcompat = (f == 3'd0); endcase
    endfunction
    // reject a pixel: every depth in [lo, hi] fails func against the stored depth sd
    function automatic rejpx(input [2:0] f, input [23:0] lo, hi, sd);
        case (f)
            3'd0: rejpx = 1'b1;                                  // NEVER
            3'd2: rejpx = (lo > sd) || (hi < sd);                // EQUAL
            3'd5: rejpx = (lo == sd) && (hi == sd);              // NOTEQUAL
            3'd7: rejpx = 1'b0;                                  // ALWAYS
            default: rejpx = !dcmp(f, lo, sd) && !dcmp(f, hi, sd);   // LESS LEQUAL GREATER GEQUAL: monotone
        endcase
    endfunction
endpackage
