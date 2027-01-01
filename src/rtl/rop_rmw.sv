// rop_rmw — the read-modify-write pipe of the band being rendered (a part of b_rop). Per fragment pair, in spec
// order: scissor -> stencil -> depth -> blend -> dither -> colour mask -> write of the merged cell.
// Stages: accept (the render bank's port A reads the pair's cell) -> v0 (the cell on rd_a — the clear cell when it
// is not of the bank's epoch —, the blend starts) -> v1 (stencil / depth decision) -> v2 .. v5 -> v6 (port A writes
// the merged cell; pixel_blend_b has 6 stages, its result lands with v6). Lanes NL2 = 2 x SAMPLES: lane p*NS + s =
// pixel p of the pair, sample s. Accept waits while v6 writes, while the band set-up writes the bank, and while the
// pair's cell is in flight in v0 .. v5 (haz: a register, computed a cycle ahead from the address the back end
// presents next).
`default_nettype none
module rop_rmw #(
    parameter int CW      = 13,
    parameter int CELLS   = 2560,
    parameter int SAMPLES = 1
)(
    input  wire        clk, rst,
    input  wire [1:0]  fmt,                       // render-target format (tmu24 codes)
    // the draw's state (levels; they change only while the pipe is empty)
    input  wire        scissor_en,
    input  wire signed [CW-1:0] sc_x0, sc_y0, sc_x1, sc_y1,
    input  wire        stencil_en,
    input  wire [2:0]  stencil_func,      stencil_func_back,
    input  wire [7:0]  stencil_ref,       stencil_ref_back,
    input  wire [7:0]  stencil_vmask,     stencil_vmask_back,
    input  wire [7:0]  stencil_wmask,     stencil_wmask_back,
    input  wire [2:0]  op_sfail,  op_dpfail,  op_dppass,
    input  wire [2:0]  op_sfail_back, op_dpfail_back, op_dppass_back,
    input  wire        depth_test_en, depth_mask,
    input  wire [2:0]  depth_func,
    input  wire        blend_en,
    input  wire [3:0]  blend_src_factor, blend_dst_factor, blend_src_factor_a, blend_dst_factor_a,
    input  wire [2:0]  blend_op, blend_op_a,
    input  wire [51:0] blend_c16,
    input  wire [25:0] blend_ca,
    input  wire [3:0]  color_mask,
    input  wire        dither_en,
    // the clear values a never-written cell of a fast-cleared band reads as
    input  wire [51:0] clear_c16,
    input  wire        clear_dither,
    input  wire [23:0] clear_depth,
    input  wire [7:0]  clear_stencil,
    // rop_band (levels): the band is set up (fragments are taken); its set-up writes the render bank this cycle; the
    // render bank's epoch. band_y0 / nl only bound the simulation check of an accepted fragment's row
    input  wire        run,
    input  wire        su_we,
    input  wire [rop_pkg::EPOCHW-1:0] ep_r,
    input  wire [10:0] band_y0,
    input  wire [3:0]  nl,
    // the fragment pair (valid / ready): frag_x even, frag_pv the pixels present; frag_addr its cell, frag_addr_n the
    // cell the back end presents next cycle
    input  wire        frag_valid,
    input  wire [1:0]  frag_pv,
    input  wire signed [CW-1:0] frag_x, frag_y,
    input  wire [2*52-1:0] frag_c16,
    input  wire [2*26-1:0] frag_sa,
    input  wire [2*SAMPLES*24-1:0] frag_z,
    input  wire [2*SAMPLES-1:0]    frag_scov,
    input  wire        frag_front,
    output wire        frag_ready,
    input  wire [$clog2(CELLS)-1:0] frag_addr, frag_addr_n,
    // rop_banks, port A of the render bank: accept reads cell frag_addr (rd_a the cycle after); v6 writes
    // pipe_wr_word to cell s6_addr
    output wire        accept,
    input  wire [2*SAMPLES*rop_pkg::CELLW+rop_pkg::EPOCHW-1:0] rd_a,
    output wire        v6_o,
    output wire [$clog2(CELLS)-1:0] s6_addr_o,
    output wire [2*SAMPLES*rop_pkg::CELLW+rop_pkg::EPOCHW-1:0] pipe_wr_word,
    // levels: no pair in v0 .. v6; that, and no set-up write
    output wire        pipe_empty,
    output wire        rmw_idle
);
    import rop_pkg::*;
    localparam int NS    = SAMPLES;
    localparam int AW    = $clog2(CELLS);
    localparam int PW    = NS*CELLW;                // one pixel
    localparam int P2W   = 2*PW;                    // one cell = the pair {pixel 1, pixel 0}
    localparam int NL2   = 2*NS;                    // merge lanes: lane p*NS + s = pixel p, sample s
    // the part's own reset register: one cycle behind the input
    (* max_fanout = 64 *) reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;

    function automatic cmp(input [2:0] f, input [DW-1:0] a, b);
        case (f) 3'd0:cmp=0; 3'd1:cmp=(a<b); 3'd2:cmp=(a==b); 3'd3:cmp=(a<=b);
                 3'd4:cmp=(a>b); 3'd5:cmp=(a!=b); 3'd6:cmp=(a>=b); default:cmp=1; endcase
    endfunction
    function automatic cmp8(input [2:0] f, input [7:0] a, b);
        case (f) 3'd0:cmp8=0; 3'd1:cmp8=(a<b); 3'd2:cmp8=(a==b); 3'd3:cmp8=(a<=b);
                 3'd4:cmp8=(a>b); 3'd5:cmp8=(a!=b); 3'd6:cmp8=(a>=b); default:cmp8=1; endcase
    endfunction
    function automatic [7:0] sop(input [2:0] o, input [7:0] s, ref8);
        case (o) 3'd0:sop=s; 3'd1:sop=0; 3'd2:sop=ref8;
                 3'd3:sop=(s==8'hff)?8'hff:s+8'd1; 3'd4:sop=(s==0)?8'd0:s-8'd1;
                 3'd5:sop=~s; 3'd6:sop=s+8'd1; default:sop=s-8'd1; endcase
    endfunction
    // the clear colour at pixel (x, y)
    function automatic [31:0] dclear(input [CW-1:0] x, input [CW-1:0] y);
        dclear = dclear_px(x[1:0], y[1:0], clear_dither, clear_c16);
    endfunction

    reg [CW-1:0] s0_x, s0_y;                                    // the pair in v0 (its even x: its clear colours)
    function automatic [PW-1:0] clear_px(input [CW-1:0] x, y);  // a never-written pixel of a fast-cleared band
        clear_px = {NS{ {clear_stencil, clear_depth, dclear(x, y)} }};
    endfunction
    wire [P2W-1:0] clear_cell = {clear_px(s0_x + 1'b1, s0_y), clear_px(s0_x, s0_y)};
    wire           rd_hit  = (rd_a[P2W +: EPOCHW] == ep_r);
    wire [P2W-1:0] rd_eff  = rd_hit ? rd_a[P2W-1:0] : clear_cell;

    // ---- RMW pipeline: accept -> v0 .. v6 (write) ----
    reg v0, v1, v2, v3, v4, v5, v6;
    reg [AW-1:0] s0_addr, s1_addr, s2_addr, s3_addr, s4_addr, s5_addr, s6_addr;
    // lanes NL2 = 2 x NS: lane p*NS + s = pixel p of the pair, sample s (the cell is pixel-major: lane l at [l*CELLW +: CELLW])
    reg [DW-1:0] s0_fz [0:NL2-1], s1_fz [0:NL2-1], s2_fz [0:NL2-1], s3_fz [0:NL2-1], s4_fz [0:NL2-1], s5_fz [0:NL2-1], s6_fz [0:NL2-1];
    reg [NL2-1:0] s0_scov, s1_scov;               // a pixel not present / outside the scissor has no covered samples
    reg [51:0]   s0_c16 [0:1]; reg [25:0] s0_sa [0:1];
    reg [3:0]    s0_t [0:1];
    reg          s0_ff, s1_ff;
    reg [NL2-1:0] s2_cw, s3_cw, s4_cw, s5_cw, s6_cw;
    reg [7:0]    s2_sten [0:NL2-1], s3_sten [0:NL2-1], s4_sten [0:NL2-1], s5_sten [0:NL2-1], s6_sten [0:NL2-1];
    reg [DW-1:0] s2_keepz [0:NL2-1], s3_keepz [0:NL2-1], s4_keepz [0:NL2-1], s5_keepz [0:NL2-1], s6_keepz [0:NL2-1];
    reg [31:0]   s2_keepc [0:NL2-1], s3_keepc [0:NL2-1], s4_keepc [0:NL2-1], s5_keepc [0:NL2-1], s6_keepc [0:NL2-1];
    reg [P2W-1:0] rd_eff_r;
    wire signed [CW-1:0] frag_x1 = frag_x + 1'b1;
    wire in_sc_y = (frag_y>=sc_y0 && frag_y<sc_y1);
    wire [1:0] in_scissor = {~scissor_en | (frag_x1>=sc_x0 && frag_x1<sc_x1 && in_sc_y), ~scissor_en | (frag_x>=sc_x0 && frag_x<sc_x1 && in_sc_y)};
    wire [1:0] pv_eff = frag_pv & in_scissor;     // the pixels that enter the pipe
    // haz: the fragment's cell is in stages 0..5 (a read-modify-write in flight). A REGISTER, computed a cycle ahead from
    // frag_addr_n against the stages as they will stand next cycle: the fragment accepted now in stage 0, stages 0..4 moved
    // up one (the pipeline shifts every cycle; the valid bits gate). Exact: haz_r at t+1 == the direct compare at t+1.
    reg  haz_r;
    wire accept_pipe;
    always @(posedge clk) begin
        if (rst_q) haz_r <= 1'b0;
        else haz_r <= (accept_pipe && (frag_addr_n==frag_addr)) || (v0 && (frag_addr_n==s0_addr)) || (v1 && (frag_addr_n==s1_addr)) ||
                      (v2 && (frag_addr_n==s2_addr)) || (v3 && (frag_addr_n==s3_addr)) || (v4 && (frag_addr_n==s4_addr));
    end
    wire haz = haz_r;
    wire accept_ok = ~v6 & ~su_we & ~haz;
    assign frag_ready = run & ((pv_eff != 2'b00) ? accept_ok : 1'b1);
    assign accept_pipe = run & frag_valid & (pv_eff != 2'b00) & accept_ok;
    // synthesis translate_off
    always @(posedge clk) if (!rst_q) begin
        if (accept_pipe && (frag_y < $signed({2'b0,band_y0}) || frag_y >= $signed({2'b0,band_y0}) + $signed({9'd0, nl})))
            $fatal(1, "b_rop: accepted fragment y=%0d outside band [%0d,%0d)", frag_y, band_y0, band_y0+nl);
        if (frag_valid && frag_x[0]) $fatal(1, "b_rop: a fragment pair with an odd x (%0d)", frag_x);
    end
    // synthesis translate_on
    assign pipe_empty = ~v0 & ~v1 & ~v2 & ~v3 & ~v4 & ~v5 & ~v6;
    assign rmw_idle   = pipe_empty & ~su_we;
    assign accept     = accept_pipe;
    assign v6_o       = v6;
    assign s6_addr_o  = s6_addr;

    wire [2:0] sfn  = s1_ff ? stencil_func   : stencil_func_back;
    wire [7:0] sref = s1_ff ? stencil_ref    : stencil_ref_back;
    wire [7:0] svm  = s1_ff ? stencil_vmask  : stencil_vmask_back;
    wire [7:0] swm  = s1_ff ? stencil_wmask  : stencil_wmask_back;
    wire [2:0] osf  = s1_ff ? op_sfail       : op_sfail_back;
    wire [2:0] odpf = s1_ff ? op_dpfail      : op_dpfail_back;
    wire [2:0] odpp = s1_ff ? op_dppass      : op_dppass_back;

    wire [31:0] blend_final_s [0:NL2-1];
    wire [7:0]  new_sten_s    [0:NL2-1];
    wire        cw_s          [0:NL2-1];
    assign pipe_wr_word[P2W +: EPOCHW] = ep_r;
    genvar gs;
    generate for (gs=0; gs<NL2; gs=gs+1) begin : LANE
        localparam int GP = gs / NS;                                 // the lane's pixel of the pair
        wire [31:0]   rd_color = rd_eff[gs*CELLW       +: 32];      // blend destination: live in v0
        wire [DW-1:0] rd_depth = rd_eff_r[gs*CELLW+32    +: DW];
        wire [7:0]    rd_sten  = rd_eff_r[gs*CELLW+32+DW +: 8];
        wire spass = ~stencil_en | cmp8(sfn, sref & svm, rd_sten & svm);
        wire dpass = ~depth_test_en | cmp(depth_func, s1_fz[gs], rd_depth);
        wire [2:0] sop_sel = spass ? (dpass ? odpp : odpf) : osf;
        wire [7:0] sop_raw = sop(sop_sel, rd_sten, sref);
        wire [7:0] sten_new = stencil_en ? ((sop_raw & swm)|(rd_sten & ~swm)) : rd_sten;
        assign cw_s[gs]       = s1_scov[gs] & spass & dpass;
        assign new_sten_s[gs] = s1_scov[gs] ? sten_new : rd_sten;
        pixel_blend_b u_pb (.clk, .fmt, .src_c16(s0_c16[GP]), .src_alpha(s0_sa[GP]), .dst_color(rd_color), .blend_c16, .blend_ca,
            .enable(blend_en), .src_factor(blend_src_factor), .dst_factor(blend_dst_factor),
            .src_factor_a(blend_src_factor_a), .dst_factor_a(blend_dst_factor_a),
            .op(blend_op), .op_a(blend_op_a), .mask(color_mask), .dith(s0_t[GP]), .final_color(blend_final_s[gs]));
        assign pipe_wr_word[gs*CELLW +: CELLW] = { s6_sten[gs],
                                                   (s6_cw[gs] & depth_mask) ? s6_fz[gs] : s6_keepz[gs],
                                                   s6_cw[gs] ? blend_final_s[gs] : s6_keepc[gs] };
    end endgenerate

    integer k;
    always @(posedge clk) begin
        if (rst_q) begin v0<=1'b0; v1<=1'b0; v2<=1'b0; v3<=1'b0; v4<=1'b0; v5<=1'b0; v6<=1'b0; end
        else begin
            v0 <= accept_pipe;
            if (accept_pipe) begin
                s0_addr<=frag_addr; s0_ff<=frag_front; s0_x<=frag_x; s0_y<=frag_y;
                for (int p = 0; p < 2; p++) begin
                    s0_c16[p]<=frag_c16[p*52 +: 52]; s0_sa[p]<=frag_sa[p*26 +: 26];
                    s0_t[p]<=dither_en ? bayer(frag_y[1:0], {frag_x[1], 1'(p)}) : 4'd0;   // (x + p)[1:0] of the even x
                    for (k=0;k<NS;k=k+1) begin s0_fz[p*NS+k]<=frag_z[(p*NS+k)*DW +: DW]; s0_scov[p*NS+k]<=frag_scov[p*NS+k] & pv_eff[p]; end
                end
            end
            v1 <= v0;
            if (v0) begin
                rd_eff_r<=rd_eff; s1_addr<=s0_addr; s1_scov<=s0_scov; s1_ff<=s0_ff;
                for (k=0;k<NL2;k=k+1) s1_fz[k]<=s0_fz[k];
            end
            v2 <= v1;
            if (v1) begin
                s2_addr<=s1_addr;
                for (k=0;k<NL2;k=k+1) begin
                    s2_cw[k]<=cw_s[k]; s2_sten[k]<=new_sten_s[k]; s2_fz[k]<=s1_fz[k];
                    s2_keepz[k]<=rd_eff_r[k*CELLW+32 +: DW]; s2_keepc[k]<=rd_eff_r[k*CELLW +: 32];
                end
            end
            v3 <= v2; v4 <= v3; v5 <= v4; v6 <= v5;
            s3_addr<=s2_addr; s4_addr<=s3_addr; s5_addr<=s4_addr; s6_addr<=s5_addr;
            s3_cw<=s2_cw; s4_cw<=s3_cw; s5_cw<=s4_cw; s6_cw<=s5_cw;
            for (k=0;k<NL2;k=k+1) begin
                s3_sten[k]<=s2_sten[k]; s4_sten[k]<=s3_sten[k]; s5_sten[k]<=s4_sten[k]; s6_sten[k]<=s5_sten[k];
                s3_fz[k]<=s2_fz[k]; s4_fz[k]<=s3_fz[k]; s5_fz[k]<=s4_fz[k]; s6_fz[k]<=s5_fz[k];
                s3_keepz[k]<=s2_keepz[k]; s4_keepz[k]<=s3_keepz[k]; s5_keepz[k]<=s4_keepz[k]; s6_keepz[k]<=s5_keepz[k];
                s3_keepc[k]<=s2_keepc[k]; s4_keepc[k]<=s3_keepc[k]; s5_keepc[k]<=s4_keepc[k]; s6_keepc[k]<=s5_keepc[k];
            end
        end
    end
endmodule
`default_nettype wire
