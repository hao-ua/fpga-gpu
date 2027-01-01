// da_gcmd — board A's dispatcher, the geometry stage's command port (a_geom): holds the port's registers and applies the
// geometry operation the sequencer picked (g_op: 0 frame, 1 load, 2 uniforms, 3 attribute, 4 state, 5 draw) from the
// command's fields, and starts A's render side for a forwarded FLUSH.
//   s_gwait (level): a geometry command waits for what it needs. gw_ok answers (level, registered): every geometry
//   command waits for g_busy low (the geometry side); a FRAME_BEGIN also for g_fb_ok (its bank is not being streamed).
//   Draws overlap: a DRAW waits for g_draw_ok only, VS_UNIFORMS / VERTEX_ATTR for !g_copy_busy (they write shadows),
//   VS_STATE for nothing (the DRAW snapshots it); VS_PROGRAM and FRAME_BEGIN still drain (g_busy). In the cycle gw_ok
//   is seen the operation is applied: one-cycle strobes (g_frame, g_ld_start, g_ad_we / g_ac_we, g_st_we, g_dr_start)
//   with their data registers.
//   s_guni (level): the uniform words are taken from the entry reader's stream (take_uni with wcur), four per
//   uniform -> one parameter write (g_param_we with g_param_idx / g_param_data).
//   s_grwait (level): a forwarded FLUSH waits for the geometry, its memory writes and the previous stream (g_busy,
//   g_mem_ok, g_rbusy), then
//   g_render (one cycle) starts the render side with the frame's values from the FLUSH's fields; not when the FLUSH
//   is dead (fl_dead || sync_go: the sequencer raises the error).
`default_nettype none
module da_gcmd (
    input  wire          clk, rst,
    // the sequencer's phase, its operation and the looked-up buffer base (bytes)
    input  wire          s_gwait, s_guni, s_grwait,
    input  wire [2:0]    g_op,
    input  wire [29:0]   g_base,
    output reg           gw_ok,
    // the command's fields and the body word stream
    input  wire [3:0]    nf,
    input  wire [479:0]  fld,
    input  wire [31:0]   wcur,
    input  wire          take_uni,
    // the render monitor / the link port: the FLUSH waiting here has no frame on B any more
    input  wire          fl_dead, sync_go,
    // the transfer engine (idle: no write of A's memory is still on its way)
    input  wire          x_busy, x_cmd_valid,
    // the geometry stage
    input  wire          g_busy, g_rbusy, g_fb_ok, g_draw_ok, g_copy_busy,
    input  wire          g_mem_ok,               // level: the geometry's records and bin lists are all in the DDR
    output reg           g_render,
    output reg           g_frame, g_ld_start, g_param_we, g_ad_we, g_ac_we, g_st_we, g_dr_start,
    output reg  [28:0]   g_ld_addr,
    output reg  [29:0]   g_ad_base, g_ad_stride, g_ad_off,   // bytes (VERTEX_ATTR: the buffer's base; stride, offset)
    output reg  [29:0]   g_dr_idx_base,         // byte address of index 0 (DRAW)
    output reg  [2:0]    g_ad_type,             // attr_conv type code
    output reg           g_ad_norm,
    output reg  [11:0]   g_ld_len, g_st_w, g_st_h,
    output reg  [7:0]    g_param_idx, g_st_fsmask,
    output reg  [95:0]   g_param_data, g_ac_const, g_st_vp,
    output reg  [95:0]   g_st_gb,                // {gyhi, gylo, gxhi, gxlo}: the guard band's NDC bounds (VS_STATE words 9..12)
    output reg  [47:0]   g_st_z,                 // {zo, zs}: the depth range (VS_STATE words 7, 8)
    output reg  [47:0]   g_st_sc,                // {y1, x1, y0, x0}, 12 bits each: the draw's rectangle [x0, x1) x [y0, y1) in pixels — its
                                                 // scissor box cut to the target (VS_STATE words 13, 14 when the command has them,
                                                 // else the whole target; x1 / y1 never beyond the target)
    output reg  [3:0]    g_ad_idx, g_ac_idx,
    output reg           g_ad_en, g_st_cw, g_dr_indexed, g_dr_u8,
    output reg           g_st_z0,                // VS_STATE word 4 bit 24: the clip volume 0 <= z <= w (depth reversed by the library)
    output reg  [3:0]    g_st_zc,                // VS_STATE word 4 [28:25]: the draw's coarse-depth flags {INV, STRICT, CULL, OCC} (a promise
                                                 //   about its depth state, a_render's coarse depth; 0 = A culls nothing of the draw)
    output reg           g_st_lazy,              // VS_STATE word 4 bit 29: TRI items only in bands where a quad follows
    output reg           g_cz_d16,               // with g_render, from the FLUSH: the depth attachment has 16 bits
    output reg  [23:0]   g_cz_init,              //   the depth every pixel starts the frame with, the largest when unknown (loaded)
    output reg           g_skip,                 //   FLUSH flags bit 10: bands with nothing binned that the clear does not reach are not walked
    output reg           g_cl_any,               //   the clear writes something B keeps in its DDR: colour with a non-zero mask, or depth /
                                                 //   stencil (a non-zero mask) into a depth-stencil image
    output reg           g_cl_sc,                //   the clear is scissored: rows g_cl_y0 <= y < g_cl_y1 (the FLUSH's box, as B reads it)
    output reg  [12:0]   g_cl_y0, g_cl_y1,
    output reg  [2:0]    g_ad_size, g_dr_mode,
    output reg  [31:0]   g_dr_first, g_dr_count,
    output reg  [1:0]    g_st_cull,
    output reg  [6:0]    g_st_lw,                // the line width (pixels, Q10)
    output reg  [12:0]   g_st_did,
    // profile: cycles a geometry command waited
    output reg  [31:0]   c_gwait
);
    (* keep = "true" *) reg rst_q = 1'b1;                      // the part's own copy
    always @(posedge clk) rst_q <= rst;

    wire [31:0]  f [0:14];                          // the command's fixed fields
    generate for (genvar gk = 0; gk < 15; gk = gk + 1) begin : FI
        assign f[gk] = fld[gk*32 +: 32];
    end endgenerate
    // VS_STATE's rectangle, words 13 {y0, x0} and 14 {y1, x1} (16 bits each, as the draw state's scissor words): x1 / y1
    // cut to the target of the same command (word 5), a start beyond 4 095 held there (an empty rectangle: nothing drawn)
    wire [11:0]  sc_x0c = (f[13][15:12] != 4'd0) ? 12'hFFF : f[13][11:0];
    wire [11:0]  sc_y0c = (f[13][31:28] != 4'd0) ? 12'hFFF : f[13][27:16];
    wire [11:0]  sc_x1c = (f[14][15:0]  > {4'd0, f[5][11:0]})  ? f[5][11:0]  : f[14][11:0];
    wire [11:0]  sc_y1c = (f[14][31:16] > {4'd0, f[5][27:16]}) ? f[5][27:16] : f[14][27:16];

    // the D_GWAIT condition as a register (timing at 120 MHz: the geometry's busy — an OR over the vertex core's warps and
    // stages — would sit in the clock enable of every register loaded in D_GWAIT): it holds the previous cycle's condition
    // while in D_GWAIT, so a geometry command fires one cycle later (a few per frame) and never on a stale g_op
    // a geometry command that READS A's memory (a DRAW's indices and vertices, a program LOAD) waits for the transfer engine
    // to be idle as well: WRITE_BUFFER's last data words go to xfer_lin, whose burst FIFO can still hold up to 14 bursts of
    // them when the dispatcher reaches the next command, and a DRAW fetching the end of that buffer would read what the
    // streaming ring held before (one-frame phantom triangles). The write-after-read direction waits for the geometry in
    // the sequencer's D_XCMD.
    wire x_idle = !x_busy && !x_cmd_valid;
    wire gw_c = (g_op == 3'd0) ? (!g_busy && g_fb_ok) : (g_op == 3'd1) ? (!g_busy && x_idle) :
                (g_op == 3'd2 || g_op == 3'd3) ? !g_copy_busy : (g_op == 3'd4) ? 1'b1 : (g_draw_ok && x_idle);
    always @(posedge clk) gw_ok <= ~rst_q & s_gwait & gw_c;
    reg  [1:0]   uni_k;                             // uniform word 0..3 being packed

    always @(posedge clk) begin
        g_frame <= 1'b0; g_ld_start <= 1'b0; g_param_we <= 1'b0; g_ad_we <= 1'b0; g_ac_we <= 1'b0; g_st_we <= 1'b0; g_dr_start <= 1'b0;
        g_render <= 1'b0;
        if (rst_q) begin
            c_gwait <= 0;
        end else begin
            if (s_gwait) c_gwait <= c_gwait + 1;                                       // a geometry command waits for the stage (draw / load / uniforms)

            // ---- geometry commands: wait for what each needs, then apply (FRAME / load wait for their completion); a frame
            //      begin also waits until the bank it takes is no longer being streamed (g_fb_ok)
            if (s_gwait) begin
                if (gw_ok) begin                                          // (gw_c, registered: see its declaration)
                    case (g_op)
                        3'd0: begin g_frame <= 1'b1; end
                        3'd1: begin g_ld_start <= 1'b1; g_ld_addr <= 29'((g_base + f[1][29:0]) >> 2); g_ld_len <= f[2][11:0]; end   // bytes -> words
                        3'd2: begin g_param_idx <= f[0][7:0]; uni_k <= 2'd0; end
                        3'd3: begin
                            g_ad_we <= 1'b1; g_ac_we <= 1'b1; g_ad_idx <= f[0][3:0]; g_ac_idx <= f[0][3:0]; g_ad_en <= f[0][8];
                            g_ad_size <= f[0][18:16]; g_ad_type <= f[0][22:20]; g_ad_norm <= f[0][24];
                            g_ad_base <= g_base; g_ad_stride <= f[2][29:0]; g_ad_off <= f[3][29:0];
                            g_ac_const <= {f[7][23:0], f[6][23:0], f[5][23:0], f[4][23:0]};
                        end
                        3'd4: begin
                            g_st_we <= 1'b1; g_st_vp <= {f[3][23:0], f[2][23:0], f[1][23:0], f[0][23:0]}; g_st_z <= {f[8][23:0], f[7][23:0]};
                            g_st_gb <= {f[12][23:0], f[11][23:0], f[10][23:0], f[9][23:0]};
                            g_st_cull <= f[4][1:0]; g_st_cw <= f[4][8]; g_st_z0 <= f[4][24]; g_st_lw <= f[4][15:9]; g_st_fsmask <= f[4][23:16];
                            g_st_zc <= f[4][28:25]; g_st_lazy <= f[4][29];
                            g_st_w <= f[5][11:0]; g_st_h <= f[5][27:16]; g_st_did <= f[6][12:0];
                            g_st_sc <= (nf == 4'd15) ? {sc_y1c, sc_x1c, sc_y0c, sc_x0c} : {f[5][27:16], f[5][11:0], 12'd0, 12'd0};
                        end
                        default: begin
                            g_dr_start <= 1'b1; g_dr_mode <= f[0][2:0]; g_dr_indexed <= f[0][8]; g_dr_u8 <= f[0][16];
                            g_dr_idx_base <= g_base + f[2][29:0];
                            g_dr_first <= f[3]; g_dr_count <= f[4];
                        end
                    endcase
                end
            end
            // a forwarded FLUSH: B runs the frame from the render stream, which A's render side now produces from the
            // frame's bank once the geometry has drained and the previous stream has ended
            // a FLUSH forwarded before a SYNC has no frame on B any more: it is not streamed
            if (s_grwait) begin
                if (fl_dead || sync_go) begin
                end else if (!g_busy && !g_rbusy && g_mem_ok) begin
                    g_render <= 1'b1;
                    // the frame's starting depth for the coarse depth (as board B starts its bands, b_rop): the clear
                    // depth when no depth-stencil image is attached or the clear covers it unscissored, else unknown
                    // (the largest)
                    g_cz_d16 <= f[0][25];
                    g_cz_init <= (f[6][15:0] == 16'h0 || (f[0][23] && !f[0][17])) ? f[3][23:0] : (f[0][25] ? 24'h00FFFF : 24'hFFFFFF);
                    // the bands the walk may leave out: nothing binned and nothing of the clear that B writes back
                    g_skip <= f[0][26];
                    g_cl_any <= (f[0][16] && f[0][21:18] != 4'h0) ||
                                (f[6][15:0] != 16'h0 && (f[0][23] || (f[0][24] && f[6][23:16] != 8'h0)));
                    g_cl_sc <= f[0][17]; g_cl_y0 <= f[4][28:16]; g_cl_y1 <= f[5][28:16];
                end
            end
            if (s_guni) begin                                   // 4 body words per uniform -> one param write
                if (take_uni) begin
                    g_param_data[uni_k*24 +: 24] <= wcur[23:0]; uni_k <= uni_k + 1'b1;
                    if (uni_k == 2'd3) g_param_we <= 1'b1;
                end
                if (g_param_we) g_param_idx <= g_param_idx + 1'b1;
            end
        end
    end
endmodule
`default_nettype wire
