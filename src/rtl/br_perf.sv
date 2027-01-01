// br_perf — the render engine's cycle counters.
// Per frame: counted from go to done and latched into perf with done: 0 frame cycles, 1 flush busy (packer /
// accumulators / writer), 2 at a band change (the band queue full, or fragments waiting for their band), 3 at a draw
// change (the wait for the bank + the bucket / uniform / program load), 4 FS busy, 5 band set-up (clear / wipe /
// load), 6 the render stream empty while an item is expected (A / link bound), 7 the back end stalled by the ROP.
// perf_dc, latched with perf, splits word 3: {draw states loaded [63:32], cycles of the wait for the bank [31:0]}; the
// rest of word 3 is the loads themselves.
// frame_err: a stack violation killed a warp this frame.
// Cumulative (PROF; 24 32-bit counters since reset, word k at [k*32 +: 32], counted while a frame is in progress):
//  0 cycles          1 flush busy       2 band change       3 draw change       4 FS busy      5 band set-up
//  6 stream empty    7 ROP stall        (0..7 as perf, summed over the frames)
//  8 cycles with an issue               9 sum of warps waiting with a texture lookup outstanding
// 10 sum of warps whose head micro-op is not loaded (program fetch)       11 sum of warps waiting otherwise
// 12 sum of busy warps                 13 sum of live TEXes                14 warps launched
// 15 pixel-issuer cycles (4 per quad through quad_setup)                   16 a QUAD waits for room in the early queue
// 17 a quad that passed waits for a warp slot                              18 the texture unit holds work
// 19 the texture filter's head waits for data                              20 texture requests (quads)
// 21 sum of quads inside the texture unit (request .. result; / word 20 = the round trip)
// 22 texture DDR reads                 23 sum of texture DDR reads outstanding (/ word 22 = cycles per read)
// Every event is registered before its counter (a counter's enable never sits behind a decision chain); the core's
// events arrive two cycles late and are gated with the frame's run bit as it is then — the sums are off by a few
// cycles per frame at most. With PROF = 0 the 24 words read 0.
// All inputs are levels or strobes of the other parts, read as they are.
`default_nettype none
module br_perf #(
    parameter bit PROF = 1'b0
)(
    input  wire         clk, rst,
    input  wire         go,
    input  wire         run,                     // a frame is in progress (the sequencer is busy)
    input  wire         st_band, st_load, st_item, st_fdone,
    input  wire         st_dsw, st_dsgo,         // of st_load: the wait for the bank / a load begins
    input  wire         quad_blk,
    input  wire         sb_valid,                // the render stream's head beat is there
    input  wire         flush_busy, band_busy,
    input  wire         fs_idle, fs_out_valid, fs_out_err, fs_start,
    input  wire         st_bandwait, st_ropstall,
    input  wire         pi_run, lw_ctx,
    input  wire [21:0]  fs_pev,                  // profile events of the core
    input  wire [1:0]   tm_pev,                  // ... and of the texture unit
    input  wire         tx_req, tx_ready, tx_res_v,
    input  wire         t_en, t_rdy, t_valid,
    output reg  [255:0] perf,                    // the last frame's cycle counters (latched with done)
    output reg  [63:0]  perf_dc,
    output reg          frame_err,               // the last frame hit a stack violation (its quads were killed; with done)
    output wire [24*32-1:0] hwprof
);
    (* max_fanout = 64 *) reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;
    reg [31:0] pc [0:9]; reg ferr;               // 0..7: perf; 8, 9: perf_dc
    always @(posedge clk) begin
        if (rst_q) begin for (int i = 0; i < 10; i++) pc[i] <= 32'd0; ferr <= 1'b0; perf <= '0; perf_dc <= '0; frame_err <= 1'b0; end
        else if (go) begin for (int i = 0; i < 10; i++) pc[i] <= 32'd0; ferr <= 1'b0; end
        else if (run) begin
            pc[0] <= pc[0] + 32'd1;
            if (flush_busy) pc[1] <= pc[1] + 32'd1;
            if (st_band || st_bandwait) pc[2] <= pc[2] + 32'd1;   // the band queue full / fragments waiting for their band
            if (st_load) pc[3] <= pc[3] + 32'd1;
            if (!fs_idle) pc[4] <= pc[4] + 32'd1;
            if (band_busy) pc[5] <= pc[5] + 32'd1;
            if (st_item && !sb_valid) pc[6] <= pc[6] + 32'd1;
            if (st_ropstall) pc[7] <= pc[7] + 32'd1;
            if (st_dsw)  pc[8] <= pc[8] + 32'd1;
            if (st_dsgo) pc[9] <= pc[9] + 32'd1;
            if (fs_out_valid && fs_out_err) ferr <= 1'b1;
            if (st_fdone && !flush_busy) begin                            // with done
                for (int i = 0; i < 8; i++) perf[i*32 +: 32] <= pc[i];
                perf_dc <= {pc[9], pc[8]};
                frame_err <= ferr;
            end
        end
    end
    // tq_n = quads inside the texture unit, dq_n = its DDR reads outstanding
    generate if (PROF) begin : HWP
        reg [31:0] hp [0:23];
        reg        e_run, e_fl, e_bc, e_dc, e_fs, e_bs, e_se, e_rs, e_st, e_pi, e_eq, e_lw, e_tb, e_fw, e_rq, e_dr;
        reg [5:0]  tq_n; reg [4:0] dq_n;
        always @(posedge clk) begin
            e_run <= run; e_fl <= run & flush_busy; e_bc <= run & (st_band || st_bandwait);
            e_dc <= run & st_load;
            e_fs <= run & ~fs_idle; e_bs <= run & band_busy; e_se <= st_item & ~sb_valid; e_rs <= run & st_ropstall;
            e_st <= fs_start; e_pi <= pi_run; e_eq <= st_item & sb_valid & quad_blk; e_lw <= lw_ctx;
            e_tb <= run & tm_pev[0]; e_fw <= run & tm_pev[1]; e_rq <= tx_req & tx_ready; e_dr <= t_en & t_rdy;
            if (rst_q) begin tq_n <= 6'd0; dq_n <= 5'd0; for (int i = 0; i < 24; i++) hp[i] <= 32'd0; end
            else begin
                tq_n <= tq_n + 6'(tx_req & tx_ready) - 6'(tx_res_v);
                dq_n <= dq_n + 5'(t_en & t_rdy) - 5'(t_valid);
                hp[0] <= hp[0] + 32'(e_run);  hp[1] <= hp[1] + 32'(e_fl);  hp[2] <= hp[2] + 32'(e_bc);  hp[3] <= hp[3] + 32'(e_dc);
                hp[4] <= hp[4] + 32'(e_fs);   hp[5] <= hp[5] + 32'(e_bs);  hp[6] <= hp[6] + 32'(e_se);  hp[7] <= hp[7] + 32'(e_rs);
                if (e_run) begin
                    hp[8]  <= hp[8]  + 32'(fs_pev[21]);     hp[9]  <= hp[9]  + 32'(fs_pev[20:17]); hp[10] <= hp[10] + 32'(fs_pev[12:9]);
                    hp[11] <= hp[11] + 32'(fs_pev[16:13]);  hp[12] <= hp[12] + 32'(fs_pev[8:5]);   hp[13] <= hp[13] + 32'(fs_pev[4:0]);
                    hp[21] <= hp[21] + 32'(tq_n);           hp[23] <= hp[23] + 32'(dq_n);
                end
                hp[14] <= hp[14] + 32'(e_st); hp[15] <= hp[15] + 32'(e_pi); hp[16] <= hp[16] + 32'(e_eq); hp[17] <= hp[17] + 32'(e_lw);
                hp[18] <= hp[18] + 32'(e_tb); hp[19] <= hp[19] + 32'(e_fw); hp[20] <= hp[20] + 32'(e_rq); hp[22] <= hp[22] + 32'(e_dr);
            end
        end
        for (genvar hi = 0; hi < 24; hi++) begin : HO assign hwprof[hi*32 +: 32] = hp[hi]; end
    end else begin : NHWP
        assign hwprof = '0;
    end endgenerate
endmodule
`default_nettype wire
