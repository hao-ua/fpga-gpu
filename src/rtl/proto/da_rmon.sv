// da_rmon — board A's dispatcher, the render monitor: watches the frame being streamed to board B beside the command
// sequencer. A frame B does not take is given up after RENDER_TIMEOUT cycles, or when a credit SYNC goes out.
//   g_render (strobe, from the geometry port, with mseq / sub_idx): a frame's stream starts; g_render_done (strobe):
//   its last beat is on its way to B; g_rwalk (level): the walk itself still runs; sync_go (strobe): link_a_port
//   sends a SYNC.
//   g_abort / g_abort_soft / g_resync (one-cycle strobes): what the render side and the link port are asked to do.
//   rerr_pend (level) with r_seq / r_idx / rerr_rt: an aborted frame's error waits for the next command boundary; the
//   sequencer raises it in its header phase (s_hdr), which clears rerr_pend here.
//   fl_dead (level): a SYNC went out since the FLUSH waiting for its stream's start (s_grwait) was forwarded; cleared
//   when the next forward ends (fw_end, strobe).
`default_nettype none
module da_rmon #(
    parameter int    RENDER_TIMEOUT = 300_000_000   // a FLUSH's frame that B has not finished by then is aborted (ERR_RENDER)
)(
    input  wire          clk, rst,
    // the frame's start and the command it belongs to
    input  wire          g_render,
    input  wire [31:0]   mseq,
    input  wire [7:0]    sub_idx,
    // the render side and the link port
    input  wire          g_render_done, g_rwalk, sync_go,
    output reg           g_abort,                // one cycle: the render side and the link's render FIFO give the frame up
    output reg           g_abort_soft,           // one cycle (RENDER_TIMEOUT): the render side ends the frame IN-BAND at its next item
                                                 // boundary (FRAME_END with its abort bit): B pairs it with its FLUSH as any frame
    output reg           g_resync,               // one cycle (twice RENDER_TIMEOUT, the soft end did not get out): a credit re-sync,
                                                 // whose SYNC (sync_go) then kills the frame (g_abort) on both boards
    // the sequencer's phases and the forward stream's end
    input  wire          s_hdr, s_grwait, fw_end,
    // the deferred error
    output reg           rerr_pend,
    output reg  [31:0]   r_seq, rerr_rt,
    output reg  [7:0]    r_idx,
    output reg           fl_dead                 // a SYNC went out since the FLUSH waiting in s_grwait was forwarded
);
    (* keep = "true" *) reg rst_q = 1'b1;                      // the part's own copy
    always @(posedge clk) rst_q <= rst;

    // cycles of the frame being streamed (RENDER_TIMEOUT)
    reg  [31:0]  rt;
    reg          r_active, r_aborted;
    reg          r_hard;                            // the frame was killed (the SYNC) or a re-sync was asked for

    always @(posedge clk) begin
        g_abort <= 1'b0; g_abort_soft <= 1'b0; g_resync <= 1'b0;
        if (rst_q) begin
            r_active <= 1'b0; r_aborted <= 1'b0; r_hard <= 1'b0; rerr_pend <= 1'b0; rt <= 0; fl_dead <= 1'b0;
        end else begin
            // ---- the render monitor: a frame B does not take is given up after RENDER_TIMEOUT: ended in-band
            //      at the render side's next item boundary (g_abort_soft; nothing dropped, so B's parser stays in step and pairs
            //      it with its FLUSH); if even that cannot get out (B takes nothing) for another RENDER_TIMEOUT, a credit re-sync
            //      (g_resync). A frame whose walk has ended by the first timeout has nothing left to end in-band (its tail waits
            //      in the link port, FRAME_END included): it is left alone, and only the re-sync gives it up.
            //      A frame streaming when a SYNC goes out (A's start, B restarted, that re-sync) dies with it: the render
            //      side and the link FIFO drop it (g_abort), B empties its render buffer and drops every FLUSH older than the SYNC.
            //      Each time the FLUSH gets EV_ERROR ERR_RENDER, emitted at the next command boundary (s_hdr). A link drop alone gives
            //      nothing up: the link layer holds the data across a retrain, and an abort for it (a SYNC) could miss B's
            //      FLUSH and hang B.
            if (g_render) begin r_active <= 1'b1; r_aborted <= 1'b0; r_hard <= 1'b0; rt <= 0; r_seq <= mseq; r_idx <= sub_idx; end
            else if (r_active) begin
                if (g_render_done) begin r_active <= 1'b0; if (r_aborted) begin rerr_pend <= 1'b1; rerr_rt <= rt; end end
                else if (sync_go) begin g_abort <= 1'b1; r_aborted <= 1'b1; r_hard <= 1'b1; end
                else if (!r_aborted && rt == RENDER_TIMEOUT) begin
                    if (g_rwalk) begin g_abort_soft <= 1'b1; r_aborted <= 1'b1; end
                    rt <= rt + 1;
                end
                else if (!r_hard && rt == 2 * RENDER_TIMEOUT) begin g_resync <= 1'b1; r_hard <= 1'b1; end
                else if (rt != 32'hFFFF_FFFF) rt <= rt + 1;
            end
            if (sync_go && s_grwait) fl_dead <= 1'b1;

            if (s_hdr) begin
                if (rerr_pend) begin                        // the sequencer raises the error this cycle
                    rerr_pend <= 1'b0;
                end
            end
            if (fw_end) fl_dead <= 1'b0;
        end
    end
endmodule
`default_nettype wire
