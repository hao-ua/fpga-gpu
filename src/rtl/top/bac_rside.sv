// bac_rside — the render side as board A's dispatcher sees it. A frame's stream is over when a_render has ended it
// AND its beats have left the link port's run-ahead FIFO for the packet FIFO: until then the next frame's walk waits,
// and the dispatcher's render monitor (its timeout, a SYNC) still owns the frame. The done pulse is registered and
// never falls into the cycle of sync_go: a SYNC empties that FIFO, and the monitor must see the SYNC before the
// frame's end.
//   rst_pre : the DDR-side reset one clock ahead (bac_rst rst_d1); rst_q equals the board's rst_ddr
//   g_rwalk, g_rwalk_done : a_render's own busy level and done pulse;  rs_held : the run-ahead FIFO holds beats
//   g_rbusy : level, the render side is busy;  g_render_done : one-cycle pulse, the frame's stream is over
`default_nettype none
module bac_rside (
    input  wire clk_sys, rst_pre,
    input  wire g_rwalk, g_rwalk_done, rs_held, l_sync_go,
    output wire g_rbusy, g_render_done
);
    (* keep = "true" *) reg rst_q = 1'b1;                      // the part's own copy
    always @(posedge clk_sys) rst_q <= rst_pre;
    reg  g_rtail, g_rdone_q;
    always @(posedge clk_sys) begin
        g_rdone_q <= 1'b0;
        if (rst_q) g_rtail <= 1'b0;
        else if (g_rwalk_done) g_rtail <= 1'b1;
        else if (g_rtail && !rs_held && !l_sync_go) begin g_rtail <= 1'b0; g_rdone_q <= 1'b1; end
    end
    assign g_rbusy       = g_rwalk | g_rwalk_done | g_rtail;
    assign g_render_done = g_rdone_q;
endmodule
`default_nettype wire
