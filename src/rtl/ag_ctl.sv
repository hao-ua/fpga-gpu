// ag_ctl — frame control of board A's geometry stage (a part of a_geom): the two banks (a frame begin takes the
// other bank for the frame being built, the first frame after reset bank 0; the frame's FLUSH hands the bank it was
// built in to the render side), the bin clear in flight, and the command port's status lines.
// Ports, by neighbour:
//   the command port   g_frame, g_render (strobes); g_frame_done (combinational: the clear's done strobe while a clear
//                      is in flight); g_rbusy (the render side's busy level, passed on); g_fb_ok (combinational from
//                      rn_busy and the bank registers: the bank a frame begin would take is not being streamed);
//                      g_draw_ok (combinational: the vertex stage takes a draw and the state queue has room); g_busy
//                      (combinational: the OR of the geometry side's busy levels); g_fin (level: the dispatcher waits
//                      for the frame's memory); g_mem_ok (level, from registers: no bin line is ahead of the pool and
//                      the write queue is empty — with g_busy low, the bank's records and bin lists are in the DDR);
//   a_setup, tri_binner2   gbank_c (combinational from g_frame and the register: the bank of the frame being built,
//                      valid in the frame-begin cycle already);
//   a_render           gbank (a level, the register: the bank a FLUSH streams); rn_busy (its busy level);
//   tri_binner2        b_clear_done (a strobe), b_busy (a level); b_flush (a level, a register: g_fin while nothing
//                      in front of the binner is at work — no push can follow, so its pending lines go to the pool);
//                      b_dirty (a level: a pending line is ahead of the pool);
//   ag_wq              wq_busy (a level: a burst is queued or on the write port);
//   a_vertex           dr_ok (a level, combinational there), dr_busy, vo_valid (levels);
//   a_setup            s_busy, push_valid (levels);
//   ag_dstate          sf_full, sf_cnt (levels);
//   ag_loader          ld_run (a level);
//   ag_prof, ag_sprof  clearing (a level, the register); ag_sprof takes g_busy too.
`default_nettype none
module ag_ctl (
    input  wire        clk, rst,
    input  wire        g_frame,
    input  wire        g_render,
    output wire        g_frame_done,
    output wire        g_rbusy,
    output wire        g_fb_ok,
    output wire        g_draw_ok,
    output wire        g_busy,
    input  wire        g_fin,
    output wire        g_mem_ok,
    output reg         gbank,
    output wire        gbank_c,
    output reg         clearing,
    input  wire        rn_busy,
    input  wire        b_clear_done, b_busy,
    output reg         b_flush,
    input  wire        b_dirty, wq_busy,
    input  wire        dr_ok, dr_busy, vo_valid,
    input  wire        s_busy, push_valid,
    input  wire        sf_full,
    input  wire [2:0]  sf_cnt,
    input  wire        ld_run
);
    // the part's own reset register: one cycle behind the input
    reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;

    assign g_draw_ok = dr_ok & ~sf_full;
    // ---- the banks: g_frame takes the other bank for the new frame (the first frame after reset: bank 0); the render
    //      side streams the bank the frame was built in
    reg rbank;
    assign gbank_c = g_frame ? ~gbank : gbank;    // the bank of the frame being built, valid in the frame-begin cycle already (the clear samples it)
    always @(posedge clk) begin
        if (rst_q) begin gbank <= 1'b1; rbank <= 1'b0; end
        else begin
            if (g_frame) gbank <= ~gbank;
            if (g_render) rbank <= gbank;
        end
    end
    assign g_rbusy = rn_busy;
    assign g_fb_ok = ~(rn_busy & (rbank == ~gbank));
    // ---- the bin clear in flight
    always @(posedge clk) if (rst_q) clearing <= 1'b0; else if (g_frame) clearing <= 1'b1; else if (b_clear_done) clearing <= 1'b0;
    assign g_frame_done = clearing & b_clear_done;
    assign g_busy = dr_busy | s_busy | b_busy | clearing | ld_run | vo_valid | push_valid | (sf_cnt != 3'd0);   // the geometry side (the render side: g_rbusy)
    // ---- the frame's memory. While the dispatcher waits for it, new work cannot arrive: once everything in front of
    //      the binner is idle it stays idle, so the condition of the cycle before still holds.
    always @(posedge clk)
        b_flush <= ~rst_q & g_fin & ~(dr_busy | s_busy | clearing | ld_run | vo_valid | push_valid | (sf_cnt != 3'd0));
    assign g_mem_ok = ~(b_dirty | wq_busy);
endmodule
`default_nettype wire
