// bac_prof — board A's own cumulative cycle counters for the STATUS vector (the host takes deltas):
//   pa_geom, pa_render : cycles the geometry side / the render side (band walk) was busy
//   pa_rsfull          : cycles a_render was stalled by the full render FIFO (a beat offered, not taken)
//   m_cwait, m_wwait   : the DDR controller's side of every port: commands it refused (app_en without app_rdy),
//                        write data it refused
//   m_rwsw             : switches between reads and writes among the commands it took (each costs the DDR bus a
//                        turnaround)
//   rst_pre : the DDR-side reset one clock ahead (bac_rst rst_d1); rst_q equals the board's rst_ddr
`default_nettype none
module bac_prof (
    input  wire        clk_sys, rst_pre,
    input  wire        g_busy, g_rbusy, rs_v, rs_r,
    input  wire        app_en, app_rdy, app_wdf_wren, app_wdf_rdy,
    input  wire [2:0]  app_cmd,
    output reg  [31:0] pa_geom, pa_render, pa_rsfull,
    output reg  [31:0] m_cwait, m_wwait, m_rwsw
);
    (* keep = "true" *) reg rst_q = 1'b1;                      // the part's own copy
    always @(posedge clk_sys) rst_q <= rst_pre;
    always @(posedge clk_sys) begin
        if (rst_q) begin pa_geom <= 0; pa_render <= 0; pa_rsfull <= 0; end
        else begin
            if (g_busy) pa_geom <= pa_geom + 1;
            if (g_rbusy) pa_render <= pa_render + 1;
            if (rs_v && !rs_r) pa_rsfull <= pa_rsfull + 1;
        end
    end
    reg m_cw_c, m_ww_c, m_sw_c, m_last_rd;
    always @(posedge clk_sys) begin
        m_cw_c <= app_en && !app_rdy;
        m_ww_c <= app_wdf_wren && !app_wdf_rdy;
        m_sw_c <= app_en && app_rdy && (app_cmd[0] != m_last_rd);
        if (app_en && app_rdy) m_last_rd <= app_cmd[0];
        if (rst_q) begin m_cwait <= 32'd0; m_wwait <= 32'd0; m_rwsw <= 32'd0; end
        else begin
            if (m_cw_c) m_cwait <= m_cwait + 1;
            if (m_ww_c) m_wwait <= m_wwait + 1;
            if (m_sw_c) m_rwsw <= m_rwsw + 1;
        end
    end
endmodule
`default_nettype wire
