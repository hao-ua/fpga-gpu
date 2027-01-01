// bbc_events — board B's display events for the status words: presents completed (c_pres) and a sticky flag for a
// mode change that ended without the video MMCM's lock (lock_fail).
//   rst_pre : the DDR-side reset one clock ahead (bbc_rst rst_d1); rst_q equals the board's rst_ddr
`default_nettype none
module bbc_events (
    input  wire        clk_sys, rst_pre,
    input  wire        pres_done, mode_done, mode_ok,
    output reg  [31:0] c_pres,
    output reg         lock_fail
);
    (* keep = "true" *) reg rst_q = 1'b1;                      // the part's own copy
    always @(posedge clk_sys) rst_q <= rst_pre;
    always @(posedge clk_sys) begin
        if (rst_q) begin c_pres <= 0; lock_fail <= 1'b0; end
        else begin
            if (pres_done) c_pres <= c_pres + 1;
            if (mode_done && !mode_ok) lock_fail <= 1'b1;
        end
    end
endmodule
`default_nettype wire
