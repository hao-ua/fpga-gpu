// bac_rst — board A's reset registers. Each reset is registered twice: the MIG's reset register sits beside the DDR
// banks while the users are spread over the whole die, more than a cycle of routing; the second stage may be replicated
// (max_fanout). rst_d1 is replicated as well: alone it would drive about 70 replicas of rst_ddr spread over the die.
//   rst_s          : the system reset
//   rst_ddr        : the system reset, held until the DDR calibration completes
//   rst_s1, rst_d1 : the first stages, one clock ahead of rst_s / rst_ddr; a consumer's own reset register loaded
//                    from one of them equals rst_s / rst_ddr in every cycle
`default_nettype none
module bac_rst (clk_sys, rst_sys, calib_done, rst_s1, rst_d1, rst_s, rst_ddr);
    input  wire clk_sys, rst_sys, calib_done;
    output rst_s1, rst_d1, rst_s, rst_ddr;
    reg rst_s1 = 1'b1; (* max_fanout = 12 *) reg rst_d1 = 1'b1;
    (* max_fanout = 40 *) reg rst_s = 1'b1, rst_ddr = 1'b1;
    always @(posedge clk_sys) begin
        rst_s1 <= rst_sys; rst_d1 <= rst_sys | ~calib_done;
        rst_s  <= rst_s1;  rst_ddr <= rst_d1;
    end
endmodule
`default_nettype wire
