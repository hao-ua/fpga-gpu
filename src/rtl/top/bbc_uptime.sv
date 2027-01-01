// bbc_uptime — board B's uptime in milliseconds since the system reset (status word 2).
//   rst_pre : the system reset one clock ahead (bbc_rst rst_s1); rst_q equals the board's rst_s
`default_nettype none
module bbc_uptime #(
    parameter int MS_CYCLES = 100_000       // clk_sys cycles per millisecond
) (
    input  wire        clk_sys, rst_pre,
    output reg  [31:0] uptime_ms
);
    reg rst_q = 1'b1;
    always @(posedge clk_sys) rst_q <= rst_pre;
    reg [31:0] ms_div;
    always @(posedge clk_sys) begin
        if (rst_q) begin ms_div <= 0; uptime_ms <= 0; end
        else if (ms_div == MS_CYCLES - 1) begin ms_div <= 0; uptime_ms <= uptime_ms + 1; end
        else ms_div <= ms_div + 1;
    end
endmodule
`default_nettype wire
