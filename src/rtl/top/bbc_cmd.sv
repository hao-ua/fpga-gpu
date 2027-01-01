// bbc_cmd — board B's debug command: the JTAG USER2 register's command, else the bench port's, and the one command
// executed here: op 0x06 LINKCTL [31:0] (b_bringup ignores it), b0 = fill words on B's transmit lane.
//   rst_pre : the system reset one clock ahead (bbc_rst rst_s1); rst_q equals the board's rst_s
//   h_cv / h_cmd : one-cycle valid beside the 64-bit command
`default_nettype none
module bbc_cmd #(
    parameter [31:0] LINKCTL_DEFAULT = 32'h1
) (
    input  wire        clk_sys, rst_pre,
    input  wire        j_cv, dbg_cmd_valid,
    input  wire [63:0] j_cmd, dbg_cmd,
    output wire        h_cv,
    output wire [63:0] h_cmd,
    output reg  [31:0] linkctl
);
    reg rst_q = 1'b1;
    always @(posedge clk_sys) rst_q <= rst_pre;
    assign h_cv  = j_cv | dbg_cmd_valid;
    assign h_cmd = j_cv ? j_cmd : dbg_cmd;
    always @(posedge clk_sys)
        if (rst_q) linkctl <= LINKCTL_DEFAULT;
        else if (h_cv && h_cmd[63:56] == 8'h06) linkctl <= h_cmd[31:0];
endmodule
`default_nettype wire
