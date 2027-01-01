// dsb_sync — board B display: the pixel -> clk crossings of the frame-sync and underrun toggles. Each toggle goes
// through a three-stage synchroniser; an edge between the last two stages is one pulse in clk, passed on only
// while the video runs.
`default_nettype none
module dsb_sync (
    input  wire clk,
    input  wire run,
    input  wire fs_tog, ur_tog,                     // toggles from the pixel domain
    output wire frame_sync, underrun                // pulses (clk)
);
    (* ASYNC_REG = "TRUE" *) reg [2:0] fs_s, ur_s;
    always @(posedge clk) begin fs_s <= {fs_s[1:0], fs_tog}; ur_s <= {ur_s[1:0], ur_tog}; end
    assign frame_sync = run & (fs_s[2] ^ fs_s[1]);
    assign underrun   = run & (ur_s[2] ^ ur_s[1]);
endmodule
`default_nettype wire
