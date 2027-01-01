// dsb_fstat — board B display: the frame statistics. Frames and underruns counted while the video runs, and the
// number of clk cycles between the last two frame syncs.
`default_nettype none
module dsb_fstat (
    input  wire        clk, rst,
    input  wire        frame_sync, underrun,        // pulses (clk)
    output reg  [31:0] st_frames,                   // vsyncs while running
    output reg  [31:0] st_underruns,                // display lines consumed without the next line ready
    output reg  [31:0] st_frame_cyc                 // clk cycles between the last two vsyncs
);
    reg  [31:0] fc;
    always @(posedge clk) begin
        if (rst) begin
            st_frames <= 0; st_underruns <= 0; st_frame_cyc <= 0; fc <= 0;
        end else begin
            if (underrun) st_underruns <= st_underruns + 1;
            if (frame_sync) begin st_frames <= st_frames + 1; st_frame_cyc <= fc; fc <= 0; end
            else if (fc != 32'hFFFFFFFF) fc <= fc + 1;
        end
    end
endmodule
`default_nettype wire
