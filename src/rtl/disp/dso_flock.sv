// dso_flock — display output: the frame-lock signals. A pulse (lb_rd_frame_sync) and a toggle (frame_sync_toggle,
// for the crossing into the system clock) at the start of every vertical sync.
`timescale 1ns/1ps
module dso_flock (
    input  wire pixel_clk,
    input  wire vt_rst_n,               // asynchronous, active-low
    input  wire vsync,
    input  wire vt_vsync_pol,
    output reg  lb_rd_frame_sync,
    output reg  frame_sync_toggle
);
    reg vsync_active_q;
    always @(posedge pixel_clk or negedge vt_rst_n) begin
        if (!vt_rst_n) begin vsync_active_q <= 1'b0; lb_rd_frame_sync <= 1'b0; frame_sync_toggle <= 1'b0; end
        else begin
            vsync_active_q   <= (vsync == vt_vsync_pol);
            lb_rd_frame_sync <= (vsync == vt_vsync_pol) & ~vsync_active_q;
            if ((vsync == vt_vsync_pol) & ~vsync_active_q) frame_sync_toggle <= ~frame_sync_toggle;
        end
    end
endmodule
