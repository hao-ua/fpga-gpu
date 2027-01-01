// dso_stage — display output: the sync polarity around the post stage. The timing's sync signals go into the post
// stage as "active" levels (polarity removed); what comes out of it is registered once, the pixel forced to black
// outside the active area, and the mode's polarity is applied after the register (the registers reset to a
// constant, the polarities are run-time values).
`timescale 1ns/1ps
module dso_stage (
    input  wire        pixel_clk,
    input  wire        vt_rst_n,               // asynchronous, active-low
    input  wire        vt_hsync_pol, vt_vsync_pol,
    // from the video timing, to the post stage
    input  wire        hsync, vsync,
    output wire        in_hs, in_vs,
    // from the post stage, to the encoders
    input  wire        p_de, p_hs, p_vs,
    input  wire [23:0] p_rgb,
    output reg         de_d,
    output wire        hsync_d, vsync_d,
    output reg  [23:0] rgb_d
);
    assign in_hs = (hsync == vt_hsync_pol);
    assign in_vs = (vsync == vt_vsync_pol);
    // registered "active" flags reset to a constant; the polarity is applied after them (run-time polarities)
    reg hs_act_d, vs_act_d;
    always @(posedge pixel_clk or negedge vt_rst_n) begin
        if (!vt_rst_n) begin de_d <= 1'b0; hs_act_d <= 1'b0; vs_act_d <= 1'b0; rgb_d <= 24'h0; end
        else begin de_d <= p_de; hs_act_d <= p_hs; vs_act_d <= p_vs; rgb_d <= p_de ? p_rgb : 24'h0; end
    end
    assign hsync_d = hs_act_d ? vt_hsync_pol : ~vt_hsync_pol;
    assign vsync_d = vs_act_d ? vt_vsync_pol : ~vt_vsync_pol;
endmodule
