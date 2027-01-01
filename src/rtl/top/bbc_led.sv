// bbc_led — board B's LEDs: LED0 = DDR calibrated, LED1 = video running and the board link trained (blinks while
// the link is not up, steady when both are).
`default_nettype none
module bbc_led (
    input  wire       clk_sys,
    input  wire       video_on, mmcm_locked, l_trained, l_far_up, calib_done,
    output wire [1:0] led
);
    reg [24:0] blink = 0;
    always @(posedge clk_sys) blink <= blink + 25'd1;
    assign led = {video_on & mmcm_locked & (l_trained & l_far_up | blink[24]), calib_done};
endmodule
`default_nettype wire
