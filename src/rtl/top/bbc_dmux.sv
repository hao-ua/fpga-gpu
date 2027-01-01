// bbc_dmux — board B's display controls: from the command processor (c_*), else from the bring-up harness (h_*).
// The harness starts nothing while the command processor is busy, so the two never request together. Combinational.
//   set_mode / pres_* : to disp_b;  h_mode_busy : the display as the harness sees it (busy while the mode changes or
//   the command processor works)
`default_nettype none
module bbc_dmux (
    // command processor
    input  wire        c_set_mode, c_pres_valid, c_pres_origin, c_pres_now, cp_busy,
    input  wire [2:0]  c_set_mode_id,
    input  wire [1:0]  c_pres_fmt,
    input  wire [29:0] c_pres_base,
    input  wire [15:0] c_pres_pitch,
    input  wire [12:0] c_pres_w, c_pres_h,
    input  wire [31:0] c_pres_tag,
    // harness
    input  wire        h_set_mode, h_pres_valid, h_pres_565, h_pres_origin, h_pres_now,
    input  wire [2:0]  h_set_mode_id,
    input  wire [29:0] h_pres_base,
    input  wire [15:0] h_pres_pitch,
    input  wire [12:0] h_pres_w, h_pres_h,
    input  wire [31:0] h_pres_tag,
    // display
    input  wire        mode_busy,
    output wire        set_mode, pres_valid, pres_origin, pres_now, h_mode_busy,
    output wire [2:0]  set_mode_id,
    output wire [1:0]  pres_fmt,
    output wire [29:0] pres_base,
    output wire [15:0] pres_pitch,
    output wire [12:0] pres_w, pres_h,
    output wire [31:0] pres_tag
);
    wire        d_cp = c_pres_valid;
    assign set_mode    = c_set_mode | h_set_mode;
    assign set_mode_id = c_set_mode ? c_set_mode_id : h_set_mode_id;
    assign pres_valid  = c_pres_valid | h_pres_valid;
    assign pres_base   = d_cp ? c_pres_base : h_pres_base;
    assign pres_pitch  = d_cp ? c_pres_pitch : h_pres_pitch;
    assign pres_w      = d_cp ? c_pres_w : h_pres_w;
    assign pres_h      = d_cp ? c_pres_h : h_pres_h;
    assign pres_fmt    = d_cp ? c_pres_fmt : {1'b0, h_pres_565};
    assign pres_origin = d_cp ? c_pres_origin : h_pres_origin;
    assign pres_now    = d_cp ? c_pres_now : h_pres_now;
    assign pres_tag    = d_cp ? c_pres_tag : h_pres_tag;
    assign h_mode_busy = mode_busy | cp_busy;
endmodule
`default_nettype wire
