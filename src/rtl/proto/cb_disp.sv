// cb_disp — board B command processor: the display's commands. Holds what SET_MODE, PRESENT, SET_PALETTE's publish
// and CURSOR / CURSOR_POS hand to disp_b / disp_ctl_b, and a held PRESENT's wait counter.
// Ports:
//   from the sequencer, strobes: sm_ld (the mode id of an accepted SET_MODE), sm_go (the mode change starts),
//     pres_ld (a PRESENT's image passed its checks: the scanout request), hold_clr / hold_inc (the hold counter),
//     pal_go (publish the palette), cur_show / cur_hide / cur_move / cur_pos (the cursor command)
//   f0, f1, f2: the command's first three fields (levels); it_rdesc_v: the image table's descriptor (level, valid
//     with pres_ld)
//   out: the display ports (set_mode, pres_valid, pal_pub, cur_cmd are one-cycle pulses beside their data), hold_to
//     (level: the hold has timed out)
// No reset state: the pulses follow the sequencer's strobes.
`default_nettype none
module cb_disp
    import img_pkg::*;
    import cb_pkg::*;
#(
    parameter int HOLD_TIMEOUT = 50_000_000         // a held PRESENT gives up waiting
)(
    input  wire         clk,
    input  wire         sm_ld, sm_go, pres_ld, hold_clr, hold_inc, pal_go,
    input  wire         cur_show, cur_hide, cur_move, cur_pos,
    input  wire [31:0]  f0, f1, f2,
    input  wire [127:0] it_rdesc_v,
    output reg          set_mode,
    output reg  [2:0]   set_mode_id,
    output reg          pres_valid,
    output reg  [29:0]  pres_base,
    output reg  [15:0]  pres_pitch,
    output reg  [12:0]  pres_w, pres_h,
    output reg  [1:0]   pres_fmt,
    output reg          pres_origin, pres_now,
    output reg  [31:0]  pres_tag,
    output wire         hold_to,
    output reg          pal_pub,
    output reg          cur_cmd,
    output reg  [2:0]   cur_op,
    output reg  [1:0]   cur_mode,
    output reg          cur_take, cur_setpos,
    output reg  [5:0]   cur_hx, cur_hy,
    output reg  [15:0]  cur_x, cur_y
);
    img_desc_t  it_rdesc;
    assign it_rdesc = img_desc_t'(it_rdesc_v);
    reg  [31:0] hold_t;
    assign hold_to = hold_t >= HOLD_TIMEOUT;

    always @(posedge clk) begin
        set_mode <= 1'b0; pres_valid <= 1'b0; pal_pub <= 1'b0; cur_cmd <= 1'b0;
        if (sm_ld) set_mode_id <= f0[2:0];
        if (sm_go) set_mode <= 1'b1;
        if (pres_ld) begin
            pres_valid <= 1'b1; pres_base <= it_rdesc.base; pres_pitch <= it_rdesc.pitch;
            pres_w <= it_rdesc.width; pres_h <= it_rdesc.height;
            pres_fmt <= sf_of(it_rdesc.format); pres_origin <= it_rdesc.origin;
            pres_now <= f0[16]; pres_tag <= {1'b1, 15'h0, f0[15:0]};
        end
        if (hold_clr) hold_t <= 0;
        if (hold_inc) hold_t <= hold_t + 1;
        if (pal_go) pal_pub <= 1'b1;
        if (cur_show) begin
            cur_cmd <= 1'b1; cur_op <= 3'd2; cur_mode <= f0[9:8]; cur_take <= f0[16];
            cur_setpos <= f0[17]; cur_hx <= f1[5:0]; cur_hy <= f1[13:8];
            cur_x <= f2[15:0]; cur_y <= f2[31:16];
        end
        if (cur_hide) begin cur_cmd <= 1'b1; cur_op <= 3'd3; end
        if (cur_move) begin cur_cmd <= 1'b1; cur_op <= 3'd4; cur_x <= f1[15:0]; cur_y <= f1[31:16]; end
        if (cur_pos) begin cur_cmd <= 1'b1; cur_op <= 3'd4; cur_x <= f0[15:0]; cur_y <= f0[31:16]; end
    end
    wire _unused = &{1'b0, it_rdesc.rsvd, it_rdesc.vol, it_rdesc.usage, it_rdesc.layout, it_rdesc.samples, it_rdesc.layers,
                     it_rdesc.levels};
endmodule
`default_nettype wire
