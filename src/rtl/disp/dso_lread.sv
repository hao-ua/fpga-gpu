// dso_lread — display output: the line buffer's read side. Pixel enable and index follow the video timing; at the
// end of each active line the line is released (lb_rd_line_done) if the next one is ready, else the underrun
// toggle flips and the same line is shown again.
`timescale 1ns/1ps
module dso_lread (
    input  wire        pixel_clk,
    input  wire        vt_rst_n,               // asynchronous, active-low
    input  wire        de,
    input  wire [11:0] x, y,
    input  wire        lb_rd_buf_avail,
    output wire        lb_rd_pixel_en,
    output wire [10:0] lb_rd_pixel_idx,
    output reg         lb_rd_line_done,
    output wire        dbg_lb_underrun_toggle
);
    assign lb_rd_pixel_en  = de;
    assign lb_rd_pixel_idx = x[10:0];
    reg [11:0] y_q;
    reg        de_q, underrun_toggle_q;
    wire de_fall = de_q & ~de;
    always @(posedge pixel_clk or negedge vt_rst_n) begin
        if (!vt_rst_n) begin de_q <= 1'b0; y_q <= 12'd0; lb_rd_line_done <= 1'b0; underrun_toggle_q <= 1'b0; end
        else begin
            de_q <= de; y_q <= y;
            lb_rd_line_done <= de_fall & lb_rd_buf_avail;
            if (de_fall & ~lb_rd_buf_avail) underrun_toggle_q <= ~underrun_toggle_q;
        end
    end
    assign dbg_lb_underrun_toggle = underrun_toggle_q;
    wire _unused = &{1'b0, y_q, x[11]};
endmodule
