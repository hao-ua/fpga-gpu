// dso_preroll — display output: the preroll gate. The video timing and every stage after it stay in reset until the
// line buffer has shown a filled buffer for PREROLL_NONEMPTY_CYCLES pixel clocks in a row; vt_rst_n / vt_rst is that
// reset (the pixel-domain reset and the gate together).
`timescale 1ns/1ps
module dso_preroll #(
    parameter int PREROLL_NONEMPTY_CYCLES = 1024
) (
    input  wire pixel_clk,
    input  wire rst_n,                  // pixel-domain reset, active-low, asynchronous
    input  wire lb_rd_buf_avail,
    output wire vt_rst_n,               // reset of the timing and the stages after it, active-low
    output wire vt_rst                  // the same, active-high
);
    localparam int CW = $clog2(PREROLL_NONEMPTY_CYCLES + 1);
    reg [CW-1:0] preroll_ctr;
    reg          preroll_done;
    always @(posedge pixel_clk or negedge rst_n) begin
        if (!rst_n) begin preroll_ctr <= '0; preroll_done <= 1'b0; end
        else if (!preroll_done) begin
            if (!lb_rd_buf_avail) preroll_ctr <= '0;
            else if (preroll_ctr == PREROLL_NONEMPTY_CYCLES[CW-1:0]) preroll_done <= 1'b1;
            else preroll_ctr <= preroll_ctr + 1'b1;
        end
    end
    assign vt_rst_n = rst_n & preroll_done;
    assign vt_rst   = ~vt_rst_n;
endmodule
