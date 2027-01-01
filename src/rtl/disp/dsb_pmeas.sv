// dsb_pmeas — board B display: the pixel clock measurement. The pixel domain's Gray counter is synchronised into
// clk and sampled every MS_CYCLES clocks; the difference of two samples is the pixel clock in kHz when MS_CYCLES
// clocks are one millisecond.
`default_nettype none
module dsb_pmeas #(
    parameter int MS_CYCLES = 100_000               // clk cycles per ms
)(
    input  wire        clk, rst,
    input  wire [19:0] pc_gray,                     // pixel domain
    output reg  [31:0] st_pix_khz                   // measured pixel clock, kHz (1 ms gate)
);
    (* ASYNC_REG = "TRUE" *) reg [19:0] pg_s1, pg_s2;
    always @(posedge clk) begin pg_s1 <= pc_gray; pg_s2 <= pg_s1; end
    reg  [19:0] pg_bin, pc_prev;
    integer gi;
    always @(*) begin
        pg_bin[19] = pg_s2[19];
        for (gi = 18; gi >= 0; gi = gi - 1) pg_bin[gi] = pg_bin[gi + 1] ^ pg_s2[gi];
    end
    reg  [31:0] ms_cnt;
    always @(posedge clk) begin
        if (rst) begin
            ms_cnt <= 0; pc_prev <= 0; st_pix_khz <= 0;
        end else begin
            if (ms_cnt == MS_CYCLES - 1) begin ms_cnt <= 0; st_pix_khz <= {12'h0, pg_bin - pc_prev}; pc_prev <= pg_bin; end
            else ms_cnt <= ms_cnt + 1;
        end
    end
endmodule
`default_nettype wire
