// lc_guard — contention guard (user clock). While our TX lane is tri-stated (the first GUARD_CYCLES after reset)
// it watches the lane's LCLK pin. The board pull-down keeps the pin low if nobody drives it; more than GUARD_TOGGLES
// level changes mean another driver is present, and the lane then stays off (guard_fail). Otherwise the lane is
// enabled, once.
`default_nettype none
module lc_guard #(
    parameter int GUARD_CYCLES  = 10_000_000,
    parameter int GUARD_TOGGLES = 100_000
)(
    input  wire clk, rst,
    input  wire lclk_sense,         // the LCLK pin's level, asynchronous
    output reg  guard_fail,
    output reg  tx_enabled
);
    (* ASYNC_REG = "TRUE" *) reg [1:0] sense_s = 0;
    reg        sense_d = 0;
    reg [31:0] toggles = 0;
    reg [31:0] guard_cnt = 0;
    always @(posedge clk) begin
        sense_s <= {sense_s[0], lclk_sense};
        sense_d <= sense_s[1];
        if (rst) begin
            toggles <= 0; guard_cnt <= 0; guard_fail <= 0; tx_enabled <= 0;
        end else if (!tx_enabled && !guard_fail) begin
            if ((sense_s[1] ^ sense_d) && toggles != 32'hFFFFFFFF) toggles <= toggles + 1;
            if (guard_cnt == GUARD_CYCLES) begin
                if (toggles > GUARD_TOGGLES) guard_fail <= 1; else tx_enabled <= 1;
            end else guard_cnt <= guard_cnt + 1;
        end
    end
endmodule
`default_nettype wire
