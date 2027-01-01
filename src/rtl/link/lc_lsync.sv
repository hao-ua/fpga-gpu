// lc_lsync — crossings into the TX lane clock, each a 2-FF synchroniser:
//   the far end's XOFF and UP wires (recovered-clock domain) for the framer and the ARQ transmitter;
//   our RX FIFO's XOFF (recovered-clock domain) and our trained flag (user clock) for the XOFF / UP wires we drive;
//   the fill setting (user clock, static).
`default_nettype none
module lc_lsync (
    input  wire lclk,
    input  wire rx_xoff_raw, rx_up_raw,     // lclk_rx
    input  wire xoff_r,                     // lclk_rx
    input  wire trained_i,                  // clk
    input  wire fill_en,                    // clk
    output wire far_xoff, far_up,
    output wire our_xoff, our_up,
    output wire fill
);
    (* ASYNC_REG = "TRUE" *) reg [1:0] xoff_s = 0, up_ls = 0;
    always @(posedge lclk) begin xoff_s <= {xoff_s[0], rx_xoff_raw}; up_ls <= {up_ls[0], rx_up_raw}; end
    (* ASYNC_REG = "TRUE" *) reg [1:0] our_xoff_s = 0, trn_s = 0, fill_s = 0;
    always @(posedge lclk) begin
        our_xoff_s <= {our_xoff_s[0], xoff_r};
        trn_s <= {trn_s[0], trained_i};
        fill_s <= {fill_s[0], fill_en};
    end
    assign far_xoff = xoff_s[1];
    assign far_up   = up_ls[1];
    assign our_xoff = our_xoff_s[1];
    assign our_up   = trn_s[1];
    assign fill     = fill_s[1];
endmodule
`default_nettype wire
