// bac_lok — the board link as board A's dispatcher and the STATUS flags see it: our receiver trained, the far end
// reports its receiver up, and board B's STATUS packets keep arriving. Combinational.
`default_nettype none
module bac_lok (
    input  wire l_trained, l_far_up, b_alive,
    output wire link_ok
);
    assign link_ok = l_trained & l_far_up & b_alive;
endmodule
`default_nettype wire
