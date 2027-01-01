// tmu_order — the order of the texture unit's results across its back halves (a part of tmu24 when it has two).
// A quad goes to the back half of its writer class and comes back through that back half's own pipeline; the consumer
// takes the results in request order. This part records the back half of every quad as an F4 takes it (push with
// cls: the quads leave the level-of-detail part's stage f in request order) and tells each back half when its next
// result is the next one in request order (go, a register per back half). A back half lets the job that completes a
// result leave its job FIFO only then (pop: it leaves), and everything behind that FIFO has the same fixed latency in
// every back half: the results reach the consumer in request order, never two in one cycle.
`default_nettype none
module tmu_order #(
    parameter int NB = 2,                     // back halves
    parameter int DEPTH = 128                 // quads between an F4's take and the job FIFOs' heads, at most (a power
                                              // of two; a back half holds up to 45 one-job quads there)
)(
    input  wire        clk, rst,
    input  wire        push,                     // an F4 takes stage f's quad
    input  wire        cls,                      // its back half
    input  wire [NB-1:0] pop,                    // back half k's result-completing job leaves its job FIFO
    output reg  [NB-1:0] go                      // back half k's next result is the next one in request order
);
    localparam int AW = $clog2(DEPTH);
    // the part's own reset register: one cycle behind the input (kept: not merged with the other parts')
    (* keep = "true", max_fanout = 64 *) reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;
    (* ram_style = "distributed" *) reg ord [0:DEPTH-1];
    reg [AW-1:0] oh, ot;
    wire [AW-1:0] oh1 = oh + 1'b1;
    wire p = |pop;
    // next cycle's head: the entry at the head, or behind it after a pop (both read from registers' addresses, the
    // pop only picks), or the quad pushed now when nothing is left
    wire v0 = (oh != ot), v1 = (oh1 != ot);
    wire c0 = v0 ? ord[oh] : cls, c1 = v1 ? ord[oh1] : cls;
    wire nv = (p ? v1 : v0) | push;
    wire nc = p ? c1 : c0;
    always @(posedge clk) begin
        if (push) ord[ot] <= cls;
        if (rst_q) begin oh <= '0; ot <= '0; go <= '0; end
        else begin
            if (push) ot <= ot + 1'b1;
            if (p) oh <= oh1;
            go <= nv ? (NB'(1) << nc) : '0;
        end
    end
    // synthesis translate_off
    always @(posedge clk) if (!rst_q) begin
        if (push && (ot + 1'b1) == oh) $fatal(1, "tmu_order: the order queue overflows");
        if ((pop & ~go) != '0) $fatal(1, "tmu_order: a result left out of turn (pop %b, go %b)", pop, go);
        if (!$onehot0(pop)) $fatal(1, "tmu_order: two results left in one cycle");
    end
    // synthesis translate_on
endmodule
`default_nettype wire
