// ix_rbuf — img_xfer's row buffer: 8 lanes of {key, 32-bit word}, two halves of 2**RB_LOG2 pixels; pixel k of a half is
// in lane k mod 8, a burst's 8 words fill one lane row. Memory only: no control state, no reset.
//   rb_we / rb_wa / rb_wd   pixel write port (the reader): address {half, index}, lane rb_wa[2:0]
//   bb_we / bb_wa / bb_wd   burst write port (the reader): lane row {half, row}, every lane, key 0
//   rb_re / rb_ra -> rb_q   pixel read port (the writer): the word is there the cycle after, held until the next read
//   bb_re / bb_ra -> ln_w   burst read port (the writer): the 8 lanes' words of the row, the cycle after
`default_nettype none
module ix_rbuf #(
    parameter int RB_LOG2 = 12                    // a half: 2**RB_LOG2 pixels
)(
    input  wire         clk,
    input  wire         rb_we,
    input  wire [RB_LOG2:0] rb_wa,
    input  wire [32:0]  rb_wd,
    input  wire         bb_we,
    input  wire [RB_LOG2-3:0] bb_wa,
    input  wire [255:0] bb_wd,
    input  wire         rb_re,
    input  wire [RB_LOG2:0] rb_ra,
    output wire [32:0]  rb_q,
    input  wire         bb_re,
    input  wire [RB_LOG2-3:0] bb_ra,
    output wire [255:0] ln_w
);
    localparam int   RBA = RB_LOG2 + 1;           // row buffer address bits (half + index)
    // ---------------- row buffer: 8 lanes of {key, word}, a lane row per 8 pixels / per burst ----------------
    localparam int RBR = RBA - 3;                 // lane row address bits: {half, row in the half}
    wire [RBR-1:0] ln_ra = bb_re ? bb_ra : rb_ra[RBA-1:3];
    wire        ln_re = rb_re || bb_re;
    wire [32:0] ln_q [0:7];                       // every lane's word of the row read the cycle before
    reg  [2:0]  rb_sel;                           // the pixel read's lane
    genvar gl;
    generate for (gl = 0; gl < 8; gl = gl + 1) begin : g_lane
        (* ram_style = "block" *) reg [32:0] lm [0:(1 << RBR) - 1];
        reg  [32:0] q;
        wire        we = bb_we || (rb_we && rb_wa[2:0] == 3'(gl));
        wire [RBR-1:0] wa = bb_we ? bb_wa : rb_wa[RBA-1:3];
        wire [32:0] wd = bb_we ? {1'b0, bb_wd[gl*32 +: 32]} : rb_wd;
        always @(posedge clk) begin
            if (we) lm[wa] <= wd;
            if (ln_re) q <= lm[ln_ra];
        end
        assign ln_q[gl] = q;
        assign ln_w[gl*32 +: 32] = q[31:0];
    end endgenerate
    always @(posedge clk) if (rb_re) rb_sel <= rb_ra[2:0];
    assign rb_q = ln_q[rb_sel];
endmodule
`default_nettype wire
