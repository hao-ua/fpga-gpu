// float_cvt_i2f — signed integer -> float (EXP_W,MAN_W), round-to-nearest-even.
// Latency 2 (input reg -> normalize/round -> output reg), II=1; SPLIT = 1: the normalized value registered before the round /
// pack, latency 3 (timing at 120 MHz: the attribute feed's 49-bit converters are 24 logic levels in one stage).
// SMAG = 1: ival is sign and magnitude, {sign, magnitude[IW-2:0]}, instead of two's complement (a zero magnitude gives +0
// whatever the sign bit).
`default_nettype none
module float_cvt_i2f #(
    parameter int IW    = 32,
    parameter int EXP_W = 7,
    parameter int MAN_W = 16,
    parameter bit SPLIT = 1'b0,
    parameter bit SMAG  = 1'b0
)(
    input  wire                 clk,
    input  wire                 rst,
    input  wire                 in_valid,
    input  wire signed [IW-1:0] ival,
    output reg                  out_valid,
    output reg  [EXP_W+MAN_W:0] result
);
    localparam int W    = 1+EXP_W+MAN_W;
    localparam int BIAS = (1<<(EXP_W-1))-1;
    localparam int INF_E= (1<<EXP_W)-1;
    localparam int MW   = SMAG ? IW-1 : IW;                     // the magnitude's bits
    localparam int NG   = (MW+3)/4;                             // its nibbles, from the top (the last one filled with zeros)
    localparam int GW   = $clog2(NG+1);
    localparam int LZW  = GW+2;                                 // the leading-zero count; all ones = the value is 0
    localparam int NW   = (MW > MAN_W+3) ? MW : MAN_W+3;        // the normalized magnitude: 1, MAN_W mantissa bits, guard, sticky bits
    localparam bit OVF  = (MW+BIAS >= INF_E);                   // a value can round beyond the largest exponent
    localparam int EW   = OVF ? EXP_W+2 : EXP_W;                // the biased exponent's bits before the overflow test

    // ===== S0: |ival| and its leading zeros — registered so the shift+round path in S1 is a separate, shorter stage
    wire          sgnw = ival[IW-1];
    wire [MW-1:0] magw = SMAG ? ival[MW-1:0] : (ival[MW-1:0] ^ {MW{sgnw}}) + MW'(sgnw);
    // the count in two digits: the first nibble that is not 0 (NG or more of them 0: all ones), the zeros inside it
    wire [4*NG-1:0] magp = (4*NG)'(magw) << (4*NG-MW);
    reg [GW-1:0] lzg; reg [1:0] lzn;
    always @* begin
        lzg = '1; lzn = 2'd3;
        for (int g = NG-1; g >= 0; g--)
            if (magp[4*(NG-1-g) +: 4] != 4'd0) begin
                lzg = GW'(g);
                lzn = magp[4*(NG-1-g)+3] ? 2'd0 : magp[4*(NG-1-g)+2] ? 2'd1 : magp[4*(NG-1-g)+1] ? 2'd2 : 2'd3;
            end
    end
    reg v0; reg sgn0; reg [MW-1:0] mag0; reg [LZW-1:0] lz0;
    always @(posedge clk) begin
        v0  <= in_valid;
        sgn0<= sgnw;
        mag0<= magw;
        lz0 <= {lzg, lzn};
    end

    // ===== S1: normalize to 1.MAN_W (S1a), round, pack (S1b; one stage unless SPLIT) =====
    // one left shift brings the leading 1 to the top; below it the mantissa, the guard bit and the sticky bits
    wire [NW-1:0]    nrm   = (NW'(mag0) << (NW-MW)) << lz0;
    wire [MAN_W-1:0] man_n = nrm[NW-2 -: MAN_W];
    wire             g_n   = nrm[NW-2-MAN_W], stk_n = |nrm[NW-3-MAN_W:0];
    wire             nz_n  = ~&lz0;
    wire [EW-1:0]    ex_n  = nz_n ? EW'(MW-1+BIAS) - EW'(lz0) : '0;   // the biased exponent, 0 for the value 0
    wire [MAN_W-1:0] man_s; wire g_s, stk_s; wire [EW-1:0] ex_s; wire v_s, sgn_s;
    generate if (SPLIT) begin : g_split
        reg [MAN_W-1:0] man_r; reg g_r, stk_r; reg [EW-1:0] ex_r; reg v_r, sgn_r;
        always @(posedge clk) begin man_r<=man_n; g_r<=g_n; stk_r<=stk_n; ex_r<=ex_n; v_r<=v0; sgn_r<=sgn0 & nz_n; end
        assign man_s=man_r; assign g_s=g_r; assign stk_s=stk_r; assign ex_s=ex_r; assign v_s=v_r; assign sgn_s=sgn_r;
    end else begin : g_one
        assign man_s=man_n; assign g_s=g_n; assign stk_s=stk_n; assign ex_s=ex_n; assign v_s=v0; assign sgn_s=sgn0 & nz_n;
    end endgenerate
    // a mantissa that rounds up to 2 carries into the exponent
    wire [EW+MAN_W-1:0] rnd = {ex_s, man_s} + (EW+MAN_W)'(g_s & (stk_s | man_s[0]));
    wire         inf = OVF && (rnd[EW+MAN_W-1:MAN_W] >= EW'(INF_E));
    wire [W-1:0] res = inf ? {sgn_s, {EXP_W{1'b1}}, {MAN_W{1'b0}}} : {sgn_s, rnd[EXP_W+MAN_W-1:0]};

    always @(posedge clk) begin
        out_valid <= v_s & ~rst;
        result    <= res;
    end
endmodule
`default_nettype wire
