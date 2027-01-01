// vf_conv — the vertex feed's conversion and write into the core's lane.
//   Stage P1 (p1_v with the job's lane, attribute, type, normalized flag, size, byte offset, the selected 20 bytes
//   or the constant) -> the four components' raw words -> attr_conv (four converters, latency 6) -> the vec4 written
//   into the core's lane: va_we with va_lane / va_idx / va_data, components beyond the attribute's size read
//   (0, 0, 0, 1). A constant goes through the converters as FP24. wr_now: a converted attribute is written this cycle.
//   Ports: stage P1 registered, p1_v one cycle per job; va_we a one-cycle strobe with its data.
`default_nettype none
module vf_conv #(
    parameter int W = 24,
    parameter int NL = 16
)(
    input  wire        clk, rst,
    input  wire        p1_v, p1_const, p1_nm,
    input  wire [$clog2(NL)-1:0] p1_lane,
    input  wire [3:0]  p1_a,
    input  wire [2:0]  p1_ty, p1_sz,
    input  wire [1:0]  p1_o,
    input  wire [159:0] p1_sel,
    input  wire [4*W-1:0] p1_cval,
    output wire        wr_now,
    // vertex core: attributes of the warp being filled
    output reg         va_we,
    output reg  [$clog2(NL)-1:0] va_lane,
    output reg  [3:0]  va_idx,
    output reg  [4*W-1:0] va_data
);
    localparam int LNW = $clog2(NL);
    localparam [W-1:0] ONE1 = ((1 << 6) - 1) << 16;         // FP24 1.0 = 0x3F0000 (W = 24)
    localparam [2:0] T_FP24 = 3'd6;
    (* keep = "true" *) reg rst_q = 1'b1;                      // the part's own copy
    always @(posedge clk) rst_q <= rst;
    wire [127:0] w128 = p1_sel[p1_o*8 +: 128];
    wire [1:0] p1_esz_l = (p1_ty[2:1] == 2'b00) ? 2'd0 : (p1_ty[2:1] == 2'b01) ? 2'd1 : 2'd2;
    wire [31:0] craw [0:3]; wire [W-1:0] cres [0:3]; wire [3:0] cres_v;
    genvar gk;
    generate for (gk = 0; gk < 4; gk = gk + 1) begin : CV
        assign craw[gk] = p1_const ? {{(32-W){1'b0}}, p1_cval[gk*W +: W]} :
                          (p1_esz_l == 2'd0) ? {24'd0, w128[gk*8 +: 8]} : (p1_esz_l == 2'd1) ? {16'd0, w128[gk*16 +: 16]} : w128[gk*32 +: 32];
        attr_conv #(.EXP_W(7), .MAN_W(W-8)) u_cv (.clk, .rst(rst_q), .in_valid(p1_v), .raw(craw[gk]), .ty(p1_const ? T_FP24 : p1_ty), .nm(p1_nm),
            .out_valid(cres_v[gk]), .result(cres[gk]));
    end endgenerate
    reg  [LNW-1:0] dl_lane [0:5]; reg [3:0] dl_a [0:5]; reg [2:0] dl_sz [0:5];   // the job's lane / attribute / size alongside the converters (latency 6)
    assign wr_now = cres_v[0];
    always @(posedge clk) begin
        if (rst_q) begin
            va_we <= 1'b0;
        end else begin
            va_we <= 1'b0;
            dl_lane[0] <= p1_lane; dl_a[0] <= p1_a; dl_sz[0] <= p1_sz;
            for (int k = 1; k < 6; k++) begin dl_lane[k] <= dl_lane[k-1]; dl_a[k] <= dl_a[k-1]; dl_sz[k] <= dl_sz[k-1]; end
            if (wr_now) begin
                va_we <= 1'b1; va_lane <= dl_lane[5]; va_idx <= dl_a[5];
                for (int k = 0; k < 4; k++) va_data[k*W +: W] <= (k < int'(dl_sz[5])) ? cres[k] : (k == 3) ? ONE1 : '0;
            end
        end
    end
    wire _unused = &{1'b0, cres_v[3:1]};
endmodule
`default_nettype wire
