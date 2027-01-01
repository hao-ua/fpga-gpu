// vf_pipe — the vertex feed's address pipe and the two descriptor banks it reads.
//   While g_run the attributes 0..15 of the vertex vidx enter one per cycle (ga counts them; a miss in the vertex
//   cache — s_ptq without hit — restarts it at 0): stage 0 holds the attribute's descriptor out of the draw's bank
//   (read without a register at {dbank, attribute}) and index * stride, stage 1 the byte address
//   base + offset + index * stride (mod 2^30) and the address of the burst after it. s1_cross: the attribute's span
//   reaches into the second burst. Stage 1 is held until its attribute is taken: take_en (the lookup has both
//   entries) for an enabled attribute, take_cn (job space) for a disabled one.
//   The banks are written through dw_* (one entry per cycle while the descriptors are copied).
//   Ports: g_run, s_ptq, hit, vidx, dbank, jq_space, take_en levels; stage 1 and ga, s0_v as levels; dw_* a memory
//   write port.
`default_nettype none
module vf_pipe (
    input  wire        clk, rst,
    input  wire        g_run,
    input  wire        s_ptq,
    input  wire        hit,
    input  wire [31:0] vidx,
    input  wire        dbank,
    input  wire        jq_space,
    input  wire        take_en,
    output wire        take_cn,
    output reg  [4:0]  ga,                       // the attribute entering the pipe (0..16)
    output reg         s0_v,
    output reg         s1_v, s1_en, s1_nm,
    output reg  [3:0]  s1_a,
    output reg  [2:0]  s1_ty, s1_sz,
    output reg  [29:0] s1_addr, s1_addr1,        // s1_addr1 = s1_addr + 32 (the next burst)
    output wire        s1_cross,
    // the banks' write port
    input  wire        dw_we,
    input  wire [4:0]  dw_a,
    input  wire        dw_en,
    input  wire [2:0]  dw_ty,
    input  wire        dw_nm,
    input  wire [2:0]  dw_sz,
    input  wire [29:0] dw_bo, dw_strd
);
    (* keep = "true" *) reg rst_q = 1'b1;                      // the part's own copy
    always @(posedge clk) rst_q <= rst;
    reg         d_en [0:31]; reg [2:0] d_ty [0:31]; reg d_nm [0:31]; reg [2:0] d_sz [0:31];   // {bank, attribute}
    reg  [29:0] d_bo [0:31], d_strd [0:31];
    reg         s0_en, s0_nm; reg [3:0] s0_a; reg [2:0] s0_ty, s0_sz; reg [29:0] s0_prod, s0_bo;
    wire [1:0]  s1_esz_l = (s1_ty[2:1] == 2'b00) ? 2'd0 : (s1_ty[2:1] == 2'b01) ? 2'd1 : 2'd2;   // log2 of the element size
    wire [5:0]  s1_span = 6'(s1_sz) << s1_esz_l;
    assign      s1_cross = (6'(s1_addr[4:0]) + s1_span) > 6'd32;
    assign take_cn = s1_v & ~s1_en & jq_space;
    wire take    = take_en | take_cn;
    wire adv     = ~s1_v | take;
    // the strides in two registers ahead of the multiplier: strd = the entering attribute's (ga), strd_n = the one after
    // it. Before a vertex (ga = 16, the pipe empty) strd_n holds attribute 0's; the lookup's cycle moves it up
    reg  [29:0] strd, strd_n;
    wire [3:0]  sn_a = g_run ? ga[3:0] + 4'd2 : {3'd0, s_ptq};
    always @(posedge clk) begin
        if (!g_run | adv) strd_n <= d_strd[{dbank, sn_a}];
        if (s_ptq | (g_run & adv)) strd <= strd_n;
    end
    // synthesis translate_off
    always @(posedge clk) if (!rst_q && g_run && ga != 5'd16 && strd !== d_strd[{dbank, ga[3:0]}]) $fatal(1, "vf_pipe: the stride ahead is not attribute %0d's", ga);
    // synthesis translate_on
    always @(posedge clk) begin
        if (rst_q) begin
            ga <= 5'd16; s0_v <= 1'b0; s1_v <= 1'b0;
        end else begin
            // ---------------- the address pipe (the draw's descriptor bank)
            if (adv) begin
                s1_v <= s0_v; s1_en <= s0_en; s1_nm <= s0_nm; s1_a <= s0_a; s1_ty <= s0_ty; s1_sz <= s0_sz;
                s1_addr <= s0_bo + s0_prod; s1_addr1 <= s0_bo + s0_prod + 30'd32;
                s0_v <= g_run & (ga != 5'd16); s0_a <= ga[3:0]; s0_en <= d_en[{dbank, ga[3:0]}]; s0_ty <= d_ty[{dbank, ga[3:0]}]; s0_nm <= d_nm[{dbank, ga[3:0]}]; s0_sz <= d_sz[{dbank, ga[3:0]}];
                s0_prod <= 30'(vidx[29:0] * strd); s0_bo <= d_bo[{dbank, ga[3:0]}];
                if (g_run && ga != 5'd16) ga <= ga + 5'd1;
            end
            // the shadow descriptors into the draw's bank
            if (dw_we) begin
                d_en[dw_a] <= dw_en; d_ty[dw_a] <= dw_ty; d_nm[dw_a] <= dw_nm; d_sz[dw_a] <= dw_sz;
                d_bo[dw_a] <= dw_bo; d_strd[dw_a] <= dw_strd;
            end
            // a miss in the vertex cache: the vertex's 16 attributes
            if (s_ptq) begin
                if (hit) begin end
                else begin
                    ga <= 5'd0;
                end
            end
        end
    end
    wire _unused = &{1'b0, vidx[31:30]};
endmodule
`default_nettype wire
