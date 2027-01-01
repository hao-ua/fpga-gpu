// vf_desc — the vertex feed's attribute descriptor shadow (the host's current state) and its copy into a draw's bank.
//   Host side: ad_we writes one attribute's descriptor (type, normalized, size, base + offset, stride) and its enable
//   bit, ac_we one attribute's constant; the tables take a write in any cycle, the enable / constant-written masks only
//   out of reset.
//   Copy: dr_go (one cycle: a draw starts) puts the copy at attribute 0; while s_copy is high one attribute per cycle
//   goes out on the bank write port — dw_we with dw_a = {dbank, attribute} and the attribute's entry, its constant
//   resolved (the written one, or (0, 0, 0, 1) when none was written); cp_last is high in the cycle of attribute 15.
//   Ports: dr_go a one-cycle strobe; s_copy, dbank levels; dw_* a memory write port (enable, address and data in the
//   same cycle, read from the tables without a register).
`default_nettype none
module vf_desc #(
    parameter int W = 24
)(
    input  wire        clk, rst,
    // attribute descriptor table (the shadow)
    input  wire        ad_we,
    input  wire [3:0]  ad_idx,
    input  wire        ad_en,
    input  wire [2:0]  ad_type,                  // attr_conv's type codes
    input  wire        ad_norm,
    input  wire [2:0]  ad_size,                  // components 1..4
    input  wire [29:0] ad_base, ad_stride, ad_off,   // bytes
    input  wire        ac_we,
    input  wire [3:0]  ac_idx,
    input  wire [4*W-1:0] ac_const,
    // the copy
    input  wire        dr_go,
    input  wire        s_copy,
    input  wire        dbank,
    output wire        cp_last,
    // the banks' write port
    output wire        dw_we,
    output wire [4:0]  dw_a,                     // {bank, attribute}
    output wire        dw_en,
    output wire [2:0]  dw_ty,
    output wire        dw_nm,
    output wire [2:0]  dw_sz,
    output wire [29:0] dw_bo, dw_strd,
    output wire [4*W-1:0] dw_const
);
    localparam [W-1:0] ONE1 = ((1 << 6) - 1) << 16;         // FP24 1.0 = 0x3F0000 (W = 24)
    reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;
    reg  [2:0]  s_ty [0:15]; reg s_nm [0:15]; reg [2:0] s_sz [0:15];
    reg  [29:0] s_bo [0:15], s_strd [0:15];      // base + offset (bytes), stride (bytes)
    reg  [4*W-1:0] s_const [0:15];
    reg  [15:0] en_mask, cv_mask;                // enabled; a constant was written (else the ES 2.0 default (0, 0, 0, 1))
    always @(posedge clk) begin
        if (ad_we) begin s_ty[ad_idx] <= ad_type; s_nm[ad_idx] <= ad_norm; s_sz[ad_idx] <= ad_size; s_bo[ad_idx] <= ad_base + ad_off; s_strd[ad_idx] <= ad_stride; end
        if (ac_we) s_const[ac_idx] <= ac_const;
    end
    always @(posedge clk) begin
        if (rst_q) begin en_mask <= 16'd0; cv_mask <= 16'd0; end
        else begin
            if (ad_we) en_mask[ad_idx] <= ad_en;
            if (ac_we) cv_mask[ac_idx] <= 1'b1;
        end
    end
    reg  [3:0]  cp_i;                            // the copy's attribute
    always @(posedge clk) begin
        if (rst_q) begin end
        else begin
            if (dr_go) cp_i <= 4'd0;
            if (s_copy) cp_i <= cp_i + 4'd1;
        end
    end
    assign cp_last  = (cp_i == 4'd15);
    assign dw_we    = s_copy;
    assign dw_a     = {dbank, cp_i};
    assign dw_en    = en_mask[cp_i];
    assign dw_ty    = s_ty[cp_i];
    assign dw_nm    = s_nm[cp_i];
    assign dw_sz    = s_sz[cp_i];
    assign dw_bo    = s_bo[cp_i];
    assign dw_strd  = s_strd[cp_i];
    assign dw_const = cv_mask[cp_i] ? s_const[cp_i] : {ONE1, {3*W{1'b0}}};
endmodule
`default_nettype wire
