// vf_jobw — the vertex feed's job word and its registered push into the job FIFO.
//   Three sources, one push register (jq_push with jq_wd, one cycle; the job is in the FIFO the cycle after):
//   * the lookup's last burst of an enabled attribute (lk_done, not the first of two): an ATTR job {lane, attribute,
//     format, byte offset, the entries};
//   * a disabled attribute leaving the pipe (take_cn): a CONST job {lane, attribute, the draw's bank};
//   * the issue sequencer's launch (ln_go): a LAUNCH job {the varmask in lane / a, {bank, point size} in ty, the lanes
//     filled less 1 in o, the slot in e0}.
//   Job word: {two, e1[3:0], e0[3:0], o[4:0], sz[2:0], nm, ty[2:0], a[3:0], lane[4:0], kind[1:0]}.
//   Ports: lk_done, take_cn, ln_go one-cycle strobes with their fields as levels in the same cycle.
`default_nettype none
module vf_jobw #(
    parameter int NL = 16,
    parameter int NSLOT = 8,
    parameter int NCE = 16
)(
    input  wire        clk, rst,
    // an enabled attribute's lookup
    input  wire        lk_done,
    input  wire        l_ph,
    input  wire        s1_cross,
    input  wire [$clog2(NCE)-1:0] l_e0, lk_e,
    input  wire [3:0]  s1_a,
    input  wire [2:0]  s1_ty, s1_sz,
    input  wire        s1_nm,
    input  wire [29:0] s1_addr,
    // a disabled attribute
    input  wire        take_cn,
    // the launch
    input  wire        ln_go,
    input  wire [$clog2(NL+1)-1:0] cl,
    input  wire [$clog2(NSLOT)-1:0] cs,
    input  wire        dbank, dps,
    input  wire [7:0]  dvm,
    // the job FIFO's write port
    output reg         jq_push,
    output reg  [31:0] jq_wd
);
    localparam int LNW = $clog2(NL), CLW = $clog2(NL + 1);
    if (NL != 4 && NL != 8 && NL != 16 && NL != 32) $error("vtx_feed: NL is 4, 8, 16 or 32 (a 5-bit lane in the job)");
    localparam [1:0] K_ATTR = 2'd0, K_CONST = 2'd1, K_LAUNCH = 2'd2;
    localparam [2:0] T_FP24 = 3'd6;
    reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;
    function automatic [31:0] mkjob(input [1:0] kind, input [4:0] lane, input [3:0] a, input [2:0] ty, input nm, input [2:0] sz,
                                    input [4:0] o, input [3:0] e0, input [3:0] e1, input two);
        mkjob = {two, e1, e0, o, sz, nm, ty, a, lane, kind};
    endfunction
    always @(posedge clk) begin
        if (rst_q) begin
            jq_push <= 1'b0;
        end else begin
            jq_push <= 1'b0;
            if (lk_done) begin
                if (!l_ph && s1_cross) begin end
                else begin
                    jq_push <= 1'b1; jq_wd <= mkjob(K_ATTR, 5'(cl[LNW-1:0]), s1_a, s1_ty, s1_nm, s1_sz, s1_addr[4:0], l_ph ? 4'(l_e0) : 4'(lk_e), 4'(lk_e), l_ph);
                end
            end
            if (take_cn) begin jq_push <= 1'b1; jq_wd <= mkjob(K_CONST, 5'(cl[LNW-1:0]), s1_a, T_FP24, dbank, 3'd4, 5'd0, 4'd0, 4'd0, 1'b0); end
            if (ln_go) begin                                        // {varmask in lane / a, {bank, ps} in ty, the lanes in o, the slot in e0}
                jq_push <= 1'b1; jq_wd <= mkjob(K_LAUNCH, {1'b0, dvm[3:0]}, dvm[7:4], {1'b0, dbank, dps}, 1'b0, 3'd0, 5'(cl - CLW'(1)), 4'(cs), 4'd0, 1'b0);
            end
        end
    end
    wire _unused = &{1'b0, s1_addr[29:5]};
endmodule
`default_nettype wire
