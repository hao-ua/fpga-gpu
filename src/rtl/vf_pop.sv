// vf_pop — the vertex feed's job FIFO and the build side's pop stage.
//   The FIFO takes the registered push (jq_push with jq_wd); jq_space / jq_space_nx tell the issue side there is room
//   (now / still next cycle, the push in flight counted). Jobs are popped in order, one per cycle:
//   * an ATTR job when its bursts' data is present (c_v of its entries): the component bytes are selected out of the
//     two-burst window (the cache's data, read without a register) into stage P1; p0_attr with j_e0 / j_e1 / j_two
//     unlocks the entries;
//   * a CONST job: the attribute's constant out of the job's bank (block RAM, its output register p1_cval loaded at
//     the pop) into stage P1;
//   * a LAUNCH job when every earlier write has been made (inflight = 0): in_start with the warp's lanes and bank,
//     launch with the slot, varmask and point-size flag.
//   All of them wait for the core (in_ready) and never follow a launch directly. inflight counts the jobs popped and
//   not yet written (wr_now).
//   The cache's data is written by the returned burst whose return-order entry names a cache entry (r_valid without
//   rq_head[4]); the constants' bank through dw_we / dw_a / dw_const.
//   Ports: jq_push a one-cycle strobe with its word; stage P1 registered, p1_v one cycle per job; in_start / launch
//   one-cycle strobes with their data; c_v, in_ready levels.
`default_nettype none
module vf_pop #(
    parameter int W = 24,
    parameter int NL = 16,
    parameter int NSLOT = 8,
    parameter int NCE = 16,
    parameter int JQ = 64                        // job FIFO depth (a power of 2)
)(
    input  wire        clk, rst,
    // the job FIFO
    input  wire        jq_push,
    input  wire [31:0] jq_wd,
    output wire        jq_space, jq_space_nx,
    output wire        jv,
    // the burst cache: entries with data, the popped job's entries
    input  wire [NCE-1:0] c_v,
    output wire        p0_attr,
    output wire [3:0]  j_e0, j_e1,
    output wire        j_two,
    // the returned burst and the head of the return order; the constants' bank write port
    input  wire        r_valid,
    input  wire [4:0]  rq_head,
    input  wire [255:0] rd_data,
    input  wire        dw_we,
    input  wire [4:0]  dw_a,
    input  wire [4*W-1:0] dw_const,
    // stage P1
    output reg         p1_v, p1_const, p1_nm,
    output reg  [$clog2(NL)-1:0] p1_lane,
    output reg  [3:0]  p1_a,
    output reg  [2:0]  p1_ty, p1_sz,
    output reg  [1:0]  p1_o,
    output reg  [159:0] p1_sel,
    output reg  [4*W-1:0] p1_cval,
    input  wire        wr_now,
    output reg  [7:0]  inflight,                 // jobs popped and not yet written
    // vertex core / result slots: the launch
    input  wire        in_ready,
    output reg         in_start,
    output reg         in_bank,                  // the launching warp's uniform bank
    output reg  [NL-1:0] in_active,
    output reg         launch,
    output reg  [$clog2(NSLOT)-1:0] launch_slot,
    output reg  [7:0]  launch_varmask,
    output reg         launch_ps,
    // simulation check
    output wire [$clog2(JQ):0] chk_jq_cnt
);
    localparam int SW = $clog2(NSLOT), CW = $clog2(NCE), JW = $clog2(JQ);
    localparam int LNW = $clog2(NL);
    localparam [1:0] K_ATTR = 2'd0, K_CONST = 2'd1, K_LAUNCH = 2'd2;
    (* keep = "true" *) reg rst_q = 1'b1;                      // the part's own copy
    always @(posedge clk) rst_q <= rst;
    (* ram_style = "block" *) reg [4*W-1:0] d_const [0:31];   // the constant resolved (the default when none was written);
                                                 // block RAM: its one read lands in p1_cval at the pop
    (* ram_style = "distributed" *) reg [255:0] c_d [0:NCE-1];
    // job FIFO
    (* ram_style = "distributed" *) reg [31:0] jq [0:JQ-1];
    reg  [JW-1:0] jq_wp, jq_rp; reg [JW:0] jq_cnt;
    assign jq_space = (jq_cnt < (JW+1)'(JQ - 2));              // the push is registered: a decision may follow before the count sees it
    wire jq_pop;
    assign jq_space_nx = ((jq_cnt + (JW+1)'(jq_push)) < (JW+1)'(JQ - 2));
    assign chk_jq_cnt = jq_cnt;
    // ================================================================ the build side
    assign jv = (jq_cnt != '0);
    wire [31:0] jh = jq[jq_rp];
    wire [1:0] j_kind = jh[1:0]; wire [4:0] j_lane = jh[6:2]; wire [3:0] j_a = jh[10:7]; wire [2:0] j_ty = jh[13:11]; wire j_nm = jh[14];
    wire [2:0] j_sz = jh[17:15]; wire [4:0] j_o = jh[22:18]; assign j_e0 = jh[26:23]; assign j_e1 = jh[30:27]; assign j_two = jh[31];
    assign p0_attr = jv & (j_kind == K_ATTR) & c_v[j_e0[CW-1:0]] & (~j_two | c_v[j_e1[CW-1:0]]) & in_ready & ~in_start;
    wire p0_const  = jv & (j_kind == K_CONST) & in_ready & ~in_start;
    wire p0_launch = jv & (j_kind == K_LAUNCH) & (inflight == 8'd0) & in_ready & ~in_start;
    assign jq_pop = p0_attr | p0_const | p0_launch;
    wire [511:0] cwin = {c_d[j_e1[CW-1:0]], c_d[j_e0[CW-1:0]]};
    wire [159:0] csel = cwin[j_o[4:2]*32 +: 160];
    // a CONST job's value (nm = the draw's bank): p1_cval is the block RAM's output register, loaded at the pop
    always @(posedge clk) if (p0_attr | p0_const) p1_cval <= d_const[{j_nm, j_a}];
    always @(posedge clk) begin
        if (rst_q) begin
            in_start <= 1'b0; launch <= 1'b0;
            jq_wp <= '0; jq_rp <= '0; jq_cnt <= '0;
            inflight <= 8'd0; p1_v <= 1'b0;
        end else begin
            in_start <= 1'b0; launch <= 1'b0;
            if (r_valid) begin
                if (rq_head[4]) begin end
                else begin c_d[rq_head[CW-1:0]] <= rd_data; end
            end
            // the resolved constants into the draw's bank
            if (dw_we) begin
                d_const[dw_a] <= dw_const;
            end
            // ---------------- the job FIFO (the push is registered: it lands the cycle after the decision)
            if (jq_push) begin jq[jq_wp] <= jq_wd; jq_wp <= jq_wp + JW'(1); end
            if (jq_pop) jq_rp <= jq_rp + JW'(1);
            jq_cnt <= jq_cnt + (JW+1)'(jq_push) - (JW+1)'(jq_pop);
            // ---------------- the build side
            p1_v <= p0_attr | p0_const;
            if (p0_attr | p0_const) begin
                p1_const <= p0_const; p1_lane <= j_lane[LNW-1:0]; p1_a <= j_a; p1_ty <= j_ty; p1_nm <= j_nm; p1_sz <= j_sz; p1_o <= j_o[1:0];
                p1_sel <= csel;
            end
            if (p0_launch) begin                                    // (a launch job's o = the warp's lanes filled, less 1)
                in_start <= 1'b1; in_active <= NL'((33'd2 << j_o) - 33'd1); in_bank <= j_ty[1];
                launch <= 1'b1; launch_slot <= j_e0[SW-1:0]; launch_varmask <= {j_a, j_lane[3:0]}; launch_ps <= j_ty[0];
            end
            inflight <= inflight + 8'(p0_attr | p0_const) - 8'(wr_now);
        end
    end
    wire _unused = &{1'b0, j_lane, rq_head[3:0]};
endmodule
`default_nettype wire
