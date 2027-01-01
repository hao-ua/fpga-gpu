// vf_issue — the vertex feed's draw state and issue sequencer.
//   A draw starts (dr_start while issue_idle), its descriptors are copied (16 cycles, until cp_last), then per index:
//   the launch of a partly filled warp first (the assembler waits for a vertex of the forming warp: need with
//   need_slot = cs; a warp otherwise launches full, so that the core's lanes are used), the draw's end,
//   or the next index (idx_ready and no reference waiting) -> the vertex cache's answer (hit) -> on a miss the 16
//   attributes through the address pipe (done when ga = 16 and both stages are empty) -> the next lane, or the launch
//   of a full warp -> a launch job (when the job FIFO has space) -> the next result slot (any free slot other than
//   the forming one).
//   Outputs: the draw's state as levels (indexed, u8, ip, vidx, cs, cl, dbank, dps, dvm; ix_act: the prefetcher may
//   fetch), the decisions as one-cycle strobes (dr_go: the draw is taken; ln_go: the launch job is pushed; nw_go: slot
//   ns is taken, with alloc / alloc_slot registered) and the state levels s_ptq (the cache is asked this cycle), g_run
//   (the pipe gathers), issue_idle, dcopy_busy. busy collects the feed's activity.
`default_nettype none
module vf_issue #(
    parameter int NL = 16,                       // lanes of the vertex core's warp
    parameter int NSLOT = 8                      // result slots of vtx_rbuf
)(
    input  wire        clk, rst,
    input  wire        dr_start,
    input  wire        dr_indexed, dr_u8,
    input  wire [29:0] dr_idx_base,              // byte address of index 0
    input  wire [31:0] dr_first, dr_count,
    input  wire        dr_bank,
    input  wire [7:0]  dr_varmask,
    input  wire        dr_ps,
    output wire        busy,
    output wire        issue_idle,
    output wire        dcopy_busy,
    input  wire [NSLOT-1:0] slot_free,
    input  wire        need,                     // the assembler waits for result slot need_slot
    input  wire [$clog2(NSLOT)-1:0] need_slot,
    output reg         alloc,
    output reg  [$clog2(NSLOT)-1:0] alloc_slot,
    // the draw's state
    output reg         indexed, u8,
    output reg  [29:0] ip,                       // the byte position of the next index
    output wire        ix_act,
    output reg  [31:0] vidx,                     // the resolved vertex index
    output reg  [$clog2(NSLOT)-1:0] cs,          // the forming warp's result slot
    output reg  [$clog2(NL+1)-1:0] cl,           // lanes filled (0..NL)
    output reg         dbank, dps,
    output reg  [7:0]  dvm,
    // the decisions
    output wire        dr_go,
    output wire        s_ptq,
    output wire        g_run,
    output wire        ln_go,
    output wire        nw_go,
    output reg  [$clog2(NSLOT)-1:0] ns,
    // the other parts' answers
    input  wire        cp_last,
    input  wire [15:0] iraw,
    input  wire        idx_ready,
    input  wire        hit,
    input  wire        ref_valid,
    input  wire [4:0]  ga,
    input  wire        s0_v, s1_v,
    input  wire        jq_space,
    // activity (busy)
    input  wire        jv,
    input  wire [7:0]  inflight,
    input  wire        in_start, va_we, jq_push
);
    localparam int SW = $clog2(NSLOT);
    localparam int CLW = $clog2(NL + 1);
    (* keep = "true" *) reg rst_q = 1'b1;                      // the part's own copy
    always @(posedge clk) rst_q <= rst;
    reg  [31:0] first, count, i;
    reg         end_pend;                        // after the launch: the draw is over (no next index)
    typedef enum logic [2:0] {I_IDLE, I_COPY, I_IDX, I_PTQ, I_GATH, I_LAUNCH, I_NEWSLOT} ist_t;
    ist_t ist;
    assign issue_idle = (ist == I_IDLE);
    assign dcopy_busy = (ist == I_COPY);
    // the next slot: ANY free one other than the forming slot
    reg ns_ok;
    always @* begin
        ns_ok = 1'b0; ns = '0;
        for (int k = NSLOT-1; k >= 0; k--) if (slot_free[k] && k != int'(cs)) begin ns_ok = 1'b1; ns = SW'(k); end
    end
    wire [31:0] idx_val = !indexed ? first + i : u8 ? {24'd0, iraw[7:0]} : {16'd0, iraw};
    assign ix_act = indexed & (ist != I_IDLE) & (i != count);
    assign g_run  = (ist == I_GATH);
    assign s_ptq  = (ist == I_PTQ);
    assign dr_go  = (ist == I_IDLE) & dr_start;
    assign ln_go  = (ist == I_LAUNCH) & jq_space;
    assign nw_go  = (ist == I_NEWSLOT) & ns_ok;
    assign busy = (ist != I_IDLE) | jv | (inflight != 8'd0) | in_start | va_we | ref_valid | jq_push;
    always @(posedge clk) begin
        if (rst_q) begin
            ist <= I_IDLE; alloc <= 1'b0;
            cs <= '0; cl <= '0; end_pend <= 1'b0; i <= 32'd0; count <= 32'd0; indexed <= 1'b0; u8 <= 1'b0;
            ip <= 30'd0;
        end else begin
            alloc <= 1'b0;
            case (ist)
                I_IDLE: if (dr_start) begin
                    indexed <= dr_indexed; u8 <= dr_u8; ip <= dr_idx_base; first <= dr_first; count <= dr_count;
                    dbank <= dr_bank; dvm <= dr_varmask; dps <= dr_ps;
                    i <= 32'd0; end_pend <= 1'b0; ist <= I_COPY;
                end
                // the shadow descriptors into the draw's bank (16 cycles)
                I_COPY: begin
                    if (cp_last) ist <= I_IDX;
                end
                // the next index (or the draw's end); the launch the assembler waits for comes first
                I_IDX: begin
                    if (need && need_slot == cs && cl != '0) ist <= I_LAUNCH;
                    else if (i == count) begin
                        if (cl != '0) begin end_pend <= 1'b1; ist <= I_LAUNCH; end else ist <= I_IDLE;
                    end else if (idx_ready && !ref_valid) begin vidx <= idx_val; i <= i + 32'd1; ip <= ip + (u8 ? 30'd1 : 30'd2); ist <= I_PTQ; end
                end
                // cache lookup: a hit goes on to the next index, a miss to the gather
                I_PTQ: begin
                    if (hit) ist <= I_IDX;
                    else begin
                        ist <= I_GATH;
                    end
                end
                // the 16 attributes through the pipe; done when it has drained
                I_GATH: if (ga == 5'd16 && !s0_v && !s1_v) begin
                    if (cl == CLW'(NL-1)) begin cl <= CLW'(NL); ist <= I_LAUNCH; end else begin cl <= cl + CLW'(1); ist <= I_IDX; end   // (the warp is full with its NL-th lane)
                end
                // launch the forming warp (a job, behind its lanes' writes), then take the next slot
                I_LAUNCH: if (jq_space) begin
                    ist <= I_NEWSLOT;
                end
                I_NEWSLOT: if (ns_ok) begin
                    alloc <= 1'b1; alloc_slot <= ns; cs <= ns; cl <= '0;
                    ist <= end_pend ? I_IDLE : I_IDX;
                end
                default: ist <= I_IDLE;
            endcase
        end
    end
endmodule
`default_nettype wire
