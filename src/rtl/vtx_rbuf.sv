// vtx_rbuf — the vertex result buffer of board A's front end (a_vertex.sv). Finished warps leave
//   the vertex core in launch order; this block copies each one's rows — gl_Position and the varyings the fragment
//   shader reads (varmask) — out of the core's output store (out_sel, one row per cycle, the row registered) into FOUR
//   BANKS of block RAM, so that a row — one component of all lanes — is written in one cycle and the assembler reads any
//   vertex's vec4 in one. Component c of lane l lies in bank (l + c) mod 4 at address {result slot, vec4 index, c}
//   (index 0..7 = varying, 8 = gl_Position, 9 = the gl_PointSize row when ps_en: a POINTS draw), the lanes l, l + 4,
//   l + 8 .. side by side in one word: the lanes of a row go to all four banks, and so do the components of a lane.
//   NSLOT result slots: the feed allocates them in order (alloc clears the slot's done flag), the launch order maps the
//   core's retiring warp to its slot (a small FIFO), done[slot] rises after the last row, and a reference count per
//   slot (one per reference the feed pushes, one less per reference the assembler releases) says when a slot is free
//   again (slot_free). Read port: {rd_slot, rd_vidx, rd_lane} -> rd_data (the vec4), valid the cycle after. A row
//   passes a register before it is written, so the last one is in the banks at the end of the first cycle of done: the
//   assembler registers the address of a read that done allows, so its read comes a cycle later than that.
`default_nettype none
module vtx_rbuf #(
    parameter int W = 24,
    parameter int NL = 16,                       // lanes of the vertex core's warp (4, 8, 16 or 32): NL / 4 to a bank's word
    parameter int NSLOT = 8,
    parameter int LQ = 8,                        // launched-slot FIFO depth (>= the core's warps in flight)
    parameter int RCW = 7                        // bits of a slot's reference count: every reference in the assembler (its
                                                 // queue and the few it holds) may point at one slot
)(
    input  wire        clk, rst,
    // vertex core results
    input  wire        out_valid,
    output reg         out_ack,
    output reg  [6:0]  out_sel,
    input  wire [NL*W-1:0] out_row,
    // slots
    input  wire        launch,                   // slot launch_slot was launched into the core, with its draw's copy set:
    input  wire [$clog2(NSLOT)-1:0] launch_slot,
    input  wire [7:0]  launch_varmask,           //   the varyings to copy (the fragment shader's read set) and
    input  wire        launch_ps,                //   whether to copy the gl_PointSize row too (vec4 index 9; a POINTS draw)
                                                 //   (per launch: draws overlap in the core)
    input  wire        alloc,                    // slot alloc_slot begins a new use
    input  wire [$clog2(NSLOT)-1:0] alloc_slot,
    input  wire        ref_inc,                  // a reference to slot ref_inc_slot was pushed
    input  wire [$clog2(NSLOT)-1:0] ref_inc_slot,
    input  wire        ref_dec,                  // a reference to slot ref_dec_slot was released
    input  wire [$clog2(NSLOT)-1:0] ref_dec_slot,
    output wire [NSLOT-1:0] slot_free,
    output reg  [NSLOT-1:0] done,
    output wire        lq_empty,
    // read port (the assembler)
    input  wire [$clog2(NSLOT)-1:0] rd_slot,
    input  wire [3:0]  rd_vidx,
    input  wire [$clog2(NL)-1:0] rd_lane,
    output wire [4*W-1:0] rd_data
);
    localparam int SW = $clog2(NSLOT), AW = SW + 4, LNW = $clog2(NL);
    // ---- launched-slot FIFO: {point size row, varmask, slot}
    localparam int LW = $clog2(LQ);
    reg [SW+8:0] lq [0:LQ-1]; reg [LW-1:0] lq_wp, lq_rp; reg [LW:0] lq_cnt;
    assign lq_empty = (lq_cnt == '0);
    // ---- reference counts, and the in-flight guard: a slot is free only when no reference is left AND its warp is not
    //      between its allocation and the end of its copy (the assembler releases a draw's trailing
    //      references unread, so a count can reach 0 while the warp still runs; re-allocating the slot then would clear
    //      its done flag, which the late copy sets again for the wrong use). Slot 0 is the forming slot after reset.
    reg [RCW-1:0] rc [0:NSLOT-1];
    reg [NSLOT-1:0] inflight;
    genvar gs;
    generate for (gs = 0; gs < NSLOT; gs = gs + 1) begin : RC
        always @(posedge clk)
            if (rst) rc[gs] <= '0;
            else rc[gs] <= rc[gs] + RCW'(ref_inc && ref_inc_slot == SW'(gs)) - RCW'(ref_dec && ref_dec_slot == SW'(gs));
        assign slot_free[gs] = (rc[gs] == '0) & ~inflight[gs];
    end endgenerate
    // ---- the copy: rows of the retiring warp into the banks. out_sel = {item, comp} this cycle; the core's row for it
    //      arrives next cycle (registered read), is registered then (r_row) and written the cycle after, at the address
    //      registered alongside.
    reg        c_run; reg [SW-1:0] c_slot; reg [9:0] c_rem;    // bit 9 = point size, 8 = position, 7..0 = varyings still to copy
    reg [1:0]  c_comp;
    reg        w_v, w_last; reg [AW-1:0] w_addr; reg [1:0] w_comp; reg [SW-1:0] w_slot;
    reg [3:0]  c_item;                                          // the vec4 being read (8 = position first, 9 = point size last)
    always @* begin c_item = 4'd9; for (int k = 7; k >= 0; k--) if (c_rem[k]) c_item = 4'(k); if (c_rem[8]) c_item = 4'd8; end
    wire c_last_item = ((c_rem & (c_rem - 10'd1)) == 10'd0);
    wire c_last = c_run & c_last_item & (c_comp == 2'd3);      // the last row of the warp is being read
    always @* out_sel = {(c_item == 4'd8) ? 5'd16 : (c_item == 4'd9) ? 5'd17 : {1'b0, c_item}, c_comp};
    always @(posedge clk) begin
        if (rst) begin c_run <= 1'b0; w_v <= 1'b0; w_last <= 1'b0; out_ack <= 1'b0; lq_wp <= '0; lq_rp <= '0; lq_cnt <= '0; done <= '0; inflight <= NSLOT'(1); end
        else begin
            out_ack <= 1'b0;
            if (launch) begin lq[lq_wp] <= {launch_ps, launch_varmask, launch_slot}; lq_wp <= lq_wp + 1'b1; end
            if (alloc) begin done[alloc_slot] <= 1'b0; inflight[alloc_slot] <= 1'b1; end
            if (w_v && w_last) inflight[w_slot] <= 1'b0;
            w_v <= c_run; w_last <= c_last; w_addr <= {c_slot, c_item}; w_comp <= c_comp; w_slot <= c_slot;
            if (!c_run) begin
                if (out_valid && lq_cnt != '0 && !out_ack) begin
                    c_run <= 1'b1; c_slot <= lq[lq_rp][SW-1:0]; c_rem <= {lq[lq_rp][SW+8], 1'b1, lq[lq_rp][SW+7:SW]}; c_comp <= 2'd0;
                end
            end else begin
                c_comp <= c_comp + 1'b1;
                if (c_comp == 2'd3) begin
                    c_rem <= c_rem & ~(10'd1 << c_item);
                    if (c_last_item) begin c_run <= 1'b0; out_ack <= 1'b1; lq_rp <= lq_rp + 1'b1; end
                end
            end
            if (w_v && w_last) done[w_slot] <= 1'b1;             // the last row is written next cycle
            lq_cnt <= lq_cnt + (LW+1)'(launch) - (LW+1)'(c_last);
        end
    end
    // ---- the row's register: the core's output store -> this register -> the rotation -> the banks
    reg [NL*W-1:0] r_row; reg r_v; reg [AW-1:0] r_addr; reg [1:0] r_comp;
    always @(posedge clk) begin r_row <= out_row; r_v <= w_v & ~rst; r_addr <= w_addr; r_comp <= w_comp; end
    // ---- the banks, a word = NGL lanes of one component
    localparam int NGL = NL / 4;
    wire [NGL*W-1:0] bq [0:3];
    genvar gb, gl;
    generate for (gb = 0; gb < 4; gb = gb + 1) begin : BK
        (* ram_style="block" *) reg [NGL*W-1:0] m [0:(4 << AW)-1];
        reg  [NGL*W-1:0] q;
        // written: the lanes l with l mod 4 = gb - component; read: the component gb - lane of the lane asked for
        wire [1:0] wl = 2'(gb) - r_comp, rc_sel = 2'(gb) - rd_lane[1:0];
        wire [NGL*W-1:0] d;
        for (gl = 0; gl < NGL; gl = gl + 1) begin : BL
            wire [W-1:0] l0 = r_row[(4*gl + 0)*W +: W], l1 = r_row[(4*gl + 1)*W +: W],
                         l2 = r_row[(4*gl + 2)*W +: W], l3 = r_row[(4*gl + 3)*W +: W];
            assign d[gl*W +: W] = wl[1] ? (wl[0] ? l3 : l2) : (wl[0] ? l1 : l0);
        end
        always @(posedge clk) begin
            if (r_v) m[{r_addr, r_comp}] <= d;
            q <= m[{rd_slot, rd_vidx, rc_sel}];
        end
        assign bq[gb] = q;
    end endgenerate
    // the vec4 of the lane read: component c out of bank lane + c, the lane's place in the word
    reg [LNW-1:0] rl_q;
    always @(posedge clk) rl_q <= rd_lane;
    generate for (gb = 0; gb < 4; gb = gb + 1) begin : RQ
        reg [1:0] bs;                                            // component gb's bank
        always @(posedge clk) bs <= rd_lane[1:0] + 2'(gb);
        wire [NGL*W-1:0] bw = bq[bs];
        wire [W-1:0] ln [0:NGL-1];
        for (gl = 0; gl < NGL; gl = gl + 1) begin : LN
            assign ln[gl] = bw[gl*W +: W];
        end
        if (NGL == 1) assign rd_data[gb*W +: W] = ln[0];
        else          assign rd_data[gb*W +: W] = ln[rl_q[LNW-1:2]];
    end endgenerate
    // synthesis translate_off
    generate for (gs = 0; gs < NSLOT; gs = gs + 1) begin : RCC
        always @(posedge clk) if (!rst && (&rc[gs]) && ref_inc && ref_inc_slot == SW'(gs) && !(ref_dec && ref_dec_slot == SW'(gs)))
            $fatal(1, "vtx_rbuf: the reference count of slot %0d overflows", gs);
    end endgenerate
    // synthesis translate_on
endmodule
`default_nettype wire
