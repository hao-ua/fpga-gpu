// vtx_feed — board A's vertex fetch and warp formation (a_vertex.sv). The gather is a pipeline with many DDR reads in
//   flight.
//   For each index of a draw (u8 / u16 from the index buffer at byte address dr_idx_base, or first + i for arrays; 32-bit
//   first / count) the vertex cache — 32 entries, direct-mapped by the index's low 5 bits, tag = the upper 27 bits,
//   flushed per draw — answers with the vertex's reference {result slot, lane} on a hit; on a miss the vertex takes the next
//   lane of the warp being formed and its 16 attributes are gathered and written into the vertex core's lane (va_*), and
//   the cache takes the entry. Every index produces one reference on the ref stream, in index order.
//   The issue side and the build side are decoupled by queues so that the DDR latency overlaps everything else.
//   This module is wiring only; its parts:
//   * vf_issue  — the draw's state and the issue sequencer (index by index: cache, gather, launch, next result slot);
//   * vf_desc   — the attribute descriptors the host writes (the SHADOW) and their copy into the draw's bank at its
//                 start (16 cycles; the previous draw's jobs read their own bank);
//   * vf_vref   — the vertex cache and the reference stream;
//   * vf_ixpf   — the INDEX PREFETCHER: two burst buffers; the burst holding the next index is fetched, then the one
//                 after it;
//   * vf_pipe   — the 2-stage address pipe over the 16 attribute descriptors of a missed vertex (byte address =
//                 base + offset + index * stride, mod 2^30) with the two descriptor banks;
//   * vf_bcache — the BURST CACHE (NCE fully associative entries of 32 bytes with a reference lock): the lookup of every
//                 burst an enabled attribute touches (one or two: a component span is <= 16 bytes), the read request
//                 for a missing one, allocation (any unlocked entry, round robin);
//   * vf_ddr    — the DDR read port (the prefetcher first, then the lookup) and the order of the returns (mem_arb
//                 returns reads in issue order: a small FIFO of destinations routes each burst to its cache entry or
//                 index buffer);
//   * vf_jobw   — the JOB {lane, attribute, format, byte offset, the entries} of an enabled attribute, the CONST job
//                 of a disabled one, the LAUNCH job (the warp is full, the draw ends, or the assembler waits for a
//                 vertex of the warp being formed); launches are jobs so that they stay ordered behind the lanes'
//                 writes;
//   * vf_pop    — the job FIFO and the BUILD side's pop: an ATTR job waits for its bursts' data and selects the
//                 component bytes out of the two-burst window (any byte offset), a CONST job reads the attribute's
//                 constant (ES 2.0 §2.7: (0, 0, 0, 1) until the host sets one), a LAUNCH job waits until every
//                 earlier write has been made and the core's warp slot is free, then launches (in_start);
//   * vf_conv   — the components to FP24 (attr_conv: BYTE / UNSIGNED_BYTE / SHORT / UNSIGNED_SHORT / FIXED / FLOAT /
//                 FP24, normalized or not — ES 2.0 §2.8) and the vec4 (components beyond the attribute's size read
//                 (0, 0, 0, 1)) written into the core's lane, one job per cycle.
//   DRAW OVERLAP: a draw starts (dr_start) as soon as the issue side is idle, while the previous draw's
//   jobs, warps and primitives are still in flight. The LAUNCH job carries the draw's bank (the core's uniform bank),
//   varmask and point-size flag to the core and vtx_rbuf.
//   DDR addresses are 32-bit words (the MIG app_addr unit), a burst = 8 words = 32 bytes; buffers are byte addressed here.
`default_nettype none
module vtx_feed #(
    parameter int W = 24,
    parameter int NL = 16,                       // lanes of the vertex core's warp (vertices per warp: 4, 8, 16 or 32)
    parameter int NSLOT = 8,                     // result slots of vtx_rbuf
    parameter int NCE = 16,                     // burst cache entries (<= 16: 4-bit ids in the job)
    parameter int JQ = 64                        // job FIFO depth (a power of 2)
)(
    input  wire        clk, rst,
    // draw (dr_start while issue_idle; draws overlap — the descriptors are copied into the draw's bank
    // first, the launch jobs carry the draw's bank / varmask / point-size flag to the core and vtx_rbuf)
    input  wire        dr_start,
    input  wire        dr_indexed, dr_u8,
    input  wire [29:0] dr_idx_base,              // byte address of index 0
    input  wire [31:0] dr_first, dr_count,
    input  wire        dr_bank,                  // the draw's uniform / descriptor bank (its parity)
    input  wire [7:0]  dr_varmask,               // the varyings its warps' results need (the fragment shader's read set)
    input  wire        dr_ps,                    // a POINTS draw: the gl_PointSize row is copied too
    output wire        busy,
    output wire        issue_idle,               // the next draw may start (its jobs queue behind this one's)
    output wire        dcopy_busy,               // the descriptor shadow is being copied: no VERTEX_ATTR write meanwhile
    // attribute descriptor table (the shadow: the host's current state; copied into the draw's bank at its start)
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
    // DDR read master (mem_arb port)
    output wire        r_en,
    output wire [28:0] r_addr,
    input  wire        r_rdy, r_valid,
    input  wire [255:0] rd_data,
    // vertex core: attributes of the warp being filled, launch
    output wire        va_we,
    output wire [$clog2(NL)-1:0] va_lane,
    output wire [3:0]  va_idx,
    output wire [4*W-1:0] va_data,
    input  wire        in_ready,
    output wire        in_start,
    output wire        in_bank,                  // the launching warp's uniform bank
    output wire [NL-1:0] in_active,
    // result slots (vtx_rbuf): the launch order, the allocation of a slot, which slots are free
    output wire        launch,                   // with in_start: slot launch_slot runs in the core next
    output wire [$clog2(NSLOT)-1:0] launch_slot,
    output wire [7:0]  launch_varmask,           // its draw's copy set
    output wire        launch_ps,
    output wire        alloc,                    // slot alloc_slot is taken for the next warp (its done flag clears)
    output wire [$clog2(NSLOT)-1:0] alloc_slot,
    input  wire [NSLOT-1:0] slot_free,
    // reference stream (one per index, in index order) to the assembler
    output wire        ref_valid,
    output wire [$clog2(NSLOT)-1:0] ref_slot,
    output wire [$clog2(NL)-1:0] ref_lane,
    input  wire        ref_ready,
    input  wire        need,                     // the assembler waits for result slot need_slot (levels)
    input  wire [$clog2(NSLOT)-1:0] need_slot
);
    localparam int SW = $clog2(NSLOT), CW = $clog2(NCE), JW = $clog2(JQ);
    localparam int LNW = $clog2(NL), CLW = $clog2(NL + 1);   // a lane; lanes filled (0..NL)
    // the draw's state and the sequencer's decisions
    wire        indexed, u8;
    wire [29:0] ip;
    wire        ix_act;
    wire [31:0] vidx;
    wire [SW-1:0] cs;
    wire [CLW-1:0] cl;
    wire        dbank, dps;
    wire [7:0]  dvm;
    wire        dr_go, s_ptq, g_run, ln_go, nw_go;
    wire [SW-1:0] ns;
    // the descriptor copy and the banks' write port
    wire        cp_last;
    wire        dw_we;
    wire [4:0]  dw_a;
    wire        dw_en;
    wire [2:0]  dw_ty;
    wire        dw_nm;
    wire [2:0]  dw_sz;
    wire [29:0] dw_bo, dw_strd;
    wire [4*W-1:0] dw_const;
    // the vertex cache, the index prefetcher
    wire        hit;
    wire [15:0] iraw;
    wire        idx_ready;
    wire        ix_req;
    wire [24:0] ix_tag;
    wire        ix_go;
    // the address pipe
    wire [4:0]  ga;
    wire        s0_v;
    wire        s1_v, s1_en, s1_nm;
    wire [3:0]  s1_a;
    wire [2:0]  s1_ty, s1_sz;
    wire [29:0] s1_addr, s1_addr1;
    wire        s1_cross;
    wire        take_cn;
    // the burst cache's lookup
    wire [NCE-1:0] c_v;
    wire        lk_req_r;
    wire [24:0] lk_tag;
    wire        lk_go, lk_done;
    wire [CW-1:0] lk_e, l_e0;
    wire        l_ph;
    wire        take_en;
    wire        lk_act;
    // the return order
    wire [4:0]  rq_head;
    // the job FIFO and the build side
    wire        jq_push;
    wire [31:0] jq_wd;
    wire        jq_space, jq_space_nx;
    wire        jv;
    wire [JW:0] jq_cnt;
    wire        p0_attr;
    wire [3:0]  j_e0, j_e1;
    wire        j_two;
    wire        p1_v, p1_const, p1_nm;
    wire [LNW-1:0] p1_lane;
    wire [3:0]  p1_a;
    wire [2:0]  p1_ty, p1_sz;
    wire [1:0]  p1_o;
    wire [159:0] p1_sel;
    wire [4*W-1:0] p1_cval;
    wire        wr_now;
    wire [7:0]  inflight;

    vf_issue #(.NL(NL), .NSLOT(NSLOT)) u_iss (.clk, .rst,
        .dr_start, .dr_indexed, .dr_u8, .dr_idx_base, .dr_first, .dr_count, .dr_bank, .dr_varmask, .dr_ps,
        .busy, .issue_idle, .dcopy_busy, .slot_free, .need, .need_slot, .alloc, .alloc_slot,
        .indexed, .u8, .ip, .ix_act, .vidx, .cs, .cl, .dbank, .dps, .dvm,
        .dr_go, .s_ptq, .g_run, .ln_go, .nw_go, .ns,
        .cp_last, .iraw, .idx_ready, .hit, .ref_valid, .ga, .s0_v, .s1_v, .jq_space,
        .jv, .inflight, .in_start, .va_we, .jq_push);

    vf_desc #(.W(W)) u_desc (.clk, .rst,
        .ad_we, .ad_idx, .ad_en, .ad_type, .ad_norm, .ad_size, .ad_base, .ad_stride, .ad_off, .ac_we, .ac_idx, .ac_const,
        .dr_go, .s_copy(dcopy_busy), .dbank, .cp_last,
        .dw_we, .dw_a, .dw_en, .dw_ty, .dw_nm, .dw_sz, .dw_bo, .dw_strd, .dw_const);

    vf_vref #(.NL(NL), .NSLOT(NSLOT)) u_vref (.clk, .rst,
        .dr_go, .s_ptq, .nw_go, .ns, .vidx, .cs, .cl, .hit,
        .ref_valid, .ref_slot, .ref_lane, .ref_ready);

    vf_ixpf u_ixpf (.clk, .rst,
        .dr_go, .indexed, .u8, .ip, .ix_act, .iraw, .idx_ready,
        .ix_req, .ix_tag, .r_rdy, .ix_go,
        .r_valid, .rq_head, .rd_data);

    vf_pipe u_pipe (.clk, .rst,
        .g_run, .s_ptq, .hit, .vidx, .dbank, .jq_space, .take_en, .take_cn,
        .ga, .s0_v, .s1_v, .s1_en, .s1_nm, .s1_a, .s1_ty, .s1_sz, .s1_addr, .s1_addr1, .s1_cross,
        .dw_we, .dw_a, .dw_en, .dw_ty, .dw_nm, .dw_sz, .dw_bo, .dw_strd);

    vf_bcache #(.NCE(NCE)) u_bc (.clk, .rst,
        .dr_go, .s1_v, .s1_en, .s1_cross, .s1_addr, .s1_addr1, .jq_space, .jq_space_nx,
        .ix_req, .r_rdy, .lk_req_r, .lk_tag, .lk_go,
        .lk_done, .lk_e, .l_ph, .l_e0, .take_en,
        .r_valid, .rq_head, .p0_attr, .j_e0, .j_e1, .j_two, .c_v,
        .chk_lk_act(lk_act));

    vf_ddr #(.NCE(NCE), .JQ(JQ)) u_ddr (.clk, .rst,
        .ix_req, .ix_tag, .ix_go, .lk_req_r, .lk_tag, .lk_go, .lk_e,
        .r_en, .r_addr, .r_rdy, .r_valid, .rq_head,
        .chk_lk_act(lk_act), .chk_jq_cnt(jq_cnt));

    vf_jobw #(.NL(NL), .NSLOT(NSLOT), .NCE(NCE)) u_jobw (.clk, .rst,
        .lk_done, .l_ph, .s1_cross, .l_e0, .lk_e, .s1_a, .s1_ty, .s1_sz, .s1_nm, .s1_addr,
        .take_cn, .ln_go, .cl, .cs, .dbank, .dps, .dvm,
        .jq_push, .jq_wd);

    vf_pop #(.W(W), .NL(NL), .NSLOT(NSLOT), .NCE(NCE), .JQ(JQ)) u_pop (.clk, .rst,
        .jq_push, .jq_wd, .jq_space, .jq_space_nx, .jv,
        .c_v, .p0_attr, .j_e0, .j_e1, .j_two,
        .r_valid, .rq_head, .rd_data, .dw_we, .dw_a, .dw_const,
        .p1_v, .p1_const, .p1_nm, .p1_lane, .p1_a, .p1_ty, .p1_sz, .p1_o, .p1_sel, .p1_cval,
        .wr_now, .inflight,
        .in_ready, .in_start, .in_bank, .in_active, .launch, .launch_slot, .launch_varmask, .launch_ps,
        .chk_jq_cnt(jq_cnt));

    vf_conv #(.W(W), .NL(NL)) u_conv (.clk, .rst,
        .p1_v, .p1_const, .p1_nm, .p1_lane, .p1_a, .p1_ty, .p1_sz, .p1_o, .p1_sel, .p1_cval,
        .wr_now, .va_we, .va_lane, .va_idx, .va_data);
endmodule
`default_nettype wire
