// gpu_core — the GPU in one chip with one DDR3 memory: everything except the MIG / clock wrapper, so benches can
// attach a MIG model. clk_sys = MIG ui_clk.
//   host side    eth_stack -> fb_proto_a -> ddr_fifo (ingress ring) -> fb_dispatch_a; replies (ACK, PHY / REG, STATUS,
//                EVENT, READ_DATA) -> fb_reply -> eth_stack
//   geometry     fb_dispatch_a -> a_geom (vertex fetch, vertex core, setup, binning, the band walk) -> the render
//                stream
//   pixels       gc_cmdq -> fb_cmd_b (images, buffers, draw state, SET_MODE, PRESENT, FENCE, FLUSH) ->
//                img_table / img_write / img_xfer / b_render / disp_b (video MMCM, scanout, TMDS)
// What joins the two sides, each a queue or a strobe in clk_sys:
//   gc_cmdq      the dispatcher's commands for the pixel side, in order, to the command processor
//   gc_rsq       the render stream, a_geom -> b_render (two beats a cycle out)
//   gc_wipe      a frame the render engine does not finish is given up on both sides at once
//   gc_evq, gc_rdata   the command processor's events and read data to the reply writer
//   gc_xmux      one transfer engine (xfer_lin) for the dispatcher and the command processor
//   the cursor fast path: fb_proto_a's position straight to disp_b
// One memory arbiter. Read ports: 0 scanout (must run), 1 ingress ring, 2 img_xfer, 3 xfer_lin, 4 band load, 5 texture
// unit, 6 draw buckets / programs, 7-9 the geometry stage (vertex fetch, program load, bin lists / records). Write
// ports: 0 ingress ring, 1 xfer_lin, 2 img_write, 3 img_xfer, 4 band flush, 5-6 the geometry stage.
// One address space (byte addresses) in MEM_BYTES of memory. STATUS flags bit 29 tells the host that both sides share
// it, and STATUS words 71 / 72 give the heap's bounds:
//   0          the ingress ring (2**RING_LOG2 bursts: 64 MB)
//   64 MB      triangle records, two banks of REC_BANK_W (128 MB: 2**18 records of 512 bytes each)
//   320 MB     bin lists, two banks of POOL_W (32 MB: 2**22 entries of 8 bytes each)
//   384 MB     the host's heap, HEAP_LO .. HEAP_HI: vertex and index buffers, images, programs, pixel-side buffers.
//              One heap for both sides; the host divides it. An address outside it is refused (ERR_HEAP).
//   1008 MB    draw buckets (DS_BASE: 8192 buckets of 2048 bytes), up to the end of the memory
// Status: STATUS_WORDS words, sent in STATUS datagrams. DDR-side blocks are held in reset until calibration completes.
`default_nettype none
module gpu_core
    import img_pkg::*;
#(
    parameter [31:0] BUILD_ID       = 32'd0,
    parameter int    CLK_HZ         = 120_000_000,  // clk_sys (the MIG ui_clk); the millisecond timers below derive from it
    // Ethernet
    parameter [4:0]  IDELAY_DEFAULT = 5'd0,
    parameter bit    RXDLY_DEFAULT  = 1'b0,
    parameter bit    PHY_E          = 1'b0,         // the PHY: 0 RTL8211F, 1 RTL8211E
    parameter [47:0] MY_MAC         = 48'h00_0a_35_01_02_03,
    parameter [31:0] FALLBACK_IP    = {8'd192, 8'd168, 8'd1, 8'd10},   // the address when DHCP gets no lease
    parameter bit    DHCP           = 1'b1,         // 0: FALLBACK_IP from reset, no DHCP
    parameter [8*32-1:0] HOSTNAME   = "fpga-gpu",   // the DHCP host name (option 12)
    parameter int    DHCP_FALLBACK_MS = 10_000,
    parameter int    MDIO_RST_MS    = 20, MDIO_WAIT_MS = 100, MDIO_POLL_US = 5000,
    parameter int    STATUS_PERIOD  = CLK_HZ / 10,          // 100 ms
    parameter int    TRIAL_CYCLES   = CLK_HZ / 5,           // 200 ms
    parameter int    PHY_TRIAL_CYCLES = 8 * CLK_HZ,         // 8 s
    parameter int    SNAP_CYCLES    = CLK_HZ / 1000,        // 1 ms
    // the address space (app_addr units of 4 bytes; the heap and the memory size in bytes)
    parameter [31:0] MEM_BYTES      = 32'h4000_0000,
    parameter int    RING_LOG2      = 21,
    parameter [28:0] REC_BASE       = 29'h1000000,
    parameter [28:0] REC_BANK_W     = 29'h2000000,
    parameter [28:0] BINLIST_BASE   = 29'h5000000,
    parameter [28:0] POOL_W         = 29'h800000,
    parameter [31:0] HEAP_LO        = 32'h1800_0000,
    parameter [31:0] HEAP_HI        = 32'h3F00_0000,
    parameter [28:0] DS_BASE        = 29'h0FC0_0000,
    // the queues between the two sides
    parameter int    CQ_AW          = 12,           // command queue: 2**CQ_AW words
    parameter int    RSQ_AW         = 11,           // render stream queue: 2 x 2**RSQ_AW beats
    parameter int    RENDER_TIMEOUT = 3 * CLK_HZ,   // 3 s: a FLUSH's frame not finished by then is ended, at twice that wiped
    // display
    parameter int    DEFAULT_MODE   = 1,
    parameter bit    SIM_MODE4      = 1'b0,
    parameter int    LOCK_TIMEOUT   = CLK_HZ / 50,          // 20 ms
    parameter int    MS_CYCLES      = CLK_HZ / 1000,
    // the vertex core's attached parts: its lanes (4, 8, 16 or 32) and its quarter-rate units per kind (-1 = one per
    // four lanes; 0 = none, where the compilers lower the kind — STATUS flags bit 31: no SIN / COS, bit 30: no integer
    // divider)
    parameter int    VS_NL          = 16,
    parameter int    VS_NSFU        = -1,
    parameter int    VS_NSC         = -1,
    parameter int    VS_NCVT        = -1,
    parameter int    VS_NINT        = -1,
    parameter bit    VS_INT_DIV     = 1'b1,
    // the render engine (b_render's parameters of the same names; FS_* = its fragment core)
    parameter int    R_NLINES       = 4,
    parameter int    R_MAXW         = 1280,
    parameter int    R_CELLS        = 4096,
    parameter int    R_NTS          = 16,
    parameter bit    VOL3D          = 1'b0,
    parameter bit    F2_DUAL        = 1'b0,
    parameter bit    TC_PF          = 1'b0,
    parameter int    TMU_NB         = 1,
    parameter bit    TEX_SKIP       = 1'b1,
    parameter bit    TEX_W2         = 1'b1,
    parameter int    FS_NWARP       = 8,
    parameter int    FS_QRINF       = 8,
    parameter bit    FS_ADD3        = 1'b1,
    parameter bit    FS_QRSHORT     = 1'b0,
    parameter int    FS_WRLATE      = 1,
    parameter bit    FS_XSFU        = 1'b1,
    parameter bit    FS_XCLAMP      = 1'b0,
    parameter bit    FS_PRE         = 1'b0,
    parameter int    FS_NL          = 16,
    parameter int    FS_NSFU        = -1,
    parameter int    FS_NSC         = -1,
    parameter int    FS_NCVT        = -1,
    parameter int    FS_NINT        = -1,
    parameter bit    FS_INT_DIV     = 1'b1
)(
    input  wire         clk_sys, rst_sys, calib_done,
    input  wire         clk200,                  // 200 MHz (BUFG): the RGMII IDELAY reference and the video MMCM's input
    // Ethernet PHY
    input  wire         rgmii_rxc, rgmii_rx_ctl,
    input  wire [3:0]   rgmii_rxd,
    output wire         rgmii_txc, rgmii_tx_ctl,
    output wire [3:0]   rgmii_txd,
    output wire         phy_rstn, mdc, mdio_o, mdio_oe,
    input  wire         mdio_i,
    // MIG native port
    output wire         app_en,
    output wire [2:0]   app_cmd,
    output wire [28:0]  app_addr,
    output wire [255:0] app_wdf_data,
    output wire [31:0]  app_wdf_mask,
    output wire         app_wdf_wren, app_wdf_end,
    input  wire         app_rdy, app_wdf_rdy, app_rd_data_valid,
    input  wire [255:0] app_rd_data,
    // HDMI
    output wire         hdmi_clk_p, hdmi_clk_n,
    output wire [2:0]   hdmi_data_p, hdmi_data_n,
    output wire [3:0]   led,                     // DDR calibrated, Ethernet link up, video running, a host is known
    output wire [fb_pkg::STATUS_WORDS*32-1:0] status_vec
);
    import fb_pkg::*;
    // Ethernet buffers for datagrams of at most 1472 bytes (the hosts' limit; a frame is at most 1522 bytes with a VLAN
    // tag): payload FIFO 4 KB, reply FIFO 4 KB, receive ring 8 KB, transmit ring 4 KB
    localparam int PF_AW = 10, RF_AW = 10, ERX_AW = 13, ETX_AW = 12, MAX_FRAME = 1522;
    localparam int NR = 10, NW = 6;

    // the regions in address order: none reaches the next, the last ends inside the memory
    localparam [35:0] M_RING_END = 36'd32 << RING_LOG2;
    localparam [35:0] M_REC_LO   = {5'd0, REC_BASE, 2'b00},     M_REC_END = M_REC_LO + {4'd0, REC_BANK_W, 3'b000};
    localparam [35:0] M_BIN_LO   = {5'd0, BINLIST_BASE, 2'b00}, M_BIN_END = M_BIN_LO + {4'd0, POOL_W, 3'b000};
    localparam [35:0] M_DS_LO    = {5'd0, DS_BASE, 2'b00},      M_DS_END  = M_DS_LO + 36'h100_0000;
    generate
        if (M_RING_END > M_REC_LO || M_REC_END > M_BIN_LO || M_BIN_END > {4'd0, HEAP_LO} || HEAP_LO >= HEAP_HI ||
            {4'd0, HEAP_HI} > M_DS_LO || M_DS_END > {4'd0, MEM_BYTES}) begin : g_map_bad
            $error("gpu_core: the address regions overlap or leave the memory");
        end
    endgenerate

    // ---------------- resets: rst_s the system reset, rst_ddr the same held until the DDR calibration completes;
    //                  rst_s1 / rst_d1 one clock ahead of them, for a part's own reset register ----------------
    wire rst_s1, rst_d1, rst_s, rst_ddr;
    bac_rst u_rst (.clk_sys(clk_sys), .rst_sys(rst_sys), .calib_done(calib_done),
        .rst_s1(rst_s1), .rst_d1(rst_d1), .rst_s(rst_s), .rst_ddr(rst_ddr));

    // ---------------- Ethernet ----------------
    wire        pf_v, pf_ren; wire [35:0] pf_d;
    wire        rf_wen; wire [35:0] rf_wd; wire [RF_AW:0] rf_wcount;
    wire [4:0]  idelay_tap, phyad; wire idelay_ld, rxdly, adv1000, reinit;
    wire        phy_req, phy_wr, phy_resp; wire [15:0] phy_page, phy_wdata, phy_rdata; wire [4:0] phy_reg;
    wire        mdio_init_done, link_up, duplex; wire [1:0] speed; wire [15:0] physr, bmsr; wire [31:0] mdio_polls;
    wire [32*14-1:0] cnt; wire [31:0] snap_age;
    wire [31:0] ip_addr; wire ip_valid, ip_leased; wire [3:0] dhcp_state;
    eth_stack #(.MY_MAC(MY_MAC), .FALLBACK_IP(FALLBACK_IP), .DHCP(DHCP), .HOSTNAME(HOSTNAME),
                .DHCP_FALLBACK_MS(DHCP_FALLBACK_MS), .IDELAY_DEFAULT(IDELAY_DEFAULT), .PF_AW(PF_AW), .RF_AW(RF_AW), .RING_AW(ERX_AW),
                .TXR_AW(ETX_AW), .MAX_FRAME(MAX_FRAME), .CLK_HZ(CLK_HZ),
                .SNAP_CYCLES(SNAP_CYCLES), .MDIO_RST_MS(MDIO_RST_MS), .MDIO_WAIT_MS(MDIO_WAIT_MS),
                .MDIO_POLL_US(MDIO_POLL_US), .PHY_E(PHY_E)) u_eth (
        .clk_sys(clk_sys), .rst_sys(rst_s), .clk_idelay(clk200),
        .rgmii_rxc(rgmii_rxc), .rgmii_rx_ctl(rgmii_rx_ctl), .rgmii_rxd(rgmii_rxd),
        .rgmii_txc(rgmii_txc), .rgmii_tx_ctl(rgmii_tx_ctl), .rgmii_txd(rgmii_txd),
        .phy_rstn(phy_rstn), .mdc(mdc), .mdio_o(mdio_o), .mdio_oe(mdio_oe), .mdio_i(mdio_i),
        .pf_rvalid(pf_v), .pf_rdata(pf_d), .pf_ren(pf_ren),
        .rf_wen(rf_wen), .rf_wdata(rf_wd), .rf_wcount(rf_wcount),
        .dly_ld(idelay_ld), .dly_val(idelay_tap), .phyad(phyad), .rxdly(rxdly), .adv1000(adv1000), .reinit(reinit),
        .phy_req(phy_req), .phy_req_wr(phy_wr), .phy_req_page(phy_page), .phy_req_reg(phy_reg),
        .phy_req_wdata(phy_wdata), .phy_resp(phy_resp), .phy_resp_rdata(phy_rdata),
        .mdio_init_done(mdio_init_done), .link_up(link_up), .duplex(duplex), .speed(speed),
        .physr(physr), .bmsr(bmsr), .mdio_polls(mdio_polls), .cnt_snap(cnt), .snap_age(snap_age),
        .ip_addr(ip_addr), .ip_valid(ip_valid), .ip_leased(ip_leased), .dhcp_state(dhcp_state));

    // ---------------- memory arbiter ----------------
    // every read port has its own copy of the returned data (rd_data_p: port i's at [i*256 +: 256]) and its own
    // registered r_valid; the shared copy is not used
    wire [NR-1:0] r_en, r_rdy, r_valid; wire [NR*29-1:0] r_addr; wire [NR*256-1:0] rd_data_p;
    wire [NW-1:0] w_req, w_en, w_wren, w_wend, w_rdy, w_wdf_rdy; wire [NW*29-1:0] w_addr;
    wire [NW*256-1:0] w_data; wire [NW*32-1:0] w_mask;
    mem_arb #(.NR(NR), .NW(NW), .RO_AW(5), .RO_RESERVE(4), .MUST_RUN(10'b00_0000_0001), .RD_OWN(1'b1)) u_arb (
        .clk(clk_sys), .rst(rst_ddr), .r_en(r_en), .r_addr(r_addr), .r_rdy(r_rdy), .r_valid(r_valid), .rd_data(),
        .rd_data_p(rd_data_p),
        .w_req(w_req), .w_en(w_en), .w_addr(w_addr), .w_data(w_data), .w_mask(w_mask), .w_wren(w_wren),
        .w_wend(w_wend), .w_rdy(w_rdy), .w_wdf_rdy(w_wdf_rdy),
        .app_en(app_en), .app_cmd(app_cmd), .app_addr(app_addr), .app_wdf_data(app_wdf_data),
        .app_wdf_mask(app_wdf_mask), .app_wdf_wren(app_wdf_wren), .app_wdf_end(app_wdf_end),
        .app_rdy(app_rdy), .app_wdf_rdy(app_wdf_rdy), .app_rd_data_valid(app_rd_data_valid), .app_rd_data(app_rd_data));

    // ---------------- ingress queue (R1 / W0) ----------------
    wire         qi_v, qi_rdy, qo_v, qo_rdy; wire [255:0] qi_d, qo_d; wire [RING_LOG2:0] q_used;
    ddr_fifo #(.BASE(29'h0), .RING_LOG2(RING_LOG2)) u_q (
        .clk(clk_sys), .rst(rst_ddr), .in_valid(qi_v), .in_data(qi_d), .in_ready(qi_rdy),
        .out_valid(qo_v), .out_data(qo_d), .out_ready(qo_rdy), .used(q_used),
        .w_req(w_req[0]), .w_en(w_en[0]), .w_addr(w_addr[0*29 +: 29]), .w_data(w_data[0*256 +: 256]), .w_mask(w_mask[0*32 +: 32]),
        .w_wren(w_wren[0]), .w_wend(w_wend[0]), .w_rdy(w_rdy[0]), .w_wdf_rdy(w_wdf_rdy[0]),
        .r_en(r_en[1]), .r_addr(r_addr[1*29 +: 29]), .r_rdy(r_rdy[1]), .r_valid(r_valid[1]), .rd_data(rd_data_p[1*256 +: 256]));

    // ---------------- protocol engine ----------------
    localparam int NS = 7;
    wire [NS-1:0] s_req, s_valid, s_ready, s_done; wire [NS*16-1:0] s_len; wire [NS*32-1:0] s_data;
    wire        host_valid; wire [47:0] host_mac; wire [31:0] host_ip; wire [15:0] host_port;
    wire [31:0] exp_seq, c_acc, c_dup, c_gap, c_full, c_bad, c_ack;
    wire        fp_valid; wire [31:0] fp_pos;        // cursor fast path: {y, x}
    fb_proto_a #(.RING_LOG2(RING_LOG2), .STATUS_PERIOD(STATUS_PERIOD), .TRIAL_CYCLES(TRIAL_CYCLES),
                 .PHY_TRIAL_CYCLES(PHY_TRIAL_CYCLES),
                 .IDELAY_DEFAULT(IDELAY_DEFAULT), .RXDLY_DEFAULT(RXDLY_DEFAULT)) u_proto (
        .clk(clk_sys), .rst(rst_s), .q_ok(calib_done),
        .pf_valid(pf_v), .pf_data(pf_d), .pf_ren(pf_ren),
        .q_valid(qi_v), .q_data(qi_d), .q_ready(qi_rdy), .q_used(q_used),
        .host_valid(host_valid), .host_mac(host_mac), .host_ip(host_ip), .host_port(host_port),
        .r_req(s_req[2:0]), .r_len(s_len[47:0]), .r_valid(s_valid[2:0]), .r_data(s_data[95:0]),
        .r_ready(s_ready[2:0]), .r_done(s_done[2:0]),
        .idelay_tap(idelay_tap), .idelay_ld(idelay_ld), .rxdly(rxdly), .adv1000(adv1000), .phyad(phyad),
        .reinit(reinit), .linkctl(), .build_id(BUILD_ID),
        .phy_req(phy_req), .phy_wr(phy_wr), .phy_page(phy_page), .phy_reg(phy_reg), .phy_wdata(phy_wdata),
        .phy_resp(phy_resp), .phy_rdata(phy_rdata),
        .cur_valid(fp_valid), .cur_pos(fp_pos),
        .status_vec(status_vec),
        .exp_seq(exp_seq), .c_acc(c_acc), .c_dup(c_dup), .c_gap(c_gap), .c_full(c_full), .c_bad(c_bad), .c_ack(c_ack));

    // ---------------- dispatcher ----------------
    // the transfer engine as each of its two users sees it (gc_xmux)
    wire        ax_cv, ax_crdy, ax_busy, ax_wdv, ax_wdr, ax_rdv, ax_rdr, ax_mtd;
    wire [1:0]  ax_op, ax_flags; wire [29:0] ax_addr, ax_len; wire [31:0] ax_seed, ax_wdd;
    wire        cx_own, cx_cv, cx_crdy, cx_busy, cx_wdv, cx_wdr, cx_rdv, cx_rdr, cx_mtd;
    wire [1:0]  cx_op, cx_flags; wire [29:0] cx_addr, cx_len; wire [31:0] cx_seed, cx_wdd;
    wire        x_cv, x_crdy, x_busy, x_wdv, x_wdr, x_rdv, x_rdr, x_mtd;
    wire [1:0]  x_op, x_flags; wire [29:0] x_addr, x_len, x_mtbad; wire [31:0] x_seed, x_wdd, x_rdd, x_mterr;
    wire [31:0] c_cmds, c_errs, last_err, last_err_seq, mt_last, c_fwd, c_hdr_wait, c_gwait;
    wire        f_valid, f_last, f_ready; wire [31:0] f_data; wire [15:0] f_len;
    wire        g_abort, g_abort_soft, g_resync, sync_go;
    wire        g_fin, g_mem_ok;                     // a FLUSH / FENCE waits for the geometry's memory writes; they are all in the DDR
    wire        g_busy, g_rbusy, g_fb_ok, g_draw_ok, g_copy_busy, g_frame_done, g_ld_done, g_frame, g_ld_start, g_param_we, g_ad_we, g_ac_we, g_st_we, g_dr_start, g_err_stack;
    wire        g_rec_ovf, g_bin_ovf; wire [47:0] g_st_z, g_st_sc; wire [95:0] g_st_gb;
    wire        g_render, g_render_done, rs_v, rs_r; wire [63:0] rs_d; wire [31:0] g_c_quads;
    wire        g_rwalk, g_rwalk_done, rs_held;      // a_render's own busy / done; the render stream queue holds much of a frame
    wire [28:0] g_ld_addr; wire [29:0] g_ad_base, g_dr_idx_base, g_ad_off, g_ad_stride; wire [11:0] g_ld_len, g_st_w, g_st_h; wire [7:0] g_param_idx, g_st_fsmask;
    wire [95:0] g_param_data, g_ac_const, g_st_vp; wire [3:0] g_ad_idx, g_ac_idx; wire g_ad_en, g_ad_norm, g_st_cw, g_st_z0, g_dr_indexed, g_dr_u8;
    wire [2:0]  g_ad_size, g_ad_type, g_dr_mode; wire [31:0] g_dr_first, g_dr_count; wire [1:0] g_st_cull; wire [12:0] g_st_did;
    wire [6:0]  g_st_lw; wire [19:0] g_tri_count;
    wire [31:0] g_c_vis; wire [13*32-1:0] g_prof; wire [6*32-1:0] g_c_cz; wire [23*32-1:0] g_prof_su;
    wire [3:0]  g_st_zc; wire g_st_lazy, g_cz_d16; wire [23:0] g_cz_init;
    wire        g_skip, g_cl_any, g_cl_sc; wire [12:0] g_cl_y0, g_cl_y1; wire [31:0] g_c_bskip;
    fb_dispatch_a #(.HEAP_LO(HEAP_LO), .HEAP_HI(HEAP_HI), .RENDER_TIMEOUT(RENDER_TIMEOUT)) u_disp (
        .clk(clk_sys), .rst(rst_ddr), .q_valid(qo_v), .q_data(qo_d), .q_ready(qo_rdy),
        .x_cmd_valid(ax_cv), .x_op(ax_op), .x_addr(ax_addr), .x_len(ax_len), .x_seed(ax_seed), .x_flags(ax_flags),
        .x_cmd_ready(ax_crdy), .x_busy(ax_busy), .x_wd_valid(ax_wdv), .x_wd_data(ax_wdd), .x_wd_ready(ax_wdr),
        .x_rd_valid(ax_rdv), .x_rd_data(x_rdd), .x_rd_ready(ax_rdr),
        .x_mt_done(ax_mtd), .x_mt_errors(x_mterr), .x_mt_first_bad(x_mtbad),
        .ev_req(s_req[3]), .ev_len(s_len[63:48]), .ev_valid(s_valid[3]), .ev_data(s_data[127:96]),
        .ev_ready(s_ready[3]), .ev_done(s_done[3]),
        .rd_req(s_req[4]), .rd_len(s_len[79:64]), .rd_valid(s_valid[4]), .rd_data(s_data[159:128]),
        .rd_ready(s_ready[4]), .rd_done(s_done[4]),
        .link_ok(1'b1), .f_valid(f_valid), .f_data(f_data), .f_len(f_len), .f_last(f_last), .f_ready(f_ready),
        .c_cmds(c_cmds), .c_errs(c_errs), .last_err(last_err), .last_err_seq(last_err_seq), .mt_last_errors(mt_last),
        .c_fwd(c_fwd), .c_hdr_wait(c_hdr_wait), .c_gwait(c_gwait),
        .g_busy(g_busy), .g_rbusy(g_rbusy), .g_rwalk(g_rwalk), .g_fb_ok(g_fb_ok), .g_draw_ok(g_draw_ok), .g_copy_busy(g_copy_busy),
        .g_fin(g_fin), .g_mem_ok(g_mem_ok),
        .g_frame_done(g_frame_done), .g_ld_done(g_ld_done), .g_render_done(g_render_done), .g_render(g_render), .g_abort(g_abort),
        .g_abort_soft(g_abort_soft), .g_resync(g_resync), .sync_go(sync_go),
        .g_frame(g_frame), .g_ld_start(g_ld_start),
        .g_param_we(g_param_we), .g_ad_we(g_ad_we), .g_ac_we(g_ac_we), .g_st_we(g_st_we), .g_dr_start(g_dr_start),
        .g_ld_addr(g_ld_addr), .g_ad_base(g_ad_base), .g_dr_idx_base(g_dr_idx_base), .g_ld_len(g_ld_len), .g_st_w(g_st_w), .g_st_h(g_st_h),
        .g_param_idx(g_param_idx), .g_st_fsmask(g_st_fsmask), .g_param_data(g_param_data), .g_ac_const(g_ac_const), .g_st_vp(g_st_vp),
        .g_ad_idx(g_ad_idx), .g_ac_idx(g_ac_idx), .g_ad_en(g_ad_en), .g_ad_type(g_ad_type), .g_ad_norm(g_ad_norm), .g_st_cw(g_st_cw), .g_st_z0(g_st_z0), .g_dr_indexed(g_dr_indexed), .g_dr_u8(g_dr_u8),
        .g_ad_size(g_ad_size), .g_dr_mode(g_dr_mode), .g_ad_stride(g_ad_stride), .g_ad_off(g_ad_off), .g_dr_first(g_dr_first),
        .g_dr_count(g_dr_count), .g_st_cull(g_st_cull), .g_st_lw(g_st_lw), .g_st_did(g_st_did), .g_st_z(g_st_z), .g_st_gb(g_st_gb), .g_st_sc(g_st_sc),
        .g_st_zc(g_st_zc), .g_st_lazy(g_st_lazy), .g_cz_d16(g_cz_d16), .g_cz_init(g_cz_init),
        .g_skip(g_skip), .g_cl_any(g_cl_any), .g_cl_sc(g_cl_sc), .g_cl_y0(g_cl_y0), .g_cl_y1(g_cl_y1));

    // ---------------- the geometry stage (R7-R9, W5) ----------------
    a_geom #(.REC_BASE(REC_BASE), .REC_BANK_W(REC_BANK_W), .BINLIST_BASE(BINLIST_BASE), .POOL_W(POOL_W),
             .VS_NL(VS_NL), .VS_NSFU(VS_NSFU), .VS_NSC(VS_NSC), .VS_NCVT(VS_NCVT), .VS_NINT(VS_NINT), .VS_INT_DIV(VS_INT_DIV),
             .RD_OWN(1'b1)) u_geom (.clk(clk_sys), .rst(rst_ddr),
        .g_frame(g_frame), .g_frame_done(g_frame_done), .g_rbusy(g_rwalk), .g_fb_ok(g_fb_ok), .g_draw_ok(g_draw_ok), .g_copy_busy(g_copy_busy),
        .g_ld_start(g_ld_start), .g_ld_addr(g_ld_addr), .g_ld_len(g_ld_len), .g_ld_done(g_ld_done),
        .g_param_we(g_param_we), .g_param_idx(g_param_idx), .g_param_data(g_param_data),
        .g_ad_we(g_ad_we), .g_ad_idx(g_ad_idx), .g_ad_en(g_ad_en), .g_ad_type(g_ad_type), .g_ad_norm(g_ad_norm), .g_ad_base(g_ad_base), .g_ad_size(g_ad_size),
        .g_ad_stride(g_ad_stride), .g_ad_off(g_ad_off),
        .g_ac_we(g_ac_we), .g_ac_idx(g_ac_idx), .g_ac_const(g_ac_const),
        .g_st_we(g_st_we), .g_st_vp(g_st_vp), .g_st_z(g_st_z), .g_st_gb(g_st_gb), .g_st_sc(g_st_sc), .g_st_cull(g_st_cull), .g_st_cw(g_st_cw), .g_st_z0(g_st_z0), .g_st_lw(g_st_lw), .g_st_fsmask(g_st_fsmask), .g_st_w(g_st_w), .g_st_h(g_st_h), .g_st_did(g_st_did),
        .g_st_zc(g_st_zc), .g_st_lazy(g_st_lazy), .g_cz_d16(g_cz_d16), .g_cz_init(g_cz_init), .c_cz(g_c_cz),
        .g_skip(g_skip), .g_cl_any(g_cl_any), .g_cl_sc(g_cl_sc), .g_cl_y0(g_cl_y0), .g_cl_y1(g_cl_y1), .c_bskip(g_c_bskip),
        .g_dr_start(g_dr_start), .g_dr_mode(g_dr_mode), .g_dr_indexed(g_dr_indexed), .g_dr_u8(g_dr_u8), .g_dr_idx_base(g_dr_idx_base),
        .g_dr_first(g_dr_first), .g_dr_count(g_dr_count), .g_render(g_render), .g_abort(g_abort), .g_abort_soft(g_abort_soft), .g_render_done(g_rwalk_done),
        .c_vis(g_c_vis), .prof(g_prof), .prof_su(g_prof_su),
        .g_busy(g_busy), .g_fin(g_fin), .g_mem_ok(g_mem_ok),
        .err_stack(g_err_stack), .rec_ovf(g_rec_ovf), .bin_ovf(g_bin_ovf), .tri_count(g_tri_count), .c_quads(g_c_quads),
        .r_en(r_en[9:7]), .r_addr(r_addr[7*29 +: 3*29]), .r_rdy(r_rdy[9:7]), .r_valid(r_valid[9:7]), .rd_data(rd_data_p[7*256 +: 3*256]),
        .w_req(w_req[5]), .w_en(w_en[5]), .w_addr(w_addr[5*29 +: 29]), .w_data(w_data[5*256 +: 256]), .w_mask(w_mask[5*32 +: 32]),
        .w_wren(w_wren[5]), .w_wend(w_wend[5]), .w_rdy(w_rdy[5]), .w_wdf_rdy(w_wdf_rdy[5]),
        .rs_valid(rs_v), .rs_data(rs_d), .rs_ready(rs_r));

    // ---------------- the transfer engine (R3 / W1) and its two users ----------------
    gc_xmux u_xmux (.clk(clk_sys), .rst(rst_ddr),
        .a_cv(ax_cv), .a_op(ax_op), .a_flags(ax_flags), .a_addr(ax_addr), .a_len(ax_len), .a_seed(ax_seed),
        .a_crdy(ax_crdy), .a_busy(ax_busy), .a_wdv(ax_wdv), .a_wdd(ax_wdd), .a_wdr(ax_wdr), .a_rdv(ax_rdv), .a_rdr(ax_rdr),
        .a_mtd(ax_mtd),
        .c_own(cx_own), .c_cv(cx_cv), .c_op(cx_op), .c_flags(cx_flags), .c_addr(cx_addr), .c_len(cx_len), .c_seed(cx_seed),
        .c_crdy(cx_crdy), .c_busy(cx_busy), .c_wdv(cx_wdv), .c_wdd(cx_wdd), .c_wdr(cx_wdr), .c_rdv(cx_rdv), .c_rdr(cx_rdr),
        .c_mtd(cx_mtd),
        .x_cv(x_cv), .x_op(x_op), .x_flags(x_flags), .x_addr(x_addr), .x_len(x_len), .x_seed(x_seed),
        .x_crdy(x_crdy), .x_busy(x_busy), .x_wdv(x_wdv), .x_wdd(x_wdd), .x_wdr(x_wdr), .x_rdv(x_rdv), .x_rdr(x_rdr),
        .x_mtd(x_mtd));
    xfer_lin #(.MT_PIPE(1'b1)) u_xfer (
        .clk(clk_sys), .rst(rst_ddr), .cmd_valid(x_cv), .cmd_op(x_op), .cmd_addr(x_addr), .cmd_len(x_len),
        .cmd_seed(x_seed), .cmd_flags(x_flags), .cmd_ready(x_crdy), .busy(x_busy),
        .wd_valid(x_wdv), .wd_data(x_wdd), .wd_ready(x_wdr),
        .rd_valid_o(x_rdv), .rd_data_o(x_rdd), .rd_ready_o(x_rdr),
        .mt_done(x_mtd), .mt_errors(x_mterr), .mt_first_bad(x_mtbad),
        .w_req(w_req[1]), .w_en(w_en[1]), .w_addr(w_addr[1*29 +: 29]), .w_data(w_data[1*256 +: 256]), .w_mask(w_mask[1*32 +: 32]),
        .w_wren(w_wren[1]), .w_wend(w_wend[1]), .w_rdy(w_rdy[1]), .w_wdf_rdy(w_wdf_rdy[1]),
        .r_en(r_en[3]), .r_addr(r_addr[3*29 +: 29]), .r_rdy(r_rdy[3]), .r_valid(r_valid[3]), .rdata(rd_data_p[3*256 +: 256]));

    // ---------------- the two sides joined: the command queue, the render stream queue, the wipe ----------------
    wire        cw_valid, cw_first, cw_last, cw_ready, cw_old, cq_bound; wire [31:0] cw_data;
    wire [31:0] cq_in, cq_out, cq_cmds, cq_wait, c_wipes;
    wire        rs_abort;                           // the cycle after sync_go
    gc_cmdq #(.AW(CQ_AW)) u_cmdq (.clk(clk_sys), .rst(rst_ddr),
        .f_valid(f_valid), .f_data(f_data), .f_len(f_len), .f_last(f_last), .f_ready(f_ready), .at_bound(cq_bound),
        .c_valid(cw_valid), .c_data(cw_data), .c_first(cw_first), .c_last(cw_last), .c_ready(cw_ready),
        .wipe(sync_go), .c_old(cw_old), .c_in(cq_in), .c_out(cq_out), .c_cmds(cq_cmds), .c_wait(cq_wait));
    gc_wipe u_wipe (.clk(clk_sys), .rst(rst_ddr), .g_resync(g_resync), .at_bound(cq_bound),
        .sync_go(sync_go), .rs_abort(rs_abort), .c_wipes(c_wipes));
    // the render side as the dispatcher sees it: busy until the frame that ended has drained to half the queue
    bac_rside u_rside (.clk_sys(clk_sys), .rst_pre(rst_d1),
        .g_rwalk(g_rwalk), .g_rwalk_done(g_rwalk_done), .rs_held(rs_held), .l_sync_go(sync_go),
        .g_rbusy(g_rbusy), .g_render_done(g_render_done));
    wire        rs_valid, rs_ready, rs_valid2, rs_take2; wire [63:0] rs_data, rs_data2;   // two beats a cycle
    wire [RSQ_AW+2:0] rs_level;
    gc_rsq #(.AW(RSQ_AW)) u_rsq (.clk(clk_sys), .rst(rst_ddr),
        .in_valid(rs_v), .in_data(rs_d), .in_ready(rs_r), .clr(sync_go | g_abort),
        .rs_valid(rs_valid), .rs_valid2(rs_valid2), .rs_data(rs_data), .rs_data2(rs_data2),
        .rs_ready(rs_ready), .rs_take2(rs_take2), .held(rs_held), .level(rs_level));

    // ---------------- image engines: W2 WRITE_IMAGE, R2 / W3 READ / FILL / COPY_IMAGE ----------------
    wire        iw_cv, iw_crdy, iw_dv, iw_drdy, iw_busy; wire [1:0] iw_sf; wire [29:0] iw_row; wire [15:0] iw_pitch;
    wire [12:0] iw_x, iw_w, iw_i0; wire [23:0] iw_npix; wire [7:0] iw_tfmt; wire [31:0] iw_dd, iw_pixels;
    img_write u_iw (
        .clk(clk_sys), .rst(rst_ddr), .cmd_valid(iw_cv), .cmd_ready(iw_crdy), .cmd_row(iw_row), .cmd_pitch(iw_pitch),
        .cmd_x(iw_x), .cmd_w(iw_w), .cmd_i0(iw_i0), .cmd_npix(iw_npix), .cmd_tfmt(iw_tfmt), .cmd_sf(iw_sf),
        .d_valid(iw_dv), .d_data(iw_dd), .d_ready(iw_drdy), .busy(iw_busy), .c_pixels(iw_pixels),
        .w_req(w_req[2]), .w_en(w_en[2]), .w_addr(w_addr[2*29 +: 29]), .w_data(w_data[2*256 +: 256]), .w_mask(w_mask[2*32 +: 32]),
        .w_wren(w_wren[2]), .w_wend(w_wend[2]), .w_rdy(w_rdy[2]), .w_wdf_rdy(w_wdf_rdy[2]));
    wire        xf_cv, xf_crdy, xf_busy, xo_v, xo_rdy, xf_mx, xf_my, xf_bup, xf_key, xf_rmw;
    wire [1:0]  xf_op, xf_sf, xf_df; wire [29:0] xf_s0, xf_d0; wire [15:0] xf_sp, xf_dp;
    wire [12:0] xf_sx, xf_sy, xf_sw, xf_sh, xf_dx, xf_dy, xf_dw, xf_dh, xf_hq, xf_hu0, xf_vq, xf_vu0, xf_j0, xf_i0;
    wire [13:0] xf_hr2, xf_ha0, xf_vr2, xf_va0; wire [31:0] xf_klo, xf_khi, xf_val, xo_d, xf_ops, xf_pixels;
    wire [3:0]  xf_mask; wire [7:0] xf_tf; wire [23:0] xf_np;
    wire        xf_a1, xf_swz, xf_wrap; wire [7:0] xf_swz_sel; wire [12:0] xf_px, xf_py;
    img_xfer u_xf (
        .clk(clk_sys), .rst(rst_ddr), .cmd_valid(xf_cv), .cmd_ready(xf_crdy), .cmd_op(xf_op),
        .cmd_s_row0(xf_s0), .cmd_s_pitch(xf_sp), .cmd_s_fmt(xf_sf), .cmd_s_x(xf_sx), .cmd_s_y(xf_sy), .cmd_s_w(xf_sw),
        .cmd_s_h(xf_sh), .cmd_d_row0(xf_d0), .cmd_d_pitch(xf_dp), .cmd_d_fmt(xf_df), .cmd_d_x(xf_dx), .cmd_d_y(xf_dy),
        .cmd_d_w(xf_dw), .cmd_d_h(xf_dh), .cmd_hq(xf_hq), .cmd_hu0(xf_hu0), .cmd_vq(xf_vq), .cmd_vu0(xf_vu0),
        .cmd_hr2(xf_hr2), .cmd_ha0(xf_ha0), .cmd_vr2(xf_vr2), .cmd_va0(xf_va0), .cmd_mir_x(xf_mx), .cmd_mir_y(xf_my),
        .cmd_bottom_up(xf_bup), .cmd_key(xf_key), .cmd_key_lo(xf_klo), .cmd_key_hi(xf_khi), .cmd_value(xf_val),
        .cmd_mask(xf_mask), .cmd_rmw(xf_rmw), .cmd_tfmt(xf_tf), .cmd_j0(xf_j0), .cmd_i0(xf_i0), .cmd_npix(xf_np),
        .cmd_alpha1(xf_a1), .cmd_swz(xf_swz), .cmd_swz_sel(xf_swz_sel), .cmd_wrap(xf_wrap), .cmd_px(xf_px), .cmd_py(xf_py),
        .busy(xf_busy), .o_valid(xo_v), .o_data(xo_d), .o_ready(xo_rdy), .c_ops(xf_ops), .c_pixels(xf_pixels),
        .r_en(r_en[2]), .r_addr(r_addr[2*29 +: 29]), .r_rdy(r_rdy[2]), .r_valid(r_valid[2]), .rd_data(rd_data_p[2*256 +: 256]),
        .w_req(w_req[3]), .w_en(w_en[3]), .w_addr(w_addr[3*29 +: 29]), .w_data(w_data[3*256 +: 256]), .w_mask(w_mask[3*32 +: 32]),
        .w_wren(w_wren[3]), .w_wend(w_wend[3]), .w_rdy(w_rdy[3]), .w_wdf_rdy(w_wdf_rdy[3]));

    // ---------------- display (R0) ----------------
    wire        mode_busy, mode_done, mode_ok, video_on, mmcm_locked, pres_done, cur_valid;
    wire [2:0]  cur_mode;
    wire [31:0] cur_tag, pres_dropped;
    wire [31:0] st_frames, st_underruns, st_pix_khz, st_frame_cyc, st_mode_ok, st_mode_err;
    wire        c_set_mode, c_pres_valid, c_pres_origin, c_pres_now, cp_busy; wire [1:0] c_pres_fmt;
    wire [2:0]  c_set_mode_id;
    wire        pm_we, pal_pub, pal_busy, cr_cmd, cr_take, cr_setpos, cs_wr, cs_ready;
    wire [7:0]  pm_idx; wire [23:0] pm_data; wire [2:0] cr_op; wire [1:0] cr_mode; wire [5:0] cr_hx, cr_hy;
    wire [15:0] cr_x, cr_y; wire [11:0] cs_idx; wire [31:0] cs_data;
    wire [31:0] st_pal_pub, st_fast_moves, st_cur_cmds;
    wire [29:0] c_pres_base; wire [15:0] c_pres_pitch; wire [12:0] c_pres_w, c_pres_h; wire [31:0] c_pres_tag;
    disp_b #(.DEFAULT_MODE(DEFAULT_MODE), .SIM_MODE4(SIM_MODE4), .LOCK_TIMEOUT(LOCK_TIMEOUT), .MS_CYCLES(MS_CYCLES)) u_video (
        .clk(clk_sys), .rst(rst_ddr), .clkin200(clk200),
        .set_mode(c_set_mode), .set_mode_id(c_set_mode_id),
        .mode_busy(mode_busy), .mode_done(mode_done),
        .mode_ok(mode_ok), .cur_mode(cur_mode), .video_on(video_on), .mmcm_locked(mmcm_locked),
        .pres_valid(c_pres_valid), .pres_base(c_pres_base),
        .pres_pitch(c_pres_pitch), .pres_w(c_pres_w),
        .pres_h(c_pres_h), .pres_fmt(c_pres_fmt),
        .pres_origin(c_pres_origin), .pres_now(c_pres_now),
        .pres_tag(c_pres_tag),
        .pres_done(pres_done), .cur_valid(cur_valid), .cur_tag(cur_tag), .pres_dropped(pres_dropped),
        .pm_we(pm_we), .pm_idx(pm_idx), .pm_data(pm_data), .pal_pub(pal_pub), .pal_busy(pal_busy),
        .cr_cmd(cr_cmd), .cr_op(cr_op), .cr_mode(cr_mode), .cr_take(cr_take), .cr_setpos(cr_setpos),
        .cr_hx(cr_hx), .cr_hy(cr_hy), .cr_x(cr_x), .cr_y(cr_y), .cs_wr(cs_wr), .cs_idx(cs_idx), .cs_data(cs_data),
        .cs_ready(cs_ready), .fp_valid(fp_valid), .fp_x(fp_pos[15:0]), .fp_y(fp_pos[31:16]),
        .st_pal_pub(st_pal_pub), .st_fast_moves(st_fast_moves), .st_cur_cmds(st_cur_cmds),
        .r_en(r_en[0]), .r_addr(r_addr[0*29 +: 29]), .r_rdy(r_rdy[0]), .r_valid(r_valid[0]), .rd_data(rd_data_p[0*256 +: 256]),
        .hdmi_clk_p(hdmi_clk_p), .hdmi_clk_n(hdmi_clk_n), .hdmi_data_p(hdmi_data_p), .hdmi_data_n(hdmi_data_n),
        .st_frames(st_frames), .st_underruns(st_underruns), .st_pix_khz(st_pix_khz), .st_frame_cyc(st_frame_cyc),
        .st_mode_ok(st_mode_ok), .st_mode_err(st_mode_err));

    // ---------------- image descriptor table ----------------
    wire        it_rvalid2; wire [9:0] it_ridx2; img_desc_t it_rdesc2;
    wire        it_we, it_wvalid; wire [9:0] it_widx; img_desc_t it_wdesc;
    wire        it_rvalid1; img_desc_t it_rdesc1;   // the table's first read port: not used
    img_table u_it (.clk(clk_sys), .rst(rst_ddr), .we(it_we), .widx(it_widx),
        .wvalid(it_wvalid), .wdesc(it_wdesc),
        .ridx(10'd0), .rvalid(it_rvalid1), .rdesc(it_rdesc1), .ridx2(it_ridx2), .rvalid2(it_rvalid2), .rdesc2(it_rdesc2));

    // ---------------- render engine (R4 band load, R5 texture unit, R6 draw buckets / programs; W4 band flush)
    //                  ----------------
    wire        rd_go, rd_discard, rd_done, rd_busy, rd_cdither, rd_cen, rd_csc, rd_err_stack; wire [28:0] rd_rt_base;
    wire [10:0] rd_rt_bpl, rd_rt_width, rd_ds_bpl; wire [51:0] rd_cc16; wire [3:0] rd_ccmask; wire [11:0] rd_rt_height;
    wire [12:0] rd_cx0, rd_cy0, rd_cx1, rd_cy1; wire [23:0] rd_cdepth; wire [7:0] rd_csten, rd_csmask;
    wire [1:0]  rd_rt_fmt; wire rd_depth16, rd_ds_en, rd_cden, rd_csen; wire [28:0] rd_ds_base;
    wire [31:0] rd_quads, rd_tris, rd_ezrej, rd_ezrej1, rd_frames, rd_errs, cp_draws;
    wire [255:0] rd_perf; wire [63:0] rd_perf_dc; wire rd_ferr;   // the last frame's cycle counters / stack violation
    wire [31:0] rd_tjobs, rd_tast, rd_thit, rd_tmiss;
    b_render #(.NLINES(R_NLINES), .MAXW(R_MAXW), .CELLS(R_CELLS), .NTS(R_NTS), .DS_BASE(DS_BASE), .FS_NWARP(FS_NWARP), .VOL3D(VOL3D), .F2_DUAL(F2_DUAL), .TC_PF(TC_PF), .TMU_NB(TMU_NB),
               .TEX_SKIP(TEX_SKIP), .TEX_W2(TEX_W2), .FS_PRE(FS_PRE), .FS_XSFU(FS_XSFU), .FS_XCLAMP(FS_XCLAMP), .FS_QRINF(FS_QRINF), .FS_ADD3(FS_ADD3), .FS_QRSHORT(FS_QRSHORT), .FS_WRLATE(FS_WRLATE),
               .FS_NL(FS_NL), .FS_NSFU(FS_NSFU), .FS_NSC(FS_NSC), .FS_NCVT(FS_NCVT), .FS_NINT(FS_NINT), .FS_INT_DIV(FS_INT_DIV),
               .RD_OWN(1'b1)) u_render (.clk(clk_sys), .rst(rst_ddr),
        .rs_valid, .rs_valid2, .rs_data, .rs_data2, .rs_ready, .rs_take2, .go(rd_go), .discard(rd_discard), .abort(rs_abort), .rt_base(rd_rt_base), .rt_bpl(rd_rt_bpl), .rt_width(rd_rt_width),
        .rt_height(rd_rt_height), .rt_fmt(rd_rt_fmt), .depth16(rd_depth16), .ds_en(rd_ds_en), .ds_base(rd_ds_base), .ds_bpl(rd_ds_bpl),
        .clear_c16(rd_cc16), .clear_dither(rd_cdither), .clear_color_en(rd_cen), .clear_sc_en(rd_csc),
        .clear_cmask(rd_ccmask), .clear_x0(rd_cx0), .clear_y0(rd_cy0), .clear_x1(rd_cx1), .clear_y1(rd_cy1),
        .clear_depth(rd_cdepth), .clear_stencil(rd_csten), .clear_depth_en(rd_cden), .clear_stencil_en(rd_csen),
        .clear_smask(rd_csmask), .done(rd_done), .busy(rd_busy),
        .r_en(r_en[6]), .r_addr(r_addr[6*29 +: 29]), .r_rdy(r_rdy[6]), .r_valid(r_valid[6]), .rd_data(rd_data_p[4*256 +: 3*256]),
        .t_en(r_en[5]), .t_addr(r_addr[5*29 +: 29]), .t_rdy(r_rdy[5]), .t_valid(r_valid[5]),
        .l_en(r_en[4]), .l_addr(r_addr[4*29 +: 29]), .l_rdy(r_rdy[4]), .l_valid(r_valid[4]),
        .fw_req(w_req[4]), .fw_en(w_en[4]), .fw_addr(w_addr[4*29 +: 29]), .fw_data(w_data[4*256 +: 256]),
        .fw_mask(w_mask[4*32 +: 32]), .fw_wren(w_wren[4]), .fw_wend(w_wend[4]), .fw_rdy(w_rdy[4]),
        .fw_wdf_rdy(w_wdf_rdy[4]),
        .c_quads(rd_quads), .c_tris(rd_tris), .c_ezrej(rd_ezrej), .c_ezrej1(rd_ezrej1), .c_frames(rd_frames), .c_errs(rd_errs),
        .err_stack(rd_err_stack), .perf(rd_perf), .perf_dc(rd_perf_dc), .frame_err(rd_ferr), .hwprof(),
        .st_tjobs(rd_tjobs), .st_tast(rd_tast), .st_thit(rd_thit), .st_tmiss(rd_tmiss));

    // ---------------- command processor ----------------
    wire        ev_valid, ev_ready, prd_req, prd_valid, prd_ready; wire [159:0] ev_data;
    wire [31:0] prd_data; wire [15:0] prd_words;
    wire [15:0] cp_cmds, cp_errs; wire [31:0] cp_images;
    fb_cmd_b #(.SIM_MODE4(SIM_MODE4), .MAXW(R_MAXW), .VOL3D(VOL3D), .HEAP_LO(HEAP_LO), .HEAP_HI(HEAP_HI),
               .DS_BYTE(30'({DS_BASE, 2'b00}))) u_cp (
        .clk(clk_sys), .rst(rst_ddr),
        .c_valid(cw_valid), .c_data(cw_data), .c_first(cw_first), .c_last(cw_last), .c_ready(cw_ready),
        .c_old(cw_old), .sync_wipe(rs_abort),
        .e_valid(ev_valid), .e_data(ev_data), .e_ready(ev_ready),
        .r_req(prd_req), .r_words(prd_words), .r_valid(prd_valid), .r_data(prd_data), .r_ready(prd_ready),
        .it_ridx(it_ridx2), .it_rvalid(it_rvalid2), .it_rdesc(it_rdesc2),
        .it_we(it_we), .it_widx(it_widx), .it_wvalid(it_wvalid), .it_wdesc(it_wdesc),
        .h_active(1'b0), .x_own(cx_own), .x_cmd_valid(cx_cv), .x_op(cx_op), .x_addr(cx_addr), .x_len(cx_len),
        .x_seed(cx_seed), .x_flags(cx_flags), .x_cmd_ready(cx_crdy), .x_busy(cx_busy),
        .x_wd_valid(cx_wdv), .x_wd_data(cx_wdd), .x_wd_ready(cx_wdr),
        .x_rd_valid(cx_rdv), .x_rd_data(x_rdd), .x_rd_ready(cx_rdr),
        .x_mt_done(cx_mtd), .x_mt_errors(x_mterr), .x_mt_first_bad(x_mtbad),
        .iw_cmd_valid(iw_cv), .iw_cmd_ready(iw_crdy), .iw_row(iw_row), .iw_pitch(iw_pitch), .iw_x(iw_x), .iw_w(iw_w),
        .iw_i0(iw_i0), .iw_npix(iw_npix), .iw_tfmt(iw_tfmt), .iw_sf(iw_sf),
        .iw_d_valid(iw_dv), .iw_d_data(iw_dd), .iw_d_ready(iw_drdy), .iw_busy(iw_busy),
        .xf_cmd_valid(xf_cv), .xf_cmd_ready(xf_crdy), .xf_op(xf_op), .xf_s_fmt(xf_sf), .xf_d_fmt(xf_df),
        .xf_s_row0(xf_s0), .xf_d_row0(xf_d0), .xf_s_pitch(xf_sp), .xf_d_pitch(xf_dp),
        .xf_s_x(xf_sx), .xf_s_y(xf_sy), .xf_s_w(xf_sw), .xf_s_h(xf_sh), .xf_d_x(xf_dx), .xf_d_y(xf_dy), .xf_d_w(xf_dw),
        .xf_d_h(xf_dh), .xf_hq(xf_hq), .xf_hu0(xf_hu0), .xf_vq(xf_vq), .xf_vu0(xf_vu0), .xf_hr2(xf_hr2), .xf_ha0(xf_ha0),
        .xf_vr2(xf_vr2), .xf_va0(xf_va0), .xf_mir_x(xf_mx), .xf_mir_y(xf_my), .xf_bottom_up(xf_bup), .xf_key(xf_key),
        .xf_rmw(xf_rmw), .xf_key_lo(xf_klo), .xf_key_hi(xf_khi), .xf_value(xf_val), .xf_mask(xf_mask), .xf_tfmt(xf_tf),
        .xf_j0(xf_j0), .xf_i0(xf_i0), .xf_npix(xf_np), .xf_busy(xf_busy), .xo_valid(xo_v), .xo_data(xo_d), .xo_ready(xo_rdy),
        .xf_alpha1(xf_a1), .xf_swz(xf_swz), .xf_swz_sel(xf_swz_sel), .xf_wrap(xf_wrap), .xf_px(xf_px), .xf_py(xf_py),
        .set_mode(c_set_mode), .set_mode_id(c_set_mode_id), .mode_busy(mode_busy), .mode_done(mode_done),
        .mode_ok(mode_ok), .video_on(video_on), .frames(st_frames),
        .pres_valid(c_pres_valid), .pres_base(c_pres_base), .pres_pitch(c_pres_pitch), .pres_w(c_pres_w),
        .pres_h(c_pres_h), .pres_fmt(c_pres_fmt), .pres_origin(c_pres_origin), .pres_now(c_pres_now),
        .pres_tag(c_pres_tag), .pres_done(pres_done), .cur_tag(cur_tag),
        .pm_we(pm_we), .pm_idx(pm_idx), .pm_data(pm_data), .pal_pub(pal_pub), .pal_busy(pal_busy),
        .cur_cmd(cr_cmd), .cur_op(cr_op), .cur_mode(cr_mode), .cur_take(cr_take), .cur_setpos(cr_setpos),
        .cur_hx(cr_hx), .cur_hy(cr_hy), .cur_x(cr_x), .cur_y(cr_y), .cs_wr(cs_wr), .cs_idx(cs_idx), .cs_data(cs_data),
        .cs_ready(cs_ready),
        .rd_go, .rd_discard, .rd_rt_base, .rd_rt_bpl, .rd_rt_width, .rd_rt_height, .rd_clear_c16(rd_cc16), .rd_clear_dither(rd_cdither),
        .rd_clear_en(rd_cen), .rd_clear_sc(rd_csc), .rd_clear_cmask(rd_ccmask), .rd_clear_x0(rd_cx0),
        .rd_clear_y0(rd_cy0), .rd_clear_x1(rd_cx1), .rd_clear_y1(rd_cy1), .rd_clear_depth(rd_cdepth),
        .rd_clear_stencil(rd_csten), .rd_rt_fmt, .rd_depth16, .rd_ds_en, .rd_ds_base, .rd_ds_bpl,
        .rd_clear_depth_en(rd_cden), .rd_clear_stencil_en(rd_csen), .rd_clear_smask(rd_csmask), .rd_done, .rd_frame_err(rd_ferr),
        .c_cmds(cp_cmds), .c_errs(cp_errs), .c_images(cp_images), .c_draws(cp_draws), .busy(cp_busy));

    // ---------------- the pixel side's events and read data, then the reply writer ----------------
    wire [31:0] c_pev, c_prd;
    gc_evq u_evq (.clk(clk_sys), .rst(rst_ddr), .e_valid(ev_valid), .e_data(ev_data), .e_ready(ev_ready),
        .ev_req(s_req[5]), .ev_len(s_len[95:80]), .ev_valid(s_valid[5]), .ev_data(s_data[191:160]),
        .ev_ready(s_ready[5]), .ev_done(s_done[5]), .c_ev(c_pev));
    gc_rdata u_rdata (.clk(clk_sys), .rst(rst_ddr),
        .r_req(prd_req), .r_valid(prd_valid), .r_data(prd_data), .r_ready(prd_ready),
        .rd_req(s_req[6]), .rd_len(s_len[111:96]), .rd_valid(s_valid[6]), .rd_data(s_data[223:192]),
        .rd_ready(s_ready[6]), .rd_done(s_done[6]), .c_rd(c_prd));
    wire [31:0] c_sent, c_dropped;
    fb_reply #(.NS(NS), .RF_AW(RF_AW)) u_reply (
        .clk(clk_sys), .rst(rst_s), .host_valid(host_valid), .host_mac(host_mac), .host_ip(host_ip),
        .host_port(host_port), .s_req(s_req), .s_len(s_len), .s_valid(s_valid), .s_data(s_data),
        .s_ready(s_ready), .s_done(s_done), .rf_wen(rf_wen), .rf_wdata(rf_wd), .rf_wcount(rf_wcount),
        .c_sent(c_sent), .c_dropped(c_dropped));

    // ---------------- status: uptime, cycle counters, display events, the STATUS vector ----------------
    wire [31:0] uptime_ms, pa_geom, pa_render, pa_rsfull, m_cwait, m_wwait, m_rwsw, c_pres; wire lock_fail;
    bac_uptime #(.CLK_HZ(CLK_HZ)) u_uptime (.clk_sys(clk_sys), .rst_pre(rst_s1), .uptime_ms(uptime_ms));
    bac_prof u_prof (.clk_sys(clk_sys), .rst_pre(rst_d1),
        .g_busy(g_busy), .g_rbusy(g_rbusy), .rs_v(rs_v), .rs_r(rs_r),
        .app_en(app_en), .app_rdy(app_rdy), .app_wdf_wren(app_wdf_wren), .app_wdf_rdy(app_wdf_rdy), .app_cmd(app_cmd),
        .pa_geom(pa_geom), .pa_render(pa_render), .pa_rsfull(pa_rsfull),
        .m_cwait(m_cwait), .m_wwait(m_wwait), .m_rwsw(m_rwsw));
    bbc_events u_events (.clk_sys(clk_sys), .rst_pre(rst_d1),
        .pres_done(pres_done), .mode_done(mode_done), .mode_ok(mode_ok), .c_pres(c_pres), .lock_fail(lock_fail));
    gc_status #(.BUILD_ID(BUILD_ID), .RING_LOG2(RING_LOG2), .HEAP_LO(HEAP_LO), .HEAP_HI(HEAP_HI),
                .VS_NSC(VS_NSC), .VS_NINT(VS_NINT), .VS_INT_DIV(VS_INT_DIV),
                .FS_NSC(FS_NSC), .FS_NINT(FS_NINT), .FS_INT_DIV(FS_INT_DIV), .FS_XCLAMP(FS_XCLAMP), .FS_XSFU(FS_XSFU)) u_stat (
        .uptime_ms(uptime_ms),
        .ip_leased(ip_leased), .ip_valid(ip_valid), .dhcp_state(dhcp_state), .phyad(phyad), .idelay_tap(idelay_tap),
        .adv1000(adv1000), .rxdly(rxdly), .host_valid(host_valid), .mdio_init_done(mdio_init_done),
        .duplex(duplex), .link_up(link_up), .calib_done(calib_done), .speed(speed), .bmsr(bmsr), .physr(physr), .cnt(cnt),
        .mdio_polls(mdio_polls), .snap_age(snap_age), .ip_addr(ip_addr),
        .exp_seq(exp_seq), .c_acc(c_acc), .c_dup(c_dup), .c_gap(c_gap), .c_full(c_full), .c_bad(c_bad), .c_ack(c_ack),
        .q_used(q_used), .c_cmds(c_cmds), .c_errs(c_errs), .last_err(last_err), .last_err_seq(last_err_seq),
        .mt_last(mt_last), .c_fwd(c_fwd), .c_hdr_wait(c_hdr_wait), .c_gwait(c_gwait), .c_sent(c_sent), .c_dropped(c_dropped),
        .cq_in(cq_in), .cq_out(cq_out), .cq_cmds(cq_cmds), .cq_wait(cq_wait), .c_pev(c_pev), .c_wipes(c_wipes),
        .rs_level(16'(rs_level)),
        .c_pres(c_pres), .lock_fail(lock_fail), .cur_valid(cur_valid), .mode_busy(mode_busy), .video_on(video_on),
        .mmcm_locked(mmcm_locked), .cur_mode(cur_mode), .cur_tag(cur_tag),
        .st_frames(st_frames), .st_underruns(st_underruns), .st_pix_khz(st_pix_khz), .st_mode_ok(st_mode_ok),
        .st_mode_err(st_mode_err), .st_pal_pub(st_pal_pub), .st_cur_cmds(st_cur_cmds), .st_fast_moves(st_fast_moves),
        .cp_busy(cp_busy), .x_busy(x_busy), .cp_cmds(cp_cmds), .cp_errs(cp_errs), .cp_images(cp_images),
        .iw_pixels(iw_pixels), .xf_ops(xf_ops), .xf_pixels(xf_pixels),
        .rd_err_stack(rd_err_stack), .rd_busy(rd_busy), .rd_perf(rd_perf), .rd_perf_dc(rd_perf_dc),
        .g_rbusy(g_rbusy), .g_busy(g_busy), .g_bin_ovf(g_bin_ovf), .g_rec_ovf(g_rec_ovf), .g_err_stack(g_err_stack),
        .g_tri_count(g_tri_count), .g_c_quads(g_c_quads), .g_c_vis(g_c_vis), .g_c_bskip(g_c_bskip),
        .g_prof(g_prof), .g_c_cz(g_c_cz), .g_prof_su(g_prof_su),
        .pa_geom(pa_geom), .pa_render(pa_render), .pa_rsfull(pa_rsfull), .m_cwait(m_cwait), .m_wwait(m_wwait), .m_rwsw(m_rwsw),
        .status_vec(status_vec));

    assign led = {host_valid, video_on & mmcm_locked, link_up, calib_done};
    wire _unused = &{1'b0, it_rvalid1, it_rdesc1, pres_dropped, st_frame_cyc, rd_quads, rd_tris, rd_ezrej, rd_ezrej1,
                    rd_frames, rd_errs, cp_draws, rd_tjobs, rd_tast, rd_thit, rd_tmiss, c_prd, prd_words};
endmodule
`default_nettype wire
