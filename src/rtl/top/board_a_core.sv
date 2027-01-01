// board_a_core — board A: everything except
// the MIG/clock wrapper, so benches can attach a MIG model. clk_sys = MIG ui_clk.
//   eth_stack -> fb_proto_a -> ddr_fifo (ingress ring, mem_arb R0/W0) -> fb_dispatch_a -> xfer_lin (R1/W1)
//   replies: fb_proto_a (ACK, PHY/REG, STATUS) + fb_dispatch_a (EVENT, READ_DATA) + link_a_port (B's EVENTs and READ_DATA)
//            -> fb_reply -> eth_stack
// Board link: link_core role A on JM1/JM2; fb_dispatch_a forwards B commands as CMD packets
// through link_a_port, which also sends the IDLE keep-alive and receives B's STATUS / EVENT packets.
// Status: a STATUS_WORDS vector, sent in STATUS datagrams and readable over JTAG (link_status_jtag,
// tools/a_status_jtag.tcl). DDR-side blocks are held in reset until calibration completes.
`default_nettype none
module board_a_core #(
    parameter [31:0] BUILD_ID       = 32'd0,
    parameter [4:0]  IDELAY_DEFAULT = 5'd0,
    parameter bit    RXDLY_DEFAULT  = 1'b0,
    parameter [47:0] MY_MAC         = 48'h00_0a_35_01_02_03,
    parameter [31:0] FALLBACK_IP    = {8'd192, 8'd168, 8'd1, 8'd10},   // the address when DHCP gets no lease
    parameter bit    DHCP           = 1'b1,         // 0: FALLBACK_IP from reset, no DHCP
    parameter [8*32-1:0] HOSTNAME   = "fpga-gpu",   // the DHCP host name (option 12)
    parameter int    DHCP_FALLBACK_MS = 10_000,
    parameter int    RING_LOG2      = 21,           // ingress ring: 2**21 bursts = 64 MB at DDR address 0
    parameter int    MDIO_RST_MS    = 20, MDIO_WAIT_MS = 100, MDIO_POLL_US = 5000,
    parameter int    CLK_HZ         = 100_000_000,  // clk_sys (the MIG ui_clk); the millisecond timers below derive from it
    parameter int    STATUS_PERIOD  = CLK_HZ / 10,          // 100 ms
    parameter int    TRIAL_CYCLES   = CLK_HZ / 5,           // 200 ms
    parameter int    PHY_TRIAL_CYCLES = 8 * CLK_HZ,         // 8 s
    parameter int    SNAP_CYCLES    = CLK_HZ / 1000,        // 1 ms
    parameter bit    JTAG_STATUS    = 1'b1,
    // board link (simulation shortens the start-up times)
    parameter int    LINK_MHZ       = 100,
    parameter int    LINK_GUARD     = 10_000_000,
    parameter int    LINK_MMCM_RST  = 1_000_000,
    parameter int    LINK_IDLE_TO   = 10_000_000,
    parameter int    LINK_TRAIN_WORDS = 1024,
    parameter int    LINK_RETRY     = 100_000,
    parameter int    LINK_RELOCK    = 10_000_000,   // backstop only: relock is counted in words (link_core)
    parameter int    LINK_RWIN      = CLK_HZ,              // 1 s rate window
    parameter int    KEEPALIVE      = CLK_HZ / 1000,       // 1 ms
    parameter int    B_ALIVE        = CLK_HZ / 100,        // 10 ms
    parameter int    B_WAIT         = CLK_HZ / 10,         // 100 ms: a B command waits this long for the board link
    parameter int    RENDER_TIMEOUT = 3 * CLK_HZ,          // 3 s: a FLUSH's frame B has not finished by then is aborted
    parameter int    RS_AHEAD_AW    = 12,                  // the link port's run-ahead FIFO for the render stream: 2**RS_AHEAD_AW + 2 beats
    parameter bit    LINK_SIM_SHIFTER = 1'b0,
    // the vertex core's attached parts: its lanes (4, 8, 16 or 32 = that many four-lane modules x 4: the vertices of
    // a warp) and its quarter-rate units per kind (-1 = one per lane module; fewer = that kind's operations take
    // longer; 0 = none, where the compilers lower the kind — STATUS flags bit 31: no SIN / COS, bit 30: no integer
    // divider). a_geom VS_NL, VS_NSFU, VS_NSC, VS_NCVT, VS_NINT, VS_INT_DIV
    parameter int    VS_NL          = 16,
    parameter int    VS_NSFU        = -1,
    parameter int    VS_NSC         = -1,
    parameter int    VS_NCVT        = -1,
    parameter int    VS_NINT        = -1,
    parameter bit    VS_INT_DIV     = 1'b1
)(
    input  wire         clk_sys, rst_sys, calib_done, clk_idelay,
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
    // board link headers
    inout  wire [31:0]  jm1, jm2,
    output wire [1:0]   led
);
    import fb_pkg::*;
    localparam int RF_AW = 11;

    // ---------------- resets: rst_s the system reset, rst_ddr the same held until the DDR calibration completes;
    //                  rst_s1 / rst_d1 one clock ahead of them, for a part's own reset register. u_rst's
    //                  second-stage registers are replicated by fanout
    //                  ----------------
    wire rst_s1, rst_d1, rst_s, rst_ddr;
    bac_rst u_rst (.clk_sys(clk_sys), .rst_sys(rst_sys), .calib_done(calib_done),
        .rst_s1(rst_s1), .rst_d1(rst_d1), .rst_s(rst_s), .rst_ddr(rst_ddr));

    // ---------------- Ethernet ----------------
    wire        pf_v, pf_ren; wire [35:0] pf_d;
    wire        rf_wen; wire [35:0] rf_wd; wire [RF_AW:0] rf_wcount;
    wire [4:0]  idelay_tap, phyad; wire idelay_ld, rxdly, adv1000, reinit; wire [31:0] linkctl;
    wire        phy_req, phy_wr, phy_resp; wire [15:0] phy_page, phy_wdata, phy_rdata; wire [4:0] phy_reg;
    wire        mdio_init_done, link_up, duplex; wire [1:0] speed; wire [15:0] physr, bmsr; wire [31:0] mdio_polls;
    wire [32*14-1:0] cnt; wire [31:0] snap_age;
    wire [31:0] ip_addr; wire ip_valid, ip_leased; wire [3:0] dhcp_state;
    eth_stack #(.MY_MAC(MY_MAC), .FALLBACK_IP(FALLBACK_IP), .DHCP(DHCP), .HOSTNAME(HOSTNAME),
                .DHCP_FALLBACK_MS(DHCP_FALLBACK_MS), .IDELAY_DEFAULT(IDELAY_DEFAULT), .RF_AW(RF_AW), .CLK_HZ(CLK_HZ),
                .SNAP_CYCLES(SNAP_CYCLES), .MDIO_RST_MS(MDIO_RST_MS), .MDIO_WAIT_MS(MDIO_WAIT_MS),
                .MDIO_POLL_US(MDIO_POLL_US)) u_eth (
        .clk_sys(clk_sys), .rst_sys(rst_s), .clk_idelay(clk_idelay),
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

    // ---------------- memory arbiter: R0/W0 ingress ring, R1/W1 transfer engine, R2/R3/R4 + W2 the geometry stage
    //                  (vertex fetch, program load, the render side's bin lists / records; its write queue: triangle
    //                  records, bin lists) ----------------
    wire [4:0] r_en, r_rdy, r_valid; wire [5*29-1:0] r_addr; wire [255:0] rd_data;
    wire [2:0] w_req, w_en, w_wren, w_wend, w_rdy, w_wdf_rdy; wire [3*29-1:0] w_addr;
    wire [3*256-1:0] w_data; wire [3*32-1:0] w_mask;
    wire       g_fin, g_mem_ok;
    mem_arb #(.NR(5), .NW(3), .RO_AW(5), .RO_RESERVE(4), .MUST_RUN(5'b00000)) u_arb (
        .clk(clk_sys), .rst(rst_ddr), .r_en(r_en), .r_addr(r_addr), .r_rdy(r_rdy), .r_valid(r_valid), .rd_data(rd_data),
        .w_req(w_req), .w_en(w_en), .w_addr(w_addr), .w_data(w_data), .w_mask(w_mask), .w_wren(w_wren),
        .w_wend(w_wend), .w_rdy(w_rdy), .w_wdf_rdy(w_wdf_rdy),
        .app_en(app_en), .app_cmd(app_cmd), .app_addr(app_addr), .app_wdf_data(app_wdf_data),
        .app_wdf_mask(app_wdf_mask), .app_wdf_wren(app_wdf_wren), .app_wdf_end(app_wdf_end),
        .app_rdy(app_rdy), .app_wdf_rdy(app_wdf_rdy), .app_rd_data_valid(app_rd_data_valid), .app_rd_data(app_rd_data));

    // ---------------- ingress queue ----------------
    wire         qi_v, qi_rdy, qo_v, qo_rdy; wire [255:0] qi_d, qo_d; wire [RING_LOG2:0] q_used;
    ddr_fifo #(.BASE(29'h0), .RING_LOG2(RING_LOG2)) u_q (
        .clk(clk_sys), .rst(rst_ddr), .in_valid(qi_v), .in_data(qi_d), .in_ready(qi_rdy),
        .out_valid(qo_v), .out_data(qo_d), .out_ready(qo_rdy), .used(q_used),
        .w_req(w_req[0]), .w_en(w_en[0]), .w_addr(w_addr[28:0]), .w_data(w_data[255:0]), .w_mask(w_mask[31:0]),
        .w_wren(w_wren[0]), .w_wend(w_wend[0]), .w_rdy(w_rdy[0]), .w_wdf_rdy(w_wdf_rdy[0]),
        .r_en(r_en[0]), .r_addr(r_addr[28:0]), .r_rdy(r_rdy[0]), .r_valid(r_valid[0]), .rd_data(rd_data));

    // ---------------- protocol engine ----------------
    localparam int NS = 7;
    wire [NS-1:0] s_req, s_valid, s_ready, s_done; wire [NS*16-1:0] s_len; wire [NS*32-1:0] s_data;
    wire        host_valid; wire [47:0] host_mac; wire [31:0] host_ip; wire [15:0] host_port;
    wire [31:0] exp_seq, c_acc, c_dup, c_gap, c_full, c_bad, c_ack;
    wire [STATUS_WORDS*32-1:0] status_vec;
    wire        cur_valid; wire [31:0] cur_pos;      // cursor fast path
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
        .reinit(reinit), .linkctl(linkctl), .build_id(BUILD_ID),
        .phy_req(phy_req), .phy_wr(phy_wr), .phy_page(phy_page), .phy_reg(phy_reg), .phy_wdata(phy_wdata),
        .phy_resp(phy_resp), .phy_rdata(phy_rdata),
        .cur_valid(cur_valid), .cur_pos(cur_pos),
        .status_vec(status_vec),
        .exp_seq(exp_seq), .c_acc(c_acc), .c_dup(c_dup), .c_gap(c_gap), .c_full(c_full), .c_bad(c_bad), .c_ack(c_ack));

    // ---------------- dispatcher + transfer engine ----------------
    wire        x_cv, x_crdy, x_busy, x_wdv, x_wdr, x_rdv, x_rdr, x_mtd;
    wire [1:0]  x_op, x_flags; wire [29:0] x_addr, x_len, x_mtbad; wire [31:0] x_seed, x_wdd, x_rdd, x_mterr;
    wire [31:0] c_cmds, c_errs, last_err, last_err_seq, mt_last, c_fwd, c_hdr_wait, c_gwait;
    wire        f_valid, f_last, f_ready, link_ok; wire [31:0] f_data; wire [15:0] f_len;
    wire        g_abort, g_abort_soft, g_resync, l_sync_go;
    fb_dispatch_a #(.B_WAIT(B_WAIT), .RENDER_TIMEOUT(RENDER_TIMEOUT)) u_disp (
        .clk(clk_sys), .rst(rst_ddr), .q_valid(qo_v), .q_data(qo_d), .q_ready(qo_rdy),
        .x_cmd_valid(x_cv), .x_op(x_op), .x_addr(x_addr), .x_len(x_len), .x_seed(x_seed), .x_flags(x_flags),
        .x_cmd_ready(x_crdy), .x_busy(x_busy), .x_wd_valid(x_wdv), .x_wd_data(x_wdd), .x_wd_ready(x_wdr),
        .x_rd_valid(x_rdv), .x_rd_data(x_rdd), .x_rd_ready(x_rdr),
        .x_mt_done(x_mtd), .x_mt_errors(x_mterr), .x_mt_first_bad(x_mtbad),
        .ev_req(s_req[3]), .ev_len(s_len[63:48]), .ev_valid(s_valid[3]), .ev_data(s_data[127:96]),
        .ev_ready(s_ready[3]), .ev_done(s_done[3]),
        .rd_req(s_req[4]), .rd_len(s_len[79:64]), .rd_valid(s_valid[4]), .rd_data(s_data[159:128]),
        .rd_ready(s_ready[4]), .rd_done(s_done[4]),
        .link_ok(link_ok), .f_valid(f_valid), .f_data(f_data), .f_len(f_len), .f_last(f_last), .f_ready(f_ready),
        .c_cmds(c_cmds), .c_errs(c_errs), .last_err(last_err), .last_err_seq(last_err_seq), .mt_last_errors(mt_last),
        .c_fwd(c_fwd), .c_hdr_wait(c_hdr_wait), .c_gwait(c_gwait),
        .g_busy(g_busy), .g_rbusy(g_rbusy), .g_rwalk(g_rwalk), .g_fb_ok(g_fb_ok), .g_draw_ok(g_draw_ok), .g_copy_busy(g_copy_busy),
        .g_fin(g_fin), .g_mem_ok(g_mem_ok),
        .g_frame_done(g_frame_done), .g_ld_done(g_ld_done), .g_render_done(g_render_done), .g_render(g_render), .g_abort(g_abort),
        .g_abort_soft(g_abort_soft), .g_resync(g_resync), .sync_go(l_sync_go),
        .g_frame(g_frame), .g_ld_start(g_ld_start),
        .g_param_we(g_param_we), .g_ad_we(g_ad_we), .g_ac_we(g_ac_we), .g_st_we(g_st_we), .g_dr_start(g_dr_start),
        .g_ld_addr(g_ld_addr), .g_ad_base(g_ad_base), .g_dr_idx_base(g_dr_idx_base), .g_ld_len(g_ld_len), .g_st_w(g_st_w), .g_st_h(g_st_h),
        .g_param_idx(g_param_idx), .g_st_fsmask(g_st_fsmask), .g_param_data(g_param_data), .g_ac_const(g_ac_const), .g_st_vp(g_st_vp),
        .g_ad_idx(g_ad_idx), .g_ac_idx(g_ac_idx), .g_ad_en(g_ad_en), .g_ad_type(g_ad_type), .g_ad_norm(g_ad_norm), .g_st_cw(g_st_cw), .g_st_z0(g_st_z0), .g_dr_indexed(g_dr_indexed), .g_dr_u8(g_dr_u8),
        .g_ad_size(g_ad_size), .g_dr_mode(g_dr_mode), .g_ad_stride(g_ad_stride), .g_ad_off(g_ad_off), .g_dr_first(g_dr_first),
        .g_dr_count(g_dr_count), .g_st_cull(g_st_cull), .g_st_lw(g_st_lw), .g_st_did(g_st_did), .g_st_z(g_st_z), .g_st_gb(g_st_gb), .g_st_sc(g_st_sc),
        .g_st_zc(g_st_zc), .g_st_lazy(g_st_lazy), .g_cz_d16(g_cz_d16), .g_cz_init(g_cz_init),
        .g_skip(g_skip), .g_cl_any(g_cl_any), .g_cl_sc(g_cl_sc), .g_cl_y0(g_cl_y0), .g_cl_y1(g_cl_y1));
    // ---------------- the geometry stage (3D on A): two banks of records (64 MB + 128 MB each) and
    //                  bin lists (320 MB + 32 MB each), the host heap from 384 MB ----------------
    wire        g_busy, g_rbusy, g_fb_ok, g_draw_ok, g_copy_busy, g_frame_done, g_ld_done, g_frame, g_ld_start, g_param_we, g_ad_we, g_ac_we, g_st_we, g_dr_start, g_err_stack;
    wire        g_rec_ovf, g_bin_ovf; wire [47:0] g_st_z, g_st_sc; wire [95:0] g_st_gb;
    wire        g_render, g_render_done, rs_v, rs_r; wire [63:0] rs_d; wire [31:0] g_c_quads, cr_rs_sent, cr_rs_consumed, c_rs_pkts;
    wire        g_rwalk, g_rwalk_done, rs_held;      // a_render's own busy / done; the link port's run-ahead FIFO holds beats
    wire [28:0] g_ld_addr; wire [29:0] g_ad_base, g_dr_idx_base, g_ad_off, g_ad_stride; wire [11:0] g_ld_len, g_st_w, g_st_h; wire [7:0] g_param_idx, g_st_fsmask;
    wire [95:0] g_param_data, g_ac_const, g_st_vp; wire [3:0] g_ad_idx, g_ac_idx; wire g_ad_en, g_ad_norm, g_st_cw, g_st_z0, g_dr_indexed, g_dr_u8;
    wire [2:0]  g_ad_size, g_ad_type, g_dr_mode; wire [31:0] g_dr_first, g_dr_count; wire [1:0] g_st_cull; wire [12:0] g_st_did;
    wire [6:0]  g_st_lw; wire [19:0] g_tri_count;
    wire [31:0] g_c_vis; wire [13*32-1:0] g_prof; wire [6*32-1:0] g_c_cz; wire [23*32-1:0] g_prof_su;
    wire [3:0]  g_st_zc; wire g_st_lazy, g_cz_d16; wire [23:0] g_cz_init;
    wire        g_skip, g_cl_any, g_cl_sc; wire [12:0] g_cl_y0, g_cl_y1; wire [31:0] g_c_bskip;
    a_geom #(.REC_BASE(29'h1000000), .REC_BANK_W(29'h2000000), .BINLIST_BASE(29'h5000000), .POOL_W(29'h800000),
             .VS_NL(VS_NL), .VS_NSFU(VS_NSFU), .VS_NSC(VS_NSC), .VS_NCVT(VS_NCVT), .VS_NINT(VS_NINT), .VS_INT_DIV(VS_INT_DIV)) u_geom (.clk(clk_sys), .rst(rst_ddr),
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
        .r_en(r_en[4:2]), .r_addr(r_addr[5*29-1:2*29]), .r_rdy(r_rdy[4:2]), .r_valid(r_valid[4:2]), .rd_data(rd_data),
        .w_req(w_req[2]), .w_en(w_en[2]), .w_addr(w_addr[3*29-1:2*29]), .w_data(w_data[3*256-1:2*256]), .w_mask(w_mask[3*32-1:2*32]),
        .w_wren(w_wren[2]), .w_wend(w_wend[2]), .w_rdy(w_rdy[2]), .w_wdf_rdy(w_wdf_rdy[2]),
        .rs_valid(rs_v), .rs_data(rs_d), .rs_ready(rs_r));
    xfer_lin #(.MT_PIPE(1'b1)) u_xfer (      // the pipelined memtest count (as on B; timing at 120 MHz)
        .clk(clk_sys), .rst(rst_ddr), .cmd_valid(x_cv), .cmd_op(x_op), .cmd_addr(x_addr), .cmd_len(x_len),
        .cmd_seed(x_seed), .cmd_flags(x_flags), .cmd_ready(x_crdy), .busy(x_busy),
        .wd_valid(x_wdv), .wd_data(x_wdd), .wd_ready(x_wdr),
        .rd_valid_o(x_rdv), .rd_data_o(x_rdd), .rd_ready_o(x_rdr),
        .mt_done(x_mtd), .mt_errors(x_mterr), .mt_first_bad(x_mtbad),
        .w_req(w_req[1]), .w_en(w_en[1]), .w_addr(w_addr[57:29]), .w_data(w_data[511:256]), .w_mask(w_mask[63:32]),
        .w_wren(w_wren[1]), .w_wend(w_wend[1]), .w_rdy(w_rdy[1]), .w_wdf_rdy(w_wdf_rdy[1]),
        .r_en(r_en[1]), .r_addr(r_addr[57:29]), .r_rdy(r_rdy[1]), .r_valid(r_valid[1]), .rdata(rd_data));

    // ---------------- board link ----------------
    wire lclk, lclk90, lclk270, rst_lclk, lclk_locked;
    link_clk #(.LINK_MHZ(LINK_MHZ)) u_lclk (.clk200(clk_idelay), .rst(rst_s), .lclk(lclk), .lclk90(lclk90),
        .lclk270(lclk270), .rst_lclk(rst_lclk), .locked(lclk_locked));
    wire        l_tx_valid, l_tx_cnt2, l_tx_last, l_tx_ready, l_rx_valid, l_rx_cnt2, l_rx_last, l_rx_hdr, l_rx_ready;
    wire [63:0] l_tx_data, l_rx_data;
    wire        l_lock, l_trained, l_rx_clk_ok, l_far_up, l_training, l_guard_fail, l_tx_enabled;
    wire [7:0]  l_eye, l_phase, l_train_cnt;
    wire [31:0] l_xoff, l_tx_pkts, l_rx_words, l_rx_pkts, l_par, l_crc, l_seq, l_frm, l_drops, l_parmap, l_retx, l_disc;
    wire [8*32-1:0] l_diag;
    link_core #(.ROLE("A"), .LINK_MHZ(LINK_MHZ), .MMCM_RST_CYCLES(LINK_MMCM_RST), .GUARD_CYCLES(LINK_GUARD),
                .IDLE_TIMEOUT(LINK_IDLE_TO), .TRAIN_WORDS(LINK_TRAIN_WORDS), .RETRY_CYCLES(LINK_RETRY),
                .RELOCK_CYCLES(LINK_RELOCK), .RETRAIN_WINDOW(LINK_RWIN), .SIM_SHIFTER(LINK_SIM_SHIFTER)) u_link (
        .clk(clk_sys), .rst(rst_s), .lclk(lclk), .lclk90(lclk90), .lclk270(lclk270), .rst_lclk(rst_lclk),
        .fill_en(linkctl[0]),
        .tx_valid(l_tx_valid), .tx_data(l_tx_data), .tx_cnt2(l_tx_cnt2), .tx_last(l_tx_last), .tx_ready(l_tx_ready),
        .rx_valid(l_rx_valid), .rx_data(l_rx_data), .rx_cnt2(l_rx_cnt2), .rx_last(l_rx_last), .rx_hdr(l_rx_hdr),
        .rx_ready(l_rx_ready), .pkt_done(), .pkt_ok(),
        .lock(l_lock), .trained(l_trained), .rx_clk_ok(l_rx_clk_ok), .far_up(l_far_up), .training(l_training),
        .guard_fail(l_guard_fail), .tx_enabled(l_tx_enabled), .xoff_events(l_xoff),
        .eye_width(l_eye), .phase(l_phase), .train_cnt(l_train_cnt),
        .tx_pkts(l_tx_pkts), .rx_words(l_rx_words), .rx_pkts(l_rx_pkts), .par_errs(l_par), .crc_errs(l_crc),
        .seq_errs(l_seq), .frm_errs(l_frm), .lock_drops(l_drops), .par_map(l_parmap), .retx(l_retx), .disc(l_disc),
        .diag(l_diag), .jm1(jm1), .jm2(jm2));
    wire        b_alive; wire [B_LSTAT_WORDS*32-1:0] b_stat; wire [31:0] c_bstat, c_bev, c_bunk, c_brd;
    wire [31:0] cr_sent, cr_consumed, c_cur_sent, c_credit_wait, c_sync, c_rs_wait;
    // the render side as the dispatcher sees it: busy until a frame's beats have left the link port's run-ahead FIFO
    bac_rside u_rside (.clk_sys(clk_sys), .rst_pre(rst_d1),
        .g_rwalk(g_rwalk), .g_rwalk_done(g_rwalk_done), .rs_held(rs_held), .l_sync_go(l_sync_go),
        .g_rbusy(g_rbusy), .g_render_done(g_render_done));
    link_a_port #(.IDLE_CYCLES(KEEPALIVE), .ALIVE_CYCLES(B_ALIVE), .RS_AHEAD_AW(RS_AHEAD_AW)) u_lport (
        .clk(clk_sys), .rst(rst_s),
        .tx_valid(l_tx_valid), .tx_data(l_tx_data), .tx_cnt2(l_tx_cnt2), .tx_last(l_tx_last), .tx_ready(l_tx_ready),
        .rx_valid(l_rx_valid), .rx_data(l_rx_data), .rx_last(l_rx_last), .rx_hdr(l_rx_hdr), .rx_ready(l_rx_ready),
        .f_valid(f_valid), .f_data(f_data), .f_len(f_len), .f_last(f_last), .f_ready(f_ready),
        .rs_valid(rs_v), .rs_data(rs_d), .rs_ready(rs_r), .rs_abort(g_abort), .resync(g_resync), .sync_go(l_sync_go),
        .cur_valid(cur_valid), .cur_pos(cur_pos),
        .sent(cr_sent), .consumed(cr_consumed), .c_cur_sent(c_cur_sent), .c_credit_wait(c_credit_wait),
        .c_sync(c_sync), .rs_sent(cr_rs_sent), .rs_consumed(cr_rs_consumed), .c_rs_pkts(c_rs_pkts), .c_rs_wait(c_rs_wait),
        .rs_held(rs_held),
        .ev_req(s_req[5]), .ev_len(s_len[95:80]), .ev_valid(s_valid[5]), .ev_data(s_data[191:160]),
        .ev_ready(s_ready[5]), .ev_done(s_done[5]),
        .rd_req(s_req[6]), .rd_len(s_len[111:96]), .rd_valid(s_valid[6]), .rd_data(s_data[223:192]),
        .rd_ready(s_ready[6]), .rd_done(s_done[6]),
        .b_alive(b_alive), .b_stat(b_stat), .c_bstat(c_bstat), .c_bev(c_bev), .c_unk(c_bunk), .c_brd(c_brd));
    bac_lok u_lok (.l_trained(l_trained), .l_far_up(l_far_up), .b_alive(b_alive), .link_ok(link_ok));

    // ---------------- reply writer ----------------
    wire [31:0] c_sent, c_dropped;
    fb_reply #(.NS(NS), .RF_AW(RF_AW)) u_reply (
        .clk(clk_sys), .rst(rst_s), .host_valid(host_valid), .host_mac(host_mac), .host_ip(host_ip),
        .host_port(host_port), .s_req(s_req), .s_len(s_len), .s_valid(s_valid), .s_data(s_data),
        .s_ready(s_ready), .s_done(s_done), .rf_wen(rf_wen), .rf_wdata(rf_wd), .rf_wcount(rf_wcount),
        .c_sent(c_sent), .c_dropped(c_dropped));

    // ---------------- status: uptime, the core's own cycle counters, the STATUS vector ----------------
    wire [31:0] uptime_ms, pa_geom, pa_render, pa_rsfull, m_cwait, m_wwait, m_rwsw;
    bac_uptime #(.CLK_HZ(CLK_HZ)) u_uptime (.clk_sys(clk_sys), .rst_pre(rst_s1), .uptime_ms(uptime_ms));
    bac_prof u_prof (.clk_sys(clk_sys), .rst_pre(rst_d1),
        .g_busy(g_busy), .g_rbusy(g_rbusy), .rs_v(rs_v), .rs_r(rs_r),
        .app_en(app_en), .app_rdy(app_rdy), .app_wdf_wren(app_wdf_wren), .app_wdf_rdy(app_wdf_rdy), .app_cmd(app_cmd),
        .pa_geom(pa_geom), .pa_render(pa_render), .pa_rsfull(pa_rsfull),
        .m_cwait(m_cwait), .m_wwait(m_wwait), .m_rwsw(m_rwsw));
    bac_status #(.BUILD_ID(BUILD_ID), .RING_LOG2(RING_LOG2), .VS_NSC(VS_NSC), .VS_NINT(VS_NINT),
                                              .VS_INT_DIV(VS_INT_DIV)) u_stat (
        .uptime_ms(uptime_ms),
        .ip_leased(ip_leased), .ip_valid(ip_valid), .dhcp_state(dhcp_state), .phyad(phyad), .idelay_tap(idelay_tap),
        .adv1000(adv1000), .rxdly(rxdly), .link_ok(link_ok), .host_valid(host_valid), .mdio_init_done(mdio_init_done),
        .duplex(duplex), .link_up(link_up), .calib_done(calib_done), .speed(speed), .bmsr(bmsr), .physr(physr), .cnt(cnt),
        .mdio_polls(mdio_polls), .snap_age(snap_age), .ip_addr(ip_addr),
        .exp_seq(exp_seq), .c_acc(c_acc), .c_dup(c_dup), .c_gap(c_gap), .c_full(c_full), .c_bad(c_bad), .c_ack(c_ack),
        .q_used(q_used), .c_cmds(c_cmds), .c_errs(c_errs), .last_err(last_err), .last_err_seq(last_err_seq),
        .mt_last(mt_last), .c_fwd(c_fwd), .c_hdr_wait(c_hdr_wait), .c_gwait(c_gwait), .c_sent(c_sent), .c_dropped(c_dropped),
        .b_stat(b_stat), .b_alive(b_alive), .l_eye(l_eye), .l_phase(l_phase), .l_train_cnt(l_train_cnt),
        .l_guard_fail(l_guard_fail), .l_tx_enabled(l_tx_enabled), .l_training(l_training), .l_far_up(l_far_up),
        .l_trained(l_trained), .l_lock(l_lock), .c_bev(c_bev), .c_bstat(c_bstat), .l_crc(l_crc), .l_par(l_par),
        .l_disc(l_disc), .l_retx(l_retx), .linkctl(linkctl), .l_parmap(l_parmap), .l_drops(l_drops), .l_frm(l_frm),
        .l_xoff(l_xoff), .l_rx_words(l_rx_words), .l_diag(l_diag),
        .cr_sent(cr_sent), .cr_consumed(cr_consumed), .c_credit_wait(c_credit_wait), .c_cur_sent(c_cur_sent), .c_sync(c_sync),
        .g_rbusy(g_rbusy), .g_busy(g_busy), .g_bin_ovf(g_bin_ovf), .g_rec_ovf(g_rec_ovf), .g_err_stack(g_err_stack),
        .g_tri_count(g_tri_count), .g_c_quads(g_c_quads), .cr_rs_sent(cr_rs_sent), .cr_rs_consumed(cr_rs_consumed),
        .c_rs_pkts(c_rs_pkts), .c_rs_wait(c_rs_wait), .g_c_vis(g_c_vis), .g_c_bskip(g_c_bskip),
        .g_prof(g_prof), .g_c_cz(g_c_cz), .g_prof_su(g_prof_su),
        .pa_geom(pa_geom), .pa_render(pa_render), .pa_rsfull(pa_rsfull), .m_cwait(m_cwait), .m_wwait(m_wwait), .m_rwsw(m_rwsw),
        .status_vec(status_vec));

    generate if (JTAG_STATUS) begin : g_jtag
        // JTAG USER1 frame: {seq, status_vec (MSB = word STATUS_WORDS-1), seq, A5}, see tools/a_status_jtag.tcl
        link_status_jtag #(.FW(STATUS_WORDS * 32), .SNAP_CYCLES(1_000_000)) u_jtag (
            .clk(clk_sys), .rst(rst_s), .fields(status_vec));
    end endgenerate

    assign led = {link_up, calib_done};
    wire _unused_link = &{1'b0, lclk_locked, l_rx_clk_ok, l_tx_pkts, l_rx_pkts, l_seq, l_rx_cnt2, c_bunk, c_brd};
endmodule
`default_nettype wire
