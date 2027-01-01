// k7_top — the GPU on the Kintex-7 325T board (xc7k325tffg676-2): one chip, one DDR3 memory.
//   50 MHz oscillator -> k7_clk_mig (one MMCM: the DDR3 controller's system clock and 200 MHz; clk_sys = ui_clk = CLK_MHZ)
//   gpu_core: Ethernet (socket ETH1, RTL8211E), host protocol, geometry, render engine, display (socket HDMI2)
// KEY1 = reset. LEDs: LED1 DDR calibrated, LED2 Ethernet link up, LED3 video running, LED4 a host is known,
// LED5 the clock MMCM is locked. Socket HDMI1 is not used: its 5 V switch is held off.
// The board has its own Ethernet address, DHCP host name and fallback IP address, so it can share a network with the
// two-board design's board A.
`default_nettype none
module k7_top #(
    parameter [31:0] BUILD_ID       = 32'd0,
    parameter [47:0] MY_MAC         = 48'h00_0a_35_01_02_07,
    parameter [31:0] FALLBACK_IP    = {8'd192, 8'd168, 8'd1, 8'd11},   // the address when DHCP gets no lease
    parameter [8*32-1:0] HOSTNAME   = "fpga-gpu-k7",                   // the DHCP host name
    parameter int    CLK_MHZ        = 150,     // clk_sys in MHz: 120, 133, 150, 167, 175, 190 or 200 (the DDR rate is 8 x this)
    parameter int    IDELAY_DEFAULT = 19,      // the RGMII receive IDELAY tap after reset (with the PHY's receive delay on)
    parameter int    RXDLY_DEFAULT  = 1,       // the PHY's receive clock delay (set by its strap on this board)
    // the vertex core's attached parts: lanes per warp, quarter-rate units per kind (-1 = one per four lanes,
    // 0 = none), the integer divider
    parameter int    VS_NL          = 16,
    parameter int    VS_NSFU        = -1,
    parameter int    VS_NSC         = -1,
    parameter int    VS_NCVT        = -1,
    parameter int    VS_NINT        = -1,
    parameter int    VS_INT_DIV     = 1,
    // the fragment core's attached parts, the same way
    parameter int    FS_NL          = 16,
    parameter int    FS_NSFU        = -1,
    parameter int    FS_NSC         = -1,
    parameter int    FS_NCVT        = -1,
    parameter int    FS_NINT        = -1,
    parameter int    FS_INT_DIV     = 1,
    // the texture unit's back halves: 1, or 2 = one per texture-result writer of the fragment core
    parameter int    TMU_NB         = 2,
    // the render engine's band: lines, widest render target, depth cells
    parameter int    R_NLINES       = 4,
    parameter int    R_MAXW         = 1280,
    parameter int    R_CELLS        = 4096
)(
    input  wire        clk50,
    input  wire        key_rst_n,
    // Ethernet (RTL8211E, RGMII, 1.8 V)
    input  wire        rgmii_rxc, rgmii_rx_ctl,
    input  wire [3:0]  rgmii_rxd,
    output wire        rgmii_txc, rgmii_tx_ctl,
    output wire [3:0]  rgmii_txd,
    output wire        phy_rstn,
    output wire        eth_mdc,
    inout  wire        eth_mdio,
    // DDR3
    inout  wire [31:0] ddr3_dq,
    inout  wire [3:0]  ddr3_dqs_n, ddr3_dqs_p,
    output wire [14:0] ddr3_addr,
    output wire [2:0]  ddr3_ba,
    output wire        ddr3_ras_n, ddr3_cas_n, ddr3_we_n, ddr3_reset_n,
    output wire [0:0]  ddr3_ck_p, ddr3_ck_n, ddr3_cke, ddr3_cs_n, ddr3_odt,
    output wire [3:0]  ddr3_dm,
    // HDMI (TMDS_33)
    output wire        hdmi_clk_p, hdmi_clk_n,
    output wire [2:0]  hdmi_data_p, hdmi_data_n,
    output wire        hdmi1_out_en,           // socket HDMI1's 5 V switch (high = on)
    output wire [7:0]  led
);
    localparam int CLK_HZ = (CLK_MHZ == 133) ? 133_333_333 : (CLK_MHZ == 167) ? 166_666_667 :
                            (CLK_MHZ == 190) ? 190_476_190 : CLK_MHZ * 1_000_000;

    wire clk_sys, clk200, rst_sys, calib_done, mmcm_locked;
    wire        app_en, app_wdf_wren, app_wdf_end, app_rdy, app_wdf_rdy, app_rd_data_valid;
    wire [2:0]  app_cmd; wire [28:0] app_addr; wire [255:0] app_wdf_data, app_rd_data; wire [31:0] app_wdf_mask;

    k7_clk_mig #(.MHZ(CLK_MHZ)) u_clk_mig (
        .clk50(clk50), .rst_n(key_rst_n),
        .clk_sys(clk_sys), .clk200(clk200), .rst_sys(rst_sys), .calib_done(calib_done), .mmcm_locked(mmcm_locked),
        .ddr3_dq(ddr3_dq), .ddr3_dqs_n(ddr3_dqs_n), .ddr3_dqs_p(ddr3_dqs_p), .ddr3_addr(ddr3_addr), .ddr3_ba(ddr3_ba),
        .ddr3_ras_n(ddr3_ras_n), .ddr3_cas_n(ddr3_cas_n), .ddr3_we_n(ddr3_we_n), .ddr3_reset_n(ddr3_reset_n),
        .ddr3_ck_p(ddr3_ck_p), .ddr3_ck_n(ddr3_ck_n), .ddr3_cke(ddr3_cke), .ddr3_cs_n(ddr3_cs_n), .ddr3_odt(ddr3_odt),
        .ddr3_dm(ddr3_dm),
        .app_addr(app_addr), .app_cmd(app_cmd), .app_en(app_en), .app_wdf_data(app_wdf_data), .app_wdf_end(app_wdf_end),
        .app_wdf_wren(app_wdf_wren), .app_wdf_mask(app_wdf_mask), .app_rd_data(app_rd_data),
        .app_rd_data_valid(app_rd_data_valid), .app_rd_data_end(), .app_rdy(app_rdy), .app_wdf_rdy(app_wdf_rdy));

    wire mdio_o, mdio_oe, mdio_i;
    IOBUF u_mdio (.IO(eth_mdio), .I(mdio_o), .T(~mdio_oe), .O(mdio_i));

    wire [3:0] core_led;
    gpu_core #(.BUILD_ID(BUILD_ID), .CLK_HZ(CLK_HZ), .IDELAY_DEFAULT(IDELAY_DEFAULT[4:0]), .RXDLY_DEFAULT(RXDLY_DEFAULT[0]),
               .PHY_E(1'b1), .MY_MAC(MY_MAC), .FALLBACK_IP(FALLBACK_IP), .HOSTNAME(HOSTNAME),
               .VS_NL(VS_NL), .VS_NSFU(VS_NSFU), .VS_NSC(VS_NSC), .VS_NCVT(VS_NCVT), .VS_NINT(VS_NINT),
               .VS_INT_DIV(VS_INT_DIV != 0),
               .FS_NL(FS_NL), .FS_NSFU(FS_NSFU), .FS_NSC(FS_NSC), .FS_NCVT(FS_NCVT), .FS_NINT(FS_NINT),
               .FS_INT_DIV(FS_INT_DIV != 0), .TMU_NB(TMU_NB),
               .R_NLINES(R_NLINES), .R_MAXW(R_MAXW), .R_CELLS(R_CELLS)) u_core (
        .clk_sys(clk_sys), .rst_sys(rst_sys), .calib_done(calib_done), .clk200(clk200),
        .rgmii_rxc(rgmii_rxc), .rgmii_rx_ctl(rgmii_rx_ctl), .rgmii_rxd(rgmii_rxd),
        .rgmii_txc(rgmii_txc), .rgmii_tx_ctl(rgmii_tx_ctl), .rgmii_txd(rgmii_txd),
        .phy_rstn(phy_rstn), .mdc(eth_mdc), .mdio_o(mdio_o), .mdio_oe(mdio_oe), .mdio_i(mdio_i),
        .app_en(app_en), .app_cmd(app_cmd), .app_addr(app_addr), .app_wdf_data(app_wdf_data), .app_wdf_mask(app_wdf_mask),
        .app_wdf_wren(app_wdf_wren), .app_wdf_end(app_wdf_end), .app_rdy(app_rdy), .app_wdf_rdy(app_wdf_rdy),
        .app_rd_data_valid(app_rd_data_valid), .app_rd_data(app_rd_data),
        .hdmi_clk_p(hdmi_clk_p), .hdmi_clk_n(hdmi_clk_n), .hdmi_data_p(hdmi_data_p), .hdmi_data_n(hdmi_data_n),
        .led(core_led), .status_vec());

    assign led = {3'b000, mmcm_locked, core_led};
    assign hdmi1_out_en = 1'b0;
endmodule
`default_nettype wire
