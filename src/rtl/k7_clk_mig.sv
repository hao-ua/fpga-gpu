// k7_clk_mig — clocks and the DDR3 controller of the Kintex-7 325T board.
//   50 MHz board oscillator -> one MMCM:
//     200 MHz    clk200: the IDELAY reference of the memory controller and of the RGMII receiver, the video MMCM's input
//     2 x MHZ    the memory controller's system clock (two memory clock periods)
//   mig_7series_0 (DDR3, 32 bits, 4:1 PHY): ui_clk = clk_sys = MHZ, the DDR rate is 8 x MHZ MT/s. The design runs
//   synchronous with the memory: no clock crossing to it.
// MHZ picks the MMCM's multiplier and dividers; the controller is generated for the same clock (tools/gen_mig_k7.tcl):
//   MHZ    VCO (50 MHz x M)   system clock      reference
//   120    1200 MHz           / 5    240 MHz    / 6
//   133    1200               / 4.5  266.67     / 6
//   150    1200               / 4    300        / 6
//   167    1000               / 3    333.33     / 5
//   175    1400               / 4    350        / 7
//   190    1000               / 2.625 380.95    / 5        (clk_sys = 190.48 MHz)
//   200    1200               / 3    400        / 6
// The controller is held in reset until the MMCM locks.
`default_nettype none
module k7_clk_mig #(
    parameter int MHZ = 150
)(
    // board
    input  wire        clk50,                  // 50 MHz oscillator
    input  wire        rst_n,                  // active-low board reset
    // generated clocks / status
    output wire        clk_sys,                // MHZ (= ui_clk)
    output wire        clk200,                 // 200 MHz (BUFG)
    output wire        rst_sys,                // sync reset, clk_sys domain (active high)
    output wire        calib_done,             // DDR3 init / calibration complete
    output wire        mmcm_locked,
    // DDR3 pins
    inout  wire [31:0] ddr3_dq,
    inout  wire [3:0]  ddr3_dqs_n, ddr3_dqs_p,
    output wire [14:0] ddr3_addr,
    output wire [2:0]  ddr3_ba,
    output wire        ddr3_ras_n, ddr3_cas_n, ddr3_we_n, ddr3_reset_n,
    output wire [0:0]  ddr3_ck_p, ddr3_ck_n, ddr3_cke, ddr3_cs_n, ddr3_odt,
    output wire [3:0]  ddr3_dm,
    // native app interface (clk_sys domain)
    input  wire [28:0]  app_addr,
    input  wire [2:0]   app_cmd,
    input  wire         app_en,
    input  wire [255:0] app_wdf_data,
    input  wire         app_wdf_end, app_wdf_wren,
    input  wire [31:0]  app_wdf_mask,
    output wire [255:0] app_rd_data,
    output wire         app_rd_data_valid, app_rd_data_end,
    output wire         app_rdy, app_wdf_rdy
);
    localparam real MULT    = (MHZ == 167 || MHZ == 190) ? 20.0 : (MHZ == 175) ? 28.0 : 24.0;
    localparam real DIV_SYS = (MHZ == 120) ? 5.0 : (MHZ == 133) ? 4.5 : (MHZ == 150) ? 4.0 : (MHZ == 167) ? 3.0 :
                              (MHZ == 175) ? 4.0 : (MHZ == 190) ? 2.625 : (MHZ == 200) ? 3.0 : 0.0;
    localparam int  DIV_REF = (MHZ == 167 || MHZ == 190) ? 5 : (MHZ == 175) ? 7 : 6;
    if (DIV_SYS == 0.0) $error("k7_clk_mig: MHZ must be 120, 133, 150, 167, 175, 190 or 200");

    wire clk50_b, fb, sys_raw, ref_raw, clk_mig;
    IBUF u_ibuf (.I(clk50), .O(clk50_b));
    MMCME2_BASE #(.BANDWIDTH("OPTIMIZED"), .CLKIN1_PERIOD(20.000), .DIVCLK_DIVIDE(1), .CLKFBOUT_MULT_F(MULT),
                  .CLKOUT0_DIVIDE_F(DIV_SYS), .CLKOUT1_DIVIDE(DIV_REF), .STARTUP_WAIT("FALSE")) u_mmcm (
        .CLKIN1(clk50_b), .CLKFBIN(fb), .CLKFBOUT(fb), .CLKFBOUTB(),
        .CLKOUT0(sys_raw), .CLKOUT0B(), .CLKOUT1(ref_raw), .CLKOUT1B(), .CLKOUT2(), .CLKOUT2B(), .CLKOUT3(), .CLKOUT3B(),
        .CLKOUT4(), .CLKOUT5(), .CLKOUT6(), .LOCKED(mmcm_locked), .PWRDWN(1'b0), .RST(~rst_n));
    BUFG u_bufg_sys (.I(sys_raw), .O(clk_mig));
    BUFG u_bufg_ref (.I(ref_raw), .O(clk200));

    wire ui_clk, ui_clk_sync_rst;
    assign clk_sys = ui_clk;
    assign rst_sys = ui_clk_sync_rst;
    mig_7series_0 u_mig (
        .ddr3_dq(ddr3_dq), .ddr3_dqs_n(ddr3_dqs_n), .ddr3_dqs_p(ddr3_dqs_p),
        .ddr3_addr(ddr3_addr), .ddr3_ba(ddr3_ba),
        .ddr3_ras_n(ddr3_ras_n), .ddr3_cas_n(ddr3_cas_n), .ddr3_we_n(ddr3_we_n),
        .ddr3_reset_n(ddr3_reset_n), .ddr3_ck_p(ddr3_ck_p), .ddr3_ck_n(ddr3_ck_n),
        .ddr3_cke(ddr3_cke), .ddr3_cs_n(ddr3_cs_n), .ddr3_dm(ddr3_dm), .ddr3_odt(ddr3_odt),
        .app_addr(app_addr), .app_cmd(app_cmd), .app_en(app_en),
        .app_wdf_data(app_wdf_data), .app_wdf_end(app_wdf_end), .app_wdf_wren(app_wdf_wren),
        .app_wdf_mask(app_wdf_mask),
        .app_rd_data(app_rd_data), .app_rd_data_end(app_rd_data_end), .app_rd_data_valid(app_rd_data_valid),
        .app_rdy(app_rdy), .app_wdf_rdy(app_wdf_rdy),
        .app_sr_req(1'b0), .app_ref_req(1'b0), .app_zq_req(1'b0),
        .app_sr_active(), .app_ref_ack(), .app_zq_ack(),
        .ui_clk(ui_clk), .ui_clk_sync_rst(ui_clk_sync_rst),
        .init_calib_complete(calib_done), .device_temp(),
        .sys_clk_i(clk_mig), .clk_ref_i(clk200), .sys_rst(rst_n & mmcm_locked));
endmodule
`default_nettype wire
