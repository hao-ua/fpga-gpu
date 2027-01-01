# k7.xdc — the GPU on the Kintex-7 325T board (xc7k325tffg676-2): clock, reset key, LEDs, Ethernet socket ETH1, HDMI
# socket HDMI2. DDR3 pins and the controller's timing come from the generated MIG (tools/gen_mig_k7.tcl, from
# ip/mig_k7/mig_a.prj). The video clock groups are in k7_post.xdc (read after synthesis by tools/build_k7.tcl).
# Pin sources: the board's schematic.

# ---- 50 MHz oscillator, bank 14 (feeds the MMCM of k7_clk_mig) ----
set_property -dict {PACKAGE_PIN G22 IOSTANDARD LVCMOS33} [get_ports clk50]
create_clock -name clk50 -period 20.000 [get_ports clk50]

# ---- KEY1 = reset (low when pressed), LED1 .. LED8 (lit by a high level), bank 14, 3.3 V ----
set_property -dict {PACKAGE_PIN D26 IOSTANDARD LVCMOS33} [get_ports key_rst_n]
set_property -dict {PACKAGE_PIN A23 IOSTANDARD LVCMOS33} [get_ports {led[0]}]
set_property -dict {PACKAGE_PIN A24 IOSTANDARD LVCMOS33} [get_ports {led[1]}]
set_property -dict {PACKAGE_PIN D23 IOSTANDARD LVCMOS33} [get_ports {led[2]}]
set_property -dict {PACKAGE_PIN C24 IOSTANDARD LVCMOS33} [get_ports {led[3]}]
set_property -dict {PACKAGE_PIN C26 IOSTANDARD LVCMOS33} [get_ports {led[4]}]
set_property -dict {PACKAGE_PIN D24 IOSTANDARD LVCMOS33} [get_ports {led[5]}]
set_property -dict {PACKAGE_PIN D25 IOSTANDARD LVCMOS33} [get_ports {led[6]}]
set_property -dict {PACKAGE_PIN E25 IOSTANDARD LVCMOS33} [get_ports {led[7]}]

# ---- RGMII, socket ETH1 (RTL8211E, PHY address 1), bank 34 (high-performance bank, 1.8 V) ----
set_property -dict {PACKAGE_PIN AB2 IOSTANDARD LVCMOS18} [get_ports rgmii_rxc]
set_property -dict {PACKAGE_PIN AF4 IOSTANDARD LVCMOS18} [get_ports rgmii_rx_ctl]
set_property -dict {PACKAGE_PIN AF3 IOSTANDARD LVCMOS18} [get_ports {rgmii_rxd[0]}]
set_property -dict {PACKAGE_PIN AC3 IOSTANDARD LVCMOS18} [get_ports {rgmii_rxd[1]}]
set_property -dict {PACKAGE_PIN AE2 IOSTANDARD LVCMOS18} [get_ports {rgmii_rxd[2]}]
set_property -dict {PACKAGE_PIN AE1 IOSTANDARD LVCMOS18} [get_ports {rgmii_rxd[3]}]
set_property -dict {PACKAGE_PIN AC2 IOSTANDARD LVCMOS18 SLEW FAST} [get_ports rgmii_txc]
set_property -dict {PACKAGE_PIN Y1  IOSTANDARD LVCMOS18 SLEW FAST} [get_ports rgmii_tx_ctl]
set_property -dict {PACKAGE_PIN AC1 IOSTANDARD LVCMOS18 SLEW FAST} [get_ports {rgmii_txd[0]}]
set_property -dict {PACKAGE_PIN AB1 IOSTANDARD LVCMOS18 SLEW FAST} [get_ports {rgmii_txd[1]}]
set_property -dict {PACKAGE_PIN AB4 IOSTANDARD LVCMOS18 SLEW FAST} [get_ports {rgmii_txd[2]}]
set_property -dict {PACKAGE_PIN Y3  IOSTANDARD LVCMOS18 SLEW FAST} [get_ports {rgmii_txd[3]}]
set_property -dict {PACKAGE_PIN Y2  IOSTANDARD LVCMOS18} [get_ports phy_rstn]
set_property -dict {PACKAGE_PIN W1  IOSTANDARD LVCMOS18} [get_ports eth_mdc]
set_property -dict {PACKAGE_PIN AF5 IOSTANDARD LVCMOS18} [get_ports eth_mdio]

# Receive clock: constrained for 1000 Mbit/s (125 MHz); at 100 Mbit/s it runs at 25 MHz.
create_clock -name eth_rxc -period 8.000 [get_ports rgmii_rxc]
# RGMII receive: the PHY's straps add its 2 ns clock delay on both directions (TXDLY, RXDLY), so RXC arrives a quarter
# period after the data edges; skew +-0.5 ns, DDR (both edges). The input delays below document that.
set rgmii_rx_in [get_ports {rgmii_rx_ctl rgmii_rxd[*]}]
set_input_delay -clock eth_rxc -max -1.5 $rgmii_rx_in
set_input_delay -clock eth_rxc -min -2.5 $rgmii_rx_in
set_input_delay -clock eth_rxc -max -1.5 $rgmii_rx_in -clock_fall -add_delay
set_input_delay -clock eth_rxc -min -2.5 $rgmii_rx_in -clock_fall -add_delay
# The capture is a calibrated path: the RXC -> BUFG -> IDDR clock delay exceeds the pad -> IBUF -> IDELAY data delay, and
# the working IDELAY tap is found on the board (host/fb/eth_rx_sweep.py) and set at run time (REG message).
set_false_path -from $rgmii_rx_in
# Transmit: TXC and data leave through identical ODDRs from the same clock; the PHY adds the 2 ns TX clock delay.
# Source-synchronous by structure, not timed at the pins.
set_false_path -to [get_ports {rgmii_txc rgmii_tx_ctl rgmii_txd[*]}]

# ---- HDMI, socket HDMI2 (TMDS_33, OSERDESE2 10:1 DDR), bank 15 ----
set_property PACKAGE_PIN E18 [get_ports hdmi_clk_p]
set_property PACKAGE_PIN D18 [get_ports hdmi_clk_n]
set_property PACKAGE_PIN D19 [get_ports {hdmi_data_p[0]}]
set_property PACKAGE_PIN D20 [get_ports {hdmi_data_n[0]}]
set_property PACKAGE_PIN H17 [get_ports {hdmi_data_p[1]}]
set_property PACKAGE_PIN H18 [get_ports {hdmi_data_n[1]}]
set_property PACKAGE_PIN G19 [get_ports {hdmi_data_p[2]}]
set_property PACKAGE_PIN F20 [get_ports {hdmi_data_n[2]}]
set_property IOSTANDARD TMDS_33 [get_ports {hdmi_clk_p hdmi_clk_n hdmi_data_p[*] hdmi_data_n[*]}]
# TMDS lanes leave OSERDESE2 -> OBUFDS clocked by the serial clock; there is no external timing reference.
# Socket HDMI1's 5 V switch (high = on; the board pulls it down with 4.7 k): held low.
set_property -dict {PACKAGE_PIN E22 IOSTANDARD LVCMOS33} [get_ports hdmi1_out_en]

# ---- slow / static pins ----
set_false_path -from [get_ports {key_rst_n eth_mdio}]
set_false_path -to   [get_ports {led[*] phy_rstn eth_mdc eth_mdio hdmi1_out_en}]

# ---- clock domain crossings ----
# eth_rxc <-> the clocks made from the 50 MHz oscillator: gray-pointer FIFOs (afifo_bram), toggle-handshake snapshot,
# 2-FF synchronisers. The IDELAY control port is clocked by clk_sys; IDELAY data delay is a static setting between loads.
set_clock_groups -asynchronous -group [get_clocks eth_rxc] -group [get_clocks -include_generated_clocks clk50]

# ---- bitstream ----
set_property CONFIG_VOLTAGE 3.3              [current_design]
set_property CFGBVS         VCCO             [current_design]
set_property BITSTREAM.GENERAL.COMPRESS TRUE [current_design]
# Unused pins pulled up, as in the board vendor's designs: the serial port idles, the configuration flash stays
# deselected, the display module is out of reset, the SFP transmitters are off.
set_property BITSTREAM.CONFIG.UNUSEDPIN PULLUP [current_design]
