# k7_post.xdc — the Kintex-7 board's video clocks, read after synthesis (tools/build_k7.tcl).
# The video MMCM (u_core/u_video/u_vm/u_mmcm) is fed by the 200 MHz clock of k7_clk_mig, so Vivado derives its outputs
# from clk50; they are renamed here and declared asynchronous to every other clock made from the oscillator. The static
# MMCM attributes are the fastest mode (1280x720: 371.25 MHz serial, 74.25 MHz pixel), so these derived clocks are the
# worst case of the run-time modes.
# Crossings: line-buffer slot toggles (2-FF, ASYNC_REG), frame-sync / underrun toggles, gray-coded pixel counter,
# pixel-domain reset (rst_sync). The video timing registers change only while the pixel domain is held in reset.
# Palette and cursor: two dual-clock block RAMs (written in clk_sys, read in the pixel clock; a palette bank / shape
# bank is never written while displayed), and the cursor mailbox: a req / ack toggle pair (2-FF, ASYNC_REG) and a
# 48-bit state that is stable while req != ack.
create_generated_clock -name vid_ser [get_pins -hierarchical -filter {NAME =~ *u_vm/u_mmcm/CLKOUT0}]
create_generated_clock -name vid_pix [get_pins -hierarchical -filter {NAME =~ *u_vm/u_mmcm/CLKOUT1}]
create_generated_clock -name vid_fb  [get_pins -hierarchical -filter {NAME =~ *u_vm/u_mmcm/CLKFBOUT}]
set_clock_groups -asynchronous \
    -group [get_clocks {vid_ser vid_pix vid_fb}] \
    -group [get_clocks -include_generated_clocks clk50 -filter {NAME !~ vid_*}]
