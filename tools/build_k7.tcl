# build_k7.tcl — build the GPU for the Kintex-7 325T board (k7_top, xc7k325tffg676-2).
# Run from the repo root (log goes to tools/gen with the date/time in the name):
#   vivado -mode batch -nojournal -source tools/build_k7.tcl -log tools/gen/build_k7_<datetime>.log
# Needs the MIG generated for the same clock by tools/gen_mig_k7.tcl and the FP24 tables (tools/gen_gpu_artifacts.sh).
# Environment:
#   CLK_MHZ          clk_sys: 120 133 150 167 175 190 200 (default 150); the DDR rate is 8 x that
#   IDELAY_DEFAULT, RXDLY_DEFAULT   the RGMII receive tap and the PHY receive-delay flag after reset
#   VS_NL VS_NSFU VS_NSC VS_NCVT VS_NINT VS_INT_DIV   the vertex core's lanes (4 8 16 32), its quarter-rate units per kind
#                    (1 2 4 8, a divisor of lanes / 4; 0 = none for SIN / COS and the integer units), 0: no divider
#   FS_NL FS_NSFU FS_NSC FS_NCVT FS_NINT FS_INT_DIV   the fragment core's, the same way
#   TMU_NB           the texture unit's back halves (1 or 2)
#   R_NLINES R_MAXW R_CELLS   the render engine's band
#   (unset = the RTL's default)
#   SYNTH_THREADS    general.maxThreads during synth_design (default 8; 2 beside another build)
#   OPT_DIRECTIVE PLACE_DIRECTIVE PHYS_OPT PHYS_OPT_FANOUT ROUTE_DIRECTIVE   the implementation directives
#   ELAB_ONLY=1      RTL elaboration only (a few minutes, no build number);  SYNTH_ONLY=1  stop after synthesis;
#   BITSTREAM=1      also write the bitstream
# Output: tools/gen/k7_b<build>_<CLK_MHZ>{_synth.dcp, _routed.dcp, _timing.txt, _util.txt, ...}
set part xc7k325tffg676-2
set_param general.maxThreads 8
set synth_threads [expr {[info exists ::env(SYNTH_THREADS)] ? $::env(SYNTH_THREADS) : 8}]
set mhz [expr {[info exists ::env(CLK_MHZ)] ? $::env(CLK_MHZ) : 150}]
set_part $part
file mkdir tools/gen

# the generated inputs, checked before a build number is taken: the MIG for this clock and the FP24 tables the float
# units read with $readmemh at synthesis (a missing table is no synthesis error, only a warning and an all-zero ROM)
set ud tools/gen/ip_k7_$mhz/mig_7series_0/mig_7series_0/user_design
if {![file exists $ud/rtl/mig_7series_0.v]} { puts "ERROR: no MIG for $mhz MHz: run tools/gen_mig_k7.tcl with CLK_MHZ=$mhz first"; exit 1 }
foreach t {fp24_rcp_seed fp24_rsqrt_seed fp24_log2_lut fp24_exp2_lut fp24_sin_lut} {
    if {![file exists tools/gen/$t.mem]} { puts "ERROR: tools/gen/$t.mem missing (run tools/gen_gpu_artifacts.sh)"; exit 1 }
}

# build id: this board's own persistent counter (not tracked by git); an elaboration check takes no number
set elab [info exists ::env(ELAB_ONLY)]
set bid_file tools/gen/k7_build_id.txt
set bid 0
if {!$elab} {
    if {[file exists $bid_file]} { set fh [open $bid_file r]; catch {set bid [expr {int([string trim [read $fh]])}]}; close $fh }
    incr bid
    set fh [open $bid_file w]; puts $fh $bid; close $fh
}
set tag [expr {$elab ? "k7_elab_${mhz}" : "k7_b${bid}_${mhz}"}]
puts "=== BUILD $tag: clk_sys $mhz MHz, DDR3 [expr {8 * $mhz}] MT/s ==="

set migv [list $ud/rtl/mig_7series_0.v $ud/rtl/mig_7series_0_mig.v]
foreach d {clocking controller ecc ip_top phy ui} { set migv [concat $migv [glob -nocomplain $ud/rtl/$d/*.v]] }
read_verilog $migv
read_xdc $ud/constraints/mig_7series_0.xdc

proc part_generics {names} {
    set g {}
    foreach n $names { if {[info exists ::env($n)]} { lappend g -generic "$n=$::env($n)" } }
    if {[llength $g]} { puts "=== PARTS: $g ===" }
    return $g
}

set rtl [list \
  src/rtl/net/net_pkg.sv src/rtl/proto/fb_pkg.sv src/rtl/res/img_pkg.sv \
  src/rtl/net/rst_sync.sv src/rtl/net/afifo_bram.sv src/rtl/mem/sfifo.sv \
  src/rtl/net/eth_rgmii_rx.sv src/rtl/net/eth_mac_rx.sv src/rtl/net/eth_net_rx.sv src/rtl/net/eth_tx.sv \
  src/rtl/net/mdio_mgr.sv src/rtl/net/dhcp_client.sv \
  src/rtl/net/es_physt.sv src/rtl/net/es_svcs.sv src/rtl/net/es_svce.sv src/rtl/net/es_buf.sv \
  src/rtl/net/es_cfgs.sv src/rtl/net/es_cfge.sv src/rtl/net/es_snape.sv src/rtl/net/es_snaps.sv \
  src/rtl/net/eth_stack.sv src/rtl/rgmii_tx.sv src/rtl/rgmii_tx_adapt.sv \
  src/rtl/mem/mem_arb.sv src/rtl/mem/ddr_fifo.sv src/rtl/res/xfer_lin.sv src/rtl/res/buf_table.sv \
  src/rtl/proto/fb_reply.sv src/rtl/proto/fb_proto_a.sv \
  src/rtl/proto/da_entry.sv src/rtl/proto/da_seq.sv src/rtl/proto/da_fwd.sv src/rtl/proto/da_rdata.sv \
  src/rtl/proto/da_event.sv src/rtl/proto/da_gcmd.sv src/rtl/proto/da_rmon.sv src/rtl/proto/fb_dispatch_a.sv \
  src/rtl/vsc_pkg.sv src/rtl/shader_core_vs2.sv src/rtl/vsc_slots.sv src/rtl/vsc_warp.sv src/rtl/vsc_fetch.sv src/rtl/vsc_issue.sv \
  src/rtl/vsc_flags.sv src/rtl/vsc_x2.sv src/rtl/vsc_qcol.sv src/rtl/vsc_bufw.sv src/rtl/vsc_usel.sv \
  src/rtl/attr_conv.sv src/rtl/vf_desc.sv src/rtl/vf_issue.sv src/rtl/vf_vref.sv src/rtl/vf_ixpf.sv src/rtl/vf_pipe.sv \
  src/rtl/vf_bcache.sv src/rtl/vf_ddr.sv src/rtl/vf_jobw.sv src/rtl/vf_pop.sv src/rtl/vf_conv.sv src/rtl/vtx_feed.sv src/rtl/vtx_rbuf.sv src/rtl/vtx_asm.sv src/rtl/av_ucopy.sv src/rtl/av_draw.sv src/rtl/av_stat.sv src/rtl/a_vertex.sv \
  src/rtl/clip_near.sv src/rtl/float_addsub_w.sv src/rtl/float_mul_w.sv src/rtl/vtx_setup2.sv src/rtl/zq_tri.sv src/rtl/zq_lane.sv \
  src/rtl/asu_pkg.sv src/rtl/asu_front.sv src/rtl/asu_vset.sv src/rtl/asu_chk.sv src/rtl/asu_diff.sv src/rtl/asu_recip.sv src/rtl/asu_back.sv src/rtl/asu_rec.sv \
  src/rtl/a_setup.sv src/rtl/tri_binner2.sv \
  src/rtl/ar_pkg.sv src/rtl/ar_fetch.sv src/rtl/ar_walk.sv src/rtl/ar_cz.sv src/rtl/ar_out.sv src/rtl/a_render.sv src/rtl/ag_dstate.sv src/rtl/ag_loader.sv src/rtl/ag_ctl.sv src/rtl/ag_wq.sv src/rtl/ag_prof.sv src/rtl/ag_sprof.sv src/rtl/a_geom.sv \
  src/rtl/float_addsub.sv src/rtl/float_cmp.sv src/rtl/float_cmp3.sv src/rtl/float_cvt_f2i.sv src/rtl/float_cvt_i2f.sv \
  src/rtl/float_dot4_sum.sv src/rtl/float_madd.sv src/rtl/float_mul.sv src/rtl/float_round.sv src/rtl/float_sfu.sv \
  src/rtl/int_unit.sv src/rtl/sincos_sfu.sv src/rtl/vec4_sfu.sv src/rtl/vec4_sincos.sv \
  src/rtl/vs_lane4.sv src/rtl/vs_xdec.sv src/rtl/fs_lane4.sv src/rtl/fs_xdec.sv \
  src/rtl/shu_sfu.sv src/rtl/sfu_tab2.sv src/rtl/shu_sincos.sv src/rtl/shu_cvt.sv src/rtl/shu_int.sv src/rtl/alu_cluster.sv \
  src/rtl/res/img_table.sv src/rtl/res/img_write.sv \
  src/rtl/res/ix_pkg.sv src/rtl/res/ix_cmd.sv src/rtl/res/ix_seq.sv src/rtl/res/ix_rbuf.sv src/rtl/res/ix_reader.sv src/rtl/res/ix_wjob.sv \
  src/rtl/res/ix_pix.sv src/rtl/res/ix_bshift.sv src/rtl/res/ix_asm.sv src/rtl/res/ix_wport.sv src/rtl/res/img_xfer.sv \
  src/rtl/res/img_geom.sv src/rtl/common/udiv.sv \
  src/rtl/video_timing.sv src/rtl/tmds_encoder.sv src/rtl/tmds_serializer.sv src/rtl/display_line_buffer.sv \
  src/rtl/disp/video_mmcm.sv src/rtl/disp/scan_reader.sv src/rtl/disp/disp_post.sv \
  src/rtl/disp/dso_preroll.sv src/rtl/disp/dso_lread.sv src/rtl/disp/dso_flock.sv src/rtl/disp/dso_stage.sv \
  src/rtl/disp/disp_out_b.sv src/rtl/disp/disp_ctl_b.sv \
  src/rtl/disp/dsb_mode.sv src/rtl/disp/dsb_pxgate.sv src/rtl/disp/dsb_sync.sv src/rtl/disp/dsb_pcnt.sv \
  src/rtl/disp/dsb_pmeas.sv src/rtl/disp/dsb_fstat.sv src/rtl/disp/disp_b.sv \
  src/rtl/proto/cmd_b_div.sv src/rtl/proto/cmd_b_event.sv src/rtl/proto/cmd_b_rdata.sv \
  src/rtl/proto/cmd_b_payload.sv src/rtl/proto/cmd_b_dstate.sv \
  src/rtl/proto/cb_pkg.sv src/rtl/proto/cb_seq.sv src/rtl/proto/cb_intake.sv src/rtl/proto/cb_status.sv src/rtl/proto/cb_disp.sv \
  src/rtl/proto/cb_xcmd.sv src/rtl/proto/cb_buf.sv src/rtl/proto/cb_img.sv src/rtl/proto/cb_xjob.sv src/rtl/proto/cb_flush.sv \
  src/rtl/proto/fb_cmd_b.sv \
  src/rtl/br_pkg.sv src/rtl/rst_relay.sv src/rtl/br_seq.sv src/rtl/br_fetch.sv src/rtl/br_dstate.sv src/rtl/br_tscan.sv \
  src/rtl/br_band.sv src/rtl/br_live.sv src/rtl/br_early.sv src/rtl/br_collect.sv src/rtl/br_peek.sv src/rtl/br_launch.sv \
  src/rtl/br_backend.sv src/rtl/br_perf.sv src/rtl/b_render.sv \
  src/rtl/rop_pkg.sv src/rtl/b_rop.sv src/rtl/rop_banks.sv src/rtl/rop_band.sv src/rtl/rop_rmw.sv src/rtl/rop_flush.sv \
  src/rtl/rop_preload.sv src/rtl/rop_peek.sv src/rtl/rop_ldcell.sv src/rtl/pixel_blend_b.sv src/rtl/quad_setup.sv \
  src/rtl/fsc_pkg.sv src/rtl/shader_core_fs2.sv src/rtl/fsc_slots.sv src/rtl/fsc_triw.sv src/rtl/fsc_warp.sv src/rtl/fsc_fetch.sv \
  src/rtl/fsc_issue.sv src/rtl/fsc_flags.sv src/rtl/fsc_x2.sv src/rtl/fsc_qcol.sv src/rtl/fsc_bufw.sv src/rtl/fsc_tex.sv \
  src/rtl/fsc_prof.sv src/rtl/fsc_usel.sv src/rtl/fsc_uni.sv \
  src/rtl/tmu24.sv src/rtl/tmu_front.sv src/rtl/tmu_lod.sv src/rtl/tmu_back.sv src/rtl/tmu_jobs.sv \
  src/rtl/tmu_taps.sv src/rtl/tmu_burst.sv src/rtl/tmu_filter.sv src/rtl/tmu_cache.sv src/rtl/tmu_order.sv \
  src/rtl/tmu_stat.sv src/rtl/cube_rcp.sv src/rtl/tex_cache.sv \
  src/rtl/top/bac_rst.sv src/rtl/top/bac_rside.sv src/rtl/top/bac_uptime.sv src/rtl/top/bac_prof.sv src/rtl/top/bbc_events.sv \
  src/rtl/top/gc_cmdq.sv src/rtl/top/gc_rsq.sv src/rtl/top/gc_wipe.sv src/rtl/top/gc_evq.sv src/rtl/top/gc_rdata.sv \
  src/rtl/top/gc_xmux.sv src/rtl/top/gc_status.sv src/rtl/top/gpu_core.sv \
  src/rtl/k7_clk_mig.sv src/rtl/top/k7_top.sv]
read_verilog -sv $rtl
read_xdc src/constrs/k7.xdc
set idly {}
foreach n {IDELAY_DEFAULT RXDLY_DEFAULT} { if {[info exists ::env($n)]} { lappend idly -generic "$n=$::env($n)" } }
set generics [list -generic BUILD_ID=$bid -generic CLK_MHZ=$mhz {*}$idly \
    {*}[part_generics {VS_NL VS_NSFU VS_NSC VS_NCVT VS_NINT VS_INT_DIV FS_NL FS_NSFU FS_NSC FS_NCVT FS_NINT FS_INT_DIV TMU_NB R_NLINES R_MAXW R_CELLS}]]
if {$elab} {
    # RTL elaboration only: every module, port and parameter resolves, and the constraints find their ports
    synth_design -rtl -top k7_top -part $part -include_dirs {src/rtl/disp} {*}$generics
    set unplaced [get_ports -quiet -filter {PACKAGE_PIN == ""}]
    puts "UNPLACED_PORTS: [llength $unplaced] $unplaced"
    puts "ELAB_ONLY_DONE $tag"
    exit 0
}
set_param general.maxThreads $synth_threads
synth_design -top k7_top -part $part -include_dirs {src/rtl/disp} {*}$generics
set_param general.maxThreads 8
read_xdc src/constrs/k7_post.xdc

# every failing setup endpoint (up to 500, worst first), one line each: slack, start pin -> end pin
proc failing_paths {file} {
    set fp [open $file w]
    foreach p [get_timing_paths -delay_type max -max_paths 500 -nworst 1 -unique_pins -slack_lesser_than 0] {
        puts $fp [format "%8.3f %s -> %s" [get_property SLACK $p] [get_property STARTPOINT_PIN $p] \
            [get_property ENDPOINT_PIN $p]]
    }
    close $fp
}
write_checkpoint -force tools/gen/${tag}_synth.dcp
report_timing_summary -file tools/gen/${tag}_timing_synth.txt
failing_paths tools/gen/${tag}_failing_synth.txt
report_utilization -file tools/gen/${tag}_util_synth.txt
report_utilization -hierarchical -hierarchical_depth 3 -file tools/gen/${tag}_util_hier_synth.txt
set unplaced [get_ports -quiet -filter {PACKAGE_PIN == ""}]
puts "UNPLACED_PORTS: [llength $unplaced] $unplaced"
if {[llength $unplaced] > 0} { puts "ERROR: unplaced ports"; exit 1 }
# the synthesized design against the part: LUT cells, block-RAM tiles (a RAMB36 or FIFO36 is one, two RAMB18 / FIFO18
# share one) and DSP slices. A design over any of them is not placed: the build stops here with its checkpoint.
proc ncells {pat} { return [llength [get_cells -quiet -hierarchical -filter "IS_PRIMITIVE && REF_NAME =~ $pat"]] }
set n_lut  [ncells LUT*]
set n_ff   [expr {[ncells FD*] + [ncells LD*]}]
set n_b36  [expr {[ncells RAMB36*] + [ncells FIFO36*]}]
set n_b18  [expr {[ncells RAMB18*] + [ncells FIFO18*]}]
set n_tile [expr {$n_b36 + ($n_b18 + 1) / 2}]
set n_dsp  [ncells DSP48*]
set cap_lut 203800; set cap_ff 407600; set cap_tile 445; set cap_dsp 840
puts [format "=== FIT after synthesis: LUT %d of %d (%.1f %%), FF %d of %d (%.1f %%), RAM tiles %d of %d (%.1f %%: %d RAMB36 + %d RAMB18), DSP %d of %d (%.1f %%) ===" \
    $n_lut $cap_lut [expr {100.0 * $n_lut / $cap_lut}] $n_ff $cap_ff [expr {100.0 * $n_ff / $cap_ff}] \
    $n_tile $cap_tile [expr {100.0 * $n_tile / $cap_tile}] $n_b36 $n_b18 $n_dsp $cap_dsp [expr {100.0 * $n_dsp / $cap_dsp}]]
if {[info exists ::env(SYNTH_ONLY)]} { puts "SYNTH_ONLY_DONE $tag"; exit 0 }
if {$n_lut > $cap_lut || $n_tile > $cap_tile || $n_dsp > $cap_dsp} { puts "DOES_NOT_FIT $tag"; exit 2 }

set place_dir [expr {[info exists ::env(PLACE_DIRECTIVE)] ? $::env(PLACE_DIRECTIVE) : "AltSpreadLogic_high"}]
set route_dir [expr {[info exists ::env(ROUTE_DIRECTIVE)] ? $::env(ROUTE_DIRECTIVE) : "Explore"}]
set po_dir [expr {[info exists ::env(PHYS_OPT)] ? $::env(PHYS_OPT) : "AggressiveExplore"}]
set opt_dir [expr {[info exists ::env(OPT_DIRECTIVE)] ? $::env(OPT_DIRECTIVE) : "ExploreWithRemap"}]
set po_fan [expr {[info exists ::env(PHYS_OPT_FANOUT)] ? $::env(PHYS_OPT_FANOUT) : 1}]
puts "=== opt_design -directive $opt_dir, place_design -directive $place_dir, phys_opt_design -directive [expr {$po_fan ? "AggressiveFanoutOpt + " : ""}]$po_dir, route_design -directive $route_dir ==="
opt_design -directive $opt_dir
place_design -directive $place_dir
report_design_analysis -congestion -file tools/gen/${tag}_congestion_place.txt
if {$po_fan} { phys_opt_design -directive AggressiveFanoutOpt }
phys_opt_design -directive $po_dir
# the placed design and its failing paths, kept until the routed checkpoint exists
write_checkpoint -force tools/gen/${tag}_placed.dcp
failing_paths tools/gen/${tag}_failing_placed.txt
route_design -directive $route_dir
if {$po_dir ne "Default"} { phys_opt_design -directive $po_dir }
write_checkpoint -force tools/gen/${tag}_routed.dcp
file delete -force tools/gen/${tag}_placed.dcp
report_timing_summary -file tools/gen/${tag}_timing.txt
set wns [get_property SLACK [get_timing_paths -delay_type max]]
set whs [get_property SLACK [get_timing_paths -delay_type min]]
puts "TIMING WNS=$wns WHS=$whs"
failing_paths tools/gen/${tag}_failing.txt
report_design_analysis -congestion -file tools/gen/${tag}_congestion_route.txt
report_utilization    -file tools/gen/${tag}_util.txt
report_utilization    -hierarchical -hierarchical_depth 4 -file tools/gen/${tag}_util_hier.txt
report_io             -file tools/gen/${tag}_io.txt
report_clock_utilization -file tools/gen/${tag}_clocks.txt
report_clock_interaction -file tools/gen/${tag}_clock_interaction.txt
report_drc            -file tools/gen/${tag}_drc.txt
report_timing -group [get_clocks eth_rxc] -delay_type max -max_paths 20 -file tools/gen/${tag}_eth_paths.txt
report_timing -from [get_ports {rgmii_rx_ctl rgmii_rxd[*]}] -delay_type max -max_paths 4 -file tools/gen/${tag}_rgmii_rx_setup.txt
report_timing -from [get_ports {rgmii_rx_ctl rgmii_rxd[*]}] -delay_type min -max_paths 4 -file tools/gen/${tag}_rgmii_rx_hold.txt
report_timing -group [get_clocks {vid_pix vid_ser}] -delay_type max -max_paths 20 -file tools/gen/${tag}_video_paths.txt
if {[info exists ::env(BITSTREAM)]} {
    write_bitstream -force tools/gen/${tag}.bit
    puts "BIT_DONE tools/gen/${tag}.bit"
}
puts "BUILD_DONE $tag"
