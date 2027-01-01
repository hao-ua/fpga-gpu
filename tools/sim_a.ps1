# sim_a.ps1 — compile + elaborate + run the board-A benches in xsim (Windows). Run from the repo root.
#   powershell -File tools/sim_a.ps1 -Test mem        # tb_mem   (arbiter, DDR FIFO, transfer engine)
#   powershell -File tools/sim_a.ps1 -Test eth        # tb_eth   (RGMII 100/1000, MAC, ARP/ICMP/UDP, MDIO)
#   powershell -File tools/sim_a.ps1 -Test dhcp       # tb_dhcp  (DHCP client: lease, renewal, fallback address, conflicts)
#   powershell -File tools/sim_a.ps1 -Test board_a    # tb_board_a (whole board A core, host protocol)
#   powershell -File tools/sim_a.ps1 -Test video_mmcm # tb_video_mmcm (board B video-mode DRP ROM + MMCM reconfiguration)
#   powershell -File tools/sim_a.ps1 -Test scan       # tb_scan_reader (board B scanout reader, random images)
#   powershell -File tools/sim_a.ps1 -Test board_b    # tb_board_b (whole board B core, TMDS decoded back to frames)
#   powershell -File tools/sim_a.ps1 -Test two        # tb_two_boards (host -> A -> board link -> B -> HDMI: mode switch, present, fence)
#   powershell -File tools/sim_a.ps1 -Test img_write  # tb_img_write (board B WRITE_IMAGE engine: formats, rectangles, masks)
#   powershell -File tools/sim_a.ps1 -Test cmd_img    # tb_cmd_b_img (board B command processor: the image commands' range rules)
#   powershell -File tools/sim_a.ps1 -Test img_table  # tb_img_table (board B image table: writes, reads on both ports, resets)
#   powershell -File tools/sim_a.ps1 -Test img_geom   # tb_img_geom (board B image geometry: levels, layers, 3D slices)
#   powershell -File tools/sim_a.ps1 -Test lbp_acct   # tb_lbp_acct (board B link port: the credit counters against their definitions)
#   powershell -File tools/sim_a.ps1 -Test credit     # tb_link_credit (board link credit across board restarts)
#   powershell -File tools/sim_a.ps1 -Test b3d        # tb_board_b3d (board B's 3D path from a bench-side A link)
#   powershell -File tools/sim_a.ps1 -Test two3d -Plusargs SEED_11   # tb_two_boards3d (host -> A geometry + render -> link -> B)
#   powershell -File tools/sim_a.ps1 -Test gpu -Fast -Plusargs SEED_11   # tb_gpu_core (the one-chip core: host -> geometry -> render -> one memory)
# Checks compile and elaboration errors and prints the bench's TB_PASS / TB_FAIL line.
#   -Fast: word-level HDMI (TMDS_WORD_SIM: serializer stubs, tmds_capture decodes the encoder words at the pixel
#          clock) for board_b / two, in its own work dir (suffix _w). -Plusargs FULL implies it: the full-mode runs
#          skip the OSERDES / bit-level decoding, which the default (short) runs keep covering. -BitLevel forces
#          the serializers into a FULL run as well.
#   -Mutant <file>: compile <file> in place of the RTL file with the same name (mutation check of a bench: a
#          deliberately broken copy must make it fail); use with its own -Tag.
#   -Defines A,B: Verilog defines for the compile (no values: the tools' .bat wrappers split arguments at '='); use
#          with its own -Tag.
param([Parameter(Mandatory = $true)][string]$Test, [switch]$NoCompile, [string]$Plusargs = "", [string]$Tag = "",
      [switch]$Fast, [string]$Mutant = "", [switch]$BitLevel, [string]$Defines = "")
$ErrorActionPreference = 'Continue'
$viv  = "C:\AMDDesignTools\2026.1\Vivado\bin"
$root = (Resolve-Path "$PSScriptRoot\..").Path
if ($Plusargs -match 'FULL' -and -not $BitLevel -and ($Test -eq 'board_b' -or $Test -eq 'two')) { $Fast = $true }
if ($Fast) { $Tag = "_w$Tag" }
$work = Join-Path $root "tools\gen\sim_$Test$Tag"     # -Tag: separate work dir (run beside a running sim)
New-Item -ItemType Directory -Force $work | Out-Null
# the 3D blocks read their FP24 tables from tools/gen (relative to the run directory)
New-Item -ItemType Directory -Force (Join-Path $work "tools\gen") | Out-Null
Copy-Item (Join-Path $root "tools\gen\fp24_*.mem") -Destination (Join-Path $work "tools\gen") -Force
Copy-Item (Join-Path $root "tools\gen\*") -Include br_*.hex, bl_*.hex -Destination (Join-Path $work "tools\gen") -Force   # tb_board_b3d
Copy-Item (Join-Path $root "tools\gen\*") -Include av_*.hex, av_*.mem, as_*.hex, as_*.mem, ab_*.hex -Destination (Join-Path $work "tools\gen") -Force   # tb_board_a's 3D draw, tb_two_boards3d
Set-Location $work

$rtl = @(
  "src\rtl\net\net_pkg.sv", "src\rtl\proto\fb_pkg.sv",
  "src\rtl\net\rst_sync.sv", "src\rtl\net\afifo_bram.sv", "src\rtl\mem\sfifo.sv",
  "src\rtl\net\eth_rgmii_rx.sv", "src\rtl\net\eth_mac_rx.sv", "src\rtl\net\eth_net_rx.sv",
  "src\rtl\net\eth_tx.sv", "src\rtl\net\mdio_mgr.sv", "src\rtl\net\dhcp_client.sv",
  "src\rtl\net\es_physt.sv", "src\rtl\net\es_svcs.sv", "src\rtl\net\es_svce.sv", "src\rtl\net\es_buf.sv",
  "src\rtl\net\es_cfgs.sv", "src\rtl\net\es_cfge.sv", "src\rtl\net\es_snape.sv", "src\rtl\net\es_snaps.sv", "src\rtl\net\eth_stack.sv",
  "src\rtl\rgmii_tx.sv", "src\rtl\rgmii_tx_adapt.sv",
  "src\rtl\mem\mem_arb.sv", "src\rtl\mem\ddr_fifo.sv", "src\rtl\res\xfer_lin.sv",
  "src\rtl\res\buf_table.sv", "src\rtl\proto\fb_reply.sv", "src\rtl\proto\fb_proto_a.sv",
  "src\rtl\proto\da_entry.sv", "src\rtl\proto\da_seq.sv", "src\rtl\proto\da_fwd.sv", "src\rtl\proto\da_rdata.sv",
  "src\rtl\proto\da_event.sv", "src\rtl\proto\da_gcmd.sv", "src\rtl\proto\da_rmon.sv", "src\rtl\proto\fb_dispatch_a.sv",
  # board A 3D: the vertex core and its front end, setup / records, bins
  "src\rtl\vsc_pkg.sv", "src\rtl\shader_core_vs2.sv", "src\rtl\vsc_slots.sv", "src\rtl\vsc_warp.sv", "src\rtl\vsc_fetch.sv", "src\rtl\vsc_issue.sv",
  "src\rtl\vsc_flags.sv", "src\rtl\vsc_x2.sv", "src\rtl\vsc_qcol.sv", "src\rtl\vsc_bufw.sv", "src\rtl\vsc_usel.sv",
  "src\rtl\vs_lane4.sv", "src\rtl\vs_xdec.sv", "src\rtl\attr_conv.sv", "src\rtl\vf_desc.sv", "src\rtl\vf_issue.sv", "src\rtl\vf_vref.sv", "src\rtl\vf_ixpf.sv", "src\rtl\vf_pipe.sv", "src\rtl\vf_bcache.sv", "src\rtl\vf_ddr.sv", "src\rtl\vf_jobw.sv", "src\rtl\vf_pop.sv", "src\rtl\vf_conv.sv",
  "src\rtl\vtx_feed.sv", "src\rtl\vtx_rbuf.sv", "src\rtl\vtx_asm.sv", "src\rtl\av_ucopy.sv", "src\rtl\av_draw.sv", "src\rtl\av_stat.sv", "src\rtl\a_vertex.sv",
  "src\rtl\clip_near.sv", "src\rtl\float_addsub_w.sv", "src\rtl\float_mul_w.sv", "src\rtl\vtx_setup2.sv", "src\rtl\zq_tri.sv", "src\rtl\zq_lane.sv",
  "src\rtl\asu_pkg.sv", "src\rtl\asu_front.sv", "src\rtl\asu_vset.sv", "src\rtl\asu_chk.sv", "src\rtl\asu_diff.sv", "src\rtl\asu_recip.sv", "src\rtl\asu_back.sv", "src\rtl\asu_rec.sv",
  "src\rtl\a_setup.sv", "src\rtl\tri_binner2.sv",
  "src\rtl\ar_pkg.sv", "src\rtl\ar_fetch.sv", "src\rtl\ar_walk.sv", "src\rtl\ar_cz.sv", "src\rtl\ar_out.sv", "src\rtl\a_render.sv", "src\rtl\ag_dstate.sv", "src\rtl\ag_loader.sv", "src\rtl\ag_ctl.sv", "src\rtl\ag_wq.sv", "src\rtl\ag_prof.sv", "src\rtl\ag_sprof.sv", "src\rtl\a_geom.sv",
  "src\rtl\top\bac_rst.sv", "src\rtl\top\bac_rside.sv", "src\rtl\top\bac_lok.sv",
  "src\rtl\top\bac_uptime.sv", "src\rtl\top\bac_prof.sv", "src\rtl\top\bac_status.sv",
  "src\rtl\top\board_a_core.sv", "src\rtl\link\link_status_jtag.sv",
  # board B
  "src\rtl\res\img_pkg.sv", "src\rtl\res\img_table.sv", "src\rtl\res\img_write.sv",
  "src\rtl\res\ix_pkg.sv", "src\rtl\res\ix_cmd.sv", "src\rtl\res\ix_seq.sv", "src\rtl\res\ix_rbuf.sv", "src\rtl\res\ix_reader.sv", "src\rtl\res\ix_wjob.sv",
  "src\rtl\res\ix_pix.sv", "src\rtl\res\ix_bshift.sv", "src\rtl\res\ix_asm.sv", "src\rtl\res\ix_wport.sv", "src\rtl\res\img_xfer.sv",
  "src\rtl\res\img_geom.sv", "src\rtl\common\udiv.sv", "src\rtl\common\jtag_ctrl_reg.sv",
  "src\rtl\video_timing.sv", "src\rtl\tmds_encoder.sv", "src\rtl\tmds_serializer.sv",
  "src\rtl\display_line_buffer.sv", "src\rtl\display_out.sv",
  "src\rtl\disp\video_mmcm.sv", "src\rtl\disp\scan_reader.sv", "src\rtl\disp\disp_post.sv",
  "src\rtl\disp\dso_preroll.sv", "src\rtl\disp\dso_lread.sv", "src\rtl\disp\dso_flock.sv", "src\rtl\disp\dso_stage.sv", "src\rtl\disp\disp_out_b.sv",
  "src\rtl\disp\disp_ctl_b.sv",
  "src\rtl\disp\dsb_mode.sv", "src\rtl\disp\dsb_pxgate.sv", "src\rtl\disp\dsb_sync.sv", "src\rtl\disp\dsb_pcnt.sv", "src\rtl\disp\dsb_pmeas.sv", "src\rtl\disp\dsb_fstat.sv", "src\rtl\disp\disp_b.sv",
  "src\rtl\top\b_bringup.sv",
  "src\rtl\top\bbc_rst.sv", "src\rtl\top\bbc_dmux.sv", "src\rtl\top\bbc_imux.sv", "src\rtl\top\bbc_xmux.sv", "src\rtl\top\bbc_cmd.sv",
  "src\rtl\top\bbc_uptime.sv", "src\rtl\top\bbc_events.sv", "src\rtl\top\bbc_status.sv", "src\rtl\top\bbc_led.sv",
  "src\rtl\top\board_b_core.sv",
  # the one-chip core
  "src\rtl\top\gc_cmdq.sv", "src\rtl\top\gc_rsq.sv", "src\rtl\top\gc_wipe.sv", "src\rtl\top\gc_evq.sv", "src\rtl\top\gc_rdata.sv",
  "src\rtl\top\gc_xmux.sv", "src\rtl\top\gc_status.sv", "src\rtl\top\gpu_core.sv",
  # board link
  "src\rtl\proto\lap_pkg.sv", "src\rtl\proto\lap_tx.sv", "src\rtl\proto\lap_sync.sv", "src\rtl\proto\lap_credit.sv", "src\rtl\proto\lap_rsq.sv", "src\rtl\proto\lap_rx.sv", "src\rtl\proto\lap_stat.sv", "src\rtl\proto\lap_evq.sv", "src\rtl\proto\lap_rdata.sv", "src\rtl\proto\link_a_port.sv",
  "src\rtl\proto\lbp_rx.sv", "src\rtl\proto\lbp_acct.sv", "src\rtl\proto\lbp_cbuf.sv", "src\rtl\proto\lbp_rbuf.sv", "src\rtl\proto\lbp_tx.sv", "src\rtl\proto\link_b_port.sv", "src\rtl\proto\cmd_b_div.sv", "src\rtl\proto\cmd_b_event.sv", "src\rtl\proto\cmd_b_rdata.sv", "src\rtl\proto\cmd_b_payload.sv", "src\rtl\proto\cmd_b_dstate.sv",
  "src\rtl\proto\cb_pkg.sv", "src\rtl\proto\cb_seq.sv", "src\rtl\proto\cb_intake.sv", "src\rtl\proto\cb_status.sv", "src\rtl\proto\cb_disp.sv", "src\rtl\proto\cb_xcmd.sv", "src\rtl\proto\cb_buf.sv", "src\rtl\proto\cb_img.sv", "src\rtl\proto\cb_xjob.sv", "src\rtl\proto\cb_flush.sv", "src\rtl\proto\fb_cmd_b.sv",
  "src\rtl\common\uart_tx.sv", "sim\link_rx_shifter_sim.sv",
  # board B 3D: render engine, fragment core, TMU, ROP
  "src\rtl\br_pkg.sv", "src\rtl\rst_relay.sv", "src\rtl\br_seq.sv", "src\rtl\br_fetch.sv", "src\rtl\br_dstate.sv", "src\rtl\br_tscan.sv",
  "src\rtl\br_band.sv", "src\rtl\br_live.sv", "src\rtl\br_early.sv", "src\rtl\br_collect.sv", "src\rtl\br_peek.sv", "src\rtl\br_launch.sv",
  "src\rtl\br_backend.sv", "src\rtl\br_perf.sv", "src\rtl\b_render.sv",
  "src\rtl\rop_pkg.sv", "src\rtl\b_rop.sv", "src\rtl\rop_banks.sv", "src\rtl\rop_band.sv", "src\rtl\rop_rmw.sv", "src\rtl\rop_flush.sv",
  "src\rtl\rop_preload.sv", "src\rtl\rop_peek.sv", "src\rtl\rop_ldcell.sv", "src\rtl\pixel_blend_b.sv", "src\rtl\quad_setup.sv",
  "src\rtl\fsc_pkg.sv", "src\rtl\shader_core_fs2.sv", "src\rtl\fsc_slots.sv", "src\rtl\fsc_triw.sv", "src\rtl\fsc_warp.sv", "src\rtl\fsc_fetch.sv",
  "src\rtl\fsc_issue.sv", "src\rtl\fsc_flags.sv", "src\rtl\fsc_x2.sv", "src\rtl\fsc_qcol.sv", "src\rtl\fsc_bufw.sv", "src\rtl\fsc_tex.sv",
  "src\rtl\fsc_prof.sv", "src\rtl\fsc_usel.sv", "src\rtl\fsc_uni.sv",
  "src\rtl\fs_lane4.sv", "src\rtl\fs_xdec.sv", "src\rtl\shu_sfu.sv", "src\rtl\sfu_tab2.sv", "src\rtl\shu_sincos.sv", "src\rtl\shu_cvt.sv", "src\rtl\shu_int.sv",
  "src\rtl\alu_cluster.sv", "src\rtl\float_addsub.sv", "src\rtl\float_cmp.sv", "src\rtl\float_cmp3.sv", "src\rtl\float_cvt_f2i.sv",
  "src\rtl\float_cvt_i2f.sv", "src\rtl\float_dot4_sum.sv", "src\rtl\float_madd.sv", "src\rtl\float_mul.sv",
  "src\rtl\float_round.sv", "src\rtl\float_sfu.sv", "src\rtl\int_unit.sv", "src\rtl\sincos_sfu.sv", "src\rtl\vec4_sfu.sv",
  "src\rtl\vec4_sincos.sv", "src\rtl\tmu24.sv", "src\rtl\tmu_front.sv", "src\rtl\tmu_lod.sv", "src\rtl\tmu_back.sv",
  "src\rtl\tmu_jobs.sv", "src\rtl\tmu_taps.sv", "src\rtl\tmu_burst.sv", "src\rtl\tmu_filter.sv", "src\rtl\tmu_cache.sv",
  "src\rtl\tmu_order.sv", "src\rtl\tmu_stat.sv", "src\rtl\cube_rcp.sv", "src\rtl\tex_cache.sv"
) | ForEach-Object { Join-Path $root $_ } | Where-Object { Test-Path $_ }
$rtl = @(@($rtl) + @(Get-ChildItem (Join-Path $root "src\rtl\link\*.sv") | ForEach-Object { $_.FullName }) | Select-Object -Unique)
if ($Mutant -ne "") {
  $mf = (Resolve-Path $Mutant).Path; $mn = (Split-Path $mf -Leaf) -replace '_m[0-9]+\.sv$', '.sv'
  $rtl = @($rtl | ForEach-Object { if ((Split-Path $_ -Leaf) -eq $mn) { $mf } else { $_ } })
  Write-Output "MUTANT $mf replaces $mn"
}

switch ($Test) {
  "mem"     { $top = "tb_mem";     $tb = @("sim\mig_app_model.sv", "sim\tb_mem.sv") }
  "eth"     { $top = "tb_eth";     $tb = @("sim\rgmii_phy_model.sv", "sim\tb_eth.sv") }
  "dhcp"    { $top = "tb_dhcp";    $tb = @("sim\rgmii_phy_model.sv", "sim\tb_dhcp.sv") }
  "board_a" { $top = "tb_board_a"; $tb = @("sim\mig_app_model.sv", "sim\rgmii_phy_model.sv", "sim\tb_board_a.sv") }
  "video_mmcm" { $top = "tb_video_mmcm"; $tb = @("sim\tb_video_mmcm.sv") }
  "scan"    { $top = "tb_scan_reader"; $tb = @("sim\mig_app_model.sv", "sim\tb_scan_reader.sv") }
  "board_b" { $top = "tb_board_b"; $tb = @("sim\mig_app_model.sv", "sim\tmds_capture.sv", "sim\tb_board_b.sv") }
  "two"     { $top = "tb_two_boards"; $tb = @("sim\mig_app_model.sv", "sim\rgmii_phy_model.sv", "sim\tmds_capture.sv", "sim\tb_two_boards.sv") }
  "img_write" { $top = "tb_img_write"; $tb = @("sim\mig_app_model.sv", "sim\tb_img_write.sv") }
  "img_xfer"  { $top = "tb_img_xfer";  $tb = @("sim\mig_app_model.sv", "sim\tb_img_xfer.sv") }
  "cmd_img"   { $top = "tb_cmd_b_img"; $tb = @("sim\tb_cmd_b_img.sv") }
  "img_table" { $top = "tb_img_table"; $tb = @("sim\tb_img_table.sv") }
  "img_geom"  { $top = "tb_img_geom"; $tb = @("sim\tb_img_geom.sv") }
  "lbp_acct"  { $top = "tb_lbp_acct"; $tb = @("sim\tb_lbp_acct.sv") }
  "disp_post" { $top = "tb_disp_post"; $tb = @("sim\tb_disp_post.sv") }
  "credit"    { $top = "tb_link_credit"; $tb = @("sim\tb_link_credit.sv") }
  "b3d"       { $top = "tb_board_b3d"; $tb = @("sim\mig_app_model.sv", "sim\tmds_capture.sv", "sim\tb_board_b3d.sv") }
  "two3d"     { $top = "tb_two_boards3d"; $tb = @("sim\mig_app_model.sv", "sim\rgmii_phy_model.sv", "sim\tmds_capture.sv", "sim\tb_two_boards3d.sv") }
  "gpu"       { $top = "tb_gpu_core"; $tb = @("sim\mig_app_model.sv", "sim\rgmii_phy_model.sv", "sim\tmds_capture.sv", "sim\tb_gpu_core.sv") }
  default   { Write-Output "unknown test $Test"; exit 1 }
}
$tbf = @($tb | ForEach-Object { Join-Path $root $_ })
$glbl = "$viv\..\data\verilog\src\glbl.v"
$inc = Join-Path $root "src\rtl\disp"; $inc2 = Join-Path $root "src\rtl\link"; $inc3 = Join-Path $root "sim"

$defs = @()
if ($Fast) { $defs = @("-d", "TMDS_WORD_SIM") }
if ($Defines -ne "") { foreach ($d in $Defines -split ',') { $defs += @("-d", $d) } }
if (-not $NoCompile) {
  # the options and sources go through a command file: as arguments of the .bat they pass cmd.exe's 8 191-character
  # command-line limit (cmd then fails without an ERROR line)
  $argf = Join-Path $work "xvlog_args.f"
  @(@("-sv") + $defs + @("--include", $inc, "--include", $inc2, "--include", $inc3) + $rtl + $tbf + @($glbl)) |
    ForEach-Object { if ($_ -match '\s') { '"' + $_ + '"' } else { $_ } } | Set-Content -Encoding ascii $argf
  $out = & "$viv\xvlog.bat" -f $argf 2>&1
  # the exit code also catches a killed or crashed tool, whose output has no ERROR line
  $rc = $LASTEXITCODE
  $err = $out | Select-String -Pattern "ERROR|error:"
  if ($err -or $rc -ne 0) { $err | ForEach-Object { $_.Line }; Write-Output "COMPILE_FAIL (exit $rc)"; exit 1 }
  $out = & "$viv\xelab.bat" $top glbl -L unisims_ver -L secureip -s "${top}_snap" -timescale 1ns/1ps -debug off 2>&1
  $rc = $LASTEXITCODE
  $err = $out | Select-String -Pattern "ERROR|error:"
  if ($err -or $rc -ne 0) { $err | ForEach-Object { $_.Line }; Write-Output "ELAB_FAIL (exit $rc)"; exit 1 }
  Write-Output "COMPILE_ELAB_OK $top"
}
$xargs = @("${top}_snap", "-R")
if ($Plusargs -ne "") { foreach ($p in $Plusargs -split ',') { $xargs += @("-testplusarg", $p) } }   # "A,B" -> +A +B
& "$viv\xsim.bat" @xargs 2>&1 | Select-String -Pattern "ERROR|WARNING: .*MIG|TB_PASS|TB_FAIL|FAIL|ok:|: PASS|INFO_TB|DIAG|TRACE|MON @|tb_two_boards3d|tb_gpu_core|EV_ERROR|pixel \(|Fatal|failed" | ForEach-Object { $_.Line }
