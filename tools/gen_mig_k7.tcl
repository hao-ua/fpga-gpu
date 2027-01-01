# gen_mig_k7.tcl — (re)create the DDR3 MIG IP of the Kintex-7 325T board from ip/mig_k7/mig_a.prj for one design clock.
# Run from the repo root:
#   vivado -mode batch -nojournal -source tools/gen_mig_k7.tcl -log tools/gen/gen_mig_k7.log
# CLK_MHZ (env, default 150): clk_sys = the controller's ui_clk; the DDR rate is 8 x that. The project file is the
# 120 MHz one; for another clock its memory clock period, input clock and CAS latencies are replaced:
#   CLK_MHZ   DDR rate    tCK      system clock   CL / CWL
#   120        960 MT/s   2083 ps  240    MHz      7 / 6
#   133       1066        1875     266.67          7 / 6
#   150       1200        1667     300             9 / 7
#   167       1333        1500     333.33          9 / 7
#   175       1400        1429     350            11 / 8
#   190       1524        1313     380.95         11 / 8     (190.48 MHz)
#   200       1600        1250     400            11 / 8
# The system clock is two memory clock periods (src/rtl/k7_clk_mig.sv makes it and the 200 MHz IDELAY reference from the
# board's 50 MHz). SYNTH_IP=1 (env) also synthesizes the IP out of context, as a check; the board build reads the RTL.
# Output: tools/gen/ip_k7_<CLK_MHZ>/mig_7series_0/ (mig_7series_0.xci, mig_7series_0/user_design/{rtl,constraints}).
set mhz [expr {[info exists ::env(CLK_MHZ)] ? $::env(CLK_MHZ) : 150}]
#              tCK   input clock (MHz)  CL CWL
array set cfg {120 {2083 240.038  7 6}
               133 {1875 266.666  7 6}
               150 {1667 299.940  9 7}
               167 {1500 333.333  9 7}
               175 {1429 349.895 11 8}
               190 {1313 380.807 11 8}
               200 {1250 400.000 11 8}}
if {![info exists cfg($mhz)]} { puts "ERROR: CLK_MHZ must be one of [lsort -integer [array names cfg]]"; exit 1 }
lassign $cfg($mhz) tck fin cl cwl
set part xc7k325tffg676-2
set_part $part
set ipdir tools/gen/ip_k7_$mhz
file mkdir $ipdir
if {[file exists $ipdir/mig_7series_0]} { file delete -force $ipdir/mig_7series_0 }
create_ip -name mig_7series -vendor xilinx.com -library ip -module_name mig_7series_0 -dir $ipdir

set fh [open ip/mig_k7/mig_a.prj r]; set prj [read $fh]; close $fh
proc field {prjv tag val} {
    upvar $prjv prj
    if {[regsub "<${tag}(\[^>\]*)>\[^<\]*</${tag}>" $prj "<${tag}\\1>${val}</${tag}>" prj] != 1} { puts "ERROR: no <${tag}> in the project file"; exit 1 }
}
field prj TimePeriod $tck
field prj InputClkFreq $fin
# the controller's own MMCM: twice the memory clock where its VCO takes that (1440 MHz at most), else the memory clock
set vco [expr {int(2000000.0 / $tck)}]
if {$vco > 1440} { set vco [expr {int(1000000.0 / $tck)}] }
field prj MMCM_VCO $vco
field prj mrCasLatency $cl
field prj mr2CasWriteLatency $cwl
set fh [open $ipdir/mig_7series_0/mig_a.prj w]; puts -nonewline $fh $prj; close $fh
puts "=== MIG for clk_sys $mhz MHz: tCK $tck ps, system clock $fin MHz, CL $cl, CWL $cwl ==="

set_property -dict [list CONFIG.XML_INPUT_FILE {mig_a.prj} CONFIG.RESET_BOARD_INTERFACE {Custom} \
    CONFIG.MIG_DONT_TOUCH_PARAM {Custom} CONFIG.BOARD_MIG_PARAM {Custom}] [get_ips mig_7series_0]
generate_target all [get_ips mig_7series_0]
if {[info exists ::env(SYNTH_IP)]} { synth_ip [get_ips mig_7series_0] }
puts "MIG_DIR [get_property IP_OUTPUT_DIR [get_ips mig_7series_0]]"
puts "GEN_MIG_DONE $mhz"
