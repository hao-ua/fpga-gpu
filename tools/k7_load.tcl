# k7_load.tcl — load a bitstream into the Kintex-7 board's FPGA over JTAG. The load is volatile: the configuration
# flash is not written, and the board's power-on / reset button brings its stored design back.
#   vivado -mode batch -nojournal -nolog -source tools/k7_load.tcl -tclargs <cable serial> <bit file>
# The cable is chosen by its serial number, and the device on it must be an xc7k325t: nothing else is ever loaded.
# Prints "LOADED <device> (DONE 1) ..." on success.
if {[llength $argv] != 2} { puts "usage: -tclargs <cable serial> <bit file>"; exit 1 }
set serial [lindex $argv 0]
set bit    [lindex $argv 1]
if {![file exists $bit]} { puts "ERROR: no bitstream $bit"; exit 1 }
open_hw_manager
connect_hw_server -quiet
set tgt [get_hw_targets *$serial]
if {[llength $tgt] != 1} { puts "ERROR: no JTAG cable with serial $serial among: [get_hw_targets]"; exit 1 }
current_hw_target $tgt
open_hw_target
set dev [lindex [get_hw_devices] 0]
if {![string match xc7k325t* $dev]} {
    puts "ERROR: the device on cable $serial is $dev, not an xc7k325t"
    close_hw_target
    exit 1
}
current_hw_device $dev
set_property PROGRAM.FILE $bit $dev
program_hw_devices $dev
refresh_hw_device $dev
puts "LOADED $dev (DONE [get_property REGISTER.CONFIG_STATUS.BIT14_DONE_PIN $dev]) on $tgt with $bit"
close_hw_target
disconnect_hw_server
close_hw_manager
