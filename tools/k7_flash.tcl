# k7_flash.tcl — the Kintex-7 board's configuration flash over JTAG: read it back into a file, or write an image the
# board then boots at power-on.
#   vivado -mode batch -nojournal -nolog -source tools/k7_flash.tcl -tclargs <cable serial> backup  <file.bin> [cfgmem part]
#   vivado -mode batch -nojournal -nolog -source tools/k7_flash.tcl -tclargs <cable serial> program <image.mcs> [cfgmem part]
# The image comes from tools/write_bit_spi.tcl with size 32: SPI x4 for the board's 256 Mbit flash. The cable is chosen
# by its serial number, and the device on it must be an xc7k325t. Vivado loads its SPI bridge into the FPGA first, so
# the running design is gone in both modes.
#   backup : the whole flash is read into <file.bin>; ends with BACKUP_DONE. The FPGA is left with the bridge.
#   program: erase, program and verify; FLASH_DONE; then the FPGA is configured from the flash as at power-on and
#            BOOTED <device> (DONE <0|1>) is printed.
# Vivado prints the flash's identification ("Mfg ID : .. Memory Type : .. Memory Capacity : ..") in both modes and
# refuses a part that does not match it before anything is read or erased. The board's chip answers c2 / 20 / 19
# (Macronix, 256 Mbit), which Vivado knows as mx25l25673g: the default part.
if {[llength $argv] < 3} { puts "usage: -tclargs <cable serial> backup|program <file> \[cfgmem part\]"; exit 1 }
set serial [lindex $argv 0]
set mode   [lindex $argv 1]
set file   [lindex $argv 2]
set part   [expr {[llength $argv] > 3 ? [lindex $argv 3] : "mx25l25673g-spi-x1_x2_x4"}]
if {$mode ne "backup" && $mode ne "program"} { puts "ERROR: mode $mode is neither backup nor program"; exit 1 }
if {$mode eq "program" && ![file exists $file]} { puts "ERROR: no image $file"; exit 1 }
if {$mode eq "backup" && [file exists $file]} { puts "ERROR: $file exists already"; exit 1 }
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
refresh_hw_device -update_hw_probes false $dev
set parts [get_cfgmem_parts $part]
if {[llength $parts] == 0} {
    puts "ERROR: unknown cfgmem part $part; 256 Mbit candidates: [get_cfgmem_parts *256*spi-x1_x2_x4]"
    close_hw_target
    exit 1
}
set cfg [create_hw_cfgmem -hw_device $dev [lindex $parts 0]]
puts "FLASH: loading the SPI bridge into $dev on $tgt"
create_hw_bitstream -hw_device $dev [get_property PROGRAM.HW_CFGMEM_BITFILE $dev]
program_hw_devices $dev
refresh_hw_device $dev
if {$mode eq "backup"} {
    puts "FLASH: reading the whole flash ($part) into $file"
    readback_hw_cfgmem -force -all -file $file -format BIN $cfg
    puts "BACKUP_DONE $file ([file size $file] bytes)"
} else {
    set_property PROGRAM.ADDRESS_RANGE {use_file} $cfg
    set_property PROGRAM.FILES [list $file] $cfg
    set_property PROGRAM.PRM_FILE {} $cfg
    set_property PROGRAM.UNUSED_PIN_TERMINATION {pull-none} $cfg
    set_property PROGRAM.BLANK_CHECK 0 $cfg
    set_property PROGRAM.ERASE 1 $cfg
    set_property PROGRAM.CFG_PROGRAM 1 $cfg
    set_property PROGRAM.VERIFY 1 $cfg
    set_property PROGRAM.CHECKSUM 0 $cfg
    puts "FLASH: erase + program + verify of $file ($part)"
    program_hw_cfgmem -hw_cfgmem $cfg
    puts "FLASH_DONE $file on $tgt ($part)"
    boot_hw_device $dev
    refresh_hw_device $dev
    puts "BOOTED $dev (DONE [get_property REGISTER.CONFIG_STATUS.BIT14_DONE_PIN $dev])"
}
close_hw_target
disconnect_hw_server
close_hw_manager
