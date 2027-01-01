# Board B floorplan: a Pblock per part of the fragment core, the texture unit and the command processor, and the
# texture unit's A stage inside its burst part (one per back half).
#
# Why: the device is nearly full and the placer works on the flat netlist, so a part that is a module is not placed as
# one: without regions the fragment core's lane modules spread over the die and overlap, and the texture unit is
# pulled apart. Each part gets a
# region that holds what it needs (slices, block RAMs, DSPs) with room to spare; the regions follow the device's clock
# regions and its block-RAM / DSP columns and keep each part next to the parts it talks to:
#   the fragment core in the bottom two rows of clock regions: its lane modules in the four corners (each region has
#   >= 20 RAMB36 and 40 DSP48 for a lane module's 14 RAMB36 + 1 RAMB18 + 8 DSP48), its frame in the middle between
#   them; the lane modules' units unconstrained (they sit next to their lane module);
#   the texture unit's parts in the clock region above (X1Y2) and its edges;
#   the command processor in the row above that (X1Y3).
# Regions may overlap (a cell is held in its own region; other logic may be placed inside it). Rectangles are given on
# the device's tile grid (GRID_POINT_X / _Y: x 10..254 left to right, y 1..259 top to bottom) and turned into site
# ranges of every kind (SLICE, RAMB36, RAMB18, DSP48) inside them.
#
# The A stage (the burst buffer's one-cycle decision loop: the head's match matrix -> a_one / a_fast -> a_push ->
# the next-head mux, and the free-entry search into al_e; its timing is set by the route): a region around its
# registers and their combinational fan-in cone, nested in the burst part's.
#
# Sourced by tools/build_board.tcl for board B after opt_design, before place_design (cell names are final then).
# B_PBLOCK=0 turns all of it off; B_PARTS=0 keeps only the A stages' regions; B_PBLOCK_RECT overrides the A stage's
# rectangle of back half 0 (e.g. "SLICE_X100Y108:SLICE_X131Y135"), B_PBLOCK_RECT1 that of back half 1.

# the site ranges inside a tile-grid rectangle
proc b_rect {x0 x1 y0 y1} {
    set ts [get_tiles -filter "GRID_POINT_X >= $x0 && GRID_POINT_X <= $x1 && GRID_POINT_Y >= $y0 && GRID_POINT_Y <= $y1"]
    set r {}
    foreach kind {SLICE RAMB36 RAMB18 DSP48} {
        set ss [get_sites -quiet -of_objects $ts -filter "NAME =~ ${kind}_X*"]
        if {[llength $ss] == 0} { continue }
        set xs {}; set ys {}
        foreach s $ss { regexp {_X(\d+)Y(\d+)} $s -> x y; lappend xs $x; lappend ys $y }
        set xs [lsort -integer $xs]; set ys [lsort -integer $ys]
        lappend r "${kind}_X[lindex $xs 0]Y[lindex $ys 0]:${kind}_X[lindex $xs end]Y[lindex $ys end]"
    }
    return $r
}

# a region: a Pblock of one or more tile-grid rectangles holding the given cells
proc b_region {name rects cells} {
    if {[llength $cells] == 0} { puts "ERROR: B floorplan: no cells for $name (renamed?)"; exit 1 }
    if {[llength [get_pblocks -quiet $name]]} { delete_pblocks $name }
    create_pblock $name
    foreach rc $rects { resize_pblock $name -add [b_rect {*}$rc] }
    add_cells_to_pblock $name $cells
    set nsl [llength [get_sites -quiet -of_objects [get_pblocks $name] -filter {NAME =~ SLICE_X*}]]
    puts [format "=== B floorplan: %-16s %s: %d slices for %d cells" $name $rects $nsl [llength [get_cells -quiet -of_objects [get_pblocks $name]]]]
}

# the A stage of the burst part T (a back half's tmu_burst): its registers and their combinational fan-in cone
proc b_astage_cells {T} {
    # the stage's state: the head job, the tag CAM, the reference counts / pending bits, the allocation, the FIFO counts
    set pat {hb_q heq_q hinc_q bt_tag bt_v bd_v bt_ref bz bt_ap ap_m bwt_v bwt_e bwt_tag al_e alc_v pend jf_full jf_r
             lq_room lq_n ta_n ta_h ta_eq ta_inc}
    set regs {}
    foreach p $pat { foreach c [get_cells -quiet $T/${p}_reg*] { lappend regs $c } }
    set regs [get_cells -quiet $regs]
    # their combinational fan-in cone (all_fanin stops at the startpoints: registers, RAM outputs, ports), only the
    # burst part's own logic (the part's name compared as plain text: it holds a generate block's index)
    set dpins [get_pins -quiet -of_objects $regs -filter {DIRECTION == IN && !IS_CLOCK}]
    set cone [get_cells -quiet [all_fanin -quiet -flat -only_cells $dpins]]
    set own {}
    foreach c [filter -quiet $cone "PRIMITIVE_GROUP == LUT || PRIMITIVE_GROUP == CARRY || PRIMITIVE_GROUP == MUXFX"] {
        if {[string first "$T/" [get_property NAME $c]] == 0} { lappend own $c }
    }
    return [list $regs [get_cells -quiet $own]]
}

proc b_floorplan {} {
    if {[info exists ::env(B_PBLOCK)] && $::env(B_PBLOCK) eq "0"} { puts "=== B floorplan: off (B_PBLOCK=0)"; return }
    set parts [expr {!([info exists ::env(B_PARTS)] && $::env(B_PARTS) eq "0")}]
    set R u_core/u_render
    if {$parts} {
        # ---- the fragment core: the lane modules in the corners of the bottom two rows, the frame between them
        set lq_rect {{{188 254 209 259}} {{201 254 157 207}} {{10 72 209 259}} {{10 72 157 207}}}
        # (instance names are matched literally: LQ[0].u_ln is the generate block's instance)
        for {set q 0} {$q < 4} {incr q} {
            b_region pb_fs_lq$q [lindex $lq_rect $q] [get_cells -quiet "$R/u_fs/LQ\[$q\].u_ln"]
        }
        # the frame: the core's own cells — every cell not inside a lane module or a unit (cells synthesis made at the
        # core's level next to a part, named after it, belong to the frame)
        set fr {}
        foreach c [get_cells -quiet -hierarchical -filter "IS_PRIMITIVE && NAME =~ $R/u_fs/*"] {
            if {![regexp {/u_fs/(LQ\[\d+\]\.u_ln|USF\[\d+\]\.u_sfu|SCU\.USC\[\d+\]\.u_sc|UCV\[\d+\]\.u_cvt|INU\.UIN\[\d+\]\.u_int)/} $c]} { lappend fr $c }
        }
        b_region pb_fs_frame {{73 200 150 207}} [get_cells -quiet $fr]
        # ---- the texture unit: its parts in X1Y2 and its edges (the burst part a little to the left, towards the core).
        # The parts of a back half (BH[k].u_bh) share the rectangles of their kind; a region per part and back half
        # (pb_tmu_burst = back half 0's, pb_tmu_burst1 = back half 1's).
        b_region pb_tmu_front  {{175 254 100 165}} [get_cells -quiet $R/u_tmu/U_FRONT]
        b_region pb_tmu_lod    {{175 254 100 165}} [get_cells -quiet $R/u_tmu/U_LOD]
        b_region pb_tmu_cache  {{120 230 100 165}} [get_cells -quiet $R/u_tmu/U_CACHE]
        for {set k 0} {[llength [get_cells -quiet "$R/u_tmu/BH\[$k\].u_bh"]]} {incr k} {
            set B "$R/u_tmu/BH\[$k\].u_bh"
            set s [expr {$k ? $k : ""}]
            b_region pb_tmu_jobs$s   {{175 254 100 165}} [get_cells -quiet $B/U_JOBS]
            b_region pb_tmu_taps$s   {{141 254 100 165}} [get_cells -quiet $B/U_TAPS]
            b_region pb_tmu_burst$s  {{120 230 100 165}} [get_cells -quiet $B/U_BURST]
            b_region pb_tmu_filter$s {{120 230 120 165}} [get_cells -quiet $B/U_FILT]
        }
        if {$k == 0} { puts "ERROR: B floorplan: the texture unit has no back half (renamed?)"; exit 1 }
        # ---- the command processor: all its parts in one region of X1Y3
        b_region pb_cp {{87 227 34 85}} [get_cells -quiet u_core/u_cp]
    }
    # ---- the A stage of each back half (pb_tmu_a = back half 0's, pb_tmu_a1 = back half 1's), nested in its burst
    # part's region when the parts have regions (the burst part's region then takes the rectangle in as well).
    # The defaults: back half 0's where the placer puts most of the stage's cells by itself (around
    # SLICE_X104Y116:X135Y139); back half 1's the same columns above it. A stage is ≈ 790 flops, 1 040 LUT and
    # 34 CARRY4 = 300–450 slices of a rectangle's 832
    set rects [list SLICE_X104Y114:SLICE_X135Y139 SLICE_X104Y140:SLICE_X135Y165]
    if {[info exists ::env(B_PBLOCK_RECT)]}  { lset rects 0 $::env(B_PBLOCK_RECT) }
    if {[info exists ::env(B_PBLOCK_RECT1)]} { lset rects 1 $::env(B_PBLOCK_RECT1) }
    for {set k 0} {[llength [get_cells -quiet "$R/u_tmu/BH\[$k\].u_bh"]]} {incr k} {
        if {$k >= [llength $rects]} { puts "ERROR: B floorplan: no A stage rectangle for back half $k"; exit 1 }
        set s [expr {$k ? $k : ""}]
        set rect [lindex $rects $k]
        lassign [b_astage_cells "$R/u_tmu/BH\[$k\].u_bh/U_BURST"] regs cone
        set nlut [llength [filter -quiet $cone {PRIMITIVE_GROUP == LUT}]]
        set ncy  [llength [filter -quiet $cone {PRIMITIVE_GROUP == CARRY}]]
        set nff  [llength $regs]
        set nsl  [llength [get_sites -quiet -range $rect]]
        puts [format "=== B floorplan: pb_tmu_a%s %s (%d slices) <- %d flops + %d LUT + %d CARRY4 of the A stage of the texture unit's back half %d" $s $rect $nsl $nff $nlut $ncy $k]
        if {$nff < 500 || $nlut < 300} { puts "ERROR: B floorplan: the A stage's cells were not found (renamed?)"; exit 1 }
        if {[llength [get_pblocks -quiet pb_tmu_a$s]]} { delete_pblocks pb_tmu_a$s }
        create_pblock pb_tmu_a$s
        resize_pblock pb_tmu_a$s -add $rect
        if {$parts} {
            resize_pblock pb_tmu_burst$s -add $rect
            set_property PARENT pb_tmu_burst$s [get_pblocks pb_tmu_a$s]
        }
        add_cells_to_pblock pb_tmu_a$s [get_cells [concat $regs $cone]]
    }
    if {$k == 0} { puts "ERROR: B floorplan: the texture unit has no back half (renamed?)"; exit 1 }
}
