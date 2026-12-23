# Builds the Vivado project for design_c2m_ip on the ZCU102.
# Create and validate:  vivado -mode batch -nojournal -nolog -source build.tcl
# Up to .bit and .xsa:  vivado -mode batch -nojournal -nolog -source build.tcl -tclargs -full
# Options: -work <dir>  project folder, default <home>/c2m_build
#          -save_bd     copy the generated .bd next to this script
#          -jobs <n>    parallel jobs, default 4

set here [file dirname [file normalize [info script]]]
set part  xczu9eg-ffvb1156-2-e
set board xilinx.com:zcu102:part0:3.4

# options
set home    [expr {[info exists env(USERPROFILE)] ? $env(USERPROFILE) : $env(HOME)}]
set work    [file join [file normalize $home] c2m_build]
set full    0
set save_bd 0
set jobs    4
for {set i 0} {$i < [llength $argv]} {incr i} {
    switch -- [lindex $argv $i] {
        -full    { set full 1 }
        -save_bd { set save_bd 1 }
        -work    { set work [file normalize [lindex $argv [incr i]]] }
        -jobs    { set jobs [lindex $argv [incr i]] }
        default  { error "Unknown option [lindex $argv $i]" }
    }
}

if {![file exists [file join $here ip_repo hippocampex_axis_wrapper_1_0 component.xml]]} {
    error "IP not found, run package_ip.tcl first"
}
if {[get_board_parts -quiet $board] eq ""} {
    error "Board files for $board not found, install them from the Vivado Store"
}


# project
create_project -force c2m [file join $work c2m] -part $part
set_property board_part $board [current_project]
set_property target_language Verilog [current_project]
set_property ip_repo_paths [file join $here ip_repo] [current_project]
update_ip_catalog

# block design
source [file join $here design_c2m_ip.tcl]
set bd [get_files $bd_name.bd]
if {$save_bd} { file copy -force $bd $here }

# output products, HDL wrapper and constraints
generate_target all $bd
add_files -norecurse [make_wrapper -files $bd -top]
add_files -fileset constrs_1 -norecurse [file join $here design_c2m_ip.xdc]
set_property top ${bd_name}_wrapper [current_fileset]
update_compile_order -fileset sources_1
puts "BD_READY [file join $work c2m c2m.xpr]"

if {!$full} { return }


# synthesis, implementation, bitstream
launch_runs impl_1 -to_step write_bitstream -jobs $jobs
wait_on_run impl_1
if {[get_property PROGRESS [get_runs impl_1]] ne "100%"} {
    error "Build failed, see the run logs in [file join $work c2m c2m.runs]"
}

# reports, bitstream and hardware platform go to <work>/out
set out [file join $work out]
file mkdir $out
open_run impl_1
report_timing_summary -file [file join $out timing.rpt]
report_utilization    -file [file join $out utilization.rpt]
file copy -force [file join [get_property DIRECTORY [get_runs impl_1]] ${bd_name}_wrapper.bit] $out
write_hw_platform -fixed -include_bit -force -file [file join $out ${bd_name}_wrapper.xsa]

set wns [get_property STATS.WNS [get_runs impl_1]]
set whs [get_property STATS.WHS [get_runs impl_1]]
puts "BUILD_DONE $out  WNS=$wns ns  WHS=$whs ns"
if {$wns < 0 || $whs < 0} { error "Timing is not met, see timing.rpt" }
