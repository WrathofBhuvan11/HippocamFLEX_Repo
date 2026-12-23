# Packages ../rtl as the IP xilinx.com:user:hippocampex_axis_wrapper:1.0, revision 2.
# Run: vivado -mode batch -nojournal -nolog -source package_ip.tcl

set here   [file dirname [file normalize [info script]]]
set rtl    [file normalize [file join $here .. rtl]]
set top    hippocampex_axis_wrapper
set part   xczu9eg-ffvb1156-2-e
set ip_dir [file join $here ip_repo ${top}_1_0]

# throwaway project goes to the temp folder, not the repo
set tmp [expr {[info exists env(TEMP)] ? $env(TEMP) : "/tmp"}]
set tmp [file join [file normalize $tmp] c2m_pkg]


# copy the RTL into the IP
file delete -force $ip_dir $tmp
file mkdir [file join $ip_dir src]
foreach f [lsort [glob [file join $rtl *.sv]]] {
    file copy $f [file join $ip_dir src]
}

# IP constraints, synthesis only: readable hierarchy and one fanout limit
set f [open [file join $ip_dir src $top.xdc] w]
fconfigure $f -translation lf
puts $f {## Keep the stage names in timing reports
set_property KEEP_HIERARCHY TRUE [get_cells u_hippocampex_core]
set_property KEEP_HIERARCHY TRUE [get_cells u_hippocampex_core/u_dg_ec_stage]
set_property KEEP_HIERARCHY TRUE [get_cells u_hippocampex_core/u_ca3_stage]
set_property KEEP_HIERARCHY TRUE [get_cells u_hippocampex_core/u_ca1_stage]
set_property KEEP_HIERARCHY TRUE [get_cells u_hippocampex_core/u_ca3_stage/u_crossbar]
set_property KEEP_HIERARCHY TRUE [get_cells u_hippocampex_core/u_ca3_stage/u_mcam_predictor]

## Each active-event bit feeds a whole crossbar row
set_property MAX_FANOUT 64 [get_cells {u_hippocampex_core/u_ca3_stage/u_crossbar/active_events_reg[*]}]}
close $f

# clock for the IP's own out-of-context synthesis; ignored once it sits in the block design
set f [open [file join $ip_dir src ${top}_ooc.xdc] w]
fconfigure $f -translation lf
puts $f {## Out-of-context synthesis only, 100 MHz
create_clock -name axi_aclk -period 10.000 [get_ports axi_aclk]}
close $f


# package
create_project -force pkg $tmp -part $part
add_files [glob [file join $ip_dir src *.sv]]
add_files -fileset constrs_1 [glob [file join $ip_dir src *.xdc]]
set_property USED_IN {synthesis} [get_files $top.xdc]
set_property USED_IN {synthesis out_of_context} [get_files ${top}_ooc.xdc]
set_property top $top [current_fileset]
update_compile_order -fileset sources_1

ipx::package_project -root_dir $ip_dir -vendor xilinx.com -library user -taxonomy /UserIP
set core [ipx::current_core]
set_property name                $top       $core
set_property version             1.0        $core
set_property core_revision       2          $core
set_property display_name        ${top}_v1_0 $core
set_property description         "HippocamFLEX core with AXI4-Stream command and response ports" $core
set_property supported_families  {zynquplus Production} $core


# add a bus parameter, or update it if Vivado already inferred it
proc bus_param {bus name value} {
    set b [ipx::get_bus_interfaces $bus -of_objects [ipx::current_core]]
    set p [ipx::get_bus_parameters -quiet $name -of_objects $b]
    if {$p eq ""} { set p [ipx::add_bus_parameter $name $b] }
    set_property value $value $p
}

# resets, both active low
foreach r {axi_aresetn sw_rst_n} {
    if {[ipx::get_bus_interfaces -quiet $r -of_objects $core] eq ""} {
        ipx::infer_bus_interface $r xilinx.com:signal:reset_rtl:1.0 $core
    }
    bus_param $r POLARITY ACTIVE_LOW
}

# clock, with both streams on it
if {[ipx::get_bus_interfaces -quiet axi_aclk -of_objects $core] eq ""} {
    ipx::infer_bus_interface axi_aclk xilinx.com:signal:clock_rtl:1.0 $core
}
bus_param axi_aclk ASSOCIATED_BUSIF s_axis:m_axis
bus_param axi_aclk ASSOCIATED_RESET axi_aresetn

# derived parameters follow the ones they are computed from and cannot be edited
foreach {name expr} {
    AXIS_KEEP_WIDTH {expr {$AXIS_DATA_WIDTH / 8}}
    CTX_ADDR_W      {expr {int(ceil(log($NUM_CONTEXTS) / log(2)))}}
    EVT_ADDR_W      {expr {int(ceil(log($NUM_EVENTS) / log(2)))}}
    HV_BEATS        {expr {$HV_WIDTH / $AXIS_DATA_WIDTH}}
    RESP_BEATS      {expr {1 + $NUM_EVENTS/4 + $NUM_EVENTS/32 + $NUM_EVENTS/4}}
} {
    set p [ipx::get_user_parameters $name -of_objects $core]
    set_property enablement_value    false $p
    set_property value_tcl_expr      $expr $p
}

# interrupt, a one-clock pulse per recall result
ipx::infer_bus_interface irq_result_ready xilinx.com:signal:interrupt_rtl:1.0 $core
bus_param irq_result_ready SENSITIVITY EDGE_RISING


# write component.xml and xgui, then check
ipx::create_xgui_files $core
ipx::update_checksums $core
if {![ipx::check_integrity $core]} { error "IP integrity check failed" }
ipx::save_core $core
close_project
file delete -force $tmp
puts "IP_PACKAGED $ip_dir"
