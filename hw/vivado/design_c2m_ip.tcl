# Creates and validates the block design design_c2m_ip for the ZCU102.
# build.tcl runs this. To run it by hand, open a ZCU102 project that has the
# packaged IP (ip_repo) in its IP catalog, then: source design_c2m_ip.tcl

set bd_name    design_c2m_ip
set pl_clk_mhz 125
set board      xilinx.com:zcu102:part0:3.4
set ip_vlnv    xilinx.com:user:hippocampex_axis_wrapper:1.0
set ip_rev     2


# ---- Checks ----

if {[get_property BOARD_PART [current_project]] ne $board} {
    error "The project board must be $board"
}

# an old revision in the catalog would bring back the old RTL
set ip_def [get_ipdefs -quiet $ip_vlnv]
if {$ip_def eq "" || [get_property CORE_REVISION $ip_def] < $ip_rev} {
    error "$ip_vlnv revision $ip_rev not found, run package_ip.tcl and add ip_repo to the project"
}

create_bd_design $bd_name


# ---- Zynq PS ----

# start from the ZCU102 preset: DDR4, MIO, UART, SD, Ethernet, USB
set ps [create_bd_cell -type ip -vlnv xilinx.com:ip:zynq_ultra_ps_e:3.5 zynq_ultra_ps_e_0]
apply_bd_automation -rule xilinx.com:bd_rule:zynq_ultra_ps_e \
    -config {apply_board_preset 1} $ps

# where this system differs from the preset: no PCIe, two DisplayPort lanes, SD power pin
set_property -dict {
    CONFIG.PSU__PCIE__PERIPHERAL__ENABLE  0
    CONFIG.PSU__DP__LANE_SEL              {Dual Lower}
    CONFIG.PSU__SD1__GRP_POW__ENABLE      1
    CONFIG.PSU__SD1__GRP_POW__IO          {MIO 43}
    CONFIG.PSU__PMU__GPO2__POLARITY       low
    CONFIG.PSU_BANK_3_IO_STANDARD         LVCMOS33
} $ps

# PS to PL: one 32-bit control master, one DMA slave port, one interrupt input, one clock
set_property -dict [list \
    CONFIG.PSU__USE__M_AXI_GP0                   1  \
    CONFIG.PSU__MAXIGP0__DATA_WIDTH              32 \
    CONFIG.PSU__USE__M_AXI_GP1                   0  \
    CONFIG.PSU__USE__M_AXI_GP2                   0  \
    CONFIG.PSU__USE__S_AXI_GP2                   1  \
    CONFIG.PSU__USE__IRQ0                        1  \
    CONFIG.PSU__FPGA_PL0_ENABLE                  1  \
    CONFIG.PSU__CRL_APB__PL0_REF_CTRL__FREQMHZ   $pl_clk_mhz \
] $ps


# ---- PL cells ----

# reset synchronizer
create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset:5.0 proc_sys_reset_0

# DMA in simple mode, 32-bit, bursts of 16
create_bd_cell -type ip -vlnv xilinx.com:ip:axi_dma:7.1 axi_dma_0
set_property -dict {
    CONFIG.c_include_sg               0
    CONFIG.c_addr_width               32
    CONFIG.c_include_mm2s             1
    CONFIG.c_include_mm2s_dre         0
    CONFIG.c_m_axi_mm2s_data_width    32
    CONFIG.c_m_axis_mm2s_tdata_width  32
    CONFIG.c_mm2s_burst_size          16
    CONFIG.c_include_s2mm             1
    CONFIG.c_include_s2mm_dre         0
    CONFIG.c_m_axi_s2mm_data_width    32
    CONFIG.c_s_axis_s2mm_tdata_width  32
    CONFIG.c_s2mm_burst_size          16
} [get_bd_cells axi_dma_0]

# HippocamFLEX
create_bd_cell -type ip -vlnv $ip_vlnv hippocampex_axis_wr_0

# one output bit for the core's soft reset, released (1) at power-up
create_bd_cell -type ip -vlnv xilinx.com:ip:axi_gpio:2.0 axi_gpio_0
set_property -dict {
    CONFIG.C_GPIO_WIDTH    1
    CONFIG.C_ALL_OUTPUTS   1
    CONFIG.C_DOUT_DEFAULT  0x00000001
} [get_bd_cells axi_gpio_0]

# control path: PS to DMA and GPIO registers
create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect:1.0 smartconnect_0
set_property -dict {CONFIG.NUM_SI 1  CONFIG.NUM_MI 2} [get_bd_cells smartconnect_0]

# data path: both DMA channels to DDR
create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect:1.0 smartconnect_1
set_property -dict {CONFIG.NUM_SI 2  CONFIG.NUM_MI 1} [get_bd_cells smartconnect_1]

# interrupt bundle
create_bd_cell -type ip -vlnv xilinx.com:ip:xlconcat:2.1 xlconcat_0
set_property CONFIG.NUM_PORTS 3 [get_bd_cells xlconcat_0]


# ---- Clock and reset ----

connect_bd_net [get_bd_pins zynq_ultra_ps_e_0/pl_clk0] [get_bd_pins {
    zynq_ultra_ps_e_0/maxihpm0_fpd_aclk
    zynq_ultra_ps_e_0/saxihp0_fpd_aclk
    proc_sys_reset_0/slowest_sync_clk
    axi_dma_0/s_axi_lite_aclk
    axi_dma_0/m_axi_mm2s_aclk
    axi_dma_0/m_axi_s2mm_aclk
    hippocampex_axis_wr_0/axi_aclk
    axi_gpio_0/s_axi_aclk
    smartconnect_0/aclk
    smartconnect_1/aclk
}]

connect_bd_net [get_bd_pins zynq_ultra_ps_e_0/pl_resetn0] [get_bd_pins proc_sys_reset_0/ext_reset_in]

connect_bd_net [get_bd_pins proc_sys_reset_0/peripheral_aresetn] [get_bd_pins {
    axi_dma_0/axi_resetn
    hippocampex_axis_wr_0/axi_aresetn
    axi_gpio_0/s_axi_aresetn
    smartconnect_0/aresetn
    smartconnect_1/aresetn
}]

connect_bd_net [get_bd_pins axi_gpio_0/gpio_io_o] [get_bd_pins hippocampex_axis_wr_0/sw_rst_n]


# ---- Control: PS to DMA and GPIO ----

connect_bd_intf_net [get_bd_intf_pins zynq_ultra_ps_e_0/M_AXI_HPM0_FPD] [get_bd_intf_pins smartconnect_0/S00_AXI]
connect_bd_intf_net [get_bd_intf_pins smartconnect_0/M00_AXI] [get_bd_intf_pins axi_dma_0/S_AXI_LITE]
connect_bd_intf_net [get_bd_intf_pins smartconnect_0/M01_AXI] [get_bd_intf_pins axi_gpio_0/S_AXI]


# ---- Data: DDR to DMA to HippocamFLEX and back ----

connect_bd_intf_net [get_bd_intf_pins axi_dma_0/M_AXIS_MM2S] [get_bd_intf_pins hippocampex_axis_wr_0/s_axis]
connect_bd_intf_net [get_bd_intf_pins hippocampex_axis_wr_0/m_axis] [get_bd_intf_pins axi_dma_0/S_AXIS_S2MM]
connect_bd_intf_net [get_bd_intf_pins axi_dma_0/M_AXI_MM2S] [get_bd_intf_pins smartconnect_1/S00_AXI]
connect_bd_intf_net [get_bd_intf_pins axi_dma_0/M_AXI_S2MM] [get_bd_intf_pins smartconnect_1/S01_AXI]
connect_bd_intf_net [get_bd_intf_pins smartconnect_1/M00_AXI] [get_bd_intf_pins zynq_ultra_ps_e_0/S_AXI_HP0_FPD]


# ---- Interrupts, the order fixes the Linux IRQ numbers ----

connect_bd_net [get_bd_pins axi_dma_0/mm2s_introut] [get_bd_pins xlconcat_0/In0]
connect_bd_net [get_bd_pins axi_dma_0/s2mm_introut] [get_bd_pins xlconcat_0/In1]
connect_bd_net [get_bd_pins hippocampex_axis_wr_0/irq_result_ready] [get_bd_pins xlconcat_0/In2]
connect_bd_net [get_bd_pins xlconcat_0/dout] [get_bd_pins zynq_ultra_ps_e_0/pl_ps_irq0]


# ---- Addresses ----

# registers, seen from the PS
set ps_map [get_bd_addr_spaces zynq_ultra_ps_e_0/Data]
assign_bd_address -target_address_space $ps_map -offset 0xA0000000 -range 64K [get_bd_addr_segs axi_dma_0/S_AXI_LITE/Reg]
assign_bd_address -target_address_space $ps_map -offset 0xA0010000 -range 64K [get_bd_addr_segs axi_gpio_0/S_AXI/Reg]

# DDR, seen from both DMA channels; the on-chip memory is left out
foreach ch {Data_MM2S Data_S2MM} {
    set dma_map [get_bd_addr_spaces axi_dma_0/$ch]
    assign_bd_address -target_address_space $dma_map -offset 0x00000000 -range 2G \
        [get_bd_addr_segs zynq_ultra_ps_e_0/SAXIGP2/HP0_DDR_LOW]
    exclude_bd_addr_seg -target_address_space $dma_map \
        [get_bd_addr_segs zynq_ultra_ps_e_0/SAXIGP2/HP0_LPS_OCM]
}


regenerate_bd_layout
validate_bd_design
save_bd_design
