## design_c2m_ip.xdc: top-level constraints for design_c2m_ip_wrapper
## Board: ZCU102, xczu9eg-ffvb1156-2-e
##
## Clock: clk_pl_0, 100 MHz. The Zynq PS IP creates it, so there is no create_clock here.
## Pins:  none. Every signal stays between the PS and the PL.
## IP:    the HippocamFLEX hierarchy and fanout constraints are packaged inside the IP
##        by package_ip.tcl.
##
## The DMA and the IP share clk_pl_0. Do not add clock groups or false paths between them.

## Compressed bitstream: smaller file, faster load
set_property BITSTREAM.GENERAL.COMPRESS TRUE [current_design]
