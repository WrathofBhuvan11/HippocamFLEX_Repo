## Top-level constraints for design_c2m_ip_wrapper on the ZCU102.
## No ports leave the PL, so there are no pins to place.
## The Zynq PS IP creates the only clock, clk_pl_0.

## Smaller bitstream
set_property BITSTREAM.GENERAL.COMPRESS TRUE [current_design]
