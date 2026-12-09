# Timing constraints for the scan revision (see rx_hop.vhd)

# Dwell and start time are written while the hopper is stopped and only used
# in the RX clock domain after the synchronized run bit arrives there.
set_false_path -from [get_registers {*rx_hop:*|cfg_dwell[*] *rx_hop:*|cfg_start[*]}] \
               -to   [get_registers {*rx_hop:*|cnt[*] *rx_hop:*|eq[*]}]
