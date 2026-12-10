# Timing constraints for the scanfft revision (fft_rx_cdc.vhd, rx_hop.vhd)

# The FFT FIFOs' asynchronous clear comes from the RX clock domain. Each
# dcfifo resynchronizes aclr in both of its clock domains (READ/WRITE_ACLR_SYNCH),
# so the path into the first synchronizer stage of the other domain is
# asynchronous by design (as for the TX FIFOs in bladerf.sdc).
set_false_path -from [get_registers {*fft_rx_cdc:*|fifo_aclr}] \
               -to   [get_registers {*fft_rx_cdc:*|common_dcfifo:*|*aclr|dffe*}]

# rx_hop: dwell, start, settling time and window length are written while the
# hopper is stopped and only used in the RX clock domain after the
# synchronized run bit arrives there.
set_false_path -from [get_registers {*rx_hop:*|cfg_dwell[*] *rx_hop:*|cfg_start[*]}] \
               -to   [get_registers {*rx_hop:*|cnt[*] *rx_hop:*|eq[*]}]

# Per-entry dwell and settle (CTRL[9]): the sequencer sets nxt_dwell /
# nxt_settle at the end of an entry's load, microseconds before the hop that
# uses them, and changes them again only after it; cfg_pe is static while
# running.
set_false_path -from [get_registers {*rx_hop:*|nxt_dwell[*] *rx_hop:*|nxt_settle[*] *rx_hop:*|cfg_pe}] \
               -to   [get_registers {*rx_hop:*|cnt[*] *rx_hop:*|scnt[*] *rx_hop:*|scnt_zero *rx_hop:*|arm *rx_hop:*|gopen}]
set_false_path -from [get_registers {*rx_hop:*|cfg_settle[*] *rx_hop:*|cfg_winlen[*]}] \
               -to   [get_registers {*rx_hop:*|scnt[*] *rx_hop:*|scnt_zero *rx_hop:*|arm *rx_hop:*|gopen *rx_hop:*|gleft[*] *rx_hop:*|g *rx_hop:*|glast}]

# The run tag (RX clock) changes only when a run starts; CTRL readback is
# quasi-static (the host reads it after starting the run).
set_false_path -from [get_registers {*rx_hop:*|tag[*]}] -to [get_registers {*rx_hop:*|ctl3[*]}]
