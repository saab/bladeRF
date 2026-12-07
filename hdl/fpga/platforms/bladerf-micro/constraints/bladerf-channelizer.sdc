# Timing constraints for the channelizer revision (see chan_rx_cdc.vhd)

# The channelizer FIFOs' asynchronous clear comes from the RX clock domain. Each
# dcfifo resynchronizes aclr in both of its clock domains (READ/WRITE_ACLR_SYNCH),
# so the path into the first synchronizer stage of the other domain is
# asynchronous by design (as for the TX FIFOs in bladerf.sdc).
set_false_path -from [get_registers {*chan_rx_cdc:*|fifo_aclr}] \
               -to   [get_registers {*chan_rx_cdc:*|common_dcfifo:*|*aclr|dffe*}]

# The Nios wishbone_master bridge is clocked by chan_clock on its wishbone side
# (chan_regs). Its dcfifos and FSM are cleared by the Nios reset without a
# synchronizer. That reset releases only at boot, while both FIFOs are empty
# and idle (no pointer or FSM state can change as it releases), so its
# recovery/removal into chan_clock is not a real path.
# Only its chan_clock side is cut; the bridge's Nios-side flops keep their
# (synchronized) recovery checks. chan_regs uses its own synchronized reset.
set_false_path -from [get_registers {*|altera_reset_controller:rst_controller|r_sync_rst}] \
               -to   [get_clocks {U_chan_pll|altera_pll_i|general[0].gpll~PLL_OUTPUT_COUNTER|divclk}]
