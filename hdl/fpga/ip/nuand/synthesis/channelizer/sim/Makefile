# GHDL simulation of the polyphase channelizer against the bit-exact model
#   make model : model self-test (vs float PFB, tone placement, continuity)
#   make check : chan_rx_cdc (rx 245.76 MHz / core 124.8 MHz, dcfifo model,
#                registers over wishbone), every frame compared bit for bit
#   make check CASES="m3_all_pair_test m6_all_sat" : selected cases
F = ../../fft
C = ..
SRC = ../../fifo_readwrite_p.vhd ../../synchronizer.vhd common_dcfifo_model.vhd \
      $(F)/fft_pkg.vhd $(F)/fft_delay.vhd $(F)/fft_r2sdf_stage.vhd \
      $(C)/chan_pkg.vhd $(C)/chan_fold.vhd $(C)/chan_bfly.vhd $(C)/chan_out.vhd \
      $(C)/chan_core.vhd $(C)/chan_regs.vhd $(C)/chan_rx_cdc.vhd tb_chan_cdc.vhd

model:
	python3 pfb_model.py

build:
	ghdl -a --std=08 -frelaxed $(SRC)
	echo "0 0 0 0" > stim.txt
	ghdl -e --std=08 -frelaxed tb_chan_cdc

check: build
	python3 run.py $(CASES)

clean:
	rm -f *.cf *.o tb_chan_cdc cfg_*.txt stim_*.txt out_*.txt regs_*.txt stim.txt out.txt
