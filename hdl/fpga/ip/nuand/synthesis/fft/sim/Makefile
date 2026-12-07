# GHDL simulation of the on-FPGA FFT against numpy
#   make check      : fft_rx (single clock)
#   make check-cdc  : fft_rx_cdc, rx clock 245.76 MHz (OVERSAMPLE) / core 124.8 MHz,
#                     with a behavioural model of common_dcfifo
#   make check-bpf  : fft_bpf bit-exact against bpf_model.py, fft_bpf_regs map
H = ..
CORE = ../../fifo_readwrite_p.vhd $(H)/fft_pkg.vhd $(H)/fft_delay.vhd $(H)/fft_input.vhd \
       $(H)/fft_r2sdf_stage.vhd $(H)/fft_reorder_bfp.vhd $(H)/fft_bpf.vhd $(H)/fft_rx.vhd
check:
	ghdl -a --std=08 $(CORE) tb_fft_rx.vhd
	echo "0 0 0 0" > stim.txt
	ghdl -e --std=08 tb_fft_rx
	python3 run.py
check-cdc:
	ghdl -a --std=08 -frelaxed ../../synchronizer.vhd common_dcfifo_model.vhd $(CORE) \
	    $(H)/fft_rx_cdc.vhd $(H)/fft_bpf_regs.vhd tb_fft_cdc.vhd
	echo "0 0 0 0" > stim.txt
	ghdl -e --std=08 -frelaxed tb_fft_cdc
	FFT_TB=tb_fft_cdc python3 run.py
check-bpf:
	ghdl -a --std=08 $(H)/fft_pkg.vhd $(H)/fft_bpf.vhd tb_fft_bpf.vhd
	ghdl -e --std=08 tb_fft_bpf
	python3 run_bpf.py
	ghdl -a --std=08 $(H)/fft_bpf_regs.vhd tb_fft_bpf_regs.vhd
	ghdl -e --std=08 tb_fft_bpf_regs
	ghdl -r --std=08 tb_fft_bpf_regs --ieee-asserts=disable
clean:
	rm -f *.cf *.o tb_fft_rx tb_fft_cdc tb_fft_bpf tb_fft_bpf_regs stim*.txt out*.txt coefs*.txt
