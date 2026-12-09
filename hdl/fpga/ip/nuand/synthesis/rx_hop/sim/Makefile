# GHDL tests of rx_hop
#   make check          : against an AD9361 SPI / fast lock model (normal and
#                         preload mode, FFT gate, watchdog)
#   make check-scanfft  : rx_hop gating fft_rx_cdc as in the scanfft revision
#                         (frame alignment with the hops, run tag)
F = ../../fft
FFT = ../../fifo_readwrite_p.vhd $(F)/fft_pkg.vhd $(F)/fft_delay.vhd $(F)/fft_input.vhd \
      $(F)/fft_r2sdf_stage.vhd $(F)/fft_reorder_bfp.vhd $(F)/fft_bpf.vhd $(F)/fft_rx.vhd \
      $(F)/sim/common_dcfifo_model.vhd $(F)/fft_rx_cdc.vhd
check:
	ghdl -a --std=08 -frelaxed ../../synchronizer.vhd ../rx_hop.vhd tb_rx_hop.vhd
	ghdl -e --std=08 -frelaxed tb_rx_hop
	ghdl -r --std=08 -frelaxed tb_rx_hop --ieee-asserts=disable --stop-time=6ms
check-scanfft:
	ghdl -a --std=08 -frelaxed ../../synchronizer.vhd $(FFT) ../rx_hop.vhd tb_scanfft.vhd
	ghdl -e --std=08 -frelaxed tb_scanfft
	ghdl -r --std=08 -frelaxed tb_scanfft --ieee-asserts=disable --stop-time=5ms
	python3 check_scanfft.py out_scanfft.txt
clean:
	rm -f *.cf *.o tb_rx_hop tb_scanfft out_scanfft.txt
