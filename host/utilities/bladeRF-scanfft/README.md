# bladeRF-scanfft

Live wideband spectrum for the bladeRF 2.0 micro `scanfft` FPGA revision
(xA9): the FPGA hops the RX LO and computes the FFT; the host only sorts the
finished spectra into the sweep. See `hdl/fpga/ip/nuand/synthesis/rx_hop/README.md`.

    python3 viewer/bladerf_scanfft_view.py [--fpga scanfftxA9.rbf] [--range 2e9:6e9:50e6]
                                           [--dwell 50] [--settle 30] [--nfft 1024] [--gain 40] [--start]

Needs Python 3 with numpy, PyQt6 (or PyQt5) and pyqtgraph, and libbladeRF.
It reuses the hop table code of `../bladeRF-scan/viewer/bladerf_scan_view.py`
(the host-FFT viewer for the `scan` revision).

`viewer/test_scanfft_proc.py` tests the frame sorting offline.
