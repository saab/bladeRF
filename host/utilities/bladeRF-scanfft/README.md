# bladeRF-scanfft

Live wideband spectrum for the bladeRF 2.0 micro `scanfft` FPGA revision
(xA9): the FPGA hops the RX LO and computes the FFT; the host only sorts the
finished spectra into the sweep. See `hdl/fpga/ip/nuand/synthesis/rx_hop/README.md`.

    python3 viewer/bladerf_scanfft_view.py [--fpga scanfftxA9.rbf] [--range 2e9:6e9:50e6]
                                           [--settle 12] [--nfft 1024] [--gain 40] [--preset N]
                                           [--start] [--fixed-dwell --dwell 50]

Needs Python 3 with numpy, scipy, PyQt6 (or PyQt5) and pyqtgraph, and
libbladeRF. The hopper's host side and the functions common to all custom
revision viewers are in `../viewer-common` (see its README).

`viewer/test_scanfft_proc.py` tests the frame sorting offline.
