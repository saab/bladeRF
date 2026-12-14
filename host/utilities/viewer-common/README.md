# viewer-common

Code shared by the PyQt viewers of the bladeRF 2.0 micro custom FPGA
revisions, so every viewer offers the same common functions:

| Viewer | FPGA revision | Processing |
|---|---|---|
| `bladeRF-fft-rx/viewer/bladerf_fft_view.py` | `fft` | FFT (+ band-pass) on the FPGA, one tuning, pulse processor (PDW) |
| `bladeRF-chan-rx/viewer/bladerf_chan_view.py` | `channelizer` | polyphase channelizer on the FPGA, channel detail |
| `bladeRF-scan/viewer/bladerf_scan_view.py` | `scan` | FPGA hops the LO, host FFT |
| `bladeRF-scanfft/viewer/bladerf_scanfft_view.py` | `scanfft` | FPGA hops the LO and computes the FFT |

## Common functions (`bladerf_common.py`)

- **FPGA image**: the revision is read from the wishbone ID register
  (`BPF1`, `PFB1`, `HOP1`). Without `--fpga`, the newest
  `hdl/quartus/<rev>x*/<rev>x*.rbf` of this tree is loaded when the FPGA runs
  another revision; `--fpga FILE` always loads FILE. RAM only, as
  `bladeRF-cli -l`. scan and scanfft carry the same rx_hop (same ID, INFO and
  readback), so both scan viewers accept either image: the scan viewer works
  on both; the scanfft viewer recognizes the scan image by its RX timestamp,
  which stands still without metadata, and then loads scanfft itself (once).
- **AD9361 RX FIR**: bypassed during a run (checkbox, `--rx-fir bypass|default`),
  libbladeRF's default (DEC1) restored at stop. DEC1 lifts the band edges by
  4-6 dB (measured: +2.4 dB at +-20..24 MHz, 61.44 MSPS; bypassed -1.9 dB,
  the analog droop), and bypassing raises all levels by about 4 dB. Below
  2.08 MSPS libbladeRF needs DEC4 and keeps it; in oversample mode it is left
  alone (bypass changed nothing there and the AD9361 cannot re-enable it).
- **Clock spurs** (the board's 38.4 MHz reference leaks into the RX input):
  "Hide clock spurs" fills the bins at its multiples; "Measure spur map..."
  averages 5 s with the input terminated, and "Subtract spur map" removes
  them (maps in `~/.cache/bladerf-scan`, one per setting); "Align bins to
  clock spurs" puts every harmonic on an FFT bin centre (scan, scanfft: hop
  grid; fft: centre frequency moved by at most rate/128).
- **Hide LO leakage**: fills the LO / DC bins (every hop's, or the DC
  channel).
- **Display**: smoothing, peak hold (strongest frame since reset), max per
  update, marker on the strongest signal (LO excluded), waterfall of the mean
  or the peak per update, colours Auto / Manual / "Fit colors" (the fft
  viewer adds pass-band tracking and "Full span").
- **Command line**: `--fpga`, `--gain`, `--rx-fir`, `--preset N`,
  `--list-presets`, `--start` in every viewer.

`rx_hop_host.py` is the host side of the LO hopper (hop grid, fast lock
profiles, hop table, hopper control) shared by the scan and scanfft viewers.

## Not common, by design

| Function | Where | Why not elsewhere |
|---|---|---|
| Band-pass before the FFT | fft | only the fft revision has the FIR |
| Pulse processor (PDW) | fft | needs continuous frames of one tuning |
| 122.88 MSPS 8-bit (OVERSAMPLE), MIMO | fft, channelizer | the hopper runs at up to 61.44 MSPS, RX1 |
| Frame decimation | fft, channelizer | scans send every hop |
| Channel streams, constellation, test source | channelizer | channelizer gateware |
| Hop timing, recalibration | scan, scanfft | hopper |
| Spur map, clock-spur and LO hiding | channelizer: all-channel mode only | selected mode shows streams, not a spectrum |

Needs Python 3 with numpy, scipy (spur maps), PyQt6 (or PyQt5) and
pyqtgraph, and libbladeRF.
