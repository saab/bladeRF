# RX LO hopper (bladeRF 2.0 micro `scan` revision)

`rx_hop.vhd` steps the AD9361 RX LO through a table of up to 256 fast lock
profiles at exact RX timestamps, while samples keep streaming. It is the
`hosted` revision plus this block. Registers are documented in `rx_hop.vhd`.

    cd hdl/quartus && ./build_bladerf.sh -b bladeRF-micro -s A9 -r scan
    bladeRF-cli -l scanxA9-<date>/scanxA9.rbf       # RAM only
    bladeRF-scan -o spectrum.txt                    # 2-6 GHz, 80 hops, 8 ms per sweep

Simulation: `make check` in `sim/` (GHDL, AD9361 SPI / fast lock model).

## Why not bladerf_schedule_retune()

Measured with the stock firmware at 61.44 MSPS: about 0.4 ms per scheduled
hop with 8 frequencies, 1.3 ms with 80 (the Nios reloads each profile over
SPI). `rx_hop` needs 22.8 us. The Nios code also skips the VCO calibration
bypass and the "same ALC word" workaround of ADI's driver; `bladeRF-scan`
applies both.

## Hardware results (xA9, 2026-12-07, 61.44 MSPS, 80 hops over 2-6 GHz)

| Dwell  | Sweep | Hops   | Missed | Lost samples |
|--------|-------|--------|--------|--------------|
| 200 us | 16 ms | 4,086  | 0      | 0            |
| 100 us | 8 ms  | 40,093 | 0      | 0            |
| 50 us  | 4 ms  | 40,100 | 0      | 0            |
| 100 us | 8 ms  | 200,088 (20 s) | 0 | 0         |

LO settling, from the board's own spurs at multiples of 38.4 MHz (coherent
average of 60 sweeps, 4.2 us resolution): at the 50 frequencies with a clean
spur, median 12 us, maximum 17 us, and the final frequency is within 132 Hz.
2875 and 3825 MHz, with weaker spurs, took about 25 us. At some frequencies
(mostly 2.0-2.4 GHz, where live signals cover the spur) it was not measurable.

## Limits

- Phase is not continuous across hops.
- The host must not use RFIC functions (gain, frequency, ...) during a scan:
  they are blocked. A watchdog releases the RFIC 3.4 s after the last
  register access, so a crashed host does not lock it up.
- One gain table is used for all frequencies, so levels are not comparable
  across 1.3 and 4 GHz without calibration.
- The profiles drift with temperature; restart the tool for long runs.
- RX1 only, up to 61.44 MSPS (no OVERSAMPLE). TX must be idle.
- The tools bypass the AD9361 RX FIR during a scan and restore libbladeRF's
  default (DEC1) at exit. The default FIR lifts the band edges (on hardware at
  61.44 MSPS, +-24 MHz: tone +4.4 dB, floor +6.3 dB), which showed as a spike at
  every hop boundary. Bypassed, a tone swept across the hop stays within 1.5 dB
  (analog droop) and, at 40 dB gain, the floor within 0.6 dB up to +-22 MHz
  (+2.1 dB in the outermost bin). The SNR across the hop is the same either way.
  At low gain (0-30 dB) the ADC's own noise still rises toward the edges (+11 to
  +13 dB at +-25 MHz with 0-20 dB gain): real loss of sensitivity there; use
  more gain, or a hop step below the sample rate's usable width.

## scanfft revision (xA9 only): hopping plus on-FPGA FFT

`bladerf-scanfft.vhd` is the `fft` revision without the FFT band-pass, plus
`rx_hop`, which gates the FFT input: per hop, SETTLE samples after the hop,
exactly WINLEN = F x N samples go to the FFT. The FFT runs only while the
hopper runs and restarts with each run, so frame sequence s of a run belongs
to hop s // F (frequency entry (s // F) % n). The 4-bit run tag (CTRL[7:4])
replaces the `A` nibble of header word1.I, so frames of an older run still in
flight are recognized. The RX timestamp runs without the metadata format here,
because the FFT stream is read without metadata.

With LAST < 8 (up to 8 hop frequencies) the hopper uses **preload mode**: all
profiles are loaded into the AD9361's eight fast lock slots once, and a hop is
only recall + port + poll: 2.1 us instead of 22.8 us. This applies to the
scan revision too once it is rebuilt.

    cd hdl/quartus && ./build_bladerf.sh -b bladeRF-micro -s A9 -r scanfft
    python3 host/utilities/bladeRF-scanfft/viewer/bladerf_scanfft_view.py   # loads the newest scanfftx*.rbf

Simulation: `make check` (normal and preload mode, FFT gate, watchdog) and
`make check-scanfft` (rx_hop gating fft_rx_cdc: every frame holds the tone of
the hop its sequence number names, no settling samples, run tag) in `sim/`.

### Hardware results (xA9, build `scanfftxA9-2026-12-09_13.54.24`, 2026-12-09)

Timing closed on all clocks (worst setup slack +0.32 ns on fft_clock, worst
hold +0.021 ns); 12.2k ALM, 466 M10K, 100 DSP.

| Scan (61.44 MSPS, window on)              | Dwell | Sweep   | Hops    | Missed | Gaps | Host CPU |
|-------------------------------------------|-------|---------|---------|--------|------|----------|
| 2-6 GHz, 80 hops, N=1024, live gain change | 50 us | 4 ms    | 508,034 | 0      | 0    | 31%      |
| 2-6 GHz, live N 1024 -> 512, 2 frames/hop | 50 us | 4 ms    | 433,136 | 0      | 0    | 40%      |
| 3.4-3.8 GHz, 8 hops (preload), N=512      | 35 us | 280 us  | 502,762 | 0      | 0    | 25%      |
| 2.4-2.5 GHz, 2 hops (preload), N=256      | 20 us | 40 us   | 686,827 | 0      | 0    | 28%      |

Hop sequence on hardware: 22.75 us (profile reload), 2.075 us (preload).
FPGA FFT against the host FFT of raw samples (same board, same bitstream,
100 us dwell, 30 us settling, 1 x 1024 per hop, 2-6 GHz): per-hop median
difference 0.01 dB (5-95%: -0.33..+0.11 dB, worst hop 1.0 dB, live signals);
the board's 38.4 MHz spurs are on the same bins at the same levels.

Seen on hardware: one 64k-word USB buffer can arrive a few buffers late,
typically once at the start of a run. The viewer numbers frames from their
signed sequence steps, so those frames still go to their own hops ("late").
