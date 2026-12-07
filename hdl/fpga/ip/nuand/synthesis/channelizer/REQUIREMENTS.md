# Polyphase channelizer — requirements (bladeRF 2.0 micro xA9)

Status: agreed 2026-11-27, before design. Items marked **[default]** were not
discussed explicitly and are open to change.

## Scope

- New Quartus revision `channelizer`, **xA9 only**, built from the stock
  `bladerf.vhd` top level (not from `bladerf-fft.vhd`).
- Replaces the FFT as **RX mux mode 5**. No band-pass FIR (`fft_bpf`) and no
  FFT-spectrum mode in this revision.
- The FFT core, CDC wrapper, Wishbone register style and GHDL sim flow from
  `ip/nuand/synthesis/fft/` may be reused as building blocks.

## Signal processing

| Item              | Requirement                                                    |
|-------------------|----------------------------------------------------------------|
| Type              | 2x oversampled PFB: M channels, each decimated by M/2          |
| M                 | runtime, power of two, 8 .. 1024                               |
| Prototype filter  | runtime-loadable over Wishbone, T = 8 taps per branch (M*T real taps, ≤ 8192), designed on the host |
| Input             | one AD9361 input, RX1 or RX2 selected by config                |
| Input rate        | up to 122.88 MSPS (OVERSAMPLE) and all stock rates             |
| Throughput        | 2 samples/clk datapath (two-lane filter + 2-parallel FFT) on a ~125 MHz core clock behind dcfifos, as in `fft_rx_cdc` |
| Oversampling phase| the (-1)^k rotation from the M/2 shift is corrected on the FPGA, so each channel output is a continuous complex baseband stream **[default]** |
| Channel ordering  | natural order, channel 0 = DC, matching `fftshift` convention of the FFT revision on the host **[default]** |

## Output modes (selected by config bit)

1. **All channels**: every channel, frame by frame (header + M samples).
   - Continuous when the rate fits USB.
   - Above that, FPGA frame decimation (keep 1 of N frames), with
     the decimation factor flagged in the header. The host tool picks
     continuous when possible.
2. **Selected channels**: up to **K = 8** channels from a host-set channel
   mask/list, interleaved with a header.
   - Must be continuous. The host rejects configurations where
     `K * 2 * Fs / M` exceeds the USB budget **[default]**.

Sample format, both modes:
- SC16 fixed point with a host-set gain shift, saturation (not wrap), and a
  sticky saturation counter readable by the host.
- SC8 option (bits 11..4, as in the FFT revision) for the OVERSAMPLE bandwidth.
- No block floating point (it would break continuity across frames).

USB budget reference: ~61.44 MSPS SC16 / ~122.88 MSPS SC8 single stream
(≈ 245 MB/s).

## Framing and metadata **[default]**

- Every frame/block starts with a header: sync word, frame counter, M, mode,
  channel list/mask, frame-decimation factor, saturation flag.
- Format is defined in the design phase, modelled on the FFT revision header.
- Must survive the CDC at 245.76 MHz `rx_clock` (OVERSAMPLE) with 0 bad headers.

## Control

- `config_gpio` for mode/enable/input select/M (as the FFT revision did).
- A Wishbone register block for prototype taps, channel list, gain and status,
  with an ID register and a `config_gpio` readback presence bit checked before
  any Wishbone access.

## Host deliverables

- `host/utilities/bladeRF-chan-rx` (C): configures M, mode, channel list,
  gain and SC8/SC16. It designs and loads the prototype (Kaiser windowed sinc
  **[default]**), validates the bandwidth and writes channel streams to files.
- Python live viewer (pyqtgraph): channel power bars/waterfall in all-channel
  mode, IQ/spectrum per selected channel.

## Acceptance

1. **Sim**: GHDL testbenches bit-exact against a numpy PFB model for every M,
   both output modes, SC8/SC16, gain/saturation, and the CDC at
   245.76 / ~125 MHz.
2. **Timing**: closed on the xA9 (all clocks, positive setup/hold slack).
3. **Hardware**:
   - channel outputs match a host PFB (same model) of raw IQ captured
     through RX mux 0;
   - a tone lands in the expected channel(s) at the expected level;
   - 0 bad headers over long runs at 122.88 MSPS (≥ 100k frames);
   - pipeline validated with the counter RX mux at 122.88.

## Rough budget check (to confirm in design)

- PFB filter: 2 lanes × 8 taps × 2 real mults (complex × real coef) ≈ 32
  18×18 multipliers.
- 2-parallel 1024-pt FFT: ≈ 2 × 9 complex multipliers ≈ 72 real mults.
- Total ≈ 100 18×18 ≈ 50–100 DSP blocks of 342.
- Memory:
  - coefficient RAM: 8192 × 16 bit;
  - delay lines: 2 lanes × M·T/2 complex samples;
  - FFT/reorder buffers.
  - Well within 1220 M10K.
