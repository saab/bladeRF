# Polyphase channelizer (bladeRF 2.0 micro xA9 `channelizer` revision)

A 2x oversampled polyphase filter bank, selected as RX mux mode 5. It splits
one RX input (RX1 or RX2, up to 122.88 MSPS) into `M` channels (8..1024,
runtime), each sampled at `2·Fs/M`. The host either streams every channel
(frame by frame) or up to 8 selected channels as continuous streams.

[REQUIREMENTS.md](REQUIREMENTS.md) covers the scope and
[DESIGN.md](DESIGN.md) gives the arithmetic, blocks, header and register
map. `sim/pfb_model.py` is the bit-exact reference.

Build: `./build_bladerf.sh -b bladeRF-micro -s A9 -r channelizer` (xA9 only).

## Host tools (`host/utilities/bladeRF-chan-rx`)

- `bladeRF-chan-rx`: C capture tool.
  - Designs and loads the prototype (Kaiser windowed sinc, 8 taps per
    branch).
  - Picks the output packing and the frame decimation from the bandwidth
    rules.
  - Validates every header and writes the channels to `.sc16` files.

  ```
  bladeRF-chan-rx -s 30.72e6 -M 64 -n 10000 -O cap         # all channels
  bladeRF-chan-rx -s 30.72e6 -M 256 -c 10,-3,77 -O cap     # 3 channels
  bladeRF-chan-rx -o -s 122.88e6 -M 1024 -c 5              # OVERSAMPLE, SC8
  ```

- `viewer/bladerf_chan_view.py`: pyqtgraph live viewer, laid out like the
  FFT viewer:
  - **Left:** settings and presets.
  - **Middle:** channel power spectrum with peak hold, and a waterfall.
  - **Right:** channel detail for up to 8 watched channels (click a channel
    in all-channel mode): zoomed spectrum and waterfall, IQ constellation,
    magnitude vs time, and a table of power, peak and crest factor.
  - **Presets** (`--list-presets`, `--preset N`) match the channel grid to
    real channel plans: FM 100 kHz, airband and marine VHF 25 kHz (with
    AIS), PMR446 12.5 kHz, LoRa 868 200 kHz, GSM 900 ARFCNs, Bluetooth
    1 MHz. There are also whole-band 2.4 GHz / LTE 1800 at 122.88 MSPS,
    1024 channels, and the internal test source.
  - **Output gain** defaults to +24 dB (16-bit) or about `10·log10(M) - 6` dB
    (8-bit) above unity. dBFS readings stay relative to the ADC full scale.
  - `viewer/chan_host.py` has the shared host logic (ctypes, design, rules,
    parser).

## Output

- **All channels**: one frame of `M` samples per kept channelizer frame, in
  natural order (channel `-M/2` first). The header replaces channel `M/2`
  (Nyquist).
- **Selected channels**: header, then the listed channels, plus one zero
  sample when needed to keep two-sample words aligned.
- Samples are SC16, or SC8 in bits 11..4, after a host-set shift with
  saturation. At the default shift the channel amplitude equals the input
  amplitude in ADC LSB.
- **Two-sample words** (host streams both RX channels, `RX_X2`):
  - slots 0 and 1 carry consecutive samples;
  - needed for continuous all-channel output (`M` samples per `M/2` input
    samples);
  - limited to `Fs ≤ 61.44 MSPS`.
- A frame is sent only if the output FIFO can take all of it. Otherwise it
  is dropped whole, and the next header carries the drop flag (and the
  frame counter jumps).

## Verification

- `sim/`:
  - `make model`: the model against an ideal float PFB, tone placement and
    phase continuity.
  - `make check`: `chan_rx_cdc` in GHDL (rx 245.76 MHz / core 124.8 MHz,
    registers over Wishbone). Every output frame is compared bit for bit
    with the model, for M = 8..1024, all/selected, single/pair, SC16/SC8,
    decimation, saturation and the drop path.
- Hardware (test source):

  ```
  bladeRF-chan-rx -t -M 64 -n 20000 -R raw.bin -T taps.txt
  python3 sim/hw_check.py raw.bin taps.txt
  ```

  The core restarts on the CTRL write and the xorshift32 test source
  restarts with it, so every captured frame is compared with the model's
  frame of the same number.

### Results (xA9, build `channelizerxA9-2026-11-27_16.52.51`)

- **Timing**: closed on all clocks. The core clock (124.8 MHz) has worst
  setup slack +0.29 ns (slow 0 °C) and hold +0.009 ns.
- **Resources**: 100 DSP blocks, 355 M10K, 11.7k ALM.
- **Test source, bit for bit**: 11 configurations, every received frame
  equal to the model, 0 bad headers:
  - M = 8, 64, 128, 256, 512, 1024;
  - all channels and 8 / 4 / 3 / 2 selected;
  - single and pair words, SC16 and SC8;
  - RX1 and RX2;
  - 30.72, 61.44 and 122.88 MSPS (OVERSAMPLE).
- **Forced overload** (`-o -d 0`): whole frames dropped and counted, every
  received frame still exact.
- **RF** (FM band, M = 64): channel powers match a host PFB of a raw
  capture to within 0.1 dB (median). A mirrored spectrum would differ by up
  to 10 dB.
- **122.88 MSPS soak on RF input**: 8.2 M frames (M = 1024 all, M = 64 all,
  M = 256 with 8 selected), 0 bad headers, 0 lost, 0 FPGA drops.
