# On-FPGA FFT (bladeRF 2.0 micro `fft` revision)

Streaming FFT selected as RX mux mode 5 (`RX_MUX_FFT`). It replaces the RX
samples with FFT frames: one header plus N bins per frame, in natural order
with fftshift applied (first bin is -N/2). Use the
`bladeRF-fft-rx` host tool (`host/utilities/bladeRF-fft-rx`).

Build: `./build_bladerf.sh -b bladeRF-micro -s <A4|A5|A9> -r fft`

## Configuration (config_gpio, written by the host tool)

| Bits    | Field                                                        |
|---------|--------------------------------------------------------------|
| 10:8    | RX mux = 5                                                   |
| 24:22   | size code: N = 2^(12 - code), 64..4096                       |
| 25      | Blackman-Harris window (0 = rectangular)                     |
| 27:26   | frame decimation: keep 1 of 4^code frames                    |
| 29      | pair mode: slots 0/1 carry consecutive samples of one channel |

Readback bit 6 = 1 flags the band-pass registers below (fft revision only).

## Band-pass filter (band of interest)

A 63-tap complex FIR sits between the input (after the pair serializer) and
the window, so the FFT sees only the selected band. It runs at the full
sample rate (no decimation), works in every mode (lockstep, pair, OVERSAMPLE)
and is bypassed by default. Only the FFT path is filtered; raw IQ streaming
(RX mux 0) is unchanged.

Taps are conjugate-symmetric, `h[31+m] = g[m]`, `h[31-m] = conj(g[m])`, so any
linear-phase low-pass prototype shifted to a centre frequency fits, and the
host retunes the band (centre and width) only by loading new taps.
`bladeRF-fft-rx -b <offset_hz>:<bw_hz>` and the viewer (Band-pass box, or drag
the shaded region) design a Kaiser (beta 7, about 70 dB stop band) windowed
sinc. The transition band is about 0.07 x sample rate (2 MHz at 30.72 MSPS,
8.6 MHz at 122.88 MSPS).

Registers: `fft_bpf_regs.vhd`, on the Nios wishbone master
(`bladerf_wishbone_master_read/write`, byte addresses), clocked by the FFT
core clock.

| Byte addr        | Access | Contents                                         |
|------------------|--------|--------------------------------------------------|
| 0x000            | R      | ID 0x42504631 ("BPF1")                           |
| 0x004            | R      | [7:0] HALF = 31 (taps = 2*HALF+1), [15:8] = 16   |
| 0x008            | RW     | [0] enable (0 = bypass)                          |
| 0x00C            | RW     | write: copy shadow taps to the active bank; read: commit count |
| 0x400 + 4*m      | RW     | shadow tap pair m = 0..31: [31:16] gi, [15:0] gr, Q15; gi[0] is ignored |

A commit or an enable change restarts the FFT core (one partial frame, as for
any config change). `bladerf_enable_module(RX, true)` pulses the FPGA reset,
which clears the enable bit: set up the filter **after** enabling RX. Check config_gpio readback bit 6 **before** any wishbone
access: on a bitstream without these registers the bridge never acknowledges
and the Nios stalls until the FPGA is reloaded.

Output is block floating point: 16-bit (SC16) or, in 8-bit mode (SC8, required
by OVERSAMPLE), 8-bit mantissas in bits 11..4, each with a per-frame exponent.

## Architecture

- `fft_rx_cdc.vhd`: clock-domain wrapper. Every slot-0 `data_v` (all slots
  in parallel) goes into a dual-clock FIFO. The core runs on its own
  124.8 MHz clock (`fft_pll`, from `c5_clock2`). Its output comes back
  through a second FIFO and is read out at most every other `rx_clock`.
- `fft_rx.vhd`: core control, the input pair serializer and the output pair
  re-packer.
- `fft_bpf.vhd`: band-pass FIR (pre-adders, 4 real multipliers per tap
  pair and channel, registered adder tree), gated by the core clock enable.
  `fft_rx` adds one register stage in front of it (bypass path included).
- `fft_bpf_regs.vhd`: wishbone register block for the taps.
- `fft_input.vhd`: frame counter and window ROM.
- `fft_r2sdf_stage.vhd` ×12: radix-2 single-path delay-feedback stages. The
  first 12 - log2N stages are bypassed.
- `fft_reorder_bfp.vhd`: bit-reverse reorder, block floating point, header
  and decimation.

### Why a separate clock

With the OVERSAMPLE feature (122.88 MSPS), libbladeRF programs the AD9361
for half the rate and doubles the data interface. `rx_clock` then runs at
**245.76 MHz**, twice what `bladerf.sdc` constrains (125 MHz), and slot 0
carries a sample every other clock. The stock RX path is shallow enough to
work at that speed. The FFT core is not: it closes at about 129 MHz. Running
it at 124.8 MHz between FIFOs keeps the core properly constrained in every
mode. Only the FIFO interfaces sit in `rx_clock`, and they are comparable to
the stock sample FIFO.

### Limits

- Pair mode needs 2× the slot rate in the core clock, so it works up to
  61.44 MSPS per slot and cannot be combined with OVERSAMPLE.
  `bladeRF-fft-rx` rejects `-o -p`.
- In 8-bit mode the dynamic range per frame is about 38 dB below the strongest
  bin, which is inherent to the 8-bit block floating point.

## Verification

- `sim/`: `make check` (core) and `make check-cdc` (wrapper at
  245.76 / 124.8 MHz, using a behavioural dcfifo model) run the vendor cases
  against numpy with GHDL, including band-pass cases against the FFT of a
  bit-exact filter model (`bpf_model.py`) and a stop-band rejection check;
  in `check-cdc` the taps go through `fft_bpf_regs` over wishbone.
  `make check-bpf` compares `fft_bpf` bit for bit with the model (irregular
  clock enable, saturation).

### Hardware results (xA9, build `fftxA9-2026-11-27_13.11.51`)

Bitstream: `hdl/quartus/fftxA9-2026-11-27_13.11.51/fftxA9.rbf`
(md5 `4aa267ac19cd8d56b366a5be232b538f`), load with `bladeRF-cli -l`.
Run on 2026-12-07 with `bladeRF-fft-rx -f 98000000` on live RF (FM band).

- **Timing**: closed on all clocks (worst hold slack +0.027 ns, `fft_clock`).
- **Resources**: 228 DSP blocks, 458 M10K, 17.1k ALM.

| Mode (4096 points, window, unless noted)  | MSPS   | Frames    | Bad headers |
|-------------------------------------------|--------|-----------|-------------|
| single                                    | 30.72  | 20,000    | 0           |
| single, 1024 points                       | 30.72  | 20,000    | 0           |
| single, 64 points, rectangular            | 30.72  | 50,176    | 0           |
| single, 1024 points, `-d 2`               | 30.72  | 5,024     | 0           |
| 2x2 (`-m`)                                | 30.72  | 2x 10,000 | 0           |
| pair (`-p`)                               | 2x 30.72 | 20,000  | 0           |
| pair, `-d 1`                              | 2x 61.44 | 20,000  | 0           |
| pair, no decimation                       | 2x 61.44 | 20,001  | 631 (overrun) |
| OVERSAMPLE (`-o`)                         | 122.88 | 100,000   | 0           |

Pair mode at 61.44 MSPS without decimation produces about 490 MB/s, more than
USB 3.0 carries, so samples are dropped; use `-d 1` or higher.

Band-pass, mean power per bin (dBFS) with the filter off and on. The
out-of-band level with the filter on is the noise floor of the FFT path, so
the drop is a lower bound of the rejection. 0 bad headers in every run.

| Mode, `-b`                         | In band off / on | Out of band off / on | Drop    |
|------------------------------------|------------------|----------------------|---------|
| single 30.72, `5e6:4e6`            | -69.7 / -70.2    | -68.6 / -106.0       | 37.4 dB |
| single 30.72, `-6e6:4e6`           | -67.4 / -67.7    | -68.5 / -106.0       | 37.5 dB |
| 2x2 30.72, `5e6:4e6`, RX1          | -70.0 / -69.9    | -69.1 / -106.0       | 36.9 dB |
| 2x2 30.72, `5e6:4e6`, RX2          | -87.2 / -87.1    | -77.2 / -106.5       | 29.3 dB |
| pair 2x 30.72, `10e6:8e6`          | -67.3 / -67.6    | -66.0 / -105.9       | 39.9 dB |
| pair 2x 61.44 `-d 1`, `10e6:8e6`   | -76.9 / -77.2    | -66.6 / -106.1       | 39.5 dB |
| OVERSAMPLE 122.88, `20e6:20e6`     | -75.3 / -75.4    | -60.4 / -105.2       | 44.9 dB |

An earlier build without the band-pass was also compared with a host FFT of
raw samples captured through the stock path; the spectra matched.
