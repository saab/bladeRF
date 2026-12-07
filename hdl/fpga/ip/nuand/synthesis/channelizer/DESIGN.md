# Polyphase channelizer — design

Implements [REQUIREMENTS.md](REQUIREMENTS.md). The bit-exact reference is
`sim/pfb_model.py`; this document and the model must agree.

## 1. Arithmetic definition

Input `x[n]`: 12-bit complex, `n = 0, 1, ...` counted from the first sample
after a core (re)start. `M = 2^m`, `m = 3..10`, `D = M/2`, `T = 8`,
`L = T*M`. Prototype `h[l]`, `l = 0..L-1`, signed 16-bit Q15.

Frame `m` (one every `D` input samples):

```
z_m[r] = sat14( rnd( sum_{t=0..7} h[r + tM] * x[mD + r + tM] , 13 ) )   r = 0..M-1
Y_m[k] = sum_r z_m[r] W_M^{rk}                                           (fixed-point FFT, below)
y_k[m] = (-1)^{km} Y_m[k]                                                (oversampling phase fix)
```

`rnd(v, s)` = `(v + 2^(s-1)) >> s` (arithmetic, round half up), `sat14` saturates
to 14-bit signed. Equivalently `y_k[m] = sum_l h[l] x[mD+l] e^{-j2πk(mD+l)/M}`,
i.e. channel `k` (centre `k*Fs/M`, `k >= M/2` negative) filtered by `h`
(time-reversed, irrelevant for the symmetric prototypes the host designs)
and sampled at `2*Fs/M`. `z` carries 2 fractional bits (FRAC_BITS of the FFT IP):
with branch sums `sum_t |h[r+tM]| <= 1.0` (host normalization) `z` cannot
overflow except at the exact positive corner, where it saturates (counted).

### FFT (2-parallel)

`z_m[r]` arrives as two lanes, `A = z[r']`, `B = z[r'+D]`, `r' = 0..D-1`, one
pair per input sample. A radix-2 DIF butterfly across the lanes splits the
M-point DFT into two D-point DFTs:

```
a[r'] = A + B                                      (15 bits, resized to 16)
b[r'] = s_m * (A - B) * W_M^{r'}                   s_m = +1 (m even), -1 (m odd): b = B - A
        W_M^{r'}: Q17 cos / -sin from gen_cos/gen_msin(512)[r' << (10-m)],
        exact 1 for r' = 0, product rounded with round_shift(.., 17, 16)
Y[2k]   = D-point DFT of a,  Y[2k+1] = D-point DFT of b
```

The `s_m` factor is the `(-1)^{km}` correction: it only affects odd `k`, which
are all in lane B. Each lane is `fft_r2sdf_stage` ×9 (`LOG2N_MAX = 9`,
`NCH = 2`: lane A = channel 0, lane B = channel 1, in lockstep), with the
first `10 - m` stages bypassed, exactly as in the FFT revision. The stage
gets a new generic `WOFF` (default 0, unchanged for the FFT revision) that
widens its ports by one bit: the lanes start at 16 bits and end at 25,
which bounds `|Y| < 2^23.5` with no internal overflow for any input. The
model reproduces the stage arithmetic (DIF, `a+b`, `(a-b)·W` with
round_shift 17, exact `1` and `-j` twiddles).

Lane outputs are bit-reversed: output `i` of a frame is `Y[2·br(i)]` (lane A)
and `Y[2·br(i)+1]` (lane B), `br` over `m-1` bits.

### Output scaling

`out = sat_W( rnd(Y, shift) )`, `shift = 0..15` (host), `W = 16` (SC16) or
`W = 8` (SC8, placed in bits 11..4 of the 16-bit word, as in the FFT
revision). Saturation is counted (`SAT` status).

## 2. Block diagram

```
 rx_clock (≤245.76 MHz)       │ core_clock 124.8 MHz (fft_pll)
                              │
 adc slot0/1 ─► in dcfifo ────┼─► input select / test source (xorshift32)
 (every slot-0 data_v)  256×24│        │ 1 sample/clk max
                              │   chan_fold: 15 × variable delay (D) + 16 coef RAMs
                              │        │ lanes A,B (2 × 14 bit complex) per input sample
                              │   chan_bfly: A+B, ±(A-B)·W_M
                              │        │ 2 × 16 bit
                              │   fft_r2sdf_stage ×9 (NCH=2 lanes, WOFF=1)
                              │        │ 2 × 25 bit, bit-reversed
                              │   chan_out: frame buffer (even/odd RAM × 2 banks),
                              │        │    frame admission, readout, header, scale/sat,
                              │        │    pair packing
 fifo_writer ◄─ out dcfifo ◄──┼────────┘ ≤1 word/clk (2 samples)
   (≤1 word per 2 rx_clock)   │
              2048×64         │   chan_regs (Wishbone, Nios bridge on core_clock)
```

The rx_clock side is the same shape as `fft_rx_cdc` (shallow, proven at
245.76 MHz). The output FIFO is 2048 words deep so a whole frame (≤ 1024
words) can be admitted at once.

## 3. Blocks

### chan_fold (polyphase filter)

Input sample `n = qD + r'`. It is written into a chain of 15 delays of
length `D` (circular RAMs, runtime length, `r'` is the write pointer), so
taps `j = 0..15` see `x[(q-15+j)D + r']`. When `q >= 15`, frame `m = q-15`:

```
lane A (z[r'])   = Σ_{j even} C_j[r'] · tap_j        C_j[r'] = h[r' + jD]
lane B (z[r'+D]) = Σ_{j odd}  C_j[r'] · tap_j
```

16 coefficient RAMs `C_j` (512 × 16), read address `r'`. Multipliers:
16 taps × I/Q = 32 (12×16), two registered adder trees of 8 per lane and
component, then round/saturate. Frames start being produced after
15·D priming samples; that is the core's only warm-up, and the stages' own
sync/valid tracking handles the rest.

### chan_bfly

One complex multiplier (4 real) with a 512-entry twiddle ROM, sign by frame
parity (swap the subtraction order), `sync` = first sample of a frame.

### chan_out

- **Write**: lane bins go into `EVEN[bank][br(i)]` and `ODD[bank][br(i)]`
  (channel `2k` and `2k+1` live at index `k`); 2 RAMs × 2 banks × 512 × 50 bit
  (25-bit I/Q).
- **Admission** (when a frame's last bin is written): frame decimation keeps
  frames with `m mod 2^dec = 0` (all-channel mode only). A kept frame is
  admitted if the reader is idle **and** the output FIFO has room for the
  whole frame; the reader takes that bank and the writer flips to the
  other. Otherwise the frame is dropped (`DROP` counter, `drop` flag in the
  next header) and the writer overwrites the same bank. The reader therefore
  never shares a bank with the writer.
- **Readout**, one FIFO word per clock:

  | mode | per frame | word |
  |------|-----------|------|
  | all, pair   | `D` words: channels `M/2, M/2+1, …, M-1, 0, …, M/2-1`, two per word | slot0 = even ch, slot1 = odd ch |
  | all, single | `M` words, same order, one per word | slot0 |
  | sel, pair   | `ceil((K+1)/2)` words: header, list[0..K-1], zero pad | slot0, slot1 |
  | sel, single | `K+1` words | slot0 |

  In all-channel mode the header replaces channel `M/2` (the Nyquist channel,
  which straddles ±Fs/2 and is outside the AD9361 pass band), so a frame
  is exactly `M` samples and continuous pair mode fits the bandwidth exactly.
  In selected mode the header is an extra sample in front of the list.

### Header (first sample of every frame)

| format | I | Q |
|--------|---|---|
| SC16 | `0xC5` & `drop` & `sat` & `0` & `0` & `m-3` (3 bit): `[15:8]=0xC5, [7]=drop, [6]=sat, [2:0]=log2M-3` | frame counter `[15:0]` |
| SC8  | `0xC5` (bits 11..4) | frame counter `[7:0]` (bits 11..4) |

- The frame counter is `m` (counts every channelizer frame, dropped or not),
  so gaps show decimation and drops.
- `drop` = a frame was dropped since the previous header.
- `sat` = a saturation (fold or output) happened since the previous header.
- Hosts lock on the magic, then require the counter to advance by a
  multiple of the decimation factor at the expected frame length.

### Test source

`CTRL.test = 1` replaces the selected input with xorshift32 (`s ^= s<<13;
s ^= s>>17; s ^= s<<5`, seed `0x2545F491` at every restart). It advances
once per input sample (same pacing as the real input), and
`I = s[11:0]`, `Q = s[27:16]` (signed) after the step. The host runs the
model on the same sequence and compares captures bit for bit.

## 4. Registers (Wishbone, core clock)

Word addressed on the bus; hosts use byte address = 4 × word.

| byte | access | contents |
|------|--------|----------|
| 0x000 | R | ID `0x50464231` ("PFB1") |
| 0x004 | R | INFO: `[3:0]` log2 Mmax = 10, `[7:4]` log2 Mmin = 3, `[11:8]` T = 8, `[15:12]` Kmax = 8, `[23:16]` version = 1 |
| 0x008 | RW | CTRL (a write restarts the core): `[0]` run, `[3:1]` log2M-3, `[4]` selected mode, `[5]` pair output, `[6]` input = RX2 (slot 1), `[7]` test source, `[11:8]` shift, `[15:12]` decimation (keep 1 of 2^n, all-channel mode), `[19:16]` K-1 |
| 0x00C | R | STATUS: `[15:0]` current frame counter, `[16]` running |
| 0x010 | R, W clears | DROP: dropped frames |
| 0x014 | R, W clears | SAT: saturated samples (fold + output) |
| 0x018 | R | OUT: frames sent |
| 0x020 + 4i | RW | LIST[i], i = 0..7: `[9:0]` channel index `k` |
| 0x8000 + 4w | W | taps: `w = 256·j + r'/2`, `[15:0] = h[r' + jD]`, `[31:16] = h[r'+1 + jD]` (`r'` even, `j = 0..15`, only `r' < D` used) |

- Taps are write-only; writes are not double buffered. The host writes the
  taps, then CTRL (restart).
- The whole tap set for `M` is `M·T/2` writes (4096 for `M = 1024`).
- config_gpio readback bit 6 = 1 flags the Wishbone slave (as in the fft
  revision); hosts check it, then the ID, before anything else.
- The mux mode stays in config_gpio `[10:8] = 5`. `eight_bit` comes from the
  existing RX format path, synchronized into the core clock.

## 5. Host rules (bladeRF-chan-rx)

- Frame rate: `Fs / D`.
- Samples per frame: `M` (all) or `K+1` (selected).
- Pair output (host MIMO, 2 slots per word) is used when the single-slot
  capacity (1 sample per input sample) is exceeded and `Fs ≤ 61.44 MSPS`
  (not with OVERSAMPLE).
- USB budget: ≤ 61.44 M samples/s SC16, ≤ 122.88 M samples/s SC8.
- Fit test for a frame of `W` FIFO words every `N` input samples:
  - `W ≤ N`: the output FIFO drains one word per input sample (exactly:
    rx_clock = 2·Fs);
  - `W + 8 ≤ N · 124.8 MHz / Fs`: the reader writes one word per core clock.
- **Selected mode**:
  - the fit test must hold;
  - the USB budget must hold;
  - otherwise the configuration is rejected (it must be continuous).
- **All-channel mode**:
  - the host picks the smallest decimation that fits both limits, unless
    `-d` is given. Pair words make continuous all-channel output exactly
    fill the drain (`W = N = D`);
  - `-d 0` with a non-fitting rate is allowed: the FPGA then drops frames,
    and they are flagged.
- **Prototype**: Kaiser windowed sinc of length `8M`, -6 dB edge at ±0.5 channel
  spacing (option), β ≈ 8. Normalized so the largest 8-tap branch has
  Σ|h| ≤ 1 after Q15 rounding.
- **Shift**: chosen for unity gain (`shift = round(log2(4·Σh/2^15))`) plus a
  user gain in 6 dB steps.

## 6. Verification

- `sim/pfb_model.py`: bit-exact model. The tests check it against an ideal
  float PFB (SQNR) and against itself in reconstruction / tone placement.
- GHDL:
  - `tb_chan_core` (single clock, irregular valid) compares every output word
    bit for bit for each M, mode, pair/single, SC8/SC16, shift/saturation and
    decimation;
  - `tb_chan_cdc` runs the full wrapper at 245.76/124.8 MHz with the dcfifo
    model, registers over Wishbone, and output drain throttling (drop path).
- Hardware: test source captures compared bit for bit with the model; tone
  sweep in RF; 100k+ frames at 122.88 MSPS with 0 header errors.

## 7. Resource estimate (xA9)

| | DSP | M10K |
|---|---|---|
| fold | 16–32 | 30 delay + 16 coef |
| bfly | 2–4 | 1 |
| lanes (2 × 7 multiplying stages) | ~56 | ~10 |
| out buffer | – | ~10 |
| FIFOs | – | ~15 |
| **total** | **~75–95 / 342** | **~80 / 1220** |
