#!/usr/bin/env python3
"""Offline check of pdw.PdwProcessor on a synthetic two-channel signal:
two pulsed emitters, a noise-like wideband burst emitter, one CW carrier,
noise. Run: python3 test_pdw.py"""
import numpy as np

import pdw

RATE, N, HDR = 30.72e6, 256, 2
FREQ = 1000e6
DUR = 0.05
rng = np.random.default_rng(1)
ns = int(DUR * RATE) // N * N
t = np.arange(ns) / RATE


def pulses(f, pw, pri, amp, t0, rise=1e-6):
    # trapezoidal envelope with raised-cosine edges (real transmitters do not
    # switch instantly; hard edges splatter across the whole band)
    tau = (t - t0) % pri
    edge = lambda u: 0.5 - 0.5 * np.cos(np.pi * np.clip(u / rise, 0, 1))
    env = edge(tau) * edge(pw - tau) * (tau < pw)
    return amp * env * np.exp(2j * np.pi * f * t)


x = (pulses(5e6, 50e-6, 1e-3, 500, 0.1e-3) + pulses(-8e6, 10e-6, 370e-6, 300, 0.05e-3)
     + 200 * np.exp(2j * np.pi * 12e6 * t))
# noise-like 4 MHz wide burst at -2 MHz (OFDM-like), 200 us every 2 ms, ~10 dB
# per-bin SNR: its cells dip below threshold at random, it must stay one PDW
nb_ = rng.standard_normal(ns) + 1j * rng.standard_normal(ns)
S = np.fft.fft(nb_)
fx = np.fft.fftfreq(ns, 1 / RATE)
S[np.abs(fx + 2e6) > 2e6] = 0
burst = np.fft.ifft(S)
burst *= 10 * np.sqrt(10) / np.sqrt(np.mean(np.abs(burst) ** 2) * RATE / 4e6)
x = x + burst * (np.abs(pulses(0, 200e-6, 2e-3, 1, 0.3e-3)))
noise = lambda: 10 * (rng.standard_normal(ns) + 1j * rng.standard_normal(ns)) / np.sqrt(2)
x0 = x + noise()
x1 = x * np.exp(-1j * np.radians(30)) + noise()           # ch0 x conj(ch1) -> +30 deg

w = np.blackman(N)        # close enough to Blackman-Harris for the test


def frames(v):
    return np.fft.fftshift(np.fft.fft(v.reshape(-1, N) * w, axis=1), axes=1)[:, HDR:]


F0, F1 = frames(x0), frames(x1)
P = (np.abs(F0) ** 2).astype(np.float32)
nfr_total = len(P)

proc = pdw.PdwProcessor(thr_db=15, min_frames=1, cw_s=5e-3, floor_tau=0.01)
proc.configure(FREQ, RATE, N, True, HDR, 1, 0.0)
out = []
B = 64
for s in range(0, nfr_total, B):
    sl = slice(s, s + B)
    a, b = F0[sl], F1[sl]

    def cross(rows, cols, a=a, b=b):
        z = a[rows, cols] * np.conj(b[rows, cols])
        return z.real.astype(np.float32), z.imag.astype(np.float32)

    out.append(proc.process(np.arange(s, min(s + B, nfr_total)), P[sl],
                            np.full(len(P[sl]), 1e-6), cross))
out.append(proc.flush())
res = np.concatenate(out)

binw = RATE / N
print(f"{len(res)} PDWs, frame {N / RATE * 1e6:.2f} us, bin {binw / 1e3:.0f} kHz")
for e in pdw.emitters(res, binw, N / RATE):
    print(f"  n={e['n']:4d} rf={(e['rf'] - FREQ) / 1e6:+7.3f} MHz pw={e['pw'] * 1e6:8.1f} us "
          f"pri={e['pri'] * 1e6:8.1f} us pa={e['pa']:6.1f} dBFS cw={e['cw']}")


def pick(f):
    return res[np.abs(res["rf"] - FREQ - f) < 2 * binw]


a, b, c = pick(5e6), pick(-8e6), pick(12e6)
wb = res[np.abs(res["rf"] - FREQ + 2e6) < 1e6]
frame = N / RATE
# first emitter A pulse starts mid-frame; pulses may straddle one extra frame
ok = True
ok &= abs(len(a) - 50) <= 1 and np.all(np.abs(a["pw"] - 50e-6) <= 2 * frame)
ok &= abs(len(b) - round(DUR / 370e-6)) <= 1 and np.all(np.abs(b["pw"] - 10e-6) <= 2 * frame)
ok &= np.all(np.abs(np.diff(a["toa"]) - 1e-3) <= frame)
ok &= len(c) >= 1 and bool(c["flags"][0] & pdw.FLAG_CW)
ok &= np.all(np.abs(a["dphi"] - 30) < 5)
ok &= len(wb) == round(DUR / 2e-3) and np.all(np.abs(wb["bw"] - 4e6) < 1e6)
others = len(res) - len(a) - len(b) - len(c) - len(wb)
ok &= others <= 2
ok &= len(pdw.emitters(res, binw, frame)) == 4
print(f"A {len(a)}  B {len(b)}  CW {len(c)}  wideband {len(wb)}  other {others}  "
      f"dphi A {np.nanmedian(a['dphi']):.1f} deg  ->  {'PASS' if ok else 'FAIL'}")
raise SystemExit(0 if ok else 1)
