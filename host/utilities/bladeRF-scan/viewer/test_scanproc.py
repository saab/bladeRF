"""Offline test of scanproc.ScanProcessor: a synthetic hopped stream with one
tone per hop frequency, garbage during the settling time, random block sizes,
a start in the middle of a block and a gap.  python3 test_scanproc.py"""
import numpy as np

from scanproc import ScanProcessor

rate, step, n, nfft = 61.44e6, 50e6, 6, 1024
dwell, settle = 6144, 1843
freqs = 2e9 + (np.arange(n) + 0.5) * step
binw = rate / nfft
tone_bin = np.array([-300, -100, 0, 50, 200, 380])      # offset of each hop's tone, bins
amp = 1000.0
ts0, start = 5000, 5000 + 777
sweeps = 12
total = start - ts0 + (sweeps + 1) * n * dwell + 3000

rng = np.random.default_rng(1)
t = np.arange(total)
rel = t - (start - ts0)
hop = np.where(rel >= 0, rel // dwell, -1)
pos = rel % dwell
e = np.where(hop >= 0, hop % n, 0)
ph = 2 * np.pi * tone_bin[e] * binw / rate * t
x = amp * np.exp(1j * ph) + 3 * (rng.standard_normal(total) + 1j * rng.standard_normal(total))
x[(hop >= 0) & (pos < settle)] = 1500 * np.exp(1j * rng.uniform(0, 6.3, ((hop >= 0) & (pos < settle)).sum()))
iq = np.empty(2 * total, np.int16)
iq[0::2], iq[1::2] = np.round(x.real), np.round(x.imag)


def run(gap=None):
    p = ScanProcessor(freqs, rate, step, dwell, settle, nfft, start=start)
    k = 0
    while k < total:
        m = int(rng.integers(1, 20000))
        m = min(m, total - k)
        if gap and k <= gap[0] < k + m:                 # drop gap[1] samples here
            p.feed(ts0 + k, iq[2 * k:2 * gap[0]])
            k = gap[0] + gap[1]
            continue
        p.feed(ts0 + k, iq[2 * k:2 * (k + m)])
        k += m
    return p


for gap in (None, (start - ts0 + 3 * n * dwell + 2500, 9000)):
    p = run(gap)
    mean, mx, cnt = p.take()
    exp_cnt = sweeps - (2 if gap else 0)
    assert p.lost == (gap[1] if gap else 0), p.lost
    assert (cnt >= exp_cnt).all() and (cnt <= sweeps).all(), cnt
    db = 10 * np.log10(mean)
    # tone level: amp in an int16 full scale of 2048 -> 20 log10(amp / 2048)
    want = 20 * np.log10(amp / 2048)
    for i in range(n):
        j = int(np.nanargmax(db[i]))
        f = p.freq_axis.reshape(n, -1)[i, j]
        assert abs(f - (freqs[i] + tone_bin[i] * binw)) < 1, (i, f)
        assert abs(db[i, j] - want) < 0.1, (i, db[i, j], want)
        floor = np.nanmedian(db[i])
        assert floor < want - 50, (i, floor)    # the settling garbage is not in it
    print("gap" if gap else "no gap", "counts", cnt, "lost", p.lost, "ok")
print("PASS")
