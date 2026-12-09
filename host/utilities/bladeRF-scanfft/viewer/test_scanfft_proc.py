"""Offline test of scanfft_proc.FrameScan on a synthetic frame stream: one
tone per hop entry, garbage before the first header, frames of an old run,
a frame cut short, a sequence gap, random block sizes, 16-bit wrap.
  python3 test_scanfft_proc.py"""
import numpy as np

from scanfft_proc import FrameScan

rate, step, N, F = 61.44e6, 50e6, 256, 2
nh = 5
freqs = 2e9 + (np.arange(nh) + 0.5) * step
tone = [-90, -30, 0, 40, 100]          # bins from the centre, all inside +-step/2
rng = np.random.default_rng(3)


def frame(seq, tag, e, exp=3, amp=12000):
    i = rng.integers(-2, 3, N).astype(np.int64)
    q = rng.integers(-2, 3, N).astype(np.int64)
    i[N // 2 + tone[e]] = amp
    h1 = (tag << 12) | (int(np.log2(N)) << 8) | (1 << 7) | exp
    i[0], q[0] = 0xF00F, seq & 0xFFFF
    i[1], q[1] = h1, (~((seq & 0xFFFF) ^ h1)) & 0xFFFF
    w = np.empty(2 * N, np.int64)
    w[0::2], w[1::2] = i, q
    return ((w + 0x8000) % 0x10000 - 0x8000).astype(np.int16)


parts = [rng.integers(-3000, 3000, 778).astype(np.int16) * 2]          # junk
for s in range(30):                                                    # old run (tag 4)
    parts.append(frame(s + 1000, 4, 0))
parts.append(frame(5000, 4, 0)[:2 * 100])                              # cut short at the stop
sweeps = 400                         # 4000 frames
total = sweeps * nh * F
gap = (1234, 7)                      # frames 1234..1240 lost
for a in range(total):
    if gap[0] <= a < gap[0] + gap[1]:
        continue
    parts.append(frame(a, 5, (a // F) % nh))
stream = np.concatenate(parts)

fs = FrameScan(freqs, rate, step, N, F)
fs.set_run(5)
k = 0
while k < len(stream):
    m = int(rng.integers(1, 3000)) * 2
    blk = stream[k:k + m]
    fs.feed(blk[0::2], blk[1::2])
    k += m
acc, mx, cnt = fs.take()
# the cut-short old frame keeps a valid header: it is read at full stride
# (stale) and swallows the first frame of the new run
assert fs.stale == 31, fs.stale
assert fs.gaps == gap[1], fs.gaps
assert fs.frames == total - gap[1] - 1, fs.frames
exp_cnt = (total - nh * F - gap[1]) / nh
assert abs(cnt.mean() - exp_cnt) < 1e-9 and cnt.min() >= cnt.max() - F, cnt
mean = acc / cnt[:, None]
ref_bin = (12000 * 2.0 ** (3 - 2)) ** 2
for e in range(nh):
    j = int(np.argmax(mean[e]))
    f = fs.freq_axis.reshape(nh, -1)[e, j]
    assert abs(f - (freqs[e] + tone[e] * rate / N)) < 1, (e, f)
    assert abs(mean[e, j] / ref_bin - 1) < 1e-6 and abs(mx[e, j] / ref_bin - 1) < 1e-6
print("frames", fs.frames, "stale", fs.stale, "gaps", fs.gaps, "bad", fs.bad, "per-entry", cnt)

# sequence wrap: a long run past 65535 frames keeps the entries right
fs = FrameScan(freqs, rate, step, N, 1)
fs.set_run(1)
seqs = np.arange(65530, 65560)
for a in seqs:
    f = frame(int(a), 1, int(a) % nh)
    if a == seqs[0]:            # as if frame a - 1 had been the last one seen
        fs.abs_last, fs.seq_last = int(a) - 1, int(a - 1) & 0xFFFF
        fs.abs_min = fs.abs_max = int(a) - 1
        fs.frames = 1
    fs.feed(f[0::2], f[1::2])
acc, mx, cnt = fs.take()
for e in range(nh):
    assert int(np.argmax(acc[e])) == N // 2 + tone[e] - fs.sel[0], e
assert fs.gaps == 0

# a whole buffer of frames arriving late (seen on hardware): entries stay right
fs = FrameScan(freqs, rate, step, N, F)
fs.set_run(5)
order = list(range(0, 40)) + list(range(48, 80)) + list(range(40, 48)) + list(range(80, 400))
for a in order:
    f = frame(a, 5, (a // F) % nh)
    fs.feed(f[0::2], f[1::2])
acc, mx, cnt = fs.take()
assert fs.gaps == 0 and fs.late == 8 and fs.frames == 400, (fs.gaps, fs.late, fs.frames)
for e in range(nh):
    assert int(np.argmax(acc[e])) == N // 2 + tone[e] - fs.sel[0], e
print("PASS")
