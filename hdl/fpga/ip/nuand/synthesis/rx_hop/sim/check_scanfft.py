"""Checks out_scanfft.txt from tb_scanfft: FFT frames of N = 64 at a fixed
stride, header tag = run count, sequence from 0 in every run, and the tone of
each frame is the one of hop entry (seq // F) % NE."""
import sys

import numpy as np

N, F, NE, HDR = 64, 2, 3, 2
TONE = [5, -9, 17]
RUNS = (30, 20)                     # hops per run in the testbench

d = np.loadtxt(sys.argv[1] if len(sys.argv) > 1 else "out_scanfft.txt", dtype=np.int64)
i, q = d[:, 0] & 0xFFFF, d[:, 1] & 0xFFFF
# frames are found by their header: stopping a run clears the FFT output
# FIFO, which can cut the last frame of a run short
starts = [k for k in range(len(d) - 1)
          if i[k] == 0xF00F and (~(q[k] ^ i[k + 1])) & 0xFFFF == q[k + 1]]
runs, cur, last_seq, cut = [], None, None, 0
for n, k in enumerate(starts):
    end = starts[n + 1] if n + 1 < len(starts) else len(d)
    if end - k != N:
        assert end - k < N, f"frame at word {k} is {end - k} words"
        cut += 1
        continue
    hi, hq = i[k:k + N], q[k:k + N]
    seq, h1 = hq[0], hi[1]
    assert (h1 >> 8) & 0xF == 6, "log2N"
    tag, exp = h1 >> 12, h1 & 0x1F
    if cur is None or tag != cur:
        assert seq == 0, f"word {k}: run starts at seq {seq}"
        if cur is not None:
            assert tag == (cur + 1) % 16, "run tag not incremented"
        runs.append(0)
        cur = tag
    else:
        assert seq == last_seq + 1, f"word {k}: seq {seq} after {last_seq}"
    last_seq = seq
    runs[-1] += 1
    x = (d[k + HDR:k + N, 0] + 1j * d[k + HDR:k + N, 1]) * 2.0 ** exp
    p = np.abs(x)
    b = int(np.argmax(p)) + HDR - N // 2           # fftshifted: first bin is -N/2
    e = (seq // F) % NE
    assert b == TONE[e], f"word {k} seq {seq}: peak at bin {b}, hop entry {e} has {TONE[e]}"
    # the unsettled samples (previous entry's tone) must not be in the window
    prev = TONE[(e - 1) % NE] - HDR + N // 2
    assert p[prev] < p.max() * 1e-2, f"word {k}: previous hop's tone leaks in"
print("frames per run:", runs, "cut short at a stop:", cut)
for got, hops in zip(runs, RUNS):
    # the last frames are still in the FFT pipeline (it only advances on input)
    # when the stop clears it
    assert hops * F - 2 * F - 1 <= got <= hops * F, f"{got} frames for {hops} hops"
assert len(runs) == 2, "two runs expected"
print("PASS")
