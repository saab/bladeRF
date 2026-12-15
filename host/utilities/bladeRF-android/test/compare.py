#!/usr/bin/env python3
"""Runs the app's native processing (built for the PC from native_test.cpp)
side by side with the Python viewers' code on the same synthetic input:

  FrameParser  (fft frames, 16-bit and 8-bit)  vs bladerf_fft_view.FrameParser
  FrameScan    (test_scanfft_proc.py's stream) vs scanfft_proc.FrameScan

  g++ -O2 -std=c++17 -shared -fPIC -o libbvtest.so native_test.cpp \\
      ../app/src/main/cpp/{fft_acq,scan_acq,common}.cpp \\
      -I../../../libraries/libbladeRF/include -lbladeRF
  python3 compare.py ./libbvtest.so
"""
import ctypes as C
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
UT = os.path.join(HERE, "..", "..")
for d in ("bladeRF-fft-rx/viewer", "bladeRF-scanfft/viewer", "viewer-common"):
    sys.path.insert(0, os.path.join(UT, d))
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import scanfft_proc  # noqa: E402
import bladerf_fft_view as fv  # noqa: E402

lib = C.CDLL(sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "libbvtest.so"))
P_ = C.c_void_p
dp = np.ctypeslib.ndpointer(np.float64, flags="C")
i64 = np.ctypeslib.ndpointer(np.int64, flags="C")
i32 = np.ctypeslib.ndpointer(np.int32, flags="C")
i16 = np.ctypeslib.ndpointer(np.int16, flags="C")
lib.fp_new.restype = P_
lib.fp_new.argtypes = [C.c_int, C.c_int]
lib.fp_feed.argtypes = [P_, i32, i32, C.c_int, C.c_int, dp, dp, i64]
lib.fs_new.restype = P_
lib.fs_new.argtypes = [dp, C.c_int, C.c_double, C.c_double, C.c_int, C.c_int, C.c_int]
lib.fs_set_run.argtypes = [P_, C.c_int]
lib.fs_feed.argtypes = [P_, i16, C.c_int]
lib.fs_k.argtypes = [P_]
lib.fs_take.argtypes = [P_, dp, dp, i64, i64]

fails = []


def check(cond, what):
    print(("  ok   " if cond else "  FAIL ") + what)
    if not cond:
        fails.append(what)


# ---------------------------------------------------------------------------
# FrameParser
# ---------------------------------------------------------------------------
def fft_stream(n, eight, nfr, rng):
    """Frames with valid headers, junk in front, one corrupted header, one
    sequence gap, 16-bit sequence wrap."""
    hdr = 4 if eight else 2
    words = []
    words.append((rng.integers(-100, 100, 333), rng.integers(-100, 100, 333)))
    log2n = int(np.log2(n))
    seq = 65530
    for f in range(nfr):
        if f == 40:
            seq += 3                               # gap of 3 frames
        exp = int(rng.integers(2, 6))
        lim = 127 if eight else 2047
        i = rng.integers(-lim, lim + 1, n)
        q = rng.integers(-lim, lim + 1, n)
        s = seq & 0xFFFF
        if not eight:
            h1 = (0xA << 12) | (log2n << 8) | exp
            i[0], q[0] = 0xF00F, s
            i[1], q[1] = h1, (~(s ^ h1)) & 0xFFFF
            if f == 70:
                q[1] ^= 0x10                       # corrupted check word
            i, q = ((i + 0x8000) % 0x10000 - 0x8000), ((q + 0x8000) % 0x10000 - 0x8000)
        else:
            s0, s1 = s & 0xFF, s >> 8
            i2, q2 = (log2n << 4), (0x5 << 5) | exp
            i[0], q[0] = 0xF0, 0x0F
            i[1], q[1] = s0, s1
            i[2], q[2] = i2, q2
            i[3], q[3] = (~(s0 ^ i2)) & 0xFF, (~(s1 ^ q2)) & 0xFF
            if f == 70:
                i[3] ^= 0x10
            i, q = ((i + 0x80) % 0x100 - 0x80), ((q + 0x80) % 0x100 - 0x80)
        words.append((i, q))
        seq += 1
    i = np.concatenate([w[0] for w in words]).astype(np.int32)
    q = np.concatenate([w[1] for w in words]).astype(np.int32)
    return i, q


def frame_parser(eight):
    rng = np.random.default_rng(7)
    n = 256
    i, q = fft_stream(n, eight, 200, rng)
    hdr = 4 if eight else 2
    py = fv.FrameParser(n, eight)
    cp = lib.fp_new(n, int(eight))
    ps_py, pm_py = np.zeros(n - hdr), np.zeros(n - hdr)
    ps_c, pm_c = np.zeros(n - hdr), np.zeros(n - hdr)
    nfr_py = nfr_c = 0
    st = np.zeros(3, np.int64)
    k = 0
    while k < len(i):
        m = int(rng.integers(1, 900))
        bi, bq = np.ascontiguousarray(i[k:k + m]), np.ascontiguousarray(q[k:k + m])
        s, nf, _, _, mx = py.feed(bi, bq, 1)
        ps_py += s
        np.maximum(pm_py, mx, out=pm_py)
        nfr_py += nf
        nfr_c += lib.fp_feed(cp, bi, bq, len(bi), 1, ps_c, pm_c, st)
        k += m
    name = "8-bit" if eight else "16-bit"
    check(nfr_py == nfr_c, f"FrameParser {name}: frames {nfr_c} (python {nfr_py})")
    check(int(st[0]) == py.bad and int(st[1]) == py.gaps,
          f"FrameParser {name}: bad {st[0]} gaps {st[1]} (python {py.bad}, {py.gaps})")
    check(np.allclose(ps_c, ps_py, rtol=1e-5) and np.allclose(pm_c, pm_py, rtol=1e-6),
          f"FrameParser {name}: power sums and maxima match")


# ---------------------------------------------------------------------------
# FrameScan: test_scanfft_proc.py's stream
# ---------------------------------------------------------------------------
def frame_scan():
    rate, step, N, F = 61.44e6, 50e6, 256, 2
    nh = 5
    freqs = 2e9 + (np.arange(nh) + 0.5) * step
    tone = [-90, -30, 0, 40, 100]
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

    parts = [rng.integers(-3000, 3000, 778).astype(np.int16) * 2]
    for s in range(30):
        parts.append(frame(s + 1000, 4, 0))
    parts.append(frame(5000, 4, 0)[:2 * 100])
    total = 400 * nh * F
    gap = (1234, 7)
    for a in range(total):
        if gap[0] <= a < gap[0] + gap[1]:
            continue
        parts.append(frame(a, 5, (a // F) % nh))
    # a whole buffer late, as seen on hardware
    late = [frame(a, 5, (a // F) % nh) for a in range(total, total + 40)]
    parts += late[:10] + late[20:] + late[10:20]
    stream = np.concatenate(parts)

    py = scanfft_proc.FrameScan(freqs, rate, step, N, F)
    py.set_run(5)
    cs = lib.fs_new(np.ascontiguousarray(freqs), nh, rate, step, N, F, 1)
    lib.fs_set_run(cs, 5)
    k = 0
    while k < len(stream):
        m = int(rng.integers(1, 3000)) * 2
        blk = np.ascontiguousarray(stream[k:k + m])
        py.feed(blk[0::2], blk[1::2])
        lib.fs_feed(cs, blk, len(blk) // 2)
        k += m
    acc, mx, cnt = py.take()
    kk = lib.fs_k(cs)
    acc_c, mx_c = np.zeros((nh, kk)), np.zeros((nh, kk))
    cnt_c, st = np.zeros(nh, np.int64), np.zeros(6, np.int64)
    lib.fs_take(cs, acc_c, mx_c, cnt_c, st)
    check(kk == py.k, f"FrameScan: {kk} bins per hop (python {py.k})")
    names = ("bad", "gaps", "late", "stale", "frames", "used")
    got = dict(zip(names, (int(v) for v in st)))
    want = {n: int(getattr(py, n)) for n in names}
    check(got == want, f"FrameScan: counters {got} (python {want})")
    check(np.array_equal(cnt_c, cnt), f"FrameScan: frames per hop {cnt_c.tolist()} (python {cnt.tolist()})")
    check(np.allclose(acc_c, acc, rtol=1e-6) and np.allclose(mx_c, mx, rtol=1e-6),
          "FrameScan: per-hop power sums and maxima match")


frame_parser(False)
frame_parser(True)
frame_scan()
print("FAIL: " + "; ".join(fails) if fails else "PASS")
sys.exit(1 if fails else 0)
