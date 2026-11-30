#!/usr/bin/env python3
"""Bit-exact check of a hardware capture against the model.

    bladeRF-chan-rx -t -M 64 -n 20000 -R raw.bin -T taps.txt [...]
    python3 hw_check.py raw.bin taps.txt

The capture must use the test source (-t): the core restarts when CTRL is
written and the xorshift32 sequence starts again, so frame m of the stream
is the model's frame m. Every received frame is located by its header,
its absolute frame number is unwrapped from the 16-bit (8-bit for SC8)
counter, and its words are compared with the model. Frame-number gaps are
reported (they are lost frames: decimation, FPGA drops, or USB overflow).
"""
import sys
import numpy as np
import pfb_model as pm


def main(raw, taps):
    hdr = open(taps).readline().split()
    ctrl = int(hdr[2], 16)
    log2m = int(hdr[4])
    eight = int(hdr[6])
    sel = [int(v) for v in hdr[8:]] or None
    h = np.loadtxt(taps, dtype=np.int64, comments="#")
    M, D = 1 << log2m, 1 << (log2m - 1)
    pair = bool(ctrl >> 5 & 1)
    test = bool(ctrl >> 7 & 1)
    shift = ctrl >> 8 & 15
    decim = ctrl >> 12 & 15
    assert test, "capture must use the test source (-t)"
    if eight:
        r = np.fromfile(raw, np.int8).astype(np.int64).reshape(-1, 2) << 4
    else:
        r = np.fromfile(raw, np.int16).astype(np.int64).reshape(-1, 2)
    smp = r[:, 0] + 1j * r[:, 1]
    flen = M if sel is None else len(sel) + 1 + (1 if pair and len(sel) % 2 == 0 else 0)
    step = 1 if sel is not None else 1 << decim

    # locate frames
    def is_hdr(v):
        i = int(v.real)
        if eight:
            return i == (0xC5 - 256) << 4
        return (i >> 8) & 0xFF == 0xC5 and (i & 7) == log2m - 3
    pos = next(k for k in range(len(smp)) if is_hdr(smp[k]))
    frames = []
    prev = None
    bad = 0
    while pos + flen <= len(smp):
        if not is_hdr(smp[pos]):
            bad += 1
            pos += 1
            while pos < len(smp) and not is_hdr(smp[pos]):
                pos += 1
            prev = None
            continue
        q = int(smp[pos].imag)
        if eight:
            c = (q >> 4) & 0xFF
            m = c if prev is None else prev + ((c - prev) & 0xFF)
        else:
            c = q & 0xFFFF
            m = c if prev is None else prev + ((c - prev) & 0xFFFF)
        frames.append((m, pos))
        prev = m
        pos += flen
    if not frames:
        sys.exit("no frames found")
    m_last = frames[-1][0]
    n = (m_last + 1) * D + pm.T * M
    print(f"{len(frames)} frames (m {frames[0][0]}..{m_last}), {bad} resyncs; "
          f"running the model over {n} samples ...")
    x = pm.xorshift(n)
    Y, zs = pm.channelize(x, h, log2m)
    lost = mism = 0
    for idx, (m, p) in enumerate(frames):
        gap = m - frames[idx - 1][0] if idx else step
        drop = int(gap > step)
        lost += gap // step - 1 if idx else 0
        ref = pm.frame_samples(Y[m], m, log2m, shift, bool(eight), sel, zs[m], drop, pair)
        got = smp[p:p + flen]
        if not np.array_equal(ref, got):
            mism += 1
            if mism <= 5:
                b = np.nonzero(ref != got)[0]
                print(f"frame {m}: {len(b)} mismatches, e.g. [{b[0]}] hw {got[b[0]]} model {ref[b[0]]}")
    print(f"compared {len(frames)} frames: {mism} mismatching, {lost} lost, {bad} header resyncs")
    sys.exit(1 if mism or bad else 0)


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(sys.argv[1], sys.argv[2])
