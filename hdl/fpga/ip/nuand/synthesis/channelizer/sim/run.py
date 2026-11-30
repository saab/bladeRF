"""GHDL regression of chan_rx_cdc against the bit-exact model (pfb_model.py).

Every output frame is located by its header, keyed by its frame counter and
compared word for word with the model's frame. Frame-counter gaps must match
the decimation (or set the header's drop flag), and the DROP / OUT counters
read back over Wishbone must agree with what was received.
"""
import os
import subprocess
import sys
import numpy as np
import pfb_model as pm

HERE = os.path.dirname(os.path.abspath(__file__))


def stimulus(n, seed):
    rng = np.random.default_rng(seed)
    t = np.arange(n)
    x0 = 1200 * np.exp(2j * np.pi * 0.0712 * t) + 300 * np.exp(-2j * np.pi * 0.3301 * t)
    x0 += (rng.normal(size=n) + 1j * rng.normal(size=n)) * 20
    x1 = 900 * np.exp(2j * np.pi * (-0.21 * t + 2e-6 * t * t)) + 60 * np.exp(2j * np.pi * 0.45 * t)
    x1 += (rng.normal(size=n) + 1j * rng.normal(size=n)) * 8
    q = lambda x: np.clip(np.round(x.real), -2048, 2047) + 1j * np.clip(np.round(x.imag), -2048, 2047)
    return q(x0), q(x1)


def s16(v):
    v = int(v) & 0xFFFF
    return v - 65536 if v & 0x8000 else v


def run(name, log2m, sel=None, pair=False, eight=False, shift=None, decim=0,
        test=False, rx2=False, nfr=8, valid_div=2, gain=0, expect_drops=False):
    M = 1 << log2m
    D = M // 2
    h = pm.design(log2m)
    if shift is None:
        shift = max(0, pm.unity_shift(h) - gain + (4 if eight else 0))
    n = (nfr + 4) * D + pm.T * M + 128
    x0, x1 = stimulus(n, log2m * 7 + len(name))
    x = pm.xorshift(n) if test else (x1 if rx2 else x0)
    K = len(sel) if sel is not None else 1
    ctrl = (1 | ((log2m - 3) << 1) | ((sel is not None) << 4) | (pair << 5) | (rx2 << 6)
            | (test << 7) | (shift << 8) | (decim << 12) | ((K - 1) << 16))
    lst = list(sel or []) + [0] * (8 - K if sel is not None else 8)

    f = lambda p: os.path.join(HERE, f"{p}_{name}.txt")
    with open(f("cfg"), "w") as fh:
        fh.write(f"{ctrl}\n{' '.join(str(v) for v in lst)}\n")
        for adr, val in pm.tap_words(h, log2m):
            fh.write(f"{adr // 4} {s16(val)} {s16(val >> 16)}\n")
    np.savetxt(f("stim"), np.stack([x0.real, x0.imag, x1.real, x1.imag], 1), fmt="%d")
    cmd = ["ghdl", "-r", "--std=08", "-frelaxed", "tb_chan_cdc",
           f"-gCFG={f('cfg')}", f"-gSTIM={f('stim')}", f"-gRESULT={f('out')}",
           f"-gREGS={f('regs')}", f"-gVALID_DIV={valid_div}", f"-gEIGHT={int(eight)}",
           "--ieee-asserts=disable"]
    p = subprocess.run(cmd, cwd=HERE, capture_output=True, text=True)
    if p.returncode:
        print(p.stdout[-2000:], p.stderr[-2000:])
        raise SystemExit(f"{name}: simulation failed")
    out = np.loadtxt(f("out"), dtype=np.int64, ndmin=2)
    regs = np.loadtxt(f("regs"), dtype=np.int64, ndmin=1)

    # sample stream
    if pair:
        smp = np.empty(2 * len(out), dtype=np.complex128)
        smp[0::2] = out[:, 0] + 1j * out[:, 1]
        smp[1::2] = out[:, 2] + 1j * out[:, 3]
    else:
        smp = out[:, 0] + 1j * out[:, 1]
    flen = M if sel is None else K + 1 + (1 if pair and (K + 1) % 2 else 0)
    assert len(smp) % flen == 0, (len(smp), flen)

    Y, zs = pm.channelize(x, h, log2m)
    step = 1 if sel is not None else 1 << decim
    prev = None
    nframes = drops = 0
    for fi in range(len(smp) // flen):
        fr = smp[fi * flen:(fi + 1) * flen]
        hi, hq = int(fr[0].real), int(fr[0].imag)
        if eight:
            assert hi == (0xC5 - 256) << 4 and hq % 16 == 0, f"{name}: bad header {hi:#x}"
            lo8 = (hq >> 4) & 0xFF
            m = lo8 if prev is None else prev + ((lo8 - prev) & 0xFF)
            dflag = None
        else:
            assert (hi & 0xFF00) == 0xC500 or (hi & 0xFFFF) >> 8 == 0xC5, f"{name}: bad header {hi:#x}"
            assert (hi & 0x7) == log2m - 3
            m = hq & 0xFFFF if prev is None else prev + (((hq & 0xFFFF) - prev) & 0xFFFF)
            dflag = (hi >> 7) & 1
        gap = m + step if prev is None else m - prev    # first frame: expected m = 0
        assert gap % step == 0 and gap >= step, f"{name}: frame {m} after {prev}"
        lost = gap // step - 1
        if dflag is not None:
            assert dflag == (lost > 0), f"{name}: drop flag {dflag} with {lost} lost before frame {m}"
        drops += lost
        assert m < len(Y), f"{name}: frame {m} beyond the model ({len(Y)})"
        ref = pm.frame_samples(Y[m], m, log2m, shift, eight, sel, zs[m],
                               int(lost > 0), pair)
        bad = np.nonzero(ref != fr)[0]
        if len(bad):
            print(f"{name}: frame {m}: {len(bad)} mismatches, first at {bad[:8]}")
            for b in bad[:6]:
                print(f"   [{b}] hw {fr[b]}  model {ref[b]}")
            raise SystemExit(1)
        prev = m
        nframes += 1
    assert nframes >= (nfr // step if not expect_drops else 3), f"{name}: only {nframes} frames"
    assert regs[2] == nframes, f"{name}: OUT counter {regs[2]} vs {nframes}"
    assert regs[0] >= drops, f"{name}: DROP counter {regs[0]} < {drops}"
    if expect_drops:
        assert drops > 0, f"{name}: expected drops"
    else:
        assert drops == 0 and regs[0] == 0, f"{name}: unexpected drops ({drops}, {regs[0]})"
    sat_frames = sum(1 for m in range(len(Y)) if zs[m])
    print(f"| {name:24s} | M={M:4d} | {'sel' + str(K) if sel is not None else 'all'} "
          f"| {'pair' if pair else 'single'} | {'SC8' if eight else 'SC16'} | shift {shift:2d} "
          f"| decim {1 << decim:2d} | frames {nframes:3d} | dropped {drops:3d} "
          f"| SAT {regs[1]:5d} | OK")


CASES = {
    "m3_all_pair_test":   dict(log2m=3, pair=True, test=True, nfr=40, valid_div=4),
    "m4_all_single_d4":   dict(log2m=4, decim=2, nfr=24, valid_div=2),
    "m6_all_pair_rx2":    dict(log2m=6, pair=True, rx2=True, nfr=12, valid_div=4),
    "m6_all_single_8b_d4": dict(log2m=6, eight=True, decim=2, nfr=16, valid_div=2),
    "m7_sel5_pair":       dict(log2m=7, sel=[0, 9, 64, 127, 33], pair=True, nfr=12, valid_div=2),
    "m5_sel8_single_8b":  dict(log2m=5, sel=[16, 0, 1, 31, 2, 30, 5, 5], eight=True, nfr=16, valid_div=2),
    "m8_sel1_single_test": dict(log2m=8, sel=[200], test=True, nfr=10, valid_div=2),
    "m6_all_sat":         dict(log2m=6, pair=True, gain=6, nfr=10, valid_div=4),
    "m6_all_single_drop": dict(log2m=6, nfr=20, valid_div=2, expect_drops=True),
    "m10_all_pair_test":  dict(log2m=10, pair=True, test=True, nfr=5, valid_div=4),
    "m10_sel3_single":    dict(log2m=10, sel=[1023, 0, 517], nfr=5, valid_div=2),
}

if __name__ == "__main__":
    names = sys.argv[1:] or list(CASES)
    for nm in names:
        run(nm, **CASES[nm])
    print("all channelizer cases passed")
