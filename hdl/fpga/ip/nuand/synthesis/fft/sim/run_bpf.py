"""Bit-exact check of fft_bpf against bpf_model (irregular ce, two channels)."""
import numpy as np, subprocess, os, sys
import bpf_model as bm
HERE = os.path.dirname(os.path.abspath(__file__))

def case(name, f0, bw, amp, seed, maxgap):
    rng = np.random.default_rng(seed)
    n = 3000
    x = [np.clip(np.round(rng.normal(size=n)*amp), -2048, 2047) + 1j*np.clip(np.round(rng.normal(size=n)*amp), -2048, 2047)
         for _ in range(2)]
    if name == "fullscale":    # saturating: square wave at full scale
        x[0] = np.where((np.arange(n)//7) % 2, 2047, -2048) * (1+1j)
    gr, gi = bm.design(f0, bw)
    gap = rng.integers(0, maxgap+1, n)
    np.savetxt(os.path.join(HERE, "coefs_bpf.txt"), np.stack([gr, gi], 1), fmt="%d")
    np.savetxt(os.path.join(HERE, "stim_bpf.txt"),
               np.stack([x[0].real, x[0].imag, x[1].real, x[1].imag, gap], 1), fmt="%d")
    subprocess.run(["ghdl", "-r", "--std=08", "tb_fft_bpf", "--ieee-asserts=disable"],
                   cwd=HERE, check=True, capture_output=True)
    out = np.loadtxt(os.path.join(HERE, "out_bpf.txt"), dtype=np.int64)
    D = bm.latency()
    ok = True
    for ch in range(2):
        ref = bm.filt(x[ch], gr, gi)
        got = out[:, 2*ch] + 1j*out[:, 2*ch+1]
        # dout after ce k = filter output for input k-D (zeros before)
        exp = np.concatenate([np.zeros(D), ref[:n-D]])
        bad = np.count_nonzero(got != exp)
        ok &= bad == 0
        print(f"{name:10s} ch{ch}: f0={f0:+.3f} bw={bw:.3f} gaps<= {maxgap}: {bad} mismatches / {n}")
    return ok

ok = True
ok &= case("noise",     -0.30, 0.10, 400, 1, 0)
ok &= case("gaps",       0.17, 0.05, 600, 2, 3)
ok &= case("wide",       0.00, 0.80, 700, 3, 1)
ok &= case("fullscale",  0.25, 0.30, 100, 4, 2)
sys.exit(0 if ok else 1)
