"""Stimulus generation, GHDL run and checking of fft_rx against numpy."""
import numpy as np, subprocess, sys, os
import bpf_model as bm
HERE = os.path.dirname(os.path.abspath(__file__))
# FFT_TB=tb_fft_cdc runs the same cases through fft_rx_cdc (two clocks)
TB = os.environ.get("FFT_TB", "tb_fft_rx")
LMAX = 12
BINS = {}   # name -> [(ch, hw bins)] for extra checks

def bh(n):
    p = 2*np.pi*np.arange(n)/n
    return 0.35875 - 0.48829*np.cos(p) + 0.14128*np.cos(2*p) - 0.01168*np.cos(3*p)

def stimulus(nsamp, seed):
    rng = np.random.default_rng(seed)
    t = np.arange(nsamp)
    # ch0: strong tone + weak tone (-60 dB) + noise ; ch1: chirp-ish + noise
    x0 = 1500*np.exp(2j*np.pi*0.1234567*t) + 1.5*np.exp(-2j*np.pi*0.31*t)
    x0 += (rng.normal(size=nsamp) + 1j*rng.normal(size=nsamp)) * 2
    x1 = 900*np.exp(2j*np.pi*(0.05*t + 1e-6*t*t)) + 300*np.exp(2j*np.pi*-0.2*t)
    x1 += (rng.normal(size=nsamp) + 1j*rng.normal(size=nsamp)) * 4
    q = lambda x: (np.clip(np.round(x.real), -2048, 2047) + 1j*np.clip(np.round(x.imag), -2048, 2047))
    return q(x0), q(x1)

def parse(out, n, eight, ch):
    """Return list of (seq, exponent, info, bins[N]) from one stream."""
    v = out[:, 2*ch] + 1j*out[:, 2*ch+1]
    frames = []
    H = 4 if eight else 2
    for f in range(len(v)//n):
        w = v[f*n:(f+1)*n]
        if eight:
            raw = out[f*n:(f+1)*n, 2*ch:2*ch+2]
            assert np.all(raw % 16 == 0), "8-bit words must sit in bits 11..4"
            b = (raw >> 4) & 0xFF
            assert b[0,0] == 0xF0 and b[0,1] == 0x0F, "magic"
            seq = b[1,0] | (b[1,1] << 8)
            i2, q2 = b[2]; assert (b[3,0] == (~(b[1,0]^i2)) & 0xFF) and (b[3,1] == (~(b[1,1]^q2)) & 0xFF), "check"
            e = q2 & 0x1F; log2n = i2 >> 4
            m = raw.astype(np.int64) >> 4          # arithmetic shift keeps the sign
            bins = m[:,0] + 1j*m[:,1]
        else:
            w16 = out[f*n:(f+1)*n, 2*ch:2*ch+2].astype(np.int64)
            assert (w16[0,0] & 0xFFFF) == 0xF00F, "magic"
            seq = w16[0,1] & 0xFFFF; h1 = w16[1,0] & 0xFFFF
            assert (w16[1,1] & 0xFFFF) == (~(seq ^ h1)) & 0xFFFF, "check"
            e = h1 & 0x1F; log2n = (h1 >> 8) & 0xF; assert h1 >> 12 == 0xA
            bins = w16[:,0] + 1j*w16[:,1]
        assert 2**log2n == n, (log2n, n)
        frames.append((seq, e, H, bins * 2.0**e / 4.0))   # FRAC_BITS = 2
    return frames

def run(name, log2n, win, decim, eight=0, wb=0, nframes=6, bpf=None):
    n = 2**log2n
    nsamp = n*nframes
    x0, x1 = stimulus(nsamp, log2n + 7*win)
    stim = os.path.join(HERE, f"stim_{name}.txt"); res = os.path.join(HERE, f"out_{name}.txt")
    if wb:   # one channel x0, consecutive sample pairs per line
        a = x0.reshape(-1, 2)
        rows = np.stack([a[:,0].real, a[:,0].imag, a[:,1].real, a[:,1].imag], 1)
    else:
        rows = np.stack([x0.real, x0.imag, x1.real, x1.imag], 1)
    np.savetxt(stim, rows, fmt="%d")
    cfg = (LMAX - log2n) | (win << 3) | (decim << 4)
    cmd = ["ghdl", "-r", "--std=08", TB, f"-gCFG={cfg}", f"-gSTIM={stim}", f"-gRESULT={res}",
           f"-gEIGHT={eight}", f"-gWB={wb}", "--ieee-asserts=disable"]
    if bpf is not None:   # (f0, bw) in cycles/sample of the FFT input stream
        gr, gi = bm.design(*bpf)
        coefs = os.path.join(HERE, f"coefs_{name}.txt")
        np.savetxt(coefs, np.stack([gr, gi], 1), fmt="%d")
        cmd += ["-gBPF=1", f"-gCOEFS={coefs}"]
        # the core sees the filter output, D samples late (zeros before)
        D = bm.latency()
        x0 = np.concatenate([np.zeros(D), bm.filt(x0, gr, gi)[:nsamp-D]])
        x1 = np.concatenate([np.zeros(D), bm.filt(x1, gr, gi)[:nsamp-D]])
    if TB == "tb_fft_cdc":   # rx 245.76 MHz; pair mode is limited to 61.44 M/slot
        cmd.append(f"-gVALID_DIV={4 if wb else 2}")
        cmd.insert(3, "-frelaxed")
    subprocess.run(cmd, cwd=HERE, check=True, capture_output=True)
    out = np.loadtxt(res, dtype=np.int64, ndmin=2)
    if wb:   # each output line = (bin 2m, bin 2m+1) of the one wideband channel
        o = out
        out = np.zeros((2*len(o), 4), dtype=np.int64)
        out[0::2, :2] = o[:, :2]; out[1::2, :2] = o[:, 2:]
    chans = [x0] if wb else [x0, x1]
    w = bh(n) if win else np.ones(n)
    results = []
    for ch, x in enumerate(chans):
        frames = parse(out, n, eight, ch)
        assert len(frames) > 0, "no frames"
        for seq, e, H, bins in frames:
            if decim: assert seq % (4**decim) == 0, "decimation"
            ref = np.fft.fftshift(np.fft.fft(x[seq*n:(seq+1)*n] * w))
            err = bins[H:] - ref[H:]
            sqnr = 10*np.log10(np.sum(abs(ref[H:])**2) / np.sum(abs(err)**2))
            # ideal: exact FFT rounded to the same output grid (LSB = 2^e/4)
            lsb = 2.0**e / 4.0
            ideal = (np.round(ref.real/lsb) + 1j*np.round(ref.imag/lsb)) * lsb
            sq_ideal = 10*np.log10(np.sum(abs(ref[H:])**2) / np.sum(abs(ideal[H:]-ref[H:])**2))
            # error beyond ideal rounding, in output LSB rms
            extra = np.sqrt(max(np.mean(abs(err)**2) - np.mean(abs(ideal[H:]-ref[H:])**2), 0)) / lsb
            results.append((ch, seq, e, sqnr, sq_ideal, extra))
            BINS.setdefault(name, []).append((ch, bins))
    worst = min(r[3] for r in results)
    gap = max(r[4] - r[3] for r in results)
    extra = max(r[5] for r in results)
    if bpf is not None: name_bpf = f"bpf {bpf[0]:+.2f}/{bpf[1]:.2f}"
    print(f"| {n} | {'BH' if win else 'rect'} | {4**decim} | {'8' if eight else '16'} | {'pair' if wb else 'lockstep x2'}{' + ' + name_bpf if bpf else ''} "
          f"| {len(results)} | {min(r[2] for r in results)}-{max(r[2] for r in results)} | {worst:.1f} | {gap:.2f} | {extra:.2f} |")
    return worst, results

if __name__ == "__main__":
    pass
    cases = [("n4096_bh", 12, 1, 0), ("n4096_rect", 12, 0, 0), ("n1024_bh_d4", 10, 1, 1),
             ("n256_bh", 8, 1, 0), ("n64_rect", 6, 0, 0)]
    for c in cases: run(*c)
    run("n4096_bh_8b", 12, 1, 0, eight=1)
    run("n1024_wb_8b", 10, 1, 0, eight=1, wb=1)
    run("n4096_wb_16b", 12, 1, 0, eight=0, wb=1)
    # band-pass in front of the FFT: checked against FFT(bit-exact filter model)
    run("n4096_bh_bpf", 12, 1, 0, bpf=(-0.30, 0.10))
    run("n1024_rect_bpf_d4", 10, 0, 1, bpf=(0.12, 0.05))
    run("n4096_bh_8b_bpf", 12, 1, 0, eight=1, bpf=(0.20, 0.30))
    run("n4096_wb_16b_bpf", 12, 1, 0, wb=1, bpf=(-0.25, 0.15))
    # stop-band rejection seen by the FFT: ch0's 1500-LSB tone at +0.1235 is
    # outside a -0.30 +/- 0.05 band; ch0's 1.5-LSB tone at -0.31 is inside it
    _, rb = run("rej_off", 12, 1, 0)
    _, ra = run("rej_on",  12, 1, 0, bpf=(-0.30, 0.10))
    def tone_db(name, f):
        n = 4096; k = int(round(n/2 + f*n))
        p = [np.sum(abs(b[k-6:k+7])**2) for ch, b in BINS[name][1:] if ch == 0]   # skip frame 0 (filter fill)
        return 10*np.log10(np.mean(p))
    rej = tone_db("rej_off", 0.1234567) - tone_db("rej_on", 0.1234567)
    pas = tone_db("rej_off", -0.31) - tone_db("rej_on", -0.31)
    print(f"stop-band tone (+0.1235) rejected by {rej:.1f} dB; pass-band tone (-0.31) changed by {pas:+.2f} dB")
    assert rej > 60, rej
    assert abs(pas) < 1.0, pas
