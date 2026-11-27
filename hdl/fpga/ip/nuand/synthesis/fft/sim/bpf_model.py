"""Band-pass tap design (same algorithm as bladeRF-fft-rx) and a bit-exact
integer model of fft_bpf.vhd."""
import numpy as np

HALF = 31          # taps = 2*HALF+1
QF = 15            # coefficient fraction bits (Q15)
IN_W = 12

def design(f0, bw, half=HALF, beta=7.0):
    """Kaiser-windowed sinc low-pass of width bw shifted to f0 (both in
    cycles/sample, |f0| <= 0.5). Returns g[m] for m = 0..half as integer
    (gr, gi) pairs in Q15; full taps h[half+m] = g[m], h[half-m] = conj(g[m])."""
    m = np.arange(half + 1)
    fc = min(bw / 2.0, 0.5)
    lp = 2*fc*np.sinc(2*fc*m) * np.i0(beta*np.sqrt(1 - (m/(half+1))**2)) / np.i0(beta)
    lp /= lp[0] + 2*np.sum(lp[1:])                    # unity gain at the pass-band centre
    g = lp * np.exp(2j*np.pi*f0*m)
    q = lambda v: np.clip(np.round(v * 2**QF), -2**15, 2**15 - 1).astype(np.int64)
    gr, gi = q(g.real), q(g.imag)
    gi[0] = 0
    return gr, gi

def full_taps(gr, gi):
    g = gr + 1j*gi
    return np.concatenate([np.conj(g[:0:-1]), g])       # h[0..2*half]

def filt(x, gr, gi):
    """Exact fft_bpf output for complex integer input x (x[n<0] = 0)."""
    h = full_taps(gr, gi)
    hr, hi = h.real.astype(np.int64), h.imag.astype(np.int64)
    xr, xi = x.real.astype(np.int64), x.imag.astype(np.int64)
    ar = np.convolve(xr, hr)[:len(x)] - np.convolve(xi, hi)[:len(x)]
    ai = np.convolve(xi, hr)[:len(x)] + np.convolve(xr, hi)[:len(x)]
    rs = lambda a: np.clip((a + (1 << (QF-1))) >> QF, -2**(IN_W-1), 2**(IN_W-1) - 1)
    return rs(ar) + 1j*rs(ai)

def latency(half=HALF):
    """ce count from din to dout: delay line, pre-add, mult, combine, tree, out."""
    return 4 + int(np.ceil(np.log2(half + 1)))
