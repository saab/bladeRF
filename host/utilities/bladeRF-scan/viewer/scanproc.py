"""
scanproc.py - cuts the RX stream of the bladeRF "scan" revision into hops by
timestamp and turns each hop into spectra (numpy only, no hardware).

The FPGA hops the LO through n frequencies, one every `dwell` samples from
timestamp `start` on: hop h is at freq[h % n] from start + h * dwell. The
first `settle` samples of every hop are dropped (LO settling), then up to
`frames` FFTs of nfft samples are taken back to back. The first sweep (hops
0..n-1) is not used, as in bladeRF-scan.
"""
import numpy as np
from numpy.lib.stride_tricks import as_strided

try:
    import scipy.fft as _sf

    def _fft(x):
        return _sf.fft(x, axis=-1, workers=-1, overwrite_x=True)
except ImportError:                      # pragma: no cover
    def _fft(x):
        return np.fft.fft(x, axis=-1)

BH_GAIN = 0.35875                        # coherent gain of the 4-term Blackman-Harris


def blackman_harris(n):
    x = 2 * np.pi * np.arange(n) / n
    return (0.35875 - 0.48829 * np.cos(x) + 0.14128 * np.cos(2 * x)
            - 0.01168 * np.cos(3 * x)).astype(np.float32)


class ScanProcessor:
    def __init__(self, freqs, rate, step, dwell, settle, nfft, frames=0, start=0, window=True):
        """freqs: hop centre frequencies (Hz); dwell, settle in samples;
        frames: FFTs per hop (0 = as many as fit)."""
        self.freqs = np.asarray(freqs, float)
        self.n = len(self.freqs)
        self.rate, self.step = rate, step
        self.dwell, self.settle, self.nfft = int(dwell), int(settle), int(nfft)
        fit = (self.dwell - self.settle) // self.nfft
        if fit < 1:
            raise ValueError("dwell too short for the settling time plus one FFT")
        self.frames = fit if frames <= 0 else min(frames, fit)
        self.win = blackman_harris(self.nfft) if window else np.ones(self.nfft, np.float32)
        # bins of each hop that cover its own step: [-step/2, step/2)
        off = (np.arange(self.nfft) - self.nfft // 2) * rate / self.nfft
        keep = (off >= -step / 2) & (off < step / 2)
        self.sel = (np.flatnonzero(keep) + self.nfft // 2) % self.nfft   # unshifted bin numbers
        self.off = off[keep]
        self.k = len(self.sel)
        self.freq_axis = (self.freqs[:, None] + self.off[None, :]).ravel()
        self.ref = (2048.0 * self.nfft * (BH_GAIN if window else 1.0)) ** 2   # full-scale sinusoid
        self.lost = 0                    # samples missing in the stream (timestamp gaps)
        self.expect = None               # timestamp of the next sample
        self.restart(start)

    def restart(self, start):
        """New hop schedule from timestamp `start` (the hopper was rerun)."""
        self.start = int(start)
        self.buf = np.zeros(0, np.complex64)
        self.buf_rel = 0                 # sample number (from start) of buf[0]
        self.next_hop = 0
        self.hops_used = 0
        self.clear()

    def clear(self):
        self.acc = np.zeros((self.n, self.k))
        self.mx = np.zeros((self.n, self.k))
        self.cnt = np.zeros(self.n, np.int64)

    def take(self):
        """-> (mean power, max power) per bin since the last take, both
        (n, k) relative to full scale with NaN for hops not seen, and the
        number of FFT frames per hop frequency. Resets the accumulators."""
        cnt = self.cnt
        with np.errstate(invalid="ignore", divide="ignore"):
            mean = self.acc / (cnt[:, None] * self.frames) / self.ref
        mx = self.mx / self.ref
        mean[cnt == 0] = np.nan
        mx[cnt == 0] = np.nan
        self.clear()
        return mean, mx, cnt

    def feed(self, ts, iq):
        """ts: timestamp of the first sample; iq: int16 I/Q pairs (SC16 Q11)."""
        count = len(iq) // 2
        if self.expect is not None and ts != self.expect:
            if ts > self.expect:
                self.lost += ts - self.expect
            self.buf = np.zeros(0, np.complex64)      # no hop across a gap
            self.buf_rel = None
        self.expect = ts + count
        if ts + count <= self.start:
            self.expect = None          # count gaps only from the first hop on, as bladeRF-scan
            return
        if ts < self.start:
            iq = iq[2 * (self.start - ts):]
            count -= self.start - ts
            ts = self.start
        if self.buf_rel is None or len(self.buf) == 0:
            self.buf_rel = ts - self.start
            self.buf = np.zeros(0, np.complex64)
        old = len(self.buf)
        nb = np.empty(old + count, np.complex64)
        nb[:old] = self.buf
        nb[old:].view(np.float32)[:] = iq
        self.buf = nb
        self._process()

    def _process(self):
        d, s, need = self.dwell, self.settle, self.frames * self.nfft
        rel0 = self.buf_rel
        end = rel0 + len(self.buf)
        # skip hops whose window started before the buffer (after a gap)
        first = -(-(rel0 - s) // d)
        h0 = max(self.next_hop, first)
        h_end = (end - s - need) // d + 1 if end - s - need >= 0 else 0
        if h_end > h0:
            H = h_end - h0
            base = self.buf[h0 * d + s - rel0:]
            isz = base.itemsize
            x = as_strided(base, shape=(H, self.frames, self.nfft),
                           strides=(d * isz, self.nfft * isz, isz))
            # the first sweep (hops < n) only primes the tracking loops
            skip = max(0, min(self.n - h0, H))
            if skip < H:
                x = x[skip:]
                h0 += skip
                X = _fft(x * self.win)
                X = X[..., self.sel]
                P = X.real * X.real
                P += X.imag * X.imag                         # (H, frames, k)
                S, M = P[:, 0], P[:, 0]
                if self.frames > 1:      # elementwise is much faster than reduce over axis 1
                    S, M = S.copy(), M.copy()
                    for f in range(1, self.frames):
                        S += P[:, f]
                        np.maximum(M, P[:, f], out=M)
                # consecutive hops are consecutive table entries: add in runs
                h = h0
                while h < h_end:
                    e = h % self.n
                    r = min(self.n - e, h_end - h)
                    j = h - h0
                    self.acc[e:e + r] += S[j:j + r]
                    np.maximum(self.mx[e:e + r], M[j:j + r], out=self.mx[e:e + r])
                    self.cnt[e:e + r] += 1
                    h += r
                self.hops_used += h_end - h0
            self.next_hop = h_end
        else:
            self.next_hop = h0
        # keep from the next hop's settled part on
        cut = self.next_hop * d + s - rel0
        if cut >= len(self.buf):
            self.buf_rel, self.buf = end, np.zeros(0, np.complex64)
        elif cut > 0:
            self.buf_rel, self.buf = rel0 + cut, self.buf[cut:].copy()
