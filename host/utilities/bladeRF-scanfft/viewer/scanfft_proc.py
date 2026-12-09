"""
scanfft_proc.py - turns the FFT frame stream of the bladeRF 2.0 micro
"scanfft" revision into per-hop spectra (numpy only, no hardware).

The FPGA hops the RX LO through n frequencies (rx_hop) and feeds the on-FPGA
FFT with exactly F x N samples per hop, taken after the settling time. The FFT
restarts with every hopper run, so in a run frame sequence number s is frame
s % F of hop s // F, at hop frequency (s // F) % n. The header nibble of
word1.I carries the run tag (CTRL[7:4]), so frames of an earlier run that are
still in flight are dropped.

Frame (16-bit mode, fftshifted, first bin -N/2):
  word0 = (0xF00F, seq)   word1 = (tag|log2N|win|decim|e, ~(seq ^ word1.I))
  bins 2..N-1: block floating point, value = word * 2^(e - FRAC_BITS)
"""
import numpy as np

HDR = 2
FRAC_BITS = 2
BH_GAIN = 0.35875           # coherent gain of the 4-term Blackman-Harris window


class FrameScan:
    def __init__(self, freqs, rate, step, n, frames, window=True):
        """freqs: hop centre frequencies (Hz); n: FFT size; frames: F, FFT
        frames per hop."""
        self.freqs = np.asarray(freqs, float)
        self.nh = len(self.freqs)
        self.rate, self.step, self.n, self.F = rate, step, int(n), int(frames)
        self.log2n = int(np.log2(self.n))
        off = (np.arange(self.n) - self.n // 2) * rate / self.n
        keep = (off >= -step / 2) & (off < step / 2)
        if keep[:HDR].any():
            raise ValueError("hop step reaches the header bins: it must be below the sample rate")
        self.sel = np.flatnonzero(keep)
        self.off = off[keep]
        self.k = len(self.sel)
        self.freq_axis = (self.freqs[:, None] + self.off[None, :]).ravel()
        cg = BH_GAIN if window else 1.0
        self.ref = (2048.0 * self.n * cg) ** 2
        self.ci = np.zeros(0, np.int32)
        self.cq = np.zeros(0, np.int32)
        self.locked = False
        self.bad = 0            # header checks failed while aligned (or a cut frame)
        self.gaps = 0           # frames missing in this run (sequence gaps)
        self.late = 0           # frames that arrived after later ones (USB buffer order)
        self.stale = 0          # frames of an earlier run, dropped
        self.frames = 0         # frames of this run
        self.used = 0           # frames accumulated (after the first sweep)
        self.tag = None
        self.clear()

    def set_run(self, tag):
        """A new hopper run with this tag: frames count from sequence 0."""
        self.tag = int(tag) & 0xF
        self.abs_last = None
        self.seq_last = None
        self.abs_min = self.abs_max = 0
        self.frames = 0
        self.gaps = 0
        self.clear()

    def clear(self):
        self.acc = np.zeros((self.nh, self.k))
        self.mx = np.zeros((self.nh, self.k))
        self.cnt = np.zeros(self.nh, np.int64)

    def take(self):
        """-> (sum of power, max power, frames) per hop entry since the last
        take: (nh, k), (nh, k), (nh,), power relative to the frame word scale
        (divide by ref for full scale). Resets the accumulators."""
        out = self.acc, self.mx, self.cnt
        self.clear()
        return out

    # ---- parsing
    def _headers(self, hi, hq):
        """(frames, 2) header words -> (magic, ok, seq, log2n, tag, exp)"""
        magic = (hi[:, 0] & 0xFFFF) == 0xF00F
        seq = hq[:, 0] & 0xFFFF
        h1 = hi[:, 1] & 0xFFFF
        ok = magic & (((~(seq ^ h1)) & 0xFFFF) == (hq[:, 1] & 0xFFFF))
        return magic, ok, seq, (h1 >> 8) & 0xF, h1 >> 12, h1 & 0x1F

    def _hunt(self, i, q, pos):
        """First valid header of this size at or after pos -> (k, None),
        else (None, carry_from)."""
        for k in np.flatnonzero((i[pos:] & 0xFFFF) == 0xF00F) + pos:
            if k + HDR > len(i):
                return None, k
            _, ok, _, log2n, _, _ = self._headers(i[k:k + HDR][None], q[k:k + HDR][None])
            if ok[0] and log2n[0] == self.log2n:
                return k, None
            if not ok[0]:
                self.bad += 1
        return None, max(pos, len(i) - (HDR - 1))

    def feed(self, i, q):
        """i, q: int16 words as received (SC16_Q11, one channel)."""
        i = np.concatenate([self.ci, i.astype(np.int32)])
        q = np.concatenate([self.cq, q.astype(np.int32)])
        n, L, pos, carry = self.n, len(i), 0, None
        while carry is None:
            if not self.locked:
                k, carry = self._hunt(i, q, pos)
                if k is None:
                    break
                pos, self.locked = k, True
            m = (L - pos) // n
            if m == 0:
                carry = pos
                break
            bi = i[pos:pos + m * n].reshape(m, n)
            bq = q[pos:pos + m * n].reshape(m, n)
            magic, ok, seq, log2n, tag, exp = self._headers(bi[:, :HDR], bq[:, :HDR])
            good = ok & (log2n == self.log2n)
            r = m if good.all() else int(np.argmin(good))
            if r:
                self._frames(bi[:r], bq[:r], seq[:r], tag[:r], exp[:r])
                pos += r * n
            if r < m:
                # lost alignment: a frame cut short when a run stopped, or garbage
                self.bad += 1
                self.locked = False
                pos += 1
        self.ci, self.cq = i[carry:], q[carry:]

    def _frames(self, bi, bq, seq, tag, exp):
        cur = tag == self.tag if self.tag is not None else np.zeros(len(tag), bool)
        self.stale += int((~cur).sum())
        if not cur.any():
            return
        bi, bq, seq, exp = bi[cur], bq[cur], seq[cur].astype(np.int64), exp[cur]
        # absolute frame number in the run: the sequence counts from 0 at its
        # start. Steps are taken signed (+-32768): on hardware a whole USB
        # buffer was seen to arrive a few buffers late, and its frames still
        # belong to their own hops.
        if self.abs_last is None:
            first = int(seq[0])
            top = -1
        else:
            first = self.abs_last + ((int(seq[0]) - self.seq_last + 32768) & 0xFFFF) - 32768
            top = self.abs_max
        steps = ((np.diff(seq) + 32768) & 0xFFFF) - 32768
        absf = first + np.concatenate(([0], np.cumsum(steps)))
        before = np.maximum.accumulate(np.concatenate(([top], absf[:-1])))
        self.late += int((absf <= before).sum())
        if self.abs_last is None:
            self.abs_min = int(absf.min())
        self.abs_last, self.seq_last = int(absf[-1]), int(seq[-1])
        self.abs_min = min(self.abs_min, int(absf.min()))
        self.abs_max = max(top, int(absf.max()))
        self.frames += len(absf)
        # frames missing from the span seen so far (late ones fill their gap)
        self.gaps = max(0, self.abs_max - self.abs_min + 1 - self.frames)

        hop = absf // self.F
        use = hop >= self.nh                 # the first sweep primes the tracking loops
        if not use.any():
            return
        if not use.all():
            bi, bq, exp, hop = bi[use], bq[use], exp[use], hop[use]
        cols = self.sel
        fi = bi[:, cols].astype(np.float32)
        fq = bq[:, cols].astype(np.float32)
        P = fi * fi
        P += fq * fq
        P *= (4.0 ** (exp - FRAC_BITS)).astype(np.float32)[:, None]
        e = hop % self.nh
        # consecutive frames of one hop share an entry: reduce each run of them
        starts = np.flatnonzero(np.concatenate(([True], hop[1:] != hop[:-1])))
        S = np.add.reduceat(P, starts, axis=0)
        M = np.maximum.reduceat(P, starts, axis=0)
        eg = e[starts]
        cnt = np.diff(np.concatenate((starts, [len(hop)])))
        # hops in order are consecutive entries: add slices of them (np.add.at
        # is far slower)
        cuts = np.concatenate(([0], np.flatnonzero(np.diff(eg) != 1) + 1, [len(eg)]))
        for a, b in zip(cuts[:-1], cuts[1:]):
            e0, e1 = int(eg[a]), int(eg[a]) + (b - a)
            self.acc[e0:e1] += S[a:b]
            np.maximum(self.mx[e0:e1], M[a:b], out=self.mx[e0:e1])
            self.cnt[e0:e1] += cnt[a:b]
        self.used += len(hop)
