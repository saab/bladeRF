"""
pdw.py - pulse descriptor word (PDW) processor for the on-FPGA FFT stream.

The FFT gateware delivers consecutive, non-overlapping N-point frames, so the
stream is a time-frequency grid: one row per frame (N / rate seconds), one
column per bin (rate / N Hz). The processor works on that grid:

  1. Noise floor per bin: median of the frame powers over time, smoothed with
     an exponential time constant. A median ignores pulses with a duty cycle
     below 50 %, while steady carriers raise their own floor and drop out of
     detection after a while (CW suppression).
  2. Detection with hysteresis: a pulse needs at least one cell over
     floor x threshold (thr_db), and grows through the connected cells over
     floor x extension threshold (ext_db). Noise-like wideband signals (OFDM,
     spread spectrum) have random dips in every bin; a single threshold would
     cut one burst into dozens of fragments. Both thresholds are also applied
     to the block floating point quantum of each frame (in 8-bit mode the
     noise is often quantized to zero).
  3. Pulse extraction: connected regions (8-connectivity) form one pulse
     each. Strong cells up to 2 x merge_hz apart in frequency are bridged
     too. Pulses still on at the end of a block are carried into the next.
  4. PDW: per pulse
       toa   time of arrival, s (start of the first frame, stream time)
       pw    pulse width, s (frames x frame time)
       rf    power-weighted centre frequency, Hz
       bw    power-weighted bandwidth, Hz: sqrt(12) x the RMS spread of the
             pulse energy in frequency (the width of an equally wide flat
             spectrum; includes chirp/drift), at least one bin. Unlike the
             extent above threshold it does not grow with SNR. Window
             limited: a tone reads ~2.3 bins with Blackman-Harris
       pa    peak cell power, dBFS (same scale as the spectrum display)
       snr   peak power over the noise floor at that bin, dB
       nfr   number of frames
       dphi  RX1 - RX2 phase difference, degrees (2-channel MIMO only, NaN
             otherwise; uncalibrated, includes the fixed inter-channel offset)
       flags FLAG_CW: longer than the CW limit (reported once, truncated);
             FLAG_TRUNC: cut short by a stream gap or a configuration change

Resolution is one frame in time and one bin in frequency, so choose N for the
signals of interest (e.g. N=64 at 61.44 MSPS: 1.04 us, 960 kHz). With frame
decimation only 1 of 4^d frames is seen: short pulses are missed and pw is a
multiple of the visible frame spacing.

Thresholds: the noise power of a cell is exponentially distributed, so the
false alarm probability per cell over the median floor is 2^(-10^(thr/10)):
13 dB -> 1e-6, 15 dB -> 3e-10. With ~1e8 cells/s, 15 dB is a sane default.
"""
import numpy as np
from scipy import ndimage

PDW_DTYPE = np.dtype([("toa", "f8"), ("pw", "f8"), ("rf", "f8"), ("bw", "f8"),
                      ("pa", "f4"), ("snr", "f4"), ("nfr", "i4"), ("dphi", "f4"),
                      ("flags", "u1")])
FLAG_CW = 1
FLAG_TRUNC = 2
CSV_HEADER = "toa_s,pw_us,rf_hz,bw_hz,pa_dbfs,snr_db,frames,dphi_deg,flags"


def flag_text(f):
    return ("CW" if f & FLAG_CW else "") + ("T" if f & FLAG_TRUNC else "")


def csv_lines(pdws):
    lines = []
    for p in pdws:
        dphi = "" if np.isnan(p["dphi"]) else f"{p['dphi']:.1f}"
        lines.append(f"{p['toa']:.9f},{p['pw'] * 1e6:.3f},{p['rf']:.0f},{p['bw']:.0f},"
                     f"{p['pa']:.2f},{p['snr']:.2f},{p['nfr']},{dphi},{flag_text(int(p['flags']))}\n")
    return "".join(lines)


class _Pulse:
    """A pulse that is still open at the end of a block."""
    __slots__ = ("r0", "r1", "c0", "c1", "psum", "pcol", "pcol2", "pmax", "cmax", "xre", "xim",
                 "trunc", "emitted")

    def merge(self, o):
        self.r0, self.r1 = min(self.r0, o.r0), max(self.r1, o.r1)
        self.c0, self.c1 = min(self.c0, o.c0), max(self.c1, o.c1)
        self.psum += o.psum
        self.pcol += o.pcol
        self.pcol2 += o.pcol2
        if o.pmax > self.pmax:
            self.pmax, self.cmax = o.pmax, o.cmax
        self.xre += o.xre
        self.xim += o.xim
        self.trunc |= o.trunc
        self.emitted |= o.emitted


class PdwProcessor:
    """Turns blocks of FFT frames into PDWs. Not thread safe: one owner."""

    def __init__(self, thr_db=15.0, ext_db=6.0, min_frames=1, merge_hz=100e3, cw_s=0.1,
                 floor_tau=1.0):
        self.thr_db = thr_db
        self.ext_db = ext_db
        self.min_frames = min_frames
        self.merge_hz = merge_hz
        self.cw_s = cw_s
        self.floor_tau = floor_tau
        self.cfg = None
        self.floor = None
        self.opens = []
        self.last_abs = None
        self.cells_on = 0           # detections in the last block (diagnostic)

    # -- configuration -------------------------------------------------------
    def configure(self, freq, rate, n, window, hdr, step, t_start):
        """New stream geometry. Flushes open pulses (as truncated) and the floor."""
        out = self.flush(trunc=True)
        self.freq, self.rate, self.n, self.hdr, self.step = freq, rate, n, hdr, step
        self.tf = n / rate
        cg = 0.35875 if window else 1.0
        self.ref = (2048.0 * n * cg) ** 2
        self.t_start = t_start
        self.abs0 = None
        self.floor = None
        self.floor_age = 0.0
        self.last_abs = None
        self.cfg = (freq, rate, n, window, hdr, step)
        return out

    def floor_db(self):
        """Per-bin noise floor in dBFS (None until the first block)."""
        if self.floor is None:
            return None
        return 10 * np.log10(self.floor / self.ref)

    def flush(self, trunc=False):
        out = [self._pdw(p, trunc) for p in self.opens if not p.emitted]
        self.opens = []
        return self._pack(out)

    # -- helpers -------------------------------------------------------------
    def _time(self, absf):
        return self.t_start + (absf - self.abs0) * self.tf

    def _pdw(self, p, trunc=False, cw=False):
        if p.r1 < p.r0:
            p.r0 = p.r1 = self.last_abs
        nfr = (p.r1 - p.r0) // self.step + 1
        pw = (p.r1 - p.r0 + self.step) * self.tf
        col = p.pcol / p.psum if p.psum > 0 else 0.5 * (p.c0 + p.c1)
        var = max(p.pcol2 / p.psum - col * col, 0.0) if p.psum > 0 else 0.0
        binw = self.rate / self.n
        rf = self.freq + (col + self.hdr - self.n / 2) * binw
        fl = self.floor[p.cmax] if self.floor is not None else np.nan
        flags = (FLAG_CW if cw or pw >= self.cw_s else 0) | (FLAG_TRUNC if trunc or p.trunc else 0)
        dphi = np.degrees(np.arctan2(p.xim, p.xre)) if (p.xre or p.xim) else np.nan
        return (self._time(p.r0), pw, rf, max(np.sqrt(12 * var), 1.0) * binw,
                10 * np.log10(p.pmax / self.ref), 10 * np.log10(p.pmax / fl),
                nfr, dphi, flags)

    def _pack(self, rows):
        rows = [r for r in rows if r[6] >= self.min_frames or r[8] & FLAG_TRUNC]
        return np.array(rows, PDW_DTYPE) if rows else np.zeros(0, PDW_DTYPE)

    # -- main entry ----------------------------------------------------------
    def process(self, absf, P, quantum, cross=None):
        """absf: (m,) int64 absolute frame numbers (steps of `step`, gaps allowed)
        P: (m, nb) float32 cell power in ADC LSB^2 (bins hdr..n-1)
        quantum: (m,) power of one mantissa LSB for each frame
        cross: None, or f(rows, cols) -> (re, im) cross power ch0 x conj(ch1)
               of those cells (1-D arrays)
        -> structured array of finished PDWs (PDW_DTYPE)"""
        m, nb = P.shape
        if m == 0:
            return np.zeros(0, PDW_DTYPE)
        if self.abs0 is None:
            self.abs0 = int(absf[0])
        k = 10.0 ** (self.thr_db / 10)
        kl = 10.0 ** (min(self.ext_db, self.thr_db) / 10)
        r = max(1, int(round(self.merge_hz / (self.rate / self.n) / 2))) if self.merge_hz > 0 else 0

        # 1. floor, refreshed about 20 times per time constant from up to 16
        # frames of a block (transposed: the partition runs over contiguous
        # memory). Detection uses the floor from before this block.
        dt = m * self.step * self.tf
        self.floor_age += dt
        med = None
        if self.floor is None or self.floor.shape[0] != nb or self.floor_age >= self.floor_tau / 20:
            sub = np.ascontiguousarray(P[::max(1, m // 16)].T)
            med = np.maximum(np.median(sub, axis=1), float(quantum.min()))
        if self.floor is None or self.floor.shape[0] != nb:
            # start from the band-wide median, so carriers present from the
            # start are reported once (as CW) before they sink into the floor
            self.floor = np.full(nb, float(np.median(med)))
            self.floor_age = 0.0
            med = None

        # 2. detection: H = strong cells (seeds), Lo = cells a pulse may grow into
        H = P > (self.floor * k).astype(np.float32)
        H &= P > (quantum * k).astype(np.float32)[:, None]
        if med is not None:
            fl_old = self.floor
            a = np.exp(-self.floor_age / self.floor_tau)
            self.floor = np.exp(a * np.log(self.floor) + (1 - a) * np.log(med))
            self.floor_age = 0.0
        else:
            fl_old = self.floor
        out = []
        contiguous = self.last_abs is not None and int(absf[0]) - self.last_abs == self.step
        self.last_abs = int(absf[-1])
        if not contiguous:
            out += [self._pdw(p, trunc=True) for p in self.opens if not p.emitted]
            self.opens = []
        self.cells_on = int(H.sum())
        if self.cells_on == 0 and not self.opens:
            return self._pack(out)
        Lo = P > (fl_old * kl).astype(np.float32)
        Lo &= P > (quantum * kl).astype(np.float32)[:, None]
        Lo |= H

        # all rows, with a blank separator row wherever frames were lost
        act = np.arange(m)
        brk = np.flatnonzero(np.diff(absf) != self.step) + 1
        rows = np.insert(act, brk, -1)
        valid = rows >= 0
        if brk.size:
            Hc = np.zeros((rows.size, nb), bool)
            Hc[valid] = H
            Lc = np.zeros((rows.size, nb), bool)
            Lc[valid] = Lo
            Pc = np.zeros((rows.size, nb), np.float32)
            Pc[valid] = P
        else:
            Hc, Lc, Pc = H, Lo, P

        # 3. connected regions of Lo cells, bridged between strong cells up to
        # 2r bins apart (dilating only H: dilating Lo would let noise percolate)
        L = Lc
        if r > 0:
            L = Lc | ndimage.maximum_filter1d(Hc.view(np.uint8), 2 * r + 1, axis=1).view(bool)
        lab, nl = ndimage.label(L, structure=np.ones((3, 3), int))
        # keep regions holding a strong cell, or continuing an open pulse
        keep = [np.unique(lab[Hc])]
        if contiguous:
            for o in self.opens:
                keep.append(lab[0, max(0, o.c0 - r):o.c1 + r + 1])
        keep = np.unique(np.concatenate(keep))
        keep = keep[keep > 0]
        lut = np.zeros(nl + 1, np.int32)
        lut[keep] = np.arange(1, keep.size + 1)
        # statistics over the labelled cells only (a few % of the block)
        rr, cc = np.nonzero(Lc)
        lv = lut[lab[rr, cc]]
        sel = lv > 0
        rr, cc, lv = rr[sel], cc[sel], lv[sel] - 1
        nl = keep.size
        if nl == 0:
            out += [self._pdw(p) for p in self.opens if not p.emitted]
            self.opens = []
            return self._pack(out)
        o = np.argsort(lv, kind="stable")
        rr, cc, lv = rr[o], cc[o], lv[o]
        st = np.flatnonzero(np.r_[True, lv[1:] != lv[:-1]])
        cnt = np.diff(np.r_[st, lv.size])
        w = Pc[rr, cc].astype(np.float64)
        cf = cc.astype(np.float64)
        psum = np.add.reduceat(w, st)
        pcol = np.add.reduceat(w * cf, st)
        pcol2 = np.add.reduceat(w * cf * cf, st)
        pmax = np.maximum.reduceat(w, st)
        ismax = np.flatnonzero(w == np.repeat(pmax, cnt))
        _, first = np.unique(lv[ismax], return_index=True)
        cmax = cc[ismax[first]]
        c0, c1 = np.minimum.reduceat(cc, st), np.maximum.reduceat(cc, st)
        rmin, rmax = np.minimum.reduceat(rr, st), np.maximum.reduceat(rr, st)
        # time extent from the strong cells only: the extension cells include
        # the window-attenuated edges of strong pulses in neighbouring frames
        hs = Hc[rr, cc]
        hmin = np.minimum.reduceat(np.where(hs, rr, rows.size), st)
        hmax = np.maximum.reduceat(np.where(hs, rr, -1), st)
        if cross is not None:
            xr, xi = cross(rows[rr], cc)
            xre = np.add.reduceat(xr.astype(np.float64), st)
            xim = np.add.reduceat(xi.astype(np.float64), st)
        else:
            xre = xim = np.zeros(nl)
        absrow = np.where(valid, absf[np.maximum(rows, 0)], -1)

        ps, ts, te = [], [], []
        for j in range(nl):
            p = _Pulse()
            if hmax[j] >= 0:
                p.r0, p.r1 = int(absrow[hmin[j]]), int(absrow[hmax[j]])
            else:                       # continuation through weak cells only
                p.r0, p.r1 = 1 << 62, -(1 << 62)
            p.c0, p.c1 = int(c0[j]), int(c1[j])
            p.psum, p.pcol, p.pcol2 = float(psum[j]), float(pcol[j]), float(pcol2[j])
            p.pmax, p.cmax = float(pmax[j]), int(cmax[j])
            p.xre, p.xim = float(xre[j]), float(xim[j])
            p.trunc = p.emitted = False
            ps.append(p)
            ts.append(contiguous and rmin[j] == 0)
            te.append(rmax[j] == rows.size - 1)

        # join each open pulse with every region continuing it (a region can
        # split in the next block, or two regions can join): union-find
        parent = list(range(len(ps)))

        def find(i):
            while parent[i] != i:
                parent[i] = parent[parent[i]]
                i = parent[i]
            return i
        attached = {}
        for o in self.opens:
            hits = [i for i, p in enumerate(ps)
                    if ts[i] and o.c0 <= p.c1 + r + 1 and p.c0 <= o.c1 + r + 1]
            if not hits:
                if not o.emitted:
                    out.append(self._pdw(o))
                continue
            root = find(hits[0])
            for h in hits[1:]:
                hr = find(h)
                if hr != root:
                    parent[hr] = root
                    attached.setdefault(root, []).extend(attached.pop(hr, []))
            attached.setdefault(root, []).append(o)
        groups = {}
        for i in range(len(ps)):
            groups.setdefault(find(i), []).append(i)

        new_opens = []
        for root, members in groups.items():
            p = ps[root]
            for i in members:
                if i != root:
                    p.merge(ps[i])
            for o in attached.get(root, []):
                p.merge(o)
            if any(te[i] for i in members):
                if not p.emitted and (p.r1 - p.r0 + self.step) * self.tf >= self.cw_s:
                    out.append(self._pdw(p, cw=True))       # report CW once
                    p.emitted = True
                new_opens.append(p)
            elif not p.emitted:
                out.append(self._pdw(p))
        self.opens = new_opens
        return self._pack(out)

    @property
    def n_open(self):
        return len(self.opens)


def emitters(pdws, binw, frame, rf_tol_bins=2.0, pw_ratio=1.5):
    """Simple emitter grouping of PDWs: by RF (within rf_tol_bins bins), then
    by pulse width (a factor pw_ratio apart and more than one frame apart, as
    PW is quantized to frames). Per group: count, RF, BW, PW, PRI (TOA
    difference), peak PA, last TOA."""
    if len(pdws) == 0:
        return []
    o = np.argsort(pdws["rf"])
    p = pdws[o]
    tol = max(rf_tol_bins * binw, 1.0)
    cut = np.flatnonzero(np.diff(p["rf"]) > tol) + 1
    groups = []
    for g in np.split(p, cut):
        g = g[np.argsort(g["pw"])]
        w = g["pw"]
        split = (w[1:] > w[:-1] * pw_ratio) & (np.diff(w) > 1.5 * frame)
        for h in np.split(g, np.flatnonzero(split) + 1):
            t = np.sort(h["toa"])
            pri = np.nan
            if len(t) >= 3:
                # mean of the TOA differences near the median: averages out the
                # frame quantization, ignores missed or interleaved pulses
                d = np.diff(t)
                md = np.median(d)
                near = d[np.abs(d - md) <= 1.5 * frame]
                pri = float(near.mean() if len(near) else md)
            groups.append(dict(n=len(h), rf=float(np.median(h["rf"])), bw=float(np.median(h["bw"])),
                               pw=float(np.median(h["pw"])), pri=pri, pa=float(h["pa"].max()),
                               last=float(t[-1]), cw=bool((h["flags"] & FLAG_CW).any())))
    groups.sort(key=lambda e: -e["n"])
    return groups
