#!/usr/bin/env python3
"""
bladerf_fft_view.py - live spectrum / waterfall viewer for the bladeRF 2.0
micro "fft" FPGA revision (RX mux mode 5, on-FPGA FFT).

Talks to libbladeRF through ctypes (no Python bindings needed), configures
the FFT gateware through config_gpio (same bits as bladeRF-fft-rx), validates
every frame header and plots the result with pyqtgraph.

  python3 bladerf_fft_view.py [--fpga fftxA9.rbf] [--freq 2440e6]
                              [--rate 30.72e6] [--oversample]
                              [--bpf OFFSET:BW]

Band-pass: with a bitstream that has the FFT band-pass (63-tap FIR in front
of the FFT), "Band-pass" selects the band of interest: offset from the
centre frequency and width, or drag the shaded region on the spectrum.
While it is on, "Colors" scales the waterfall to the pass band (auto or
manual limits) instead of the full span.

Integrity counters in the status bar:
  bad hdr  frames whose magic word matched but the header check failed
  gaps     missing frame sequence numbers (frames lost anywhere on the way)
Both must stay at 0. With decimation, sequence numbers step by 4^d by design.

Pulse processor: the right-hand panel runs a PDW (pulse descriptor word)
processor on every received frame (see pdw.py): per-bin noise floor,
threshold detection, time-frequency clustering into pulses, and a PDW per
pulse (TOA, PW, RF, BW, PA, SNR, and the RX1-RX2 phase in MIMO). A simple
emitter list groups the PDWs by RF and PW and estimates the PRI. --pdw-log
appends every PDW to a CSV file. With the band-pass on, only the pass band is
searched, and every filter change restarts the noise floor. The RF axis of the
RF/TOA plot follows the spectrum, or the pass band with "Sync to passband";
drag or zoom its time axis to look back, "Sync time" returns to live.
"""
import argparse
import ctypes as C
import ctypes.util
import os
import queue
import sys
import threading
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pdw  # noqa: E402

try:
    from PyQt6 import QtCore, QtWidgets
except ImportError:                      # pragma: no cover
    from PyQt5 import QtCore, QtWidgets
import pyqtgraph as pg

# ---------------------------------------------------------------------------
# libbladeRF via ctypes
# ---------------------------------------------------------------------------
FORMAT_SC16_Q11 = 0
FORMAT_SC8_Q7 = 4
RX_X1, RX_X2 = 0, 2
GAIN_MGC = 1
FEATURE_OVERSAMPLE = 1


def RX(ch):
    return (ch << 1) | 0


# gateware config_gpio fields (see hdl/fpga/ip/nuand/synthesis/fft/README.md)
RX_MUX_FFT = 5
GPIO_RX_MUX_SHIFT, GPIO_RX_MUX_MASK = 8, 0x7 << 8
GPIO_FFT_SHIFT, GPIO_FFT_MASK = 22, 0x3F << 22
GPIO_FFT_WB = 1 << 29
LOG2N_MAX = 12
FRAC_BITS = 2

# FFT band-pass registers (hdl/fpga/ip/nuand/synthesis/fft/fft_bpf_regs.vhd)
GPIO_BPF_PRESENT = 1 << 6          # config_gpio readback: registers present
BPF_REG_ID, BPF_REG_INFO, BPF_REG_CTRL, BPF_REG_COMMIT = 0x000, 0x004, 0x008, 0x00C
BPF_REG_COEF0 = 0x400
BPF_ID = 0x42504631
BPF_KAISER_BETA = 7.0


def band_bins(n, hdr, f0, bw):
    """[first, last+1) FFT bins of a pass band (f0, bw / sample rate), at
    least 3 bins, without the header bins."""
    lo = int(np.ceil((f0 - bw / 2 + 0.5) * n))
    hi = int(np.floor((f0 + bw / 2 + 0.5) * n)) + 1
    if hi - lo < 3:
        lo = int(round((f0 + 0.5) * n)) - 1
        hi = lo + 3
    lo = min(max(lo, hdr), n - 3)
    return lo, max(min(hi, n), lo + 3)


def band_levels(row, n, hdr, f0, bw):
    """(low, high) dB colour limits for the pass band of one waterfall row.
    f0, bw: band offset and width / sample rate. Leaves out the filter skirts
    (half the 0.07 x rate transition on each side, but keeps the middle
    quarter of the band), the header bins and the LO/DC residue. None if
    nothing is left."""
    cols = len(row)
    step = n // cols
    x = (np.arange(cols) + 0.5) / cols - 0.5
    ok = np.abs(x - f0) <= max(bw / 2 - 0.035, bw / 8, 0.5 / cols)
    ok[:-(-hdr // step)] = False
    ok[(n // 2 - 2) // step:(n // 2 + 2) // step + 1] = False
    if not ok.any():
        return None
    v = row[ok]
    return float(np.percentile(v, 5)), float(v.max())


def bpf_design(f0, bw, half):
    """Q15 tap pairs for the gateware band-pass (same as bladeRF-fft-rx and
    sim/bpf_model.py): Kaiser-windowed sinc of width bw at f0 (cycles/sample)."""
    m = np.arange(half + 1)
    fc = min(bw / 2.0, 0.5)
    lp = 2 * fc * np.sinc(2 * fc * m) * np.i0(BPF_KAISER_BETA * np.sqrt(1 - (m / (half + 1)) ** 2)) \
        / np.i0(BPF_KAISER_BETA)
    lp /= lp[0] + 2 * np.sum(lp[1:])
    g = lp * np.exp(2j * np.pi * f0 * m)
    q = lambda v: np.clip(np.round(v * 32768.0), -32768, 32767).astype(np.int64)  # noqa: E731
    gr, gi = q(g.real), q(g.imag)
    gi[0] = 0
    return [int(((i & 0xFFFF) << 16) | (r & 0xFFFF)) for r, i in zip(gr, gi)]


def _load_lib():
    for cand in ("libbladeRF.so.2", "/usr/local/lib/libbladeRF.so.2",
                 ctypes.util.find_library("bladeRF")):
        if not cand:
            continue
        try:
            return C.CDLL(cand)
        except OSError:
            pass
    sys.exit("libbladeRF not found (install it or set LD_LIBRARY_PATH)")


lib = _load_lib()
lib.bladerf_strerror.restype = C.c_char_p
_sig = {
    "bladerf_open": [C.POINTER(C.c_void_p), C.c_char_p],
    "bladerf_close": [C.c_void_p],
    "bladerf_load_fpga": [C.c_void_p, C.c_char_p],
    "bladerf_enable_feature": [C.c_void_p, C.c_int, C.c_bool],
    "bladerf_set_frequency": [C.c_void_p, C.c_int, C.c_uint64],
    "bladerf_set_sample_rate": [C.c_void_p, C.c_int, C.c_uint, C.POINTER(C.c_uint)],
    "bladerf_set_bandwidth": [C.c_void_p, C.c_int, C.c_uint, C.POINTER(C.c_uint)],
    "bladerf_set_gain_mode": [C.c_void_p, C.c_int, C.c_int],
    "bladerf_set_gain": [C.c_void_p, C.c_int, C.c_int],
    "bladerf_sync_config": [C.c_void_p, C.c_int, C.c_int, C.c_uint, C.c_uint, C.c_uint, C.c_uint],
    "bladerf_config_gpio_read": [C.c_void_p, C.POINTER(C.c_uint32)],
    "bladerf_config_gpio_write": [C.c_void_p, C.c_uint32],
    "bladerf_enable_module": [C.c_void_p, C.c_int, C.c_bool],
    "bladerf_sync_rx": [C.c_void_p, C.c_void_p, C.c_uint, C.c_void_p, C.c_uint],
    "bladerf_wishbone_master_read": [C.c_void_p, C.c_uint32, C.POINTER(C.c_uint32)],
    "bladerf_wishbone_master_write": [C.c_void_p, C.c_uint32, C.c_uint32],
}
for name, args in _sig.items():
    getattr(lib, name).argtypes = args
    getattr(lib, name).restype = C.c_int


class BladeRFError(RuntimeError):
    pass


def check(status, what):
    if status < 0:
        raise BladeRFError(f"{what}: {lib.bladerf_strerror(status).decode()}")
    return status


# ---------------------------------------------------------------------------
# Frame parser: hunt for a valid header once, then process whole blocks of
# frames at the fixed stride N with numpy (no per-frame Python work), which
# keeps up with the full stream (e.g. 30k frames/s at N=4096, 122.88 MSPS).
# ---------------------------------------------------------------------------
class FrameParser:
    """Parses one stream of FFT frames. Feed it (i, q) integer arrays."""

    def __init__(self, n, eight):
        self.n, self.eight = n, eight
        self.hdr = 4 if eight else 2
        self.log2n = int(np.log2(n))
        self.ci = np.zeros(0, np.int32)
        self.cq = np.zeros(0, np.int32)
        self.locked = False
        self.bad = 0
        self.last_seq = None
        self.gaps = 0

    def _headers(self, hi, hq):
        """hi, hq: (frames, hdr) header words -> (magic, ok, seq, log2n, exp)"""
        if not self.eight:
            magic = (hi[:, 0] & 0xFFFF) == 0xF00F
            seq = hq[:, 0] & 0xFFFF
            h1 = hi[:, 1] & 0xFFFF
            ok = magic & (((~(seq ^ h1)) & 0xFFFF) == (hq[:, 1] & 0xFFFF)) & ((h1 >> 12) == 0xA)
            return magic, ok, seq, (h1 >> 8) & 0xF, h1 & 0x1F
        magic = ((hi[:, 0] & 0xFF) == 0xF0) & ((hq[:, 0] & 0xFF) == 0x0F)
        s0, s1 = hi[:, 1] & 0xFF, hq[:, 1] & 0xFF
        i2, q2 = hi[:, 2] & 0xFF, hq[:, 2] & 0xFF
        ok = (magic & (((~(s0 ^ i2)) & 0xFF) == (hi[:, 3] & 0xFF)) &
              (((~(s1 ^ q2)) & 0xFF) == (hq[:, 3] & 0xFF)) & ((q2 >> 5) == 0x5))
        return magic, ok, s0 | (s1 << 8), i2 >> 4, q2 & 0x1F

    def _hunt(self, i, q, pos):
        """First position >= pos holding a valid header of this size.
        Returns (k, None) when found, (None, carry_from) otherwise."""
        if self.eight:
            magic = ((i[pos:] & 0xFF) == 0xF0) & ((q[pos:] & 0xFF) == 0x0F)
        else:
            magic = (i[pos:] & 0xFFFF) == 0xF00F
        for k in np.nonzero(magic)[0] + pos:
            if k + self.hdr > len(i):
                return None, k                       # header not complete yet
            _, ok, _, log2n, _ = self._headers(i[k:k + self.hdr][None], q[k:k + self.hdr][None])
            if ok[0] and log2n[0] == self.log2n:
                return k, None
            if ok[0]:
                continue                             # frame of the previous size
            self.bad += 1
        return None, max(pos, len(i) - (self.hdr - 1))

    def feed(self, i, q, decim_step, want_frames=False):
        """-> (sum of bin power over the complete frames, frame count, last exp,
        chunks). With want_frames, chunks lists (seq, exp, i, q) per run of
        good frames, i/q being the (frames, n - hdr) payload words."""
        i = np.concatenate([self.ci, i.astype(np.int32)])
        q = np.concatenate([self.cq, q.astype(np.int32)])
        n, h, L = self.n, self.hdr, len(i)
        psum = np.zeros(n - h)
        nfr, exp_last, pos, carry = 0, None, 0, None
        chunks = []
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
            magic, ok, seq, log2n, exp = self._headers(bi[:, :h], bq[:, :h])
            good = ok & (log2n == self.log2n)
            r = m if good.all() else int(np.argmin(good))
            if r:
                # power of each bin = (word * 2^(exp-2))^2, summed over frames
                pw = bi[:r, h:].astype(np.float32) ** 2 + bq[:r, h:].astype(np.float32) ** 2
                psum += (4.0 ** (exp[:r] - FRAC_BITS)) @ pw
                if want_frames:
                    chunks.append((seq[:r], exp[:r], bi[:r, h:], bq[:r, h:]))
                seqs = seq[:r] if self.last_seq is None else np.concatenate([[self.last_seq], seq[:r]])
                miss = ((np.diff(seqs) & 0xFFFF) // decim_step) - 1
                self.gaps += int(miss[miss > 0].sum())
                self.last_seq = int(seq[r - 1])
                exp_last = int(exp[r - 1])
                nfr += r
                pos += r * n
            if r < m:
                # lost alignment: a corrupted header, or frames of another size
                if magic[r] and not ok[r]:
                    self.bad += 1
                self.locked = False
                pos += 1
        self.ci, self.cq = i[carry:], q[carry:]
        return psum, nfr, exp_last, chunks


# ---------------------------------------------------------------------------
# Acquisition thread
# ---------------------------------------------------------------------------
class Acquisition(threading.Thread):
    def __init__(self, cfg, fpga=None, pdw_worker=None):
        super().__init__(daemon=True)
        self.cfg = dict(cfg)
        self.fpga = fpga
        self.pdw = pdw_worker
        self.cmds = queue.Queue()
        self.stop_evt = threading.Event()
        self.lock = threading.Lock()
        self.acc = None          # summed power per stream since last take()
        self.nacc = None         # frames summed per stream
        self.stats = dict(frames=0, bad=0, gaps=0, exp=0, words=0, timeouts=0, error=None, running=False,
                          phase="starting", bpf="?")
        self.bpf_active = None      # (offset_hz, bw_hz) while the band-pass is on
        self.pdw_hold = 0.0         # no frames to the pulse processor before this time

    # -- called from the GUI thread ------------------------------------------
    def set_live(self, **kw):
        self.cmds.put(kw)

    def take(self):
        with self.lock:
            acc, nacc = self.acc, self.nacc
            self.acc, self.nacc = None, 0
            st = dict(self.stats)
        if acc is None or not nacc.any():
            return None, st
        return acc / np.maximum(nacc, 1)[:, None], st

    def stop(self):
        self.stop_evt.set()

    # -- worker --------------------------------------------------------------
    def _gpio_fft(self, dev):
        c = self.cfg
        log2n = int(np.log2(c["n"]))
        g = C.c_uint32()
        check(lib.bladerf_config_gpio_read(dev, C.byref(g)), "config_gpio_read")
        v = g.value & ~(GPIO_RX_MUX_MASK | GPIO_FFT_MASK | GPIO_FFT_WB)
        v |= RX_MUX_FFT << GPIO_RX_MUX_SHIFT
        v |= ((LOG2N_MAX - log2n) | (int(c["window"]) << 3) | (c["decim"] << 4)) << GPIO_FFT_SHIFT
        check(lib.bladerf_config_gpio_write(dev, v), "config_gpio_write")

    def _bpf(self, dev):
        """Load/enable the band-pass from cfg["bpf"] = (offset_hz, bw_hz) or
        bypass it (None). Sets stats["bpf"]; never touches the wishbone bus
        unless the bitstream flags the registers (no slave = Nios stall)."""
        c = self.cfg
        self.bpf_active = None
        g = C.c_uint32()
        check(lib.bladerf_config_gpio_read(dev, C.byref(g)), "config_gpio_read")
        if not g.value & GPIO_BPF_PRESENT:
            with self.lock:
                self.stats["bpf"] = "n/a (bitstream)"
            return
        v = C.c_uint32()
        check(lib.bladerf_wishbone_master_read(dev, BPF_REG_ID, C.byref(v)), "bpf id")
        if v.value != BPF_ID:
            with self.lock:
                self.stats["bpf"] = f"n/a (id {v.value:#x})"
            return
        check(lib.bladerf_wishbone_master_read(dev, BPF_REG_INFO, C.byref(v)), "bpf info")
        half = v.value & 0xFF
        bp = c.get("bpf")
        if bp:
            off, bw = bp
            for m, w in enumerate(bpf_design(off / c["rate"], bw / c["rate"], half)):
                check(lib.bladerf_wishbone_master_write(dev, BPF_REG_COEF0 + 4 * m, w), "bpf coef")
            check(lib.bladerf_wishbone_master_write(dev, BPF_REG_COMMIT, 1), "bpf commit")
        check(lib.bladerf_wishbone_master_write(dev, BPF_REG_CTRL, 1 if bp else 0), "bpf ctrl")
        self.bpf_active = bp
        # samples filtered the old way are still in flight: keep them from the
        # pulse processor, they would spoil its new noise floor
        words = c["rate"] * c["nch"] / 4 ** c["decim"]
        self.pdw_hold = time.time() + min(2.0, 0.2 + 2 * RX_WORDS / words)
        with self.lock:
            self.stats["bpf"] = (f"{bp[0] / 1e6:+.3f} MHz, {bp[1] / 1e6:.3f} MHz wide"
                                 if bp else "off")

    def _rf(self, dev, what):
        c = self.cfg
        for ch in range(c["nch"]):
            if what in ("all", "freq"):
                check(lib.bladerf_set_frequency(dev, RX(ch), int(c["freq"])), "set_frequency")
            if what in ("all", "gain"):
                check(lib.bladerf_set_gain_mode(dev, RX(ch), GAIN_MGC), "set_gain_mode")
                check(lib.bladerf_set_gain(dev, RX(ch), int(c["gain"])), "set_gain")

    def _post_pdw(self, res, wall, step):
        """Hand the frames of this buffer to the PDW worker (channel 0, plus
        channel 1 for the phase difference when the frames are in lockstep)."""
        c = self.cfg
        geom = (c["freq"], c["rate"], c["n"], bool(c["window"]),
                4 if c["oversample"] else 2, step, self.bpf_active)
        ch0 = res[0][3]
        ch1 = res[1][3] if len(res) > 1 else []
        for j, (seq, exp, i, q) in enumerate(ch0):
            other = None
            if j < len(ch1) and np.array_equal(ch1[j][0], seq):
                other = ch1[j][1:]
            self.pdw.post((geom, wall, seq, exp, i, q, other))

    def _phase(self, text):
        with self.lock:
            self.stats["phase"] = text

    def run(self):
        dev = C.c_void_p()
        try:
            self._phase("opening device")
            check(lib.bladerf_open(C.byref(dev), None), "open")
            if self.fpga:
                self._phase("loading FPGA image")
                # load the bitstream, then reopen so libbladeRF initializes the
                # RFIC against the new image
                check(lib.bladerf_load_fpga(dev, self.fpga.encode()), f"load_fpga {self.fpga}")
                lib.bladerf_close(dev)
                dev = C.c_void_p()
                check(lib.bladerf_open(C.byref(dev), None), "reopen")
            c = self.cfg
            over = c["oversample"]
            # low sample rates take several seconds (AD9361 filter tuning)
            self._phase("configuring radio")
            if over:
                check(lib.bladerf_enable_feature(dev, FEATURE_OVERSAMPLE, True), "enable OVERSAMPLE")
            for ch in range(c["nch"]):
                check(lib.bladerf_set_sample_rate(dev, RX(ch), int(c["rate"]), None), "set_sample_rate")
                if not over:
                    bw = int(c.get("bw") or min(56e6, max(1.5e6, 0.9 * c["rate"])))
                    check(lib.bladerf_set_bandwidth(dev, RX(ch), bw, None), "set_bandwidth")
            self._rf(dev, "all")
            fmt = FORMAT_SC8_Q7 if over else FORMAT_SC16_Q11
            # deep buffering (256 x 64k samples, ~136 ms at 122.88 MSPS) so a
            # slow GUI repaint does not overflow the USB stream
            check(lib.bladerf_sync_config(dev, RX_X2 if c["nch"] == 2 else RX_X1, fmt,
                                          256, 65536, 32, 3500), "sync_config")
            self._gpio_fft(dev)
            check(lib.bladerf_enable_module(dev, RX(0), True), "enable RX")
            # after the enable: it pulses the FPGA reset, which clears the
            # band-pass enable
            self._bpf(dev)

            # sync_rx counts samples across all channels (interleaved per sample)
            nsamp = RX_WORDS
            dtype = np.int8 if over else np.int16
            buf = np.zeros(nsamp * 2, dtype)
            parsers = [FrameParser(c["n"], over) for _ in range(c["nch"])]
            settle_until = time.time() + 0.5
            with self.lock:
                self.stats["running"] = True
                self.stats["phase"] = "waiting for FFT frames"
            while not self.stop_evt.is_set():
                # live changes between buffers
                restart_parsers = False
                while not self.cmds.empty():
                    kw = self.cmds.get()
                    self.cfg.update(kw)
                    if "freq" in kw:
                        self._rf(dev, "freq")
                    if "gain" in kw:
                        self._rf(dev, "gain")
                    if {"n", "window", "decim"} & kw.keys():
                        self._gpio_fft(dev)
                        restart_parsers = True
                    if "bpf" in kw:     # taps depend on offset/rate only, not freq
                        self._bpf(dev)      # restarts the FFT core like a cfg change
                    # the FFT core restarts mid-frame on a config change and the
                    # RF retunes: let the stream settle before counting errors
                    settle_until = time.time() + 0.5
                if restart_parsers:
                    parsers = [FrameParser(self.cfg["n"], over) for _ in range(c["nch"])]
                    with self.lock:     # frames in flight still carry the old size
                        self.acc, self.nacc = None, None
                        self.stats.update(frames=0, bad=0, gaps=0)

                st = lib.bladerf_sync_rx(dev, buf.ctypes.data, nsamp, None, 2000)
                if st < 0:
                    if lib.bladerf_strerror(st).decode().lower().startswith("operation timed out"):
                        with self.lock:
                            self.stats["timeouts"] += 1
                        continue        # e.g. heavy decimation at a low rate
                    check(st, "sync_rx")
                wall = time.time()
                step = 4 ** self.cfg["decim"]
                nch, n = c["nch"], self.cfg["n"]
                want = self.pdw is not None and self.pdw.enabled
                res = [ps.feed(buf[2 * k::2 * nch], buf[2 * k + 1::2 * nch], step, want)
                       for k, ps in enumerate(parsers)]
                if want and wall >= self.pdw_hold:
                    self._post_pdw(res, wall, step)
                with self.lock:
                    self.stats["words"] += nsamp
                    if any(r[1] for r in res):
                        h = parsers[0].hdr
                        if self.acc is None or self.acc.shape != (nch, n):
                            self.acc = np.zeros((nch, n))
                            self.acc[:, :h] = np.nan
                            self.nacc = np.zeros(nch)
                        for k, (psum, nfr, exp, _) in enumerate(res):
                            if nfr:
                                self.acc[k, h:] += psum
                                self.nacc[k] += nfr
                        self.stats["frames"] += res[0][1]
                        self.stats["phase"] = "streaming"
                        if res[0][2] is not None:
                            self.stats["exp"] = res[0][2]
                    if time.time() < settle_until:
                        for p in parsers:
                            p.bad = p.gaps = 0
                    self.stats["bad"] = sum(p.bad for p in parsers)
                    self.stats["gaps"] = sum(p.gaps for p in parsers)
        except Exception as e:      # report to the GUI
            with self.lock:
                self.stats["error"] = str(e)
        finally:
            if dev:
                g = C.c_uint32()
                if lib.bladerf_config_gpio_read(dev, C.byref(g)) == 0:
                    lib.bladerf_config_gpio_write(
                        dev, g.value & ~(GPIO_RX_MUX_MASK | GPIO_FFT_MASK | GPIO_FFT_WB))
                lib.bladerf_enable_module(dev, RX(0), False)
                if self.stats.get("bpf", "").endswith("wide"):
                    lib.bladerf_wishbone_master_write(dev, BPF_REG_CTRL, 0)   # bypass
                lib.bladerf_close(dev)
            with self.lock:
                self.stats["running"] = False
                self.stats["phase"] = "stopped"


class PdwWorker(threading.Thread):
    """Runs pdw.PdwProcessor beside the acquisition thread. If it falls behind,
    whole buffers are dropped (counted) rather than slowing down the stream;
    pulses open across a dropped buffer are reported truncated."""

    def __init__(self, log_path=None):
        super().__init__(daemon=True)
        self.q = queue.Queue(64)
        self.proc = pdw.PdwProcessor()
        self.enabled = True
        self.lock = threading.Lock()
        self.stop_evt = threading.Event()
        self.new = []
        self.stats = dict(pulses=0, dropped=0, load=0.0, open=0, floor=None, toa=0.0,
                          floor_n=0, floor_bin=0)
        self.log = None
        if log_path:
            fresh = not os.path.exists(log_path) or os.path.getsize(log_path) == 0
            self.log = open(log_path, "a", buffering=1)
            if fresh:
                self.log.write(pdw.CSV_HEADER + "\n")
        self.wall0 = None

    # -- called from other threads -------------------------------------------
    def post(self, item):
        try:
            self.q.put_nowait(item)
        except queue.Full:
            with self.lock:
                self.stats["dropped"] += 1

    def restart(self):
        """New acquisition: frame numbering starts over."""
        self.post("restart")

    def set_params(self, **kw):
        for k, v in kw.items():           # read once per block by the worker
            setattr(self.proc, k, v)

    def take(self):
        with self.lock:
            new, self.new = self.new, []
            st = dict(self.stats)
        return (np.concatenate(new) if new else np.zeros(0, pdw.PDW_DTYPE)), st

    def stop(self):
        self.stop_evt.set()

    # -- worker --------------------------------------------------------------
    def _emit(self, arr):
        if len(arr) == 0:
            return
        if self.log:
            self.log.write(pdw.csv_lines(arr))
        with self.lock:
            self.new.append(arr)
            self.stats["pulses"] += len(arr)

    def run(self):
        geom = last_seq = last_wall = None
        absn = 0
        while not self.stop_evt.is_set():
            try:
                item = self.q.get(timeout=0.2)
            except queue.Empty:
                continue
            if item == "restart":
                self._emit(self.proc.flush(trunc=True))
                geom = None
                continue
            t0 = time.perf_counter()
            g, wall, seq, exp, i, q, other = item
            freq, rate, n, window, hdr, step, band = g
            b0, b1 = band_bins(n, hdr, band[0] / rate, band[1] / rate) if band else (hdr, n)
            tf = n / rate
            if self.wall0 is None:
                self.wall0 = wall
            if g != geom:
                # new geometry (retune, FFT or band-pass change, restart): TOA
                # continues from the wall clock (to within the USB buffering
                # latency). Bins below the pass band count as header.
                self._emit(self.proc.configure(freq, rate, n, window, b0, step, wall - self.wall0))
                geom, last_seq = g, None
            # unwrap the 16-bit frame sequence numbers into absolute frames
            seq = seq.astype(np.int64)
            if last_seq is None:
                d0 = 0
            else:
                d0 = int(seq[0] - last_seq) & 0xFFFF
                lost = (wall - last_wall) / tf      # > 65535 frames lost?
                if lost > 32768:
                    d0 += 65536 * max(0, round((lost - d0) / 65536))
            absf = absn + d0 + np.concatenate(([0], np.cumsum(np.diff(seq) & 0xFFFF)))
            absn, last_seq, last_wall = int(absf[-1]), int(seq[-1]), wall

            sc = (2.0 ** (exp - FRAC_BITS)).astype(np.float32)
            cols = slice(b0 - hdr, b1 - hdr)
            fi, fq = i[:, cols].astype(np.float32), q[:, cols].astype(np.float32)
            P = (fi * fi + fq * fq) * (sc * sc)[:, None]
            cross = None
            if other is not None:
                exp1, i1, q1 = other
                i1, q1 = i1[:, cols], q1[:, cols]
                s01 = sc * (2.0 ** (exp1 - FRAC_BITS)).astype(np.float32)

                def cross(rows, cols, fi=fi, fq=fq, i1=i1, q1=q1, s01=s01):
                    a, b = fi[rows, cols], fq[rows, cols]
                    c, d = i1[rows, cols].astype(np.float32), q1[rows, cols].astype(np.float32)
                    s = s01[rows]
                    return (a * c + b * d) * s, (b * c - a * d) * s     # z0 * conj(z1)
            out = self.proc.process(absf, P, (sc * sc).astype(np.float64), cross)
            self._emit(out)
            busy = time.perf_counter() - t0
            span = len(seq) * step * tf
            with self.lock:
                st = self.stats
                st["load"] = 0.9 * st["load"] + 0.1 * busy / max(span, 1e-9)
                st["open"] = self.proc.n_open
                st["floor"] = self.proc.floor_db()
                st["floor_n"], st["floor_bin"] = n, b0
                st["toa"] = self.proc.t_start + (absn - self.proc.abs0) * tf
        if self.log:
            self.log.close()


# ---------------------------------------------------------------------------
# GUI
# ---------------------------------------------------------------------------
NORMAL_RATES = [5e6, 10e6, 20e6, 30.72e6, 40e6, 61.44e6]
OVER_RATES = [61.44e6, 92.16e6, 122.88e6]
RX_WORDS = 262144          # complex words per sync_rx call
WFC_AUTO, WFC_MANUAL, WFC_FULL = range(3)     # "Colors" selector
WFC_MIN_SPAN = 15.0        # dB, smallest automatic colour range (no signal in band)
WATERFALL_ROWS = 300
WATERFALL_COLS = 1024

# Presets: (name, oversample, rate, center Hz, gain dB, FFT size, description)
# Allocations are for Sweden / Europe. Spans > 56 MHz use OVERSAMPLE (122.88 MSPS).
PRESETS = [
    ("FM broadcast (88-108 MHz)", False, 30.72e6, 98.0e6, 20, 4096,
     "Wideband FM stations, 200 kHz wide, steady carriers. Strong signals: low gain."),
    ("Airband AM (118-137 MHz)", False, 30.72e6, 127.5e6, 45, 4096,
     "Aircraft voice, AM. Bursty: watch the waterfall for short transmissions."),
    ("DAB+ Band III (174-240 MHz)", False, 61.44e6, 207.0e6, 30, 4096,
     "Digital radio: 1.5 MHz wide flat-topped OFDM blocks."),
    ("ISM 433 MHz", False, 5e6, 433.92e6, 50, 4096,
     "Remote controls, weather sensors, car keys: short bursts in the waterfall."),
    ("LTE 800 downlink (791-821 MHz)", False, 30.72e6, 806.0e6, 35, 2048,
     "4G base stations: 5-20 MHz wide flat OFDM carriers."),
    ("GSM/LTE 900 downlink (925-960 MHz)", False, 61.44e6, 942.5e6, 35, 4096,
     "Mix of narrow 200 kHz GSM carriers and wide LTE/UMTS carriers."),
    ("ADS-B 1090 MHz", False, 10e6, 1090.0e6, 55, 1024,
     "Aircraft transponder replies: 1 MHz wide pulses, bursty."),
    ("LTE 1800 downlink (1805-1880 MHz)", True, 122.88e6, 1842.5e6, 35, 4096,
     "75 MHz of 4G downlink in one view (OVERSAMPLE 122.88 MSPS)."),
    ("UMTS/LTE 2100 downlink (2110-2170 MHz)", False, 61.44e6, 2140.0e6, 35, 4096,
     "3G/4G downlink carriers, 5-20 MHz wide."),
    ("Wi-Fi / Bluetooth 2.4 GHz (whole ISM band)", True, 122.88e6, 2441.75e6, 40, 4096,
     "All 2.4 GHz Wi-Fi channels plus Bluetooth hops (OVERSAMPLE 122.88 MSPS)."),
    ("LTE 2600 downlink (2620-2690 MHz)", True, 122.88e6, 2655.0e6, 35, 4096,
     "Wideband 4G carriers (OVERSAMPLE 122.88 MSPS)."),
    ("5G NR n78 (3.4-3.8 GHz, part)", True, 122.88e6, 3560.0e6, 45, 4096,
     "5G mid-band, up to 100 MHz carriers; time-division, so watch the waterfall."),
    ("Wi-Fi 5 GHz UNII-1 (ch 36-48)", True, 122.88e6, 5210.0e6, 50, 4096,
     "5 GHz Wi-Fi channels 36-48 (OVERSAMPLE 122.88 MSPS)."),
]


# USB 3 budget for the FFT stream, measured on this board: 2 x 40 MSPS 16-bit (320 MB/s)
# streams cleanly; 2 x 61.44 MSPS 16-bit (491.52 MB/s) does not, even with the C tool.
USB_BUDGET_BYTES = 330e6


def usb_bytes(rate, nch, over, decim=0):
    return rate * nch * (2 if over else 4) / 4 ** decim


def min_decim(rate, nch, over):
    """Smallest frame decimation that fits the USB budget (0 = keep all)."""
    for d in range(4):
        if usb_bytes(rate, nch, over, d) <= USB_BUDGET_BYTES:
            return d
    return 3


PDW_KEEP = 50000          # PDWs kept in the GUI (table, plot, emitter list, export)
PDW_TABLE_ROWS = 300
PDW_PLOT_SPAN = 10.0      # seconds of TOA shown in the RF/TOA plot
PDW_PLOT_POINTS = 8000    # most pulses drawn in it (thinned beyond that)
EMITTER_SPAN = 10.0       # seconds of PDWs grouped into the emitter list


class TableModel(QtCore.QAbstractTableModel):
    """Read-only table of preformatted strings."""

    def __init__(self, headers):
        super().__init__()
        self.headers, self.rows = headers, []

    def set_rows(self, rows):
        self.beginResetModel()
        self.rows = rows
        self.endResetModel()

    def rowCount(self, parent=QtCore.QModelIndex()):
        return len(self.rows)

    def columnCount(self, parent=QtCore.QModelIndex()):
        return len(self.headers)

    def data(self, idx, role=QtCore.Qt.ItemDataRole.DisplayRole):
        if role == QtCore.Qt.ItemDataRole.DisplayRole:
            return self.rows[idx.row()][idx.column()]
        if role == QtCore.Qt.ItemDataRole.TextAlignmentRole:
            return int(QtCore.Qt.AlignmentFlag.AlignRight | QtCore.Qt.AlignmentFlag.AlignVCenter)
        return None

    def headerData(self, sec, orient, role=QtCore.Qt.ItemDataRole.DisplayRole):
        if role == QtCore.Qt.ItemDataRole.DisplayRole and orient == QtCore.Qt.Orientation.Horizontal:
            return self.headers[sec]
        return None


def _table(model):
    v = QtWidgets.QTableView()
    v.setModel(model)
    v.verticalHeader().setVisible(False)
    v.verticalHeader().setDefaultSectionSize(18)
    v.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.ResizeMode.Stretch)
    v.setSelectionMode(QtWidgets.QAbstractItemView.SelectionMode.NoSelection)
    return v


class Viewer(QtWidgets.QMainWindow):
    def __init__(self, args):
        super().__init__()
        self.setWindowTitle("bladeRF on-FPGA FFT")
        self.fpga = args.fpga
        self.acq = None
        self.ema = None
        self.peak = None
        self.wf = None
        self.last_stats = (time.time(), 0, 0)
        self.pdw_worker = PdwWorker(args.pdw_log)
        self.pdw_worker.start()
        self.pdw_all = np.zeros(0, pdw.PDW_DTYPE)
        self.pdw_first = 0               # running number of pdw_all[0]
        self.pdw_rate = (time.time(), 0, 0.0)

        pg.setConfigOptions(antialias=False)
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        lay = QtWidgets.QHBoxLayout(central)

        # ---- controls
        form = QtWidgets.QFormLayout()
        box = QtWidgets.QGroupBox("Settings")
        box.setLayout(form)
        box.setFixedWidth(270)
        lay.addWidget(box)

        self.preset = QtWidgets.QComboBox()
        self.preset.addItem("Custom", None)
        for p in PRESETS:
            self.preset.addItem(p[0], p)
        self.preset_info = QtWidgets.QLabel()
        self.preset_info.setWordWrap(True)
        self.mode = QtWidgets.QComboBox()
        self.mode.addItems(["Normal (16-bit)", "Oversample (8-bit)"])
        self.mode.setCurrentIndex(1 if args.oversample else 0)
        self.rate = QtWidgets.QComboBox()
        self.nch = QtWidgets.QComboBox()
        self.nch.addItems(["1 (RX1)", "2 (MIMO)"])
        self.freq = QtWidgets.QDoubleSpinBox()
        self.freq.setRange(70.0, 6000.0)
        self.freq.setDecimals(3)
        self.freq.setSuffix(" MHz")
        self.freq.setValue(args.freq / 1e6)
        self.freq.setKeyboardTracking(False)
        self.gain = QtWidgets.QSpinBox()
        self.gain.setRange(-15, 60)
        self.gain.setValue(args.gain)
        self.gain.setSuffix(" dB")
        self.gain.setKeyboardTracking(False)
        self.size = QtWidgets.QComboBox()
        for k in range(6, 13):
            self.size.addItem(str(2 ** k), 2 ** k)
        self.size.setCurrentIndex(6)
        self.window = QtWidgets.QCheckBox("Blackman-Harris")
        self.window.setChecked(True)
        self.decim = QtWidgets.QComboBox()
        for d in range(4):
            self.decim.addItem(f"keep 1/{4 ** d}", d)
        self.bpf_on = QtWidgets.QCheckBox("Band-pass (FPGA, before FFT)")
        self.bpf_off = QtWidgets.QDoubleSpinBox()
        self.bpf_off.setRange(-61.44, 61.44)
        self.bpf_off.setDecimals(3)
        self.bpf_off.setSingleStep(0.1)
        self.bpf_off.setSuffix(" MHz")
        self.bpf_off.setKeyboardTracking(False)
        self.bpf_bw = QtWidgets.QDoubleSpinBox()
        self.bpf_bw.setRange(0.01, 122.88)
        self.bpf_bw.setDecimals(3)
        self.bpf_bw.setSingleStep(0.1)
        self.bpf_bw.setSuffix(" MHz")
        self.bpf_bw.setKeyboardTracking(False)
        self.bpf_bw.setValue(5.0)
        if args.bpf:
            self.bpf_on.setChecked(True)
            self.bpf_off.setValue(args.bpf[0] / 1e6)
            self.bpf_bw.setValue(args.bpf[1] / 1e6)
        # waterfall colours while the band-pass is on
        self.wfc_mode = QtWidgets.QComboBox()
        self.wfc_mode.addItems(["Auto (pass band)", "Manual", "Full span"])
        self.wfc_mode.setToolTip("Waterfall color scale while the band-pass is on.\n"
                                 "Auto: follows the noise floor and peak inside the pass band.\n"
                                 "Manual: the limits below.\n"
                                 "Full span: same scale as without the band-pass.")
        self.wfc_min, self.wfc_max = QtWidgets.QDoubleSpinBox(), QtWidgets.QDoubleSpinBox()
        for w, val in ((self.wfc_min, -90.0), (self.wfc_max, -30.0)):
            w.setRange(-200.0, 50.0)
            w.setDecimals(1)
            w.setSuffix(" dBFS")
            w.setKeyboardTracking(False)
            w.setValue(val)
        self.wfc_fit = QtWidgets.QPushButton("Fit colors to pass band")
        self.wfc_fit.setToolTip("Set the limits from the current signal once and hold them (Manual).")
        self.wfc_band = None             # tracked (low, high) inside the pass band
        self.avg = QtWidgets.QSlider(QtCore.Qt.Orientation.Horizontal)
        self.avg.setRange(0, 95)
        self.avg.setValue(70)
        self.hold = QtWidgets.QCheckBox("Peak hold")
        self.hold.setChecked(True)
        reset = QtWidgets.QPushButton("Reset peak / counters")
        reset.clicked.connect(self.reset_peak)
        self.start_btn = QtWidgets.QPushButton("Start")
        self.start_btn.clicked.connect(self.toggle)

        form.addRow("Preset", self.preset)
        form.addRow(self.preset_info)
        form.addRow("Mode", self.mode)
        form.addRow("Sample rate", self.rate)
        form.addRow("Channels", self.nch)
        form.addRow("Center freq", self.freq)
        form.addRow("RX gain", self.gain)
        form.addRow("FFT size", self.size)
        form.addRow("Window", self.window)
        form.addRow("Frame decimation", self.decim)
        form.addRow(self.bpf_on)
        form.addRow("  Offset", self.bpf_off)
        form.addRow("  Width", self.bpf_bw)
        form.addRow("  Colors", self.wfc_mode)
        form.addRow("  Color min", self.wfc_min)
        form.addRow("  Color max", self.wfc_max)
        form.addRow(self.wfc_fit)
        form.addRow("Smoothing", self.avg)
        form.addRow(self.hold)
        form.addRow(reset)
        form.addRow(self.start_btn)
        self.info = QtWidgets.QLabel()
        self.info.setWordWrap(True)
        form.addRow(self.info)

        # ---- plots
        right = QtWidgets.QVBoxLayout()
        lay.addLayout(right, 1)
        self.spec = pg.PlotWidget()
        self.spec.setLabel("left", "Power", units="dBFS")
        self.spec.setLabel("bottom", "Frequency", units="Hz")
        self.spec.showGrid(x=True, y=True, alpha=0.3)
        self.spec.setYRange(-120, 0)
        self.curves = [self.spec.plot(pen=pg.mkPen("#4fc3f7", width=1)),
                       self.spec.plot(pen=pg.mkPen("#ffb74d", width=1))]
        self.peak_curve = self.spec.plot(pen=pg.mkPen((255, 255, 255, 90), width=1))
        self.thr_curve = self.spec.plot(pen=pg.mkPen("#e57373", width=1,
                                                     style=QtCore.Qt.PenStyle.DashLine))
        # pass band of the FPGA band-pass; drag it or its edges to retune
        self.bpf_region = pg.LinearRegionItem(brush=(79, 195, 247, 30), movable=True)
        self.bpf_region.setZValue(-10)
        self.bpf_region.setVisible(False)
        self.spec.addItem(self.bpf_region)
        self.marker = pg.TextItem(anchor=(0.5, 1.2), color="w")
        self.spec.addItem(self.marker)
        right.addWidget(self.spec, 2)

        self.wfplot = pg.PlotWidget()
        self.wfplot.setLabel("bottom", "Frequency", units="Hz")
        self.wfplot.setLabel("left", "Time (newest at top)")
        self.wfimg = pg.ImageItem(axisOrder="row-major")
        self.wfimg.setColorMap(pg.colormap.get("inferno"))
        self.wfplot.addItem(self.wfimg)
        self.wfplot.setXLink(self.spec)
        right.addWidget(self.wfplot, 2)

        self._build_pdw_panel(lay)

        self.status = QtWidgets.QLabel("stopped")
        self.statusBar().addWidget(self.status, 1)

        self.mode.currentIndexChanged.connect(self.mode_changed)
        self.preset.currentIndexChanged.connect(lambda _: self.apply_preset())
        for sig in (self.mode.currentIndexChanged, self.rate.currentIndexChanged,
                    self.freq.valueChanged, self.gain.valueChanged, self.size.currentIndexChanged):
            sig.connect(self._to_custom)
        self.mode_changed()
        idx = self.rate.findData(args.rate)
        if idx >= 0:
            self.rate.setCurrentIndex(idx)
        for w in (self.rate, self.nch):
            w.currentIndexChanged.connect(self.restart_if_running)
        self.freq.valueChanged.connect(lambda v: self.live(freq=v * 1e6))
        self.gain.valueChanged.connect(lambda v: self.live(gain=v))
        self.size.currentIndexChanged.connect(lambda _: self.live_fft())
        self.window.toggled.connect(lambda _: self.live_fft())
        self.decim.currentIndexChanged.connect(lambda _: self.live_fft())
        self._bpf_sync = False
        self.bpf_on.toggled.connect(lambda _: self.bpf_changed())
        self.bpf_off.valueChanged.connect(lambda _: self.bpf_changed())
        self.bpf_bw.valueChanged.connect(lambda _: self.bpf_changed())
        self.freq.valueChanged.connect(lambda _: self.bpf_show())
        self.bpf_region.sigRegionChangeFinished.connect(self.bpf_dragged)
        self.wfc_mode.currentIndexChanged.connect(lambda _: self.wfc_changed())
        self.wfc_min.valueChanged.connect(lambda _: self.wfc_edited(self.wfc_min))
        self.wfc_max.valueChanged.connect(lambda _: self.wfc_edited(self.wfc_max))
        self.wfc_fit.clicked.connect(self.wfc_fit_now)
        self.bpf_show()

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(40)
        self.pdw_timer = QtCore.QTimer(self)
        self.pdw_timer.timeout.connect(self.pdw_tick)
        self.pdw_timer.start(250)
        self.resize(1920, 950)
        if args.start:
            self.toggle()

    # ---- pulse processor panel
    def _build_pdw_panel(self, lay):
        box = QtWidgets.QGroupBox("Pulse processor (PDW)")
        box.setFixedWidth(600)
        v = QtWidgets.QVBoxLayout(box)
        lay.addWidget(box)

        def spin(lo, hi, val, suffix, dec=None, step=None):
            w = QtWidgets.QDoubleSpinBox() if dec is not None else QtWidgets.QSpinBox()
            if dec is not None:
                w.setDecimals(dec)
            w.setRange(lo, hi)
            w.setValue(val)
            w.setSuffix(suffix)
            if step:
                w.setSingleStep(step)
            w.setKeyboardTracking(False)
            w.valueChanged.connect(self.pdw_params)
            return w

        p = self.pdw_worker.proc
        self.pdw_on = QtWidgets.QCheckBox("Enabled")
        self.pdw_on.setChecked(True)
        self.pdw_on.toggled.connect(self.pdw_params)
        self.pdw_thr = spin(6, 40, p.thr_db, " dB", 1, 0.5)
        self.pdw_thr.setToolTip("Detection threshold over the per-bin noise floor (median).\n"
                                "False alarms per cell: 13 dB ~1e-6, 15 dB ~3e-10.")
        self.pdw_minfr = spin(1, 10000, p.min_frames, " frames")
        self.pdw_minfr.setToolTip("Shortest pulse reported, in FFT frames.")
        self.pdw_ext = spin(0, 40, p.ext_db, " dB", 1, 0.5)
        self.pdw_ext.setToolTip("Extension threshold: a detected pulse grows through connected\n"
                                "cells this far over the floor (hysteresis). Keeps noise-like\n"
                                "wideband bursts (Wi-Fi, LTE) in one piece. = Threshold: off.")
        self.pdw_merge = spin(0, 10000, p.merge_hz / 1e3, " kHz", 0, 10)
        self.pdw_merge.setToolTip("Strong cells up to 2x this far apart in frequency are joined\n"
                                  "into one pulse (at least one bin; 0 = off).")
        self.pdw_cw = spin(0.01, 10000, p.cw_s * 1e3, " ms", 2)
        self.pdw_cw.setToolTip("Longer signals are reported once, flagged CW.")
        self.pdw_tau = spin(0.05, 60, p.floor_tau, " s", 2, 0.1)
        self.pdw_tau.setToolTip("Noise floor time constant. Steady carriers sink into the\n"
                                "floor after about this long and stop being reported.")
        self.pdw_show_thr = QtWidgets.QCheckBox("Threshold on spectrum")
        self.pdw_show_thr.setChecked(True)
        clear = QtWidgets.QPushButton("Clear")
        clear.clicked.connect(self.pdw_clear)
        export = QtWidgets.QPushButton("Export CSV...")
        export.clicked.connect(self.pdw_export)

        g = QtWidgets.QGridLayout()
        g.addWidget(QtWidgets.QLabel("Threshold"), 0, 0)
        g.addWidget(self.pdw_thr, 0, 1)
        g.addWidget(QtWidgets.QLabel("Min PW"), 0, 2)
        g.addWidget(self.pdw_minfr, 0, 3)
        g.addWidget(QtWidgets.QLabel("Freq merge"), 1, 0)
        g.addWidget(self.pdw_merge, 1, 1)
        g.addWidget(QtWidgets.QLabel("CW limit"), 1, 2)
        g.addWidget(self.pdw_cw, 1, 3)
        g.addWidget(QtWidgets.QLabel("Floor tau"), 2, 0)
        g.addWidget(self.pdw_tau, 2, 1)
        g.addWidget(QtWidgets.QLabel("Extension"), 2, 2)
        g.addWidget(self.pdw_ext, 2, 3)
        g.addWidget(self.pdw_on, 3, 0)
        g.addWidget(self.pdw_show_thr, 3, 1)
        g.addWidget(clear, 3, 2)
        g.addWidget(export, 3, 3)
        v.addLayout(g)
        self.pdw_info = QtWidgets.QLabel()
        self.pdw_info.setWordWrap(True)
        self.pdw_follow = True
        self.pdw_sync = QtWidgets.QPushButton("Sync time")
        self.pdw_sync.setToolTip("Return the RF/TOA plot to live time. Dragging or zooming its\n"
                                 "time axis stops following, to look back at older pulses.")
        self.pdw_sync.setEnabled(False)
        self.pdw_sync.clicked.connect(lambda: self.pdw_set_follow(True))
        self.pdw_band = QtWidgets.QPushButton("Sync to passband")
        self.pdw_band.setCheckable(True)
        self.pdw_band.setToolTip("Pressed: the RF axis of the RF/TOA plot shows the pass band and\n"
                                 "follows it. Released, or band-pass off: same range as the spectrum.")
        self.pdw_band.setEnabled(False)
        self.pdw_band.toggled.connect(self.pdw_sync_rf)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(self.pdw_info, 1)
        row.addWidget(self.pdw_band)
        row.addWidget(self.pdw_sync)
        v.addLayout(row)

        self.pdw_plot = pg.PlotWidget()
        self.pdw_plot.setLabel("bottom", "TOA", units="s")
        self.pdw_plot.setLabel("left", "RF", units="Hz")
        self.pdw_plot.showGrid(x=True, y=True, alpha=0.3)
        self.pdw_scatter = pg.ScatterPlotItem(size=4, pen=None)
        self.pdw_plot.addItem(self.pdw_scatter)
        self.pdw_plot.hideButtons()
        self.pdw_plot.setMouseEnabled(x=True, y=False)
        self.pdw_plot.getViewBox().sigRangeChangedManually.connect(lambda _: self.pdw_set_follow(False))
        self.spec.getViewBox().sigXRangeChanged.connect(self.pdw_sync_rf)
        cmap = pg.colormap.get("viridis")
        self.pdw_brushes = [pg.mkBrush(cmap.map(x / 63.0, mode="qcolor")) for x in range(64)]
        v.addWidget(self.pdw_plot, 2)

        tabs = QtWidgets.QTabWidget()
        self.pdw_model = TableModel(["TOA s", "PW us", "RF MHz", "BW kHz", "PA dBFS",
                                     "SNR dB", "dphi deg", "Flags"])
        self.emit_model = TableModel(["Count", "RF MHz", "BW kHz", "PW us", "PRI us",
                                      "PRF Hz", "PA dBFS", "Age s", "Type"])
        tabs.addTab(_table(self.pdw_model), "Pulses (newest first)")
        tabs.addTab(_table(self.emit_model), f"Emitters (last {EMITTER_SPAN:g} s)")
        v.addWidget(tabs, 3)

    def pdw_params(self, *_):
        self.pdw_worker.enabled = self.pdw_on.isChecked()
        self.pdw_worker.set_params(thr_db=self.pdw_thr.value(), ext_db=self.pdw_ext.value(),
                                   min_frames=self.pdw_minfr.value(),
                                   merge_hz=self.pdw_merge.value() * 1e3,
                                   cw_s=self.pdw_cw.value() / 1e3, floor_tau=self.pdw_tau.value())

    def pdw_clear(self):
        self.pdw_all = np.zeros(0, pdw.PDW_DTYPE)
        self.pdw_model.set_rows([])
        self.emit_model.set_rows([])
        self.pdw_scatter.clear()

    def pdw_export(self):
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Export PDWs", "pdw.csv", "CSV (*.csv)")
        if path:
            with open(path, "w") as f:
                f.write(pdw.CSV_HEADER + "\n")
                f.write(pdw.csv_lines(self.pdw_all))

    # RF/TOA plot axes: RF as the spectrum or the pass band, TOA live until dragged
    def pdw_sync_rf(self, *_):
        bp = self.bpf_value()
        self.pdw_band.setEnabled(bp is not None)
        if bp and self.pdw_band.isChecked():
            fc = self.freq.value() * 1e6 + bp[0]
            self.pdw_plot.setYRange(fc - bp[1] / 2, fc + bp[1] / 2, padding=0.02)
        else:
            self.pdw_plot.setYRange(*self.spec.getViewBox().viewRange()[0], padding=0)

    def pdw_set_follow(self, on):
        self.pdw_follow = on
        self.pdw_sync.setEnabled(not on)

    def pdw_tick(self):
        new, st = self.pdw_worker.take()
        if len(new):
            self.pdw_all = np.concatenate((self.pdw_all, new))
            cut = max(0, len(self.pdw_all) - PDW_KEEP)
            self.pdw_all = self.pdw_all[cut:]
            self.pdw_first += cut
        c = self.acq.cfg if self.acq else self.config()
        now = time.time()
        t0, n0, _ = self.pdw_rate
        if now - t0 >= 1.0:
            self.pdw_rate = (now, st["pulses"], (st["pulses"] - n0) / (now - t0))
        rate = self.pdw_rate[2]
        frame = c["n"] / c["rate"]
        binw = c["rate"] / c["n"]
        warn = ""
        if c["decim"]:
            warn = (f"<br><b>Frame decimation 1/{4 ** c['decim']}:</b> only 1 of {4 ** c['decim']} frames "
                    f"is seen, so pulses shorter than {4 ** c['decim'] * frame * 1e6:.0f} us can be "
                    f"missed and PW/TOA are quantized to {4 ** c['decim'] * frame * 1e6:.1f} us.")
        if st["dropped"]:
            warn += f"<br><b>{st['dropped']} buffers dropped</b> (processor behind the stream)."
        self.pdw_info.setText(
            f"Resolution: {frame * 1e6:.2f} us (frame) x {binw / 1e3:.1f} kHz (bin). "
            f"{rate:,.0f} pulses/s, {st['pulses']:,} total, {st['open']} open, "
            f"load {100 * st['load']:.0f}%{warn}")
        fl = st["floor"]
        if self.pdw_show_thr.isChecked() and fl is not None and st["floor_n"] == c["n"]:
            f = c["freq"] + (st["floor_bin"] + np.arange(len(fl)) - c["n"] / 2) * binw
            self.thr_curve.setData(f, fl + self.pdw_thr.value())
        else:
            self.thr_curve.setData([], [])
        a = self.pdw_all
        self.pdw_sync_rf()
        if self.pdw_follow:
            # the last PDW_PLOT_SPAN seconds, or less while there are no older
            # pulses (just started, cleared, or beyond PDW_KEEP), at least 1 s
            t1 = max(st["toa"], float(a["toa"].max()) if len(a) else 0.0)
            t0 = max(t1 - PDW_PLOT_SPAN, float(a["toa"].min()) if len(a) else 0.0)
            self.pdw_plot.setXRange(min(t0, t1 - 1.0), t1, padding=0)
        if len(a) == 0:
            return
        # RF / TOA plot over the visible time, coloured by PA, CW as squares
        t0, t1 = self.pdw_plot.getViewBox().viewRange()[0]
        vis = np.flatnonzero((a["toa"] >= t0) & (a["toa"] <= t1))
        if len(vis) > PDW_PLOT_POINTS:
            # draw every 2^k-th pulse, over the whole visible time; picked by
            # running number so the same ones stay on screen as it scrolls
            k = 2 ** int(np.ceil(np.log2(len(vis) / PDW_PLOT_POINTS)))
            vis = vis[(vis + self.pdw_first) % k == 0]
        sel = a[vis]
        if len(sel):
            lo, hi = float(np.percentile(sel["pa"], 5)), float(sel["pa"].max())
            ci = np.clip((sel["pa"] - lo) / max(hi - lo, 1.0) * 63, 0, 63).astype(int)
            sym = np.where(sel["flags"] & pdw.FLAG_CW, "s", "o")
            self.pdw_scatter.setData(x=sel["toa"], y=sel["rf"],
                                     brush=[self.pdw_brushes[k] for k in ci], symbol=list(sym))
        else:
            self.pdw_scatter.clear()
        # newest PDWs first
        rows = []
        for p in a[-PDW_TABLE_ROWS:][::-1]:
            rows.append((f"{p['toa']:.6f}", f"{p['pw'] * 1e6:.2f}", f"{p['rf'] / 1e6:.4f}",
                         f"{p['bw'] / 1e3:.0f}", f"{p['pa']:.1f}", f"{p['snr']:.1f}",
                         "" if np.isnan(p["dphi"]) else f"{p['dphi']:.0f}",
                         pdw.flag_text(int(p["flags"]))))
        self.pdw_model.set_rows(rows)
        last = float(a["toa"].max())
        em = pdw.emitters(a[a["toa"] >= last - EMITTER_SPAN], binw, frame * 4 ** c["decim"])
        rows = []
        for e in em[:200]:
            pri = e["pri"]
            rows.append((f"{e['n']}", f"{e['rf'] / 1e6:.4f}", f"{e['bw'] / 1e3:.0f}",
                         f"{e['pw'] * 1e6:.2f}", "" if np.isnan(pri) else f"{pri * 1e6:.1f}",
                         "" if np.isnan(pri) else f"{1 / pri:,.1f}", f"{e['pa']:.1f}",
                         f"{last - e['last']:.2f}", "CW" if e["cw"] else "pulsed"))
        self.emit_model.set_rows(rows)

    # ---- configuration
    def _to_custom(self, *_):
        # a manual change leaves the preset: show "Custom" (no restart)
        if self.preset.currentIndex() != 0:
            self.preset.blockSignals(True)
            self.preset.setCurrentIndex(0)
            self.preset.blockSignals(False)
            self.preset_info.setText("")

    def apply_preset(self):
        p = self.preset.currentData()
        if p is None:
            self.preset_info.setText("")
            return
        name, over, rate, freq, gain, n, desc = p
        self.preset_info.setText(desc)
        widgets = (self.mode, self.rate, self.nch, self.freq, self.gain, self.size, self.window)
        for w in widgets:                 # set everything, then restart once
            w.blockSignals(True)
        self.mode.setCurrentIndex(1 if over else 0)
        self._fill_rates(over)
        self.rate.setCurrentIndex(max(0, self.rate.findData(rate)))
        self.nch.setCurrentIndex(0)
        self.nch.setEnabled(not over)
        self.freq.setValue(freq / 1e6)
        self.gain.setValue(gain)
        self.size.setCurrentIndex(max(0, self.size.findData(n)))
        self.window.setChecked(True)
        for w in widgets:
            w.blockSignals(False)
        if self.acq and self.acq.is_alive():
            self.stop()
        self.start()

    def _fill_rates(self, over):
        self.rate.clear()
        for r in (OVER_RATES if over else NORMAL_RATES):
            self.rate.addItem(f"{r / 1e6:g} MSPS", r)
        self.rate.setCurrentIndex(self.rate.count() - 1 if over else 3)

    def mode_changed(self):
        over = self.mode.currentIndex() == 1
        self.rate.blockSignals(True)
        self._fill_rates(over)
        self.rate.blockSignals(False)
        self.nch.setEnabled(not over)
        if over:
            self.nch.setCurrentIndex(0)
        self.restart_if_running()

    def config(self):
        over = self.mode.currentIndex() == 1
        rate = self.rate.currentData()
        nch = 1 if over else self.nch.currentIndex() + 1
        n = self.size.currentData()
        d = max(self.decim.currentData(), min_decim(rate, nch, over))
        return dict(oversample=over, rate=rate, nch=nch, freq=self.freq.value() * 1e6,
                    gain=self.gain.value(), n=n, window=self.window.isChecked(),
                    decim=d, bpf=self.bpf_value(rate))

    # ---- band-pass
    def bpf_value(self, rate=None):
        """(offset_hz, bw_hz) clamped to the sample rate, or None when off."""
        if not self.bpf_on.isChecked():
            return None
        rate = rate or self.rate.currentData()
        off = max(-rate / 2, min(rate / 2, self.bpf_off.value() * 1e6))
        bw = max(1e3, min(rate, self.bpf_bw.value() * 1e6))
        return (off, bw)

    def bpf_show(self):
        bp = self.bpf_value()
        self.bpf_region.setVisible(bp is not None)
        if bp:
            fc = self.freq.value() * 1e6 + bp[0]
            self._bpf_sync = True
            self.bpf_region.setRegion((fc - bp[1] / 2, fc + bp[1] / 2))
            self._bpf_sync = False
        self.wfc_changed()
        self.pdw_sync_rf()

    # ---- waterfall colours inside the pass band
    def wfc_changed(self):
        """Enable the colour controls that apply, and repaint with them."""
        on = self.bpf_on.isChecked()
        manual = self.wfc_mode.currentIndex() == WFC_MANUAL
        self.wfc_mode.setEnabled(on)
        self.wfc_fit.setEnabled(on and self.wfc_band is not None)
        for w in (self.wfc_min, self.wfc_max):
            w.setEnabled(on and manual)
        self.wfc_paint()

    def wfc_set(self, lo, hi):
        for w, v in ((self.wfc_min, lo), (self.wfc_max, hi)):
            w.blockSignals(True)
            w.setValue(v)
            w.blockSignals(False)

    def wfc_edited(self, w):
        # keep max above min: the limit being edited pushes the other one
        lo, hi = self.wfc_min.value(), self.wfc_max.value()
        if hi < lo + 1.0:
            self.wfc_set(*((lo, lo + 1.0) if w is self.wfc_min else (hi - 1.0, hi)))
        self.wfc_paint()

    def wfc_fit_now(self):
        if self.wfc_band:
            self.wfc_set(*self.wfc_auto())
            self.wfc_mode.setCurrentIndex(WFC_MANUAL)
            self.wfc_paint()

    def wfc_auto(self):
        lo, hi = self.wfc_band
        return lo, max(hi, lo + WFC_MIN_SPAN)

    def wfc_track(self, row, c, active):
        """Follow the pass band levels: smoothed floor, fast-attack peak."""
        had = self.wfc_band is not None
        lv = None
        if active:
            off, bw = c["bpf"]
            lv = band_levels(row, c["n"], 4 if c["oversample"] else 2, off / c["rate"], bw / c["rate"])
        if lv is None:
            self.wfc_band = None
        elif not had:
            self.wfc_band = lv
        else:
            lo, hi = self.wfc_band
            self.wfc_band = (0.9 * lo + 0.1 * lv[0], max(lv[1], 0.97 * hi + 0.03 * lv[1]))
        if had != (self.wfc_band is not None):
            self.wfc_fit.setEnabled(self.bpf_on.isChecked() and not had)

    def wfc_levels(self):
        """Colour limits (dBFS) for the waterfall."""
        mode = self.wfc_mode.currentIndex()
        if self.bpf_on.isChecked():
            if mode == WFC_AUTO and self.wfc_band:
                self.wfc_set(*self.wfc_auto())       # show the limits in use
                return self.wfc_auto()
            if mode == WFC_MANUAL:
                return self.wfc_min.value(), self.wfc_max.value()
        return self.wf_lo, self.wf_lo + 60

    def wfc_paint(self):
        if self.wf is not None:
            self.wfimg.setLevels(self.wfc_levels())

    def bpf_changed(self):
        self.bpf_show()
        self.live(bpf=self.bpf_value())

    def bpf_dragged(self):
        if self._bpf_sync:
            return
        lo, hi = self.bpf_region.getRegion()
        fc = self.freq.value() * 1e6
        for w in (self.bpf_off, self.bpf_bw):
            w.blockSignals(True)
        self.bpf_off.setValue(((lo + hi) / 2 - fc) / 1e6)
        self.bpf_bw.setValue((hi - lo) / 1e6)
        for w in (self.bpf_off, self.bpf_bw):
            w.blockSignals(False)
        self.bpf_changed()

    def live(self, **kw):
        if self.acq and self.acq.is_alive():
            self.acq.set_live(**kw)

    def live_fft(self):
        c = self.config()
        self.reset_peak()
        self.live(n=c["n"], window=c["window"], decim=c["decim"])

    def restart_if_running(self):
        if self.acq and self.acq.is_alive():
            self.stop()
            self.start()

    def start(self):
        self.reset_peak()
        self.pdw_worker.restart()
        self.acq = Acquisition(self.config(), self.fpga, self.pdw_worker)
        self.fpga = None                 # load the bitstream once
        self.acq.start()
        self.start_btn.setText("Stop")

    def stop(self):
        if self.acq:
            self.acq.stop()
            self.acq.join(timeout=5)
        self.start_btn.setText("Start")

    def toggle(self):
        if self.acq and self.acq.is_alive():
            self.stop()
        else:
            self.start()

    def reset_peak(self):
        self.peak = None
        self.ema = None
        self.wf = None

    # ---- display
    def tick(self):
        if not self.acq:
            return
        spec, st = self.acq.take()
        c = self.acq.cfg
        if st["error"]:
            self.status.setText(f"ERROR: {st['error']}")
            self.start_btn.setText("Start")
            return
        now = time.time()
        t0, f0, w0 = self.last_stats
        if now - t0 >= 1.0:
            self.fps = (st["frames"] - f0) / (now - t0)
            self.wps = (st["words"] - w0) / (now - t0)
            self.last_stats = (now, st["frames"], st["words"])
        fps, wps = getattr(self, "fps", 0.0), getattr(self, "wps", 0.0)
        hint = ""
        if st["running"] and st["frames"] == 0 and st["words"] > 4e6:
            hint = "  — no FFT frames: is the fft FPGA image loaded? (use --fpga)"
        self.status.setText(
            f"{st['phase']} | {c['rate'] / 1e6:g} MSPS "
            f"{'oversample 8-bit' if c['oversample'] else '16-bit'} x{c['nch']} | N={c['n']} "
            f"decim 1/{4 ** c['decim']} | {fps:,.0f} frames/s, USB {wps / 1e6:.2f} Mword/s | "
            f"frames {st['frames']:,}  bad hdr {st['bad']}  gaps {st['gaps']}  exp {st['exp']} | "
            f"band-pass {st.get('bpf', '?')}"
            f"{'  timeouts ' + str(st['timeouts']) if st['timeouts'] else ''}{hint}")
        md = min_decim(c["rate"], c["nch"], c["oversample"])
        note = ""
        if md and c["decim"] == md and self.decim.currentData() < md:
            note = (f"\nUSB limit: {usb_bytes(c['rate'], c['nch'], c['oversample']) / 1e6:.0f} MB/s "
                    f"exceeds {USB_BUDGET_BYTES / 1e6:.0f} MB/s, so 1/{4 ** md} of the frames are sent.")
        self.info.setText(
            f"FPGA processes {c['rate'] / c['n']:,.0f} frames/s; "
            f"{c['rate'] / c['n'] / 4 ** c['decim']:,.0f}/s sent to the host "
            f"({usb_bytes(c['rate'], c['nch'], c['oversample'], c['decim']) / 1e6:.0f} MB/s).{note}")
        if spec is None:
            return
        n = c["n"]
        cg = 0.35875 if c["window"] else 1.0
        ref = (2048.0 * n * cg) ** 2
        db = 10 * np.log10(spec / ref + 1e-30)
        a = self.avg.value() / 100.0
        if self.ema is None or self.ema.shape != db.shape:
            self.ema = db
        else:
            self.ema = np.where(np.isnan(db), db, a * self.ema + (1 - a) * db)
        f = c["freq"] + (np.arange(n) - n / 2) * c["rate"] / n
        span = (c["freq"], c["rate"], n)
        if span != getattr(self, "span", None):      # follow retune / resize
            self.span = span
            self.spec.setXRange(f[0], f[-1], padding=0)
            self.wfplot.setYRange(0, WATERFALL_ROWS, padding=0)
        for k, cur in enumerate(self.curves):
            if k < len(self.ema):
                cur.setData(f, self.ema[k], connect="finite")
            else:
                cur.setData([], [])
        if self.hold.isChecked():
            self.peak = self.ema[0] if self.peak is None or self.peak.shape != self.ema[0].shape \
                else np.fmax(self.peak, self.ema[0])
            self.peak_curve.setData(f, self.peak, connect="finite")
        else:
            self.peak_curve.setData([], [])
        # strongest bin away from the LO/DC residue
        e = np.nan_to_num(self.ema[0], nan=-300.0)
        e[n // 2 - 2:n // 2 + 3] = -300.0
        k = int(np.argmax(e))
        self.marker.setText(f"{f[k] / 1e6:.3f} MHz  {e[k]:.1f} dBFS")
        self.marker.setPos(f[k], e[k])
        # waterfall: ring buffer, max-pooled to <= WATERFALL_COLS columns,
        # colour levels from the newest row (cheap at 25 Hz)
        row = np.nan_to_num(db[0], nan=np.nanmin(db[0]))
        if n > WATERFALL_COLS:
            row = row.reshape(WATERFALL_COLS, n // WATERFALL_COLS).max(1)
        if self.wf is None or self.wf.shape[1] != len(row):
            self.wf = np.full((WATERFALL_ROWS, len(row)), float(np.median(row)), np.float32)
            self.wf_idx, self.wf_lo = 0, float(np.percentile(row, 5))
        self.wf[self.wf_idx] = row
        self.wf_idx = (self.wf_idx + 1) % WATERFALL_ROWS
        self.wf_lo = 0.95 * self.wf_lo + 0.05 * float(np.percentile(row, 5))
        self.wfc_track(row, c, bool(c.get("bpf")) and st.get("bpf", "").endswith("wide"))
        img = np.concatenate((self.wf[self.wf_idx:], self.wf[:self.wf_idx]))  # newest on top
        self.wfimg.setImage(img, levels=self.wfc_levels(), autoLevels=False)
        self.wfimg.setRect(QtCore.QRectF(f[0], 0, f[-1] - f[0], WATERFALL_ROWS))

    def closeEvent(self, ev):
        self.stop()
        self.pdw_worker.stop()
        self.pdw_worker.join(timeout=2)
        ev.accept()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--fpga", help="load this .rbf (fft revision) into the FPGA first")
    ap.add_argument("--freq", type=float, default=2440e6)
    ap.add_argument("--rate", type=float, default=30.72e6)
    ap.add_argument("--gain", type=int, default=30)
    ap.add_argument("--oversample", action="store_true", help="start in 122.88 MSPS 8-bit mode")
    ap.add_argument("--start", action="store_true", help="start streaming immediately")
    ap.add_argument("--pdw-log", metavar="CSV", help="append every PDW to this CSV file")
    ap.add_argument("--bpf", metavar="OFFSET:BW", type=lambda v: tuple(float(x) for x in v.split(":")),
                    help="enable the FPGA band-pass: offset from --freq and width in Hz, e.g. 5e6:2e6")
    args = ap.parse_args()
    if args.fpga and not os.path.isfile(args.fpga):
        sys.exit(f"no such file: {args.fpga}")
    app = QtWidgets.QApplication(sys.argv)
    pg.setConfigOption("background", "#121212")
    v = Viewer(args)
    v.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
