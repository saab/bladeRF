#!/usr/bin/env python3
"""
bladerf_scan_view.py - live wideband spectrum / waterfall for the bladeRF 2.0
micro "scan" FPGA revision (rx_hop.vhd: the FPGA hops the RX LO through a
table of AD9361 fast lock profiles at exact timestamps, while RX streams).

Same hop setup as bladeRF-scan (C), through libbladeRF and ctypes; the stream
is cut into hops by timestamp and FFTed with numpy (scanproc.py), and plotted
with pyqtgraph in the style of bladerf_fft_view.py.

  python3 bladerf_scan_view.py [--fpga scanxA9.rbf] [--range 2e9:6e9:50e6]
                               [--dwell 100] [--gain 40] [--start]

If the FPGA is not the scan revision, the newest hdl/quartus/scanx*/*.rbf of
this tree is loaded (RAM only), or the one given with --fpga.

Each frequency is only watched for (dwell - settle) of every sweep, so short
bursts are caught at random; "Waterfall: peak" shows them best. RX gain
changes pause the hopper for a moment (it owns the AD9361 SPI while it runs);
range, rate, dwell and settle changes restart the scan, reusing the fast lock
profiles of frequencies already calibrated (Recalibrate measures them again:
they drift with temperature).

Status bar counters: "missed" hops (hop sequence late, FPGA), "lost" samples
(USB/FPGA overrun), "dropped" (samples the host skipped because its FFTs fell
behind; the display then averages fewer sweeps). All should stay 0. The host
FFT needs about one CPU core at 61.44 MSPS; the scanfft revision does it on
the FPGA.
Levels are relative to full scale and not calibrated; one AD9361 gain table is
used for the whole scan, so levels are offset across 1.3 and 4 GHz.
"""
import argparse
import ctypes as C
import ctypes.util
import glob
import os
import queue
import sys
import threading
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import scanproc  # noqa: E402

try:
    from PyQt6 import QtCore, QtWidgets
except ImportError:                      # pragma: no cover
    from PyQt5 import QtCore, QtWidgets
import pyqtgraph as pg

# ---------------------------------------------------------------------------
# libbladeRF via ctypes
# ---------------------------------------------------------------------------
FORMAT_SC16_Q11_META = 2      # enum: SC16_Q11, SC16_Q11_PACKED, SC16_Q11_META
# AD9361 RX FIR. libbladeRF's default (DEC1) lifts the band edges: on hardware a
# tone at +-24 MHz (61.44 MSPS) read +4.4 dB and the noise floor +6.3 dB, so every
# hop boundary showed as a spike. Bypassed, the response is within 1.5 dB (the
# analog filter's droop) and the floor within 0.7 dB across the hop, with the
# same SNR; the half-band filters still do the anti-aliasing.
RXFIR_BYPASS, RXFIR_DEC1 = 0, 2
RX_X1 = 0
DIR_RX = 0
GAIN_MGC = 1
META_FLAG_RX_NOW = 1 << 31
META_STATUS_OVERRUN = 1 << 0
ERR_TIMEOUT = -6
CH_RX0 = 0

# rx_hop registers (word numbers; the wishbone byte address is 4 x word)
GPIO_WB_PRESENT = 1 << 6           # config_gpio readback: wishbone slave present
HOP_ID = 0x484F5031                # "HOP1"
HOP_MAX = 256
R_ID, R_CTRL, R_LAST, R_DWELL, R_START_LO, R_START_HI = 0x000, 0x002, 0x003, 0x004, 0x005, 0x006
R_POLLS, R_HOPS, R_MISSED, R_BUSYMAX, R_TABLE = 0x007, 0x008, 0x009, 0x00B, 0x800
POLLS = 1
R_INFO = 0x001
# rx_hop features (INFO bits) and their CTRL enables, see rx_hop.vhd
INFO_DELTA, INFO_PE = 1 << 18, 1 << 19
CTRL_DELTA, CTRL_PE = 1 << 8, 1 << 9
HOP_BUSY_US = 22 + 0.75 * POLLS    # hop sequence in the FPGA

# fast lock profile registers, as ad9361_fastlock_store()
PROFILE_REGS = (0x231, 0x232, 0x233, 0x234, 0x235, 0x236, 0x237, 0x238,
                0x239, 0x23B, 0x23E, 0x23F, 0x240, 0x242, 0x250, 0x251, 0x005)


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


class Meta(C.Structure):
    _fields_ = [("timestamp", C.c_uint64), ("flags", C.c_uint32), ("status", C.c_uint32),
                ("actual_count", C.c_uint), ("reserved", C.c_uint8 * 32)]


lib = _load_lib()
lib.bladerf_strerror.restype = C.c_char_p
_sig = {
    "bladerf_open": [C.POINTER(C.c_void_p), C.c_char_p],
    "bladerf_close": [C.c_void_p],
    "bladerf_load_fpga": [C.c_void_p, C.c_char_p],
    "bladerf_set_frequency": [C.c_void_p, C.c_int, C.c_uint64],
    "bladerf_set_sample_rate": [C.c_void_p, C.c_int, C.c_uint, C.POINTER(C.c_uint)],
    "bladerf_set_bandwidth": [C.c_void_p, C.c_int, C.c_uint, C.POINTER(C.c_uint)],
    "bladerf_set_rfic_rx_fir": [C.c_void_p, C.c_int],
    "bladerf_set_gain_mode": [C.c_void_p, C.c_int, C.c_int],
    "bladerf_set_gain": [C.c_void_p, C.c_int, C.c_int],
    "bladerf_sync_config": [C.c_void_p, C.c_int, C.c_int, C.c_uint, C.c_uint, C.c_uint, C.c_uint],
    "bladerf_config_gpio_read": [C.c_void_p, C.POINTER(C.c_uint32)],
    "bladerf_enable_module": [C.c_void_p, C.c_int, C.c_bool],
    "bladerf_sync_rx": [C.c_void_p, C.c_void_p, C.c_uint, C.c_void_p, C.c_uint],
    "bladerf_get_timestamp": [C.c_void_p, C.c_int, C.POINTER(C.c_uint64)],
    "bladerf_get_rfic_register": [C.c_void_p, C.c_uint16, C.POINTER(C.c_uint8)],
    "bladerf_set_rfic_register": [C.c_void_p, C.c_uint16, C.c_uint8],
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


def find_bitstream():
    """Newest scan revision bitstream built in this tree, or None."""
    root = os.path.abspath(os.path.join(os.path.dirname(__file__), *[".."] * 4))
    found = glob.glob(os.path.join(root, "hdl", "quartus", "scanx*", "scanx*.rbf"))
    return max(found, key=os.path.getmtime) if found else None


def hop_freqs(fa, fb, step):
    n = int(np.ceil((fb - fa) / step - 1e-9))
    return fa + (np.arange(n) + 0.5) * step


REF_HZ = 38.4e6                # the board's reference clock (its harmonics show as spurs)
ALIGN_MIN_N = 64               # smallest FFT size: an aligned grid suits every size above


def align_unit(rate):
    """Hop centres on multiples of this put every multiple of REF_HZ on an
    FFT bin centre for every FFT size >= ALIGN_MIN_N (sample clock and LO
    both come from REF_HZ, so the spurs are coherent with the bins); None
    if the rate does not allow it."""
    u = rate / ALIGN_MIN_N
    h = REF_HZ / u
    return u if abs(h - round(h)) < 1e-9 else None


LO_MIN, LO_MAX = 70e6, 6e9    # AD9361 RX LO range (libbladeRF)


def hop_grid(fa, fb, step, rate, align=True, max_step=None):
    """-> (hop centres, step). With align, the hops keep their number and
    the step is rounded up to a multiple of align_unit(rate) (by less than
    one unit), or else rounded down with one hop more (if the wider step
    would pass max_step or a centre would leave the LO range); the centres
    sit on multiples of the unit, still covering fa..fb, with the reference
    harmonics as far from every hop centre (its LO leakage) as the grid
    allows."""
    u = align_unit(rate) if align else None
    if u is None:
        return hop_freqs(fa, fb, step), step
    n = int(np.ceil((fb - fa) / step - 1e-9))
    su_up = int(np.ceil((fb - fa) / (n * u) - 1e-9))
    su_dn = int(step // u)
    h = int(round(REF_HZ / u))
    for su in (su_up, su_dn):
        if su < 1 or (max_step is not None and su * u > max_step):
            continue
        n = int(np.ceil((fb - fa) / (su * u) - 1e-9))
        lo = max(int(np.ceil(fb / u - n * su + su / 2 - 1e-9)),       # last hop reaches fb
                 int(np.ceil(LO_MIN / u - 1e-9)))
        hi = min(int(np.floor(fa / u + su / 2 + 1e-9)),               # first hop reaches fa
                 int(np.floor(LO_MAX / u + 1e-9)) - su * (n - 1))
        if lo > hi:
            continue
        mid = (lo + hi) / 2
        best = None
        for c0 in range(lo, hi + 1):
            r = (c0 + su * np.arange(n)) % h
            key = (int(np.minimum(r, h - r).min()), -abs(c0 - mid))   # clearance, then centred
            if best is None or key > best[0]:
                best = (key, c0)
        return (best[1] + su * np.arange(n)) * u, su * u
    return hop_freqs(fa, fb, step), step


class Radio:
    """The device calls the scan needs."""

    def __init__(self, dev):
        self.dev = dev

    def wr(self, word, v):
        check(lib.bladerf_wishbone_master_write(self.dev, 4 * word, v & 0xFFFFFFFF), f"hop reg {word:#x}")

    def rd(self, word):
        v = C.c_uint32()
        check(lib.bladerf_wishbone_master_read(self.dev, 4 * word, C.byref(v)), f"hop reg {word:#x}")
        return v.value

    def rr(self, a):
        v = C.c_uint8()
        check(lib.bladerf_get_rfic_register(self.dev, a, C.byref(v)), f"rfic {a:#x}")
        return v.value

    def rw(self, a, v):
        check(lib.bladerf_set_rfic_register(self.dev, a, v), f"rfic {a:#x}")

    def hopper_present(self):
        """Never touch the wishbone bus without the flag: no slave = Nios stall."""
        g = C.c_uint32()
        check(lib.bladerf_config_gpio_read(self.dev, C.byref(g)), "config_gpio_read")
        return bool(g.value & GPIO_WB_PRESENT) and self.rd(R_ID) == HOP_ID

    def timestamp(self):
        t = C.c_uint64()
        check(lib.bladerf_get_timestamp(self.dev, DIR_RX, C.byref(t)), "get_timestamp")
        return t.value

    def read_profile(self):
        """Fast lock profile of the current RX tuning, as ad9361_fastlock_store()."""
        r = [self.rr(a) for a in PROFILE_REGS]
        I0, I1, F0, F1, F2, ALC, VT0, VT1, AVAR, CP, LF1, LF2, LF3, BIAS, VAR0, VAR1, DIV = r
        cp, r3, c3, r1 = CP & 0x3F, LF3 & 0xF, LF2 & 0xF, LF2 >> 4
        return [I0, I1, F0, F1, F2,
                (BIAS & 7) << 4 | (AVAR & 0xF),
                ((BIAS >> 3) & 3) << 3 | cp,
                cp, r3 << 4 | r3, c3 << 4 | c3,
                (LF1 & 0xF) << 4 | LF1 >> 4,
                r1 << 4 | r1,
                ((VAR0 >> 4) & 7) << 4 | (DIV & 0xF),
                ((VT1 >> 3) & 0xF) << 4 | (VAR1 & 0xF),
                VT0,
                (ALC & 0x7F) << 1 | (VT1 & 1)]


def fix_alc(prof):
    """The PLL may not lock when two consecutive profiles have the same ALC
    word (workaround in ad9361_fastlock_recall()): make neighbours differ,
    including the wrap from the last entry to the first."""
    n = len(prof)
    for i in range(1, n + 1):
        prev, nxt = prof[i - 1][15] >> 1, prof[(i + 1) % n][15] >> 1
        p = prof[i % n]
        w = p[15] >> 1
        if w == prev:
            up = w + 1 if w < 0x7F else w - 2
            if i == n and up == nxt:
                up = w - 1 if w > 0 else w + 2
            p[15] = up << 1 | (p[15] & 1)


def skip_masks(prof):
    """Delta loads: in normal mode (more than 8 entries) the hopper loads
    entry e into the slot that last held entry e - 2 (hop order), so bytes
    equal to that entry's need no write. Bit w set = byte w skipped. Call
    after fix_alc()."""
    n = len(prof)
    if n <= 8:
        return [0] * n
    return [sum(1 << w for w in range(16) if prof[e][w] == prof[(e - 2) % n][w]) for e in range(n)]


def write_table(radio, freqs, prof, port, masks=None):
    """Hop table: profile words 0..3, port/SPDT word 4, skip mask word 5."""
    for i, (p, r4) in enumerate(zip(prof, port)):
        for w in range(4):
            radio.wr(R_TABLE + 8 * i + w, p[4 * w] | p[4 * w + 1] << 8 | p[4 * w + 2] << 16 | p[4 * w + 3] << 24)
        # RX1 only; low band (< 3 GHz) = 2, high band = 1, RX2 switch off
        radio.wr(R_TABLE + 8 * i + 4, r4 | (2 if freqs[i] < 3e9 else 1) << 8)
        if masks is not None:
            radio.wr(R_TABLE + 8 * i + 5, masks[i])


# ---------------------------------------------------------------------------
# Acquisition: RX thread (stream into a pool of buffers) + this thread (hop
# processing, live commands, hopper status, which also feeds its watchdog)
# ---------------------------------------------------------------------------
RX_SAMPLES = 1 << 18           # samples per sync_rx call (4.3 ms at 61.44 MSPS)
POOL = 64                      # buffers between the RX thread and processing (280 ms)
PROFILE_CACHE = {}             # (freq, rate) -> (profile bytes, register 0x004)


class Acquisition(threading.Thread):
    def __init__(self, cfg, fpga=None):
        super().__init__(daemon=True)
        self.cfg = dict(cfg)
        self.fpga = fpga
        self.ctrl = 1                  # hopper CTRL at run (+ delta loads if supported)
        self.cmds = queue.Queue()
        self.stop_evt = threading.Event()
        self.lock = threading.Lock()
        self.proc = None
        self.pending = None            # (mean, max, cnt) summed since last take
        self.stats = dict(phase="starting", error=None, running=False, hops=0, missed=0, lost=0,
                          dropped=0, busymax=0.0, used=0, samples=0, load=0.0, timeouts=0,
                          fpga_note="")
        self.full = queue.Queue()
        self.free = queue.Queue()
        self.rx_err = None
        self.dropped = 0               # samples the RX thread had no buffer for

    # -- called from the GUI thread ------------------------------------------
    def set_live(self, **kw):
        self.cmds.put(kw)

    def take(self):
        with self.lock:
            p, self.pending = self.pending, None
            st = dict(self.stats)
        return p, st

    def stop(self):
        self.stop_evt.set()

    # -- worker --------------------------------------------------------------
    def _phase(self, text):
        with self.lock:
            self.stats["phase"] = text

    def _rx(self, dev):
        meta = Meta()
        dump = np.zeros(2 * RX_SAMPLES, np.int16)
        while not self.stop_evt.is_set():
            try:
                buf = self.free.get_nowait()
            except queue.Empty:
                buf = None
            meta.flags, meta.actual_count, meta.status = META_FLAG_RX_NOW, 0, 0
            tgt = dump if buf is None else buf
            st = lib.bladerf_sync_rx(dev, tgt.ctypes.data, RX_SAMPLES, C.addressof(meta), 2000)
            if st == ERR_TIMEOUT:
                with self.lock:
                    self.stats["timeouts"] += 1
                if buf is not None:
                    self.free.put(buf)
                continue
            if st < 0:
                self.rx_err = f"sync_rx: {lib.bladerf_strerror(st).decode()}"
                self.full.put(None)
                return
            if buf is None:
                self.dropped += meta.actual_count
                continue
            self.full.put((meta.timestamp, meta.actual_count, buf))

    def _configure(self, dev, radio):
        c = self.cfg
        rate = int(c["rate"])
        self._phase("configuring radio")
        check(lib.bladerf_set_sample_rate(dev, CH_RX0, rate, None), "set_sample_rate")
        bw = int(min(56e6, 0.9 * rate))
        check(lib.bladerf_set_bandwidth(dev, CH_RX0, bw, None), "set_bandwidth")
        check(lib.bladerf_set_rfic_rx_fir(dev, RXFIR_BYPASS), "set_rfic_rx_fir")
        check(lib.bladerf_set_gain_mode(dev, CH_RX0, GAIN_MGC), "set_gain_mode")
        check(lib.bladerf_sync_config(dev, RX_X1, FORMAT_SC16_Q11_META, 256, 32768, 32, 3000),
              "sync_config")
        # enabling RX resets the hopper, so it comes before the table
        check(lib.bladerf_enable_module(dev, CH_RX0, True), "enable RX")

        freqs = c["freqs"]
        prof, port = [], []
        for i, f in enumerate(freqs):
            key = (int(f), rate)
            if key not in PROFILE_CACHE:
                self._phase(f"calibrating {i + 1}/{len(freqs)} ({f / 1e6:.0f} MHz)")
                check(lib.bladerf_set_frequency(dev, CH_RX0, int(f)), "set_frequency")
                PROFILE_CACHE[key] = (radio.read_profile(), radio.rr(0x004))
                if self.stop_evt.is_set():
                    raise BladeRFError("stopped")
            p, r4 = PROFILE_CACHE[key]
            prof.append(list(p))
            port.append(r4)
        check(lib.bladerf_set_frequency(dev, CH_RX0, int(freqs[0])), "set_frequency")
        check(lib.bladerf_set_gain(dev, CH_RX0, int(c["gain"])), "set_gain")
        fix_alc(prof)
        self._phase("loading hop table")
        # delta loads (newer bitstreams): only the changed profile bytes
        self.ctrl = 1 | (CTRL_DELTA if radio.rd(R_INFO) & INFO_DELTA and len(freqs) > 8 else 0)
        write_table(radio, freqs, prof, port, skip_masks(prof) if self.ctrl & CTRL_DELTA else None)
        radio.wr(R_LAST, len(freqs) - 1)
        radio.wr(R_DWELL, c["dwell"])
        radio.wr(R_POLLS, POLLS)

    def _fastlock(self, radio, on):
        if on:      # as ad9361_fastlock_prepare(): no VCO calibration
            self.saved = (radio.rr(0x004), radio.rr(0x015), radio.rr(0x230))
            radio.rw(0x25B, 0)
            radio.rw(0x25F, 0)
            radio.rw(0x015, self.saved[1] | 0x02)
            radio.rw(0x230, self.saved[2] | 0x01)
        else:       # as ad9361_fastlock_prepare(false)
            r004, r015, r230 = self.saved
            radio.rw(0x25A, 0)
            a, t = radio.rr(0x236), radio.rr(0x238)
            radio.rw(0x236, a | 0x80)
            radio.rw(0x238, t | 0x01)
            radio.rw(0x236, a & 0x7F)
            radio.rw(0x238, t & 0xFE)
            radio.rw(0x230, r230)
            radio.rw(0x015, r015)
            radio.rw(0x004, r004)

    def _hopper_stop(self, radio):
        radio.wr(R_CTRL, 0)
        for _ in range(100):
            if not radio.rd(R_CTRL) & 2:       # SPI released
                return
            time.sleep(0.001)

    def _hopper_start(self, radio):
        start = radio.timestamp() + int(self.cfg["rate"]) // 10
        radio.wr(R_START_LO, start & 0xFFFFFFFF)
        radio.wr(R_START_HI, start >> 32)
        radio.wr(R_CTRL, self.ctrl)
        self.start_wall = time.time()
        return start

    def _new_proc(self, start):
        c = self.cfg
        return scanproc.ScanProcessor(c["freqs"], c["rate"], c["step"], c["dwell"], c["settle"],
                                      c["nfft"], c["frames"], start, c.get("window", True))

    def run(self):
        dev = C.c_void_p()
        radio = None
        rx = None
        prepared = running = False
        try:
            self._phase("opening device")
            check(lib.bladerf_open(C.byref(dev), None), "open")
            radio = Radio(dev)
            if not radio.hopper_present():
                path = self.fpga or find_bitstream()
                if not path:
                    raise BladeRFError('FPGA is not the "scan" revision and no scanx*.rbf was '
                                       "found: use --fpga")
                self._phase(f"loading FPGA image {os.path.basename(path)}")
                check(lib.bladerf_load_fpga(dev, path.encode()), f"load_fpga {path}")
                lib.bladerf_close(dev)
                dev = C.c_void_p()
                check(lib.bladerf_open(C.byref(dev), None), "reopen")
                radio = Radio(dev)
                if not radio.hopper_present():
                    raise BladeRFError(f"{path} is not the scan revision")
                with self.lock:
                    self.stats["fpga_note"] = f"loaded {os.path.basename(path)} (RAM only)"
            elif self.fpga:
                with self.lock:
                    self.stats["fpga_note"] = "scan revision already loaded, --fpga ignored"
            self._configure(dev, radio)
            self._fastlock(radio, True)
            prepared = True

            for _ in range(POOL):
                self.free.put(np.zeros(2 * RX_SAMPLES, np.int16))
            rx = threading.Thread(target=self._rx, args=(dev,), daemon=True)
            rx.start()
            running = True
            proc = self._new_proc(self._hopper_start(radio))
            with self.lock:
                self.proc = proc
                self.stats["running"] = True
                self.stats["phase"] = "scanning"
            base_hops = base_missed = 0
            last_poll = 0.0
            busy = 0.0
            t_run = time.time()
            while not self.stop_evt.is_set():
                # live changes
                while not self.cmds.empty():
                    kw = self.cmds.get()
                    self.cfg.update(kw)
                    if "gain" in kw:
                        # the hopper owns the AD9361 SPI: pause it, set, rerun
                        base_hops += radio.rd(R_HOPS)
                        base_missed += radio.rd(R_MISSED)
                        self._hopper_stop(radio)
                        check(lib.bladerf_set_gain(dev, CH_RX0, int(self.cfg["gain"])), "set_gain")
                        lost = proc.lost
                        proc.restart(self._hopper_start(radio))
                        proc.lost = lost
                        with self.lock:
                            self.pending = None
                    if {"nfft", "frames", "window"} & kw.keys():
                        lost, expect, start = proc.lost, proc.expect, proc.start
                        proc = self._new_proc(start)
                        proc.lost, proc.expect = lost, expect
                        with self.lock:
                            self.pending = None
                # hopper status, at least every 0.25 s (the watchdog wants < 3.4 s)
                now = time.time()
                if now - last_poll > 0.25:
                    last_poll = now
                    ctrl = radio.rd(R_CTRL)
                    if not ctrl & 1:
                        raise BladeRFError("hopper stopped (watchdog or FPGA reset)")
                    if not ctrl & 4 and now - self.start_wall > 1.0:
                        raise BladeRFError("hopper did not start")
                    hops, missed, bm = radio.rd(R_HOPS), radio.rd(R_MISSED), radio.rd(R_BUSYMAX)
                    with self.lock:
                        self.stats.update(hops=base_hops + hops, missed=base_missed + missed,
                                          busymax=bm / 80.0, dropped=self.dropped,
                                          lost=proc.lost, used=proc.hops_used)
                try:
                    item = self.full.get(timeout=0.1)
                except queue.Empty:
                    continue
                if item is None:
                    raise BladeRFError(self.rx_err or "RX stopped")
                ts, count, buf = item
                t0 = time.perf_counter()
                proc.feed(ts, buf[:2 * count])
                self.free.put(buf)
                if proc.cnt.any():
                    mean_sum = np.where(proc.cnt[:, None] > 0, proc.acc, 0.0)
                    mx = proc.mx.copy()
                    cnt = proc.cnt.copy()
                    frames, ref = proc.frames, proc.ref
                    proc.clear()
                    with self.lock:
                        if self.pending is None or self.pending[0].shape != mean_sum.shape:
                            self.pending = [mean_sum, mx, cnt, frames, ref, proc]
                        else:
                            self.pending[0] += mean_sum
                            np.maximum(self.pending[1], mx, out=self.pending[1])
                            self.pending[2] += cnt
                busy += time.perf_counter() - t0
                with self.lock:
                    self.stats["samples"] += count
                    el = time.time() - t_run
                    if el > 1.0:
                        self.stats["load"] = busy / el
                        busy, t_run = 0.0, time.time()
        except Exception as e:      # report to the GUI
            with self.lock:
                self.stats["error"] = str(e)
        finally:
            self.stop_evt.set()
            if rx:
                rx.join(timeout=3)
            if dev:
                try:
                    if running:
                        self._hopper_stop(radio)
                    if prepared:
                        self._fastlock(radio, False)
                except BladeRFError:
                    pass
                lib.bladerf_enable_module(dev, CH_RX0, False)
                lib.bladerf_set_rfic_rx_fir(dev, RXFIR_DEC1)     # libbladeRF's default
                lib.bladerf_close(dev)
            with self.lock:
                self.stats["running"] = False
                self.stats["phase"] = "stopped"


# ---------------------------------------------------------------------------
# GUI
# ---------------------------------------------------------------------------
RATES = [30.72e6, 40e6, 61.44e6]
WATERFALL_ROWS = 300
WATERFALL_COLS = 2048
LO_HIDE_BINS = 3            # bins each side of every hop's LO replaced (Blackman-Harris main lobe)


# Presets: (name, start MHz, stop MHz, step MHz, dwell us, gain dB, description)
# Allocations are for Sweden / Europe.
PRESETS = [
    ("Full range 2-6 GHz", 2000, 6000, 50, 100, 40,
     "80 hops, 8 ms per sweep. Each frequency is seen 70 us of every 8 ms."),
    ("Wi-Fi / Bluetooth 2.4 GHz", 2400, 2500, 50, 100, 40,
     "2 hops: the whole ISM band every 200 us. Wi-Fi bursts and Bluetooth hops."),
    ("LTE 2600 (2.5-2.7 GHz)", 2500, 2700, 50, 100, 35,
     "Uplink and downlink of 4G band 7, 4 hops."),
    ("S-band radar (2.7-3.1 GHz)", 2700, 3100, 50, 100, 45,
     "Air traffic control and weather radar: pulses show in the peak waterfall."),
    ("5G NR n78 (3.4-3.8 GHz)", 3400, 3800, 50, 100, 45,
     "5G mid-band, time-division: the frames come and go in the waterfall."),
    ("Wi-Fi 5 GHz (5.15-5.85 GHz)", 5150, 5850, 50, 100, 50,
     "All 5 GHz Wi-Fi channels, 14 hops."),
]


CLOCK_HZ = 38.4e6           # the board's reference: its harmonics show as spurs
SPUR_HIDE_BINS = 3          # bins each side of a clock harmonic replaced
SPUR_CAL_S = 5.0            # averaging time of a spur map
SPUR_DIR = os.path.join(os.path.expanduser("~"), ".cache", "bladerf-scan")


def hide_clock_spurs(a, freqs, off, window=True, half=SPUR_HIDE_BINS):
    """a: (n, k) dB per hop; fill the bins around every multiple of CLOCK_HZ
    linearly from their neighbours (as the LO leakage). A spur exactly on a
    bin centre (aligned hop grid) without a window is one bin wide: only
    that bin is filled."""
    a = a.copy()
    k = a.shape[1]
    step = off[1] - off[0]
    for e, fe in enumerate(freqs):
        lo_f, hi_f = fe + off[0], fe + off[-1]
        for m in range(int(np.ceil(lo_f / CLOCK_HZ)), int(np.floor(hi_f / CLOCK_HZ)) + 1):
            jx = (m * CLOCK_HZ - fe - off[0]) / step
            j = int(round(jx))
            half = 0 if not window and abs(jx - j) < 1e-3 else SPUR_HIDE_BINS
            lo, hi = j - half - 1, j + half + 1
            if lo < 0 and hi >= k:
                continue
            if lo < 0:
                a[e, :hi] = a[e, hi]
            elif hi >= k:
                a[e, lo + 1:] = a[e, lo]
            else:
                w = np.linspace(0, 1, hi - lo + 1)[1:-1]
                a[e, lo + 1:hi] = a[e, lo] * (1 - w) + a[e, hi] * w
    return a


class SpurMap:
    """Spur power above the noise floor, per hop and bin, measured with the RX
    input terminated (50 ohm). Valid for one range, rate, FFT size, window and
    gain; stored in SPUR_DIR."""

    def __init__(self, excess, floor):
        self.excess, self.floor = excess, floor

    @staticmethod
    def key(c):
        return (tuple(int(f) for f in c["freqs"]), int(c["rate"]), int(c["nfft"]),
                int(c["gain"]), bool(c.get("window", True)))

    @staticmethod
    def path(key):
        import hashlib
        return os.path.join(SPUR_DIR, "spurmap_" + hashlib.sha1(repr(key).encode()).hexdigest()[:16] + ".npz")

    @classmethod
    def measure(cls, p):
        """p: (n, k) linear mean power: keep what stands 3 dB or more above
        the local floor (running median over 31 bins)."""
        from scipy.ndimage import median_filter
        floor = median_filter(p, size=(1, 31), mode="nearest")
        excess = np.where(p > 2 * floor, p - floor, 0.0)
        return cls(excess.astype(np.float32), floor.astype(np.float32))

    def save(self, key):
        os.makedirs(SPUR_DIR, exist_ok=True)
        np.savez(self.path(key), excess=self.excess, floor=self.floor, key=np.array(repr(key)))

    @classmethod
    def load(cls, key):
        try:
            z = np.load(cls.path(key))
        except OSError:
            return None
        if str(z["key"]) != repr(key):
            return None
        return cls(z["excess"], z["floor"])

    def apply(self, p):
        """Subtract the spur power; a bin keeps at least half the floor seen
        at calibration (noise remains where only a spur was)."""
        if p.shape != self.excess.shape:
            return p
        return np.where(self.excess > 0, np.maximum(p - self.excess, 0.5 * self.floor), p)

    @property
    def count(self):
        return int(((self.excess > 0) & (np.roll(self.excess, 1, 1) == 0)).sum())


class SpurUI:
    """Spur options shared by the scan and scanfft viewers: hide the clock
    harmonics, or subtract a measured spur map."""

    def _spur_widgets(self):
        self.hide_spurs = QtWidgets.QCheckBox("Hide clock spurs")
        self.hide_spurs.setToolTip("Fill the bins at multiples of 38.4 MHz (the board's reference\n"
                                   "clock, which leaks into the RX input) from their neighbours.\n"
                                   "Cosmetic: a signal on such a bin is hidden too.")
        self.sub_spurs = QtWidgets.QCheckBox("Subtract spur map")
        self.sub_spurs.setToolTip("Subtract the spur power measured with the input terminated\n"
                                  "(Measure spur map), so a signal on a spur shows as what is\n"
                                  "above it. Needs a map for this range, rate, FFT size and gain.")
        self.spur_btn = QtWidgets.QPushButton("Measure spur map...")
        self.spur_btn.setToolTip("Average 5 s with the antenna replaced by a 50 ohm load and store\n"
                                 "the spurs for the current range, rate, FFT size and gain.")
        self.spur_btn.clicked.connect(self.measure_spurs)
        self.spur_maps = {}
        self.spur_cal = None
        self.spur_note = ""

    def _spur_map(self, c):
        key = SpurMap.key(c)
        if key not in self.spur_maps:
            self.spur_maps[key] = SpurMap.load(key)
        return self.spur_maps[key]

    def measure_spurs(self):
        r = QtWidgets.QMessageBox.question(
            self, "Spur map",
            "Replace the antenna with a 50 ohm load (or terminate the RX input), then press OK.\n\n"
            f"The spectrum is averaged for {SPUR_CAL_S:.0f} s at the current range, sample rate, FFT "
            "size and gain; a map is needed for each such setting.",
            QtWidgets.QMessageBox.StandardButton.Ok | QtWidgets.QMessageBox.StandardButton.Cancel)
        if r != QtWidgets.QMessageBox.StandardButton.Ok:
            return
        if not (self.acq and self.acq.is_alive()):
            self.start()
        self.spur_cal = dict(until=None, acc=None, cnt=None)

    def _spurs(self, mean, peak, cnt, c):
        """mean, peak: (n, k) linear power. Calibration and subtraction."""
        cal = self.spur_cal
        if cal is not None:
            if cal["until"] is None:
                cal["until"] = time.time() + SPUR_CAL_S        # from the first data of the scan
            good = cnt > 0
            w = np.where(good, cnt, 0)[:, None]
            v = np.where(good[:, None], mean, 0.0) * w
            cal["acc"] = v if cal["acc"] is None or cal["acc"].shape != v.shape else cal["acc"] + v
            cal["cnt"] = w if cal["cnt"] is None or cal["cnt"].shape != w.shape else cal["cnt"] + w
            left = cal["until"] - time.time()
            self.spur_note = f"measuring spur map, {max(0.0, left):.0f} s"
            if left <= 0:
                self.spur_cal = None
                if (cal["cnt"] == 0).any():
                    self.spur_note = "spur map failed: not every hop had data"
                else:
                    m = SpurMap.measure(cal["acc"] / cal["cnt"])
                    key = SpurMap.key(c)
                    m.save(key)
                    self.spur_maps[key] = m
                    self.sub_spurs.setChecked(True)
                    self.reset_peak()
                    self.spur_note = ""
                    QtWidgets.QMessageBox.information(
                        self, "Spur map",
                        f"Stored: {m.count} spurs above the noise floor. Reconnect the antenna.")
            return mean, peak
        if self.sub_spurs.isChecked():
            m = self._spur_map(c)
            if m is None:
                self.spur_note = "no spur map for these settings"
            else:
                self.spur_note = f"spur map: {m.count} spurs subtracted"
                mean, peak = m.apply(mean), m.apply(peak)
        else:
            self.spur_note = ""
        return mean, peak


class Viewer(SpurUI, QtWidgets.QMainWindow):
    def __init__(self, args):
        super().__init__()
        self.setWindowTitle("bladeRF wideband scan")
        self.fpga = args.fpga
        self.acq = None
        self.layout_key = None
        self.reset_peak()
        self.last_stats = (time.time(), 0, 0)
        self.rates = (0.0, 0.0)

        pg.setConfigOptions(antialias=False)
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        lay = QtWidgets.QHBoxLayout(central)

        # ---- controls
        form = QtWidgets.QFormLayout()
        box = QtWidgets.QGroupBox("Settings")
        box.setLayout(form)
        box.setFixedWidth(290)
        lay.addWidget(box)

        def mhz(lo, hi, val, dec=1):
            w = QtWidgets.QDoubleSpinBox()
            w.setRange(lo, hi)
            w.setDecimals(dec)
            w.setSuffix(" MHz")
            w.setValue(val)
            w.setKeyboardTracking(False)
            return w

        fa, fb, step = args.range
        self.preset = QtWidgets.QComboBox()
        self.preset.addItem("Custom", None)
        for p in PRESETS:
            self.preset.addItem(p[0], p)
        self.preset_info = QtWidgets.QLabel()
        self.preset_info.setWordWrap(True)
        self.fa = mhz(70, 6000, fa / 1e6)
        self.fb = mhz(70, 6000, fb / 1e6)
        self.step = mhz(1, 61.44, step / 1e6, 2)
        self.step.setToolTip("Hop spacing. Each hop shows only its own step around its LO;\n"
                             "must not exceed the sample rate (keep it inside the analog filter).")
        self.rate = QtWidgets.QComboBox()
        for r in RATES:
            self.rate.addItem(f"{r / 1e6:g} MSPS", r)
        self.rate.setCurrentIndex(max(0, self.rate.findData(args.rate)))
        self.dwell = QtWidgets.QDoubleSpinBox()
        self.dwell.setRange(30, 100000)
        self.dwell.setDecimals(0)
        self.dwell.setSuffix(" us")
        self.dwell.setValue(args.dwell)
        self.dwell.setKeyboardTracking(False)
        self.dwell.setToolTip(f"Time per hop. The FPGA needs {HOP_BUSY_US:.0f} us per hop; tested\n"
                              "down to 50 us without missed hops.")
        self.settle = QtWidgets.QDoubleSpinBox()
        self.settle.setRange(0, 10000)
        self.settle.setDecimals(0)
        self.settle.setSuffix(" us")
        self.settle.setValue(args.settle)
        self.settle.setKeyboardTracking(False)
        self.settle.setToolTip("Dropped at the start of each hop while the LO settles\n"
                               "(measured 12 us typical, 25 us worst).")
        self.gain = QtWidgets.QSpinBox()
        self.gain.setRange(-15, 60)
        self.gain.setValue(args.gain)
        self.gain.setSuffix(" dB")
        self.gain.setKeyboardTracking(False)
        self.size = QtWidgets.QComboBox()
        for k in range(6, 13):
            self.size.addItem(str(2 ** k), 2 ** k)
        self.size.setCurrentIndex(self.size.findData(args.nfft))
        self.frames = QtWidgets.QComboBox()
        for k in (1, 2, 4):
            self.frames.addItem(str(k), k)
        self.frames.addItem("all that fit", 0)
        self.frames.setToolTip("FFTs per hop, back to back after the settling time.")
        self.avg = QtWidgets.QSlider(QtCore.Qt.Orientation.Horizontal)
        self.avg.setRange(0, 95)
        self.avg.setValue(70)
        self.hold = QtWidgets.QCheckBox("Peak hold")
        self.hold.setChecked(True)
        self.show_max = QtWidgets.QCheckBox("Max per update")
        self.show_max.setToolTip("Strongest FFT frame of each bin since the last screen update.")
        self.hide_lo = QtWidgets.QCheckBox("Hide LO leakage")
        self.hide_lo.setChecked(True)
        self._spur_widgets()
        self.hide_lo.setToolTip("Every hop has its LO/DC residue in its middle: fill those bins\n"
                                "from their neighbours.")
        self.wf_src = QtWidgets.QComboBox()
        self.wf_src.addItems(["Mean", "Peak"])
        self.wf_src.setToolTip("Mean: average power per update. Peak: strongest frame per update,\n"
                               "shows short bursts.")
        self.wfc_mode = QtWidgets.QComboBox()
        self.wfc_mode.addItems(["Auto", "Manual"])
        self.wfc_min, self.wfc_max = QtWidgets.QDoubleSpinBox(), QtWidgets.QDoubleSpinBox()
        for w, val in ((self.wfc_min, -100.0), (self.wfc_max, -40.0)):
            w.setRange(-200.0, 50.0)
            w.setDecimals(1)
            w.setSuffix(" dBFS")
            w.setKeyboardTracking(False)
            w.setValue(val)
        reset = QtWidgets.QPushButton("Reset peak / counters")
        reset.clicked.connect(self.reset_peak)
        self.recal = QtWidgets.QPushButton("Recalibrate")
        self.recal.setToolTip("Measure the fast lock profiles again (they drift with temperature),\n"
                              "then restart the scan.")
        self.recal.clicked.connect(self.recalibrate)
        self.align = QtWidgets.QCheckBox("Align bins to clock spurs")
        self.align.setChecked(True)
        self.align.setToolTip("Hop centres on multiples of rate/64 and the step rounded up (by less\n"
                              "than 1 MHz, same number of hops): every multiple of the 38.4 MHz\n"
                              "reference then falls exactly on an FFT bin centre. Each clock spur\n"
                              "reads the same in every hop and run; without the window it is one\n"
                              "bin wide, so Hide clock spurs blanks only that bin.")
        self.window = QtWidgets.QCheckBox("Blackman-Harris")
        self.window.setChecked(True)
        self.window.setToolTip("Off: rectangular window. Leaks around strong signals, but with\n"
                               "aligned bins a clock spur stays in one bin.")
        self.start_btn = QtWidgets.QPushButton("Start")
        self.start_btn.clicked.connect(self.toggle)

        form.addRow("Preset", self.preset)
        form.addRow(self.preset_info)
        form.addRow("Start", self.fa)
        form.addRow("Stop", self.fb)
        form.addRow("Hop step", self.step)
        form.addRow(self.align)
        form.addRow("Sample rate", self.rate)
        form.addRow("Dwell", self.dwell)
        form.addRow("Settling", self.settle)
        form.addRow("RX gain", self.gain)
        form.addRow("FFT size", self.size)
        form.addRow("Window", self.window)
        form.addRow("FFTs per hop", self.frames)
        form.addRow("Smoothing", self.avg)
        form.addRow(self.hold)
        form.addRow(self.show_max)
        form.addRow(self.hide_lo)
        form.addRow(self.hide_spurs)
        form.addRow(self.sub_spurs)
        form.addRow("Waterfall", self.wf_src)
        form.addRow("  Colors", self.wfc_mode)
        form.addRow("  Color min", self.wfc_min)
        form.addRow("  Color max", self.wfc_max)
        form.addRow(reset)
        form.addRow(self.recal)
        form.addRow(self.spur_btn)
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
        self.max_curve = self.spec.plot(pen=pg.mkPen("#ffb74d", width=1))
        self.curve = self.spec.plot(pen=pg.mkPen("#4fc3f7", width=1))
        self.peak_curve = self.spec.plot(pen=pg.mkPen((255, 255, 255, 90), width=1))
        for cv in (self.curve, self.max_curve, self.peak_curve):
            cv.setDownsampling(auto=True, method="peak")
            cv.setClipToView(True)
        # boundaries of the AD9361 gain tables / RX band switch
        for f, txt in ((1.3e9, "gain table"), (3e9, "RX band"), (4e9, "gain table")):
            ln = pg.InfiniteLine(f, pen=pg.mkPen((255, 255, 255, 40), style=QtCore.Qt.PenStyle.DotLine),
                                 label=txt, labelOpts=dict(position=0.95, color=(200, 200, 200, 120)))
            self.spec.addItem(ln)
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

        self.status = QtWidgets.QLabel("stopped")
        self.statusBar().addWidget(self.status, 1)

        self.preset.currentIndexChanged.connect(lambda _: self.apply_preset())
        for sig in (self.fa.valueChanged, self.fb.valueChanged, self.step.valueChanged,
                    self.rate.currentIndexChanged, self.dwell.valueChanged, self.settle.valueChanged,
                    self.align.toggled):
            sig.connect(self._to_custom)
            sig.connect(self.restart_if_running)
        self.gain.valueChanged.connect(self._to_custom)
        self.gain.valueChanged.connect(lambda v: self.live(gain=v))
        self.window.toggled.connect(lambda _: self.live_fft())
        self.size.currentIndexChanged.connect(lambda _: self.live_fft())
        self.frames.currentIndexChanged.connect(lambda _: self.live_fft())
        self.wfc_mode.currentIndexChanged.connect(lambda _: self.wfc_changed())
        self.wfc_changed()
        self.update_info()

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(40)
        self.resize(1600, 950)
        if args.start:
            self.toggle()

    # ---- configuration
    def config(self):
        """Scan settings from the controls, or (None, reason)."""
        rate = self.rate.currentData()
        fa, fb, step = self.fa.value() * 1e6, self.fb.value() * 1e6, self.step.value() * 1e6
        dwell_us, settle_us = self.dwell.value(), self.settle.value()
        nfft = self.size.currentData()
        if fb <= fa:
            return None, "Stop must be above start."
        if step > rate:
            return None, "The hop step must not exceed the sample rate."
        freqs, step = hop_grid(fa, fb, step, rate, self.align.isChecked(), max_step=rate)
        if not 2 <= len(freqs) <= HOP_MAX:
            return None, f"{len(freqs)} hops: must be 2 to {HOP_MAX}. Change the range or step."
        dwell, settle = int(dwell_us * 1e-6 * rate), int(settle_us * 1e-6 * rate)
        if dwell_us < HOP_BUSY_US + 1 or settle + nfft > dwell:
            return None, (f"Dwell too short: it needs more than {HOP_BUSY_US + 1:.0f} us and room for "
                          f"the settling time plus one FFT ({nfft / rate * 1e6:.1f} us).")
        return dict(rate=rate, step=step, freqs=freqs, dwell=dwell, settle=settle, nfft=nfft,
                    frames=self.frames.currentData(), gain=self.gain.value(),
                    window=self.window.isChecked()), None

    def update_info(self):
        c, err = self.config()
        if err:
            self.info.setText(f"<b>{err}</b>")
            return
        rate, n = c["rate"], len(c["freqs"])
        fit = (c["dwell"] - c["settle"]) // c["nfft"]
        fr = fit if not c["frames"] else min(c["frames"], fit)
        sweep = n * c["dwell"] / rate
        used = fr * c["nfft"] / rate
        self.info.setText(
            f"{n} hops of {c['step'] / 1e6:.2f} MHz, sweep {sweep * 1e3:.2f} ms ({1 / sweep:,.0f}/s). Each frequency is seen "
            f"{used * 1e6:.0f} us of every {sweep * 1e3:.2f} ms ({100 * used / sweep:.1f}%), "
            f"{fr} FFT{'s' if fr > 1 else ''} of {c['nfft']} per hop, "
            f"bin {rate / c['nfft'] / 1e3:.0f} kHz. Levels are not calibrated; the gain table "
            "is the start frequency's.")

    def _to_custom(self, *_):
        if self.preset.currentIndex() != 0:
            self.preset.blockSignals(True)
            self.preset.setCurrentIndex(0)
            self.preset.blockSignals(False)
            self.preset_info.setText("")
        self.update_info()

    def apply_preset(self):
        p = self.preset.currentData()
        if p is None:
            self.preset_info.setText("")
            return
        _, fa, fb, step, dwell, gain, desc = p
        self.preset_info.setText(desc)
        widgets = (self.fa, self.fb, self.step, self.rate, self.dwell, self.gain)
        for w in widgets:                 # set everything, then restart once
            w.blockSignals(True)
        self.fa.setValue(fa)
        self.fb.setValue(fb)
        self.step.setValue(step)
        self.rate.setCurrentIndex(self.rate.findData(61.44e6))
        self.dwell.setValue(dwell)
        self.gain.setValue(gain)
        for w in widgets:
            w.blockSignals(False)
        self.update_info()
        if self.acq and self.acq.is_alive():
            self.stop()
        self.start()

    def live(self, **kw):
        self.reset_peak()
        if self.acq and self.acq.is_alive():
            self.acq.set_live(**kw)

    def live_fft(self):
        self.update_info()
        c, err = self.config()
        if err:
            return
        self.live(nfft=c["nfft"], frames=c["frames"], window=c["window"])

    def restart_if_running(self, *_):
        if self.acq and self.acq.is_alive():
            self.stop()
            self.start()

    def recalibrate(self):
        PROFILE_CACHE.clear()
        self.restart_if_running()

    def start(self):
        c, err = self.config()
        if err:
            self.status.setText(f"not started: {err}")
            return
        self.reset_peak()
        self.acq = Acquisition(c, self.fpga)
        self.fpga = None                 # load the bitstream once
        self.acq.start()
        self.start_btn.setText("Stop")

    def stop(self):
        if self.acq:
            self.acq.stop()
            self.acq.join(timeout=8)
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
        self.wf_lo = None

    def wfc_changed(self):
        manual = self.wfc_mode.currentIndex() == 1
        for w in (self.wfc_min, self.wfc_max):
            w.setEnabled(manual)

    # ---- display
    def _status(self, st, c):
        now = time.time()
        t0, s0, h0 = self.last_stats
        if now - t0 >= 1.0:
            self.rates = ((st["samples"] - s0) / (now - t0), (st["used"] - h0) / (now - t0))
            self.last_stats = (now, st["samples"], st["used"])
        sps, hps = self.rates
        n = len(c["freqs"])
        hw_lost = max(0, st["lost"] - st["dropped"])    # gaps the host did not cause itself
        bad = st["missed"] or hw_lost or st["dropped"]
        self.status.setText(
            f"{st['phase']} | {c['rate'] / 1e6:g} MSPS, {sps / 1e6:.2f} MS/s in | {n} hops, "
            f"{hps / n:,.0f} sweeps/s | hops {st['hops']:,}  "
            f"{'<b>' if bad else ''}missed {st['missed']}  lost {hw_lost:,}  "
            f"dropped {st['dropped']:,}{'</b>' if bad else ''} | hop sequence max "
            f"{st['busymax']:.1f} us | processing {100 * st['load']:.0f}%"
            f"{'  timeouts ' + str(st['timeouts']) if st['timeouts'] else ''}"
            f"{' | ' + st['fpga_note'] if st['fpga_note'] else ''}"
            f"{' | ' + self.spur_note if self.spur_note else ''}")

    def _hide_lo(self, a, off):
        """a: (n, k) dB per hop; fill the bins around each hop's LO linearly."""
        j0 = int(np.argmin(np.abs(off)))
        lo, hi = j0 - LO_HIDE_BINS - 1, j0 + LO_HIDE_BINS + 1
        if lo < 0 or hi >= a.shape[1]:
            return a
        a = a.copy()
        w = np.linspace(0, 1, hi - lo + 1)[1:-1]
        a[:, lo + 1:hi] = a[:, lo:lo + 1] * (1 - w) + a[:, hi:hi + 1] * w
        return a

    def tick(self):
        if not self.acq:
            return
        p, st = self.acq.take()
        c = self.acq.cfg
        if st["error"]:
            self.status.setText(f"ERROR: {st['error']}")
            self.start_btn.setText("Start")
            return
        self._status(st, c)
        if p is None:
            return
        acc, mx, cnt, frames, ref, proc = p
        with np.errstate(divide="ignore", invalid="ignore"):
            mean, peak = acc / (cnt[:, None] * frames) / ref, mx / ref
            mean, peak = self._spurs(mean, peak, cnt, c)
            mean = 10 * np.log10(mean + 1e-30)
            peak = 10 * np.log10(peak + 1e-30)
        mean[cnt == 0] = np.nan
        peak[cnt == 0] = np.nan
        if self.hide_lo.isChecked():
            mean, peak = self._hide_lo(mean, proc.off), self._hide_lo(peak, proc.off)
        if self.hide_spurs.isChecked():
            mean = hide_clock_spurs(mean, proc.freqs, proc.off, c.get("window", True))
            peak = hide_clock_spurs(peak, proc.freqs, proc.off, c.get("window", True))
        f = proc.freq_axis
        mean, peak = mean.ravel(), peak.ravel()
        key = (f[0], f[-1], len(f))
        if key != self.layout_key:            # new range / FFT size
            self.layout_key = key
            self.reset_peak()
            self.spec.setXRange(f[0], f[-1], padding=0)
            self.wfplot.setYRange(0, WATERFALL_ROWS, padding=0)
        a = self.avg.value() / 100.0
        if self.ema is None or self.ema.shape != mean.shape:
            self.ema = mean
        else:
            self.ema = np.where(np.isnan(mean), self.ema, a * self.ema + (1 - a) * mean)
        self.curve.setData(f, self.ema, connect="finite")
        self.max_curve.setData(f, peak, connect="finite") if self.show_max.isChecked() \
            else self.max_curve.setData([], [])
        if self.hold.isChecked():
            self.peak = peak if self.peak is None or self.peak.shape != peak.shape \
                else np.fmax(self.peak, peak)
            self.peak_curve.setData(f, self.peak, connect="finite")
        else:
            self.peak_curve.setData([], [])
        e = np.nan_to_num(self.ema, nan=-300.0)
        k = int(np.argmax(e))
        self.marker.setText(f"{f[k] / 1e6:.3f} MHz  {e[k]:.1f} dBFS")
        self.marker.setPos(f[k], e[k])

        # waterfall: one row per update, max-pooled to <= WATERFALL_COLS columns
        row = mean if self.wf_src.currentIndex() == 0 else peak
        row = np.nan_to_num(row, nan=float(np.nanmin(row)) if np.isfinite(row).any() else -150.0)
        cols = min(WATERFALL_COLS, len(row))
        edges = np.linspace(0, len(row), cols + 1).astype(int)[:-1]
        row = np.maximum.reduceat(row, edges).astype(np.float32)
        if self.wf is None or self.wf.shape[1] != len(row):
            self.wf = np.full((WATERFALL_ROWS, len(row)), float(np.median(row)), np.float32)
            self.wf_idx = 0
        lo5 = float(np.percentile(row, 5))
        self.wf_lo = lo5 if self.wf_lo is None else 0.95 * self.wf_lo + 0.05 * lo5
        self.wf[self.wf_idx] = row
        self.wf_idx = (self.wf_idx + 1) % WATERFALL_ROWS
        levels = (self.wfc_min.value(), self.wfc_max.value()) if self.wfc_mode.currentIndex() == 1 \
            else (self.wf_lo, self.wf_lo + 60)
        img = np.concatenate((self.wf[self.wf_idx:], self.wf[:self.wf_idx]))  # newest on top
        self.wfimg.setImage(img, levels=levels, autoLevels=False)
        self.wfimg.setRect(QtCore.QRectF(f[0], 0, f[-1] - f[0], WATERFALL_ROWS))

    def closeEvent(self, ev):
        self.stop()
        ev.accept()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--fpga", help="load this .rbf (scan revision) if the FPGA is not the scan revision")
    ap.add_argument("--range", metavar="A:B:STEP", default="2e9:6e9:50e6",
                    type=lambda v: tuple(float(x) for x in v.split(":")),
                    help="scan range and hop spacing in Hz (default 2e9:6e9:50e6)")
    ap.add_argument("--rate", type=float, default=61.44e6)
    ap.add_argument("--dwell", type=float, default=100, help="us per hop (default 100)")
    ap.add_argument("--settle", type=float, default=30, help="us dropped after each hop (default 30)")
    ap.add_argument("--gain", type=int, default=40)
    ap.add_argument("--nfft", type=int, default=1024, choices=[2 ** k for k in range(6, 13)])
    ap.add_argument("--start", action="store_true", help="start scanning immediately")
    args = ap.parse_args()
    if len(args.range) != 3:
        sys.exit("--range expects start:stop:step")
    if args.fpga and not os.path.isfile(args.fpga):
        sys.exit(f"no such file: {args.fpga}")
    app = QtWidgets.QApplication(sys.argv)
    pg.setConfigOption("background", "#121212")
    v = Viewer(args)
    v.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
