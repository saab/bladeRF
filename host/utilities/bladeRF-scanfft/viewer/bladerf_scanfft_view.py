#!/usr/bin/env python3
"""
bladerf_scanfft_view.py - live wideband spectrum / waterfall for the bladeRF
2.0 micro "scanfft" FPGA revision (xA9): the FPGA hops the RX LO (rx_hop) AND
computes the FFT, so the host only sorts finished spectra into the sweep.

Per hop the FPGA drops the settling time, then passes exactly F x N samples to
the on-FPGA FFT (F frames of N points). The FFT restarts with every hopper
run, so frame s of a run belongs to hop s // F, hop frequency (s // F) % n;
the frame header carries the run tag. See hdl/fpga/ip/nuand/synthesis/rx_hop.

  python3 bladerf_scanfft_view.py [--fpga scanfftxA9.rbf] [--range 2e9:6e9:50e6]
                                  [--settle 12] [--nfft 1024] [--gain 40] [--start]
                                  [--fixed-dwell --dwell 50]

If the FPGA is not the scanfft revision, the newest hdl/quartus/scanfftx*/*.rbf
of this tree is loaded (RAM only), or the one given with --fpga.

Speed: with up to 8 hop frequencies all fast lock profiles sit in the AD9361
(preload mode) and a hop takes ~2 us, so the dwell is the settling time plus
the FFT window. With more, the FPGA reloads a profile per hop: ~23 us for a
whole profile, less with delta loads (only the bytes that differ from what the
fast lock slot holds). "Fastest" timing (default) gives every hop its own
dwell: settling + FFT window, or the load time of the next profile if longer,
with 10 us extra settling after the jump back to the start of a wide range.
Gain and FFT changes pause the hopper for a moment; range, rate, dwell and
settling restart the scan (fast lock profiles are reused until Recalibrate).

Status bar: "missed" hops (FPGA hop sequence late), "gaps" (FFT frames lost:
USB overrun), "dropped" (host too slow), "bad hdr" (frames cut when a run
stops are expected; others are not), "late" (frames of a USB buffer that
arrived after later ones: still sorted into their own hops). Levels are relative to full scale and
not calibrated; one AD9361 gain table serves the whole scan.
"""
import argparse
import ctypes as C
import glob
import os
import queue
import sys
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "..", "bladeRF-scan", "viewer"))
import scanfft_proc  # noqa: E402
from bladerf_scan_view import (  # noqa: E402  shared with the host-FFT scan viewer
    BladeRFError, CH_RX0, GAIN_MGC, HOP_MAX, PROFILE_CACHE, R_BUSYMAX, R_CTRL, R_DWELL, R_HOPS,
    R_LAST, R_MISSED, R_POLLS, R_START_HI, R_START_LO, R_TABLE, RXFIR_BYPASS, RXFIR_DEC1, Radio, check,
    fix_alc, hop_freqs, lib, INFO_DELTA, INFO_PE, CTRL_DELTA, CTRL_PE, skip_masks, write_table,
    SpurUI, hide_clock_spurs, hop_grid)

try:
    from PyQt6 import QtCore, QtWidgets
except ImportError:                      # pragma: no cover
    from PyQt5 import QtCore, QtWidgets
import pyqtgraph as pg

FORMAT_SC16_Q11 = 0
RX_X1 = 0
ERR_TIMEOUT = -6
R_INFO, R_SETTLE, R_WINLEN = 0x001, 0x00C, 0x00D
INFO_GATE = 1 << 17
POLLS = 1
BUSY_US_NORMAL = 22 + 0.75 * POLLS     # hop sequence, profile reload per hop
BUSY_US_PRELOAD = 2.1 + 0.75 * POLLS   # up to 8 hops: profiles stay in the AD9361

# config_gpio fields of the on-FPGA FFT (hdl/fpga/ip/nuand/synthesis/fft/README.md)
RX_MUX_FFT = 5
GPIO_RX_MUX_SHIFT, GPIO_RX_MUX_MASK = 8, 0x7 << 8
GPIO_FFT_SHIFT, GPIO_FFT_MASK = 22, 0x3F << 22
GPIO_FFT_WB = 1 << 29
LOG2N_MAX = 12


def find_bitstream():
    root = os.path.abspath(os.path.join(HERE, *[".."] * 4))
    found = glob.glob(os.path.join(root, "hdl", "quartus", "scanfftx*", "scanfftx*.rbf"))
    return max(found, key=os.path.getmtime) if found else None


def busy_us(nhops):
    return BUSY_US_PRELOAD if nhops <= 8 else BUSY_US_NORMAL


# Fastest timing (rx_hop delta loads + per-entry dwell/settle): a profile
# load costs ~1.24 us per written byte (one 48-bit SPI transfer at 40 MHz),
# and after the jump back to the start of a wide range the LO gets extra time
BYTE_US = 1.24
MARGIN_US = 1.5
JUMP_HZ, JUMP_EXTRA_US = 500e6, 10.0
TYPICAL_BYTES = 11                     # measured over 2-6 GHz: median 10, max 14 of 16


def load_us(nbytes, nhops):
    """Hop sequence (recall, port, polls, load of the next profile)."""
    if nhops <= 8:
        return BUSY_US_PRELOAD
    return BUSY_US_NORMAL - (16 - nbytes) * BYTE_US


def hop_timing(freqs, rate, settle, window, nbytes):
    """Per-entry (dwell, settle) in samples: the hop of entry e gets its
    settling time (more after a big jump) plus the FFT window, or the time
    the load during it (of entry e + 1) needs, whichever is longer."""
    n = len(freqs)
    us = rate * 1e-6
    dwells, settles = [], []
    for e in range(n):
        s = settle + (int(np.ceil(JUMP_EXTRA_US * us)) if abs(freqs[e] - freqs[e - 1]) > JUMP_HZ else 0)
        d = max(s + window + int(np.ceil(0.5 * us)),
                int(np.ceil((load_us(nbytes[(e + 1) % n], n) + MARGIN_US) * us)))
        settles.append(s)
        dwells.append(d)
    return dwells, settles


# ---------------------------------------------------------------------------
# Acquisition: RX thread (raw FFT words into a pool of buffers) + this thread
# (frame sorting, live commands, hopper status, which also feeds its watchdog)
# ---------------------------------------------------------------------------
RX_WORDS = 1 << 18
POOL = 64


class Acquisition(threading.Thread):
    def __init__(self, cfg, fpga=None):
        super().__init__(daemon=True)
        self.cfg = dict(cfg)
        self.fpga = fpga
        self.ctrl = 1                  # hopper CTRL at run: + delta loads, per-entry timing
        self.nbytes = None             # profile bytes written per load, per entry
        self.pe_ok = False
        self.cmds = queue.Queue()
        self.stop_evt = threading.Event()
        self.lock = threading.Lock()
        self.pending = None
        self.stats = dict(phase="starting", error=None, running=False, hops=0, missed=0, gaps=0,
                          bad=0, stale=0, late=0, frames=0, used=0, dropped=0, busymax=0.0, words=0,
                          load=0.0, timeouts=0, preload=False, tag=None, fpga_note="",
                          timing="", sweep_us=0.0)
        self.full, self.free = queue.Queue(), queue.Queue()
        self.rx_err = None
        self.dropped = 0
        self.saved = None

    # -- GUI thread -----------------------------------------------------------
    def set_live(self, **kw):
        self.cmds.put(kw)

    def take(self):
        with self.lock:
            p, self.pending = self.pending, None
            st = dict(self.stats)
        return p, st

    def stop(self):
        self.stop_evt.set()

    # -- worker ---------------------------------------------------------------
    def _phase(self, text):
        with self.lock:
            self.stats["phase"] = text

    def _rx(self, dev):
        dump = np.zeros(2 * RX_WORDS, np.int16)
        while not self.stop_evt.is_set():
            try:
                buf = self.free.get_nowait()
            except queue.Empty:
                buf = None
            st = lib.bladerf_sync_rx(dev, (dump if buf is None else buf).ctypes.data, RX_WORDS, None, 1000)
            if st == ERR_TIMEOUT:            # no frames while the hopper is paused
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
                self.dropped += RX_WORDS
                continue
            self.full.put(buf)

    def _gpio_fft(self, dev, on=True):
        c = self.cfg
        g = C.c_uint32()
        check(lib.bladerf_config_gpio_read(dev, C.byref(g)), "config_gpio_read")
        v = g.value & ~(GPIO_RX_MUX_MASK | GPIO_FFT_MASK | GPIO_FFT_WB)
        if on:
            v |= RX_MUX_FFT << GPIO_RX_MUX_SHIFT
            v |= ((LOG2N_MAX - int(np.log2(c["nfft"]))) | (int(c["window"]) << 3)) << GPIO_FFT_SHIFT
        check(lib.bladerf_config_gpio_write(dev, v), "config_gpio_write")

    def _fastlock(self, radio, on):
        if on:      # as ad9361_fastlock_prepare(): no VCO calibration
            self.saved = (radio.rr(0x004), radio.rr(0x015), radio.rr(0x230))
            radio.rw(0x25B, 0)
            radio.rw(0x25F, 0)
            radio.rw(0x015, self.saved[1] | 0x02)
            radio.rw(0x230, self.saved[2] | 0x01)
        elif self.saved:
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

    def _configure(self, dev, radio):
        c = self.cfg
        rate = int(c["rate"])
        self._phase("configuring radio")
        check(lib.bladerf_set_sample_rate(dev, CH_RX0, rate, None), "set_sample_rate")
        check(lib.bladerf_set_bandwidth(dev, CH_RX0, int(min(56e6, 0.9 * rate)), None), "set_bandwidth")
        check(lib.bladerf_set_rfic_rx_fir(dev, RXFIR_BYPASS), "set_rfic_rx_fir")   # flat hops
        check(lib.bladerf_set_gain_mode(dev, CH_RX0, GAIN_MGC), "set_gain_mode")
        # deep buffering (256 x 64k words) so a slow GUI repaint does not overflow USB
        check(lib.bladerf_sync_config(dev, RX_X1, FORMAT_SC16_Q11, 256, 65536, 32, 3500), "sync_config")
        # enabling RX resets the hopper (FPGA reset), so it comes before the table
        check(lib.bladerf_enable_module(dev, CH_RX0, True), "enable RX")
        self._gpio_fft(dev)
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
        info = radio.rd(R_INFO)
        masks = skip_masks(prof) if info & INFO_DELTA and len(freqs) > 8 else None
        self.ctrl = 1 | (CTRL_DELTA if masks is not None else 0)
        self.nbytes = [16 - bin(m).count("1") for m in (masks or [0] * len(freqs))]
        self.pe_ok = bool(info & INFO_PE)
        write_table(radio, freqs, prof, port, masks)
        radio.wr(R_LAST, len(freqs) - 1)
        radio.wr(R_DWELL, c["dwell"])
        radio.wr(R_POLLS, POLLS)
        radio.wr(R_SETTLE, c["settle"])
        radio.wr(R_WINLEN, c["frames"] * c["nfft"])
        self._write_timing(radio)

    def _write_timing(self, radio):
        """Per-entry dwell / settle (table words 6, 7) for the fastest timing."""
        c = self.cfg
        n = len(c["freqs"])
        if c.get("auto") and self.pe_ok:
            dwells, settles = hop_timing(c["freqs"], c["rate"], c["settle"],
                                         c["frames"] * c["nfft"], self.nbytes)
            for i in range(n):
                radio.wr(R_TABLE + 8 * i + 6, dwells[i])
                radio.wr(R_TABLE + 8 * i + 7, settles[i])
            self.ctrl |= CTRL_PE
            sweep = sum(dwells)
            timing = (f"dwell per hop {min(dwells) / c['rate'] * 1e6:.1f}-"
                      f"{max(dwells) / c['rate'] * 1e6:.1f} us")
        else:
            self.ctrl &= ~CTRL_PE
            sweep = n * c["dwell"]
            timing = f"dwell {c['dwell'] / c['rate'] * 1e6:.1f} us" + (
                " (bitstream without per-hop timing)" if c.get("auto") else "")
        if self.ctrl & CTRL_DELTA:
            timing += ", delta loads"
        with self.lock:
            self.stats.update(timing=timing, sweep_us=sweep / c["rate"] * 1e6)

    def _hopper_stop(self, radio):
        radio.wr(R_CTRL, 0)
        for _ in range(100):
            if not radio.rd(R_CTRL) & 2:       # SPI released
                return
            time.sleep(0.001)

    def _hopper_start(self, radio):
        """Run from a future timestamp; the FFT restarts with the run."""
        start = radio.timestamp() + int(self.cfg["rate"]) // 10
        radio.wr(R_START_LO, start & 0xFFFFFFFF)
        radio.wr(R_START_HI, start >> 32)
        radio.wr(R_CTRL, self.ctrl)
        time.sleep(0.002)
        ctrl = radio.rd(R_CTRL)
        self.start_wall = time.time()
        with self.lock:
            self.stats.update(preload=bool(ctrl & 8), tag=(ctrl >> 4) & 0xF)
        return (ctrl >> 4) & 0xF

    def _new_parser(self, tag):
        c = self.cfg
        p = scanfft_proc.FrameScan(c["freqs"], c["rate"], c["step"], c["nfft"], c["frames"], c["window"])
        p.set_run(tag)
        return p

    def run(self):
        dev = C.c_void_p()
        radio = rx = None
        prepared = running = False
        try:
            self._phase("opening device")
            check(lib.bladerf_open(C.byref(dev), None), "open")
            radio = Radio(dev)
            if not (radio.hopper_present() and radio.rd(R_INFO) & INFO_GATE):
                path = self.fpga or find_bitstream()
                if not path:
                    raise BladeRFError('FPGA is not the "scanfft" revision and no scanfftx*.rbf '
                                       "was found: use --fpga")
                self._phase(f"loading FPGA image {os.path.basename(path)}")
                check(lib.bladerf_load_fpga(dev, path.encode()), f"load_fpga {path}")
                lib.bladerf_close(dev)
                dev = C.c_void_p()
                check(lib.bladerf_open(C.byref(dev), None), "reopen")
                radio = Radio(dev)
                if not (radio.hopper_present() and radio.rd(R_INFO) & INFO_GATE):
                    raise BladeRFError(f"{path} is not the scanfft revision")
                with self.lock:
                    self.stats["fpga_note"] = f"loaded {os.path.basename(path)} (RAM only)"
            self._configure(dev, radio)
            self._fastlock(radio, True)
            prepared = True
            for _ in range(POOL):
                self.free.put(np.zeros(2 * RX_WORDS, np.int16))
            rx = threading.Thread(target=self._rx, args=(dev,), daemon=True)
            rx.start()
            running = True
            parser = self._new_parser(self._hopper_start(radio))
            with self.lock:
                self.stats.update(running=True, phase="scanning")
            base_hops = base_missed = base_gaps = base_stale = base_frames = base_used = base_late = 0
            quiet_until = time.time() + 0.5      # frames cut by a stop / restart
            last_poll = 0.0
            busy, t_run = 0.0, time.time()
            while not self.stop_evt.is_set():
                while not self.cmds.empty():
                    kw = self.cmds.get()
                    self.cfg.update(kw)
                    # the hopper owns the AD9361 SPI and the FFT window: pause, change, rerun
                    base_hops += radio.rd(R_HOPS)
                    base_missed += radio.rd(R_MISSED)
                    base_gaps += parser.gaps
                    base_stale += parser.stale
                    base_frames += parser.frames
                    base_used += parser.used
                    base_late += parser.late
                    self._hopper_stop(radio)
                    if "gain" in kw:
                        check(lib.bladerf_set_gain(dev, CH_RX0, int(self.cfg["gain"])), "set_gain")
                    if {"nfft", "window", "frames"} & kw.keys():
                        radio.wr(R_WINLEN, self.cfg["frames"] * self.cfg["nfft"])
                        self._write_timing(radio)        # the window is part of each dwell
                        self._gpio_fft(dev)
                    bad = parser.bad
                    parser = self._new_parser(self._hopper_start(radio))
                    parser.bad = bad
                    quiet_until = time.time() + 0.5
                    with self.lock:
                        self.pending = None
                now = time.time()
                if now - last_poll > 0.25:
                    last_poll = now
                    ctrl = radio.rd(R_CTRL)
                    if not ctrl & 1:
                        raise BladeRFError("hopper stopped (watchdog or FPGA reset)")
                    if not ctrl & 4 and now - self.start_wall > 1.0:
                        raise BladeRFError("hopper did not start")
                    hops, missed, bm = radio.rd(R_HOPS), radio.rd(R_MISSED), radio.rd(R_BUSYMAX)
                    if now < quiet_until:
                        parser.bad = 0
                    with self.lock:
                        self.stats.update(hops=base_hops + hops, missed=base_missed + missed,
                                          busymax=bm / 80.0, dropped=self.dropped,
                                          gaps=base_gaps + parser.gaps, bad=parser.bad,
                                          stale=base_stale + parser.stale,
                                          late=base_late + parser.late,
                                          frames=base_frames + parser.frames,
                                          used=base_used + parser.used)
                try:
                    buf = self.full.get(timeout=0.1)
                except queue.Empty:
                    continue
                if buf is None:
                    raise BladeRFError(self.rx_err or "RX stopped")
                t0 = time.perf_counter()
                parser.feed(buf[0::2], buf[1::2])
                self.free.put(buf)
                if parser.cnt.any():
                    acc, mx, cnt = parser.take()
                    with self.lock:
                        p = self.pending
                        if p is None or p[0].shape != acc.shape:
                            self.pending = [acc, mx, cnt, parser]
                        else:
                            p[0] += acc
                            np.maximum(p[1], mx, out=p[1])
                            p[2] += cnt
                busy += time.perf_counter() - t0
                with self.lock:
                    self.stats["words"] += RX_WORDS
                    if time.time() - t_run > 1.0:
                        self.stats["load"] = busy / (time.time() - t_run)
                        busy, t_run = 0.0, time.time()
        except Exception as e:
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
                    self._gpio_fft(dev, on=False)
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
LO_HIDE_BINS = 3

# Presets: (name, start MHz, stop MHz, step MHz, dwell us, settle us, FFT size, gain dB, description)
PRESETS = [
    ("Full range 2-6 GHz", 2000, 6000, 50, 50, 12, 1024, 40,
     "80 hops, one 1024-point FFT per hop."),
    ("Full range 2-6 GHz, fast", 2000, 6000, 50, 50, 12, 512, 40,
     "80 hops, one 512-point FFT per hop (120 kHz bins): the fastest full sweep."),
    ("Wi-Fi / Bluetooth 2.4 GHz", 2400, 2500, 50, 35, 12, 512, 40,
     "2 hops, preload mode."),
    ("LTE 2600 (2.5-2.7 GHz)", 2500, 2700, 50, 35, 12, 512, 35,
     "4 hops, preload mode: band 7."),
    ("S-band radar (2.7-3.1 GHz)", 2700, 3100, 50, 35, 12, 512, 45,
     "8 hops, preload mode. Pulses show in the peak waterfall."),
    ("5G NR n78 (3.4-3.8 GHz)", 3400, 3800, 50, 35, 12, 512, 45,
     "8 hops, preload mode."),
    ("Wi-Fi 5 GHz (5.15-5.85 GHz)", 5150, 5850, 50, 50, 12, 1024, 50,
     "14 hops: the 5 GHz Wi-Fi band."),
]


class Viewer(SpurUI, QtWidgets.QMainWindow):
    def __init__(self, args):
        super().__init__()
        self.setWindowTitle("bladeRF wideband scan, FFT on the FPGA")
        self.fpga = args.fpga
        self.acq = None
        self.layout_key = None
        self.reset_peak()
        self.last_stats = (time.time(), 0, 0, 0)
        self.rates = (0.0, 0.0, 0.0)

        pg.setConfigOptions(antialias=False)
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        lay = QtWidgets.QHBoxLayout(central)

        form = QtWidgets.QFormLayout()
        box = QtWidgets.QGroupBox("Settings")
        box.setLayout(form)
        box.setFixedWidth(300)
        lay.addWidget(box)

        def spin(lo, hi, val, suffix, dec=1, step=None):
            w = QtWidgets.QDoubleSpinBox()
            w.setRange(lo, hi)
            w.setDecimals(dec)
            w.setSuffix(suffix)
            w.setValue(val)
            if step:
                w.setSingleStep(step)
            w.setKeyboardTracking(False)
            return w

        fa, fb, step = args.range
        self.preset = QtWidgets.QComboBox()
        self.preset.addItem("Custom", None)
        for p in PRESETS:
            self.preset.addItem(p[0], p)
        self.preset_info = QtWidgets.QLabel()
        self.preset_info.setWordWrap(True)
        self.fa = spin(70, 6000, fa / 1e6, " MHz")
        self.fb = spin(70, 6000, fb / 1e6, " MHz")
        self.step = spin(1, 61.44, step / 1e6, " MHz", 2)
        self.step.setToolTip("Hop spacing. Each hop shows its own step around its LO.\n"
                             "Up to 8 hops use the fast preload mode.")
        self.align = QtWidgets.QCheckBox("Align bins to clock spurs")
        self.align.setChecked(True)
        self.align.setToolTip("Hop centres on multiples of rate/64 and the step rounded up (by less\n"
                              "than 1 MHz, same number of hops): every multiple of the 38.4 MHz\n"
                              "reference then falls exactly on an FFT bin centre. Each clock spur\n"
                              "reads the same in every hop and run; without the window it is one\n"
                              "bin wide, so Hide clock spurs blanks only that bin.")
        self.rate = QtWidgets.QComboBox()
        for r in RATES:
            self.rate.addItem(f"{r / 1e6:g} MSPS", r)
        self.rate.setCurrentIndex(max(0, self.rate.findData(args.rate)))
        self.dwell = spin(5, 100000, args.dwell, " us", 1)
        self.dwell.setToolTip("Time per hop. The FPGA's hop sequence takes ~23 us, or ~3 us\n"
                              "with up to 8 hops (preload mode).")
        self.settle = spin(0, 10000, args.settle, " us", 1)
        self.settle.setToolTip("Dropped after each hop while the LO settles, before the FFT window.\n"
                               "On an xA9 over 2-6 GHz, spectra with 12 us matched those with 40 us\n"
                               "(spurs within 0.3 dB median); the LO is within 132 Hz after 17 us.")
        self.fast = QtWidgets.QCheckBox("Fastest (dwell per hop)")
        self.fast.setChecked(not args.fixed_dwell)
        self.fast.setToolTip("Each hop lasts its settling time plus the FFT window, or as long as\n"
                             "loading the next LO profile takes if that is longer (only the bytes\n"
                             "that change are written). The hop after the jump back to the start\n"
                             "gets 10 us more settling. Needs a scanfft bitstream from 2026-12-10\n"
                             "on; older ones use the fixed dwell.")
        self.dwell.setEnabled(not self.fast.isChecked())
        self.gain = QtWidgets.QSpinBox()
        self.gain.setRange(-15, 60)
        self.gain.setValue(args.gain)
        self.gain.setSuffix(" dB")
        self.gain.setKeyboardTracking(False)
        self.size = QtWidgets.QComboBox()
        for k in range(6, 13):
            self.size.addItem(str(2 ** k), 2 ** k)
        self.size.setCurrentIndex(self.size.findData(args.nfft))
        self.window = QtWidgets.QCheckBox("Blackman-Harris")
        self.window.setChecked(True)
        self.frames = QtWidgets.QComboBox()
        self.frames.addItem("all that fit", 0)
        for k in (1, 2, 4, 8):
            self.frames.addItem(str(k), k)
        self.frames.setToolTip("FFT frames per hop, back to back after the settling time.")
        self.avg = QtWidgets.QSlider(QtCore.Qt.Orientation.Horizontal)
        self.avg.setRange(0, 95)
        self.avg.setValue(70)
        self.hold = QtWidgets.QCheckBox("Peak hold")
        self.hold.setChecked(True)
        self.show_max = QtWidgets.QCheckBox("Max per update")
        self.hide_lo = QtWidgets.QCheckBox("Hide LO leakage")
        self.hide_lo.setChecked(True)
        self._spur_widgets()
        self.wf_src = QtWidgets.QComboBox()
        self.wf_src.addItems(["Mean", "Peak"])
        self.wf_src.setToolTip("Peak: strongest frame per update, shows short bursts.")
        self.wfc_mode = QtWidgets.QComboBox()
        self.wfc_mode.addItems(["Auto", "Manual"])
        self.wfc_min = spin(-200, 50, -100, " dBFS")
        self.wfc_max = spin(-200, 50, -40, " dBFS")
        reset = QtWidgets.QPushButton("Reset peak / counters")
        reset.clicked.connect(self.reset_peak)
        self.recal = QtWidgets.QPushButton("Recalibrate")
        self.recal.setToolTip("Measure the fast lock profiles again (they drift with\n"
                              "temperature), then restart the scan.")
        self.recal.clicked.connect(self.recalibrate)
        self.start_btn = QtWidgets.QPushButton("Start")
        self.start_btn.clicked.connect(self.toggle)

        for label, w in (("Preset", self.preset), (None, self.preset_info), ("Start", self.fa),
                         ("Stop", self.fb), ("Hop step", self.step), (None, self.align), ("Sample rate", self.rate),
                         ("Timing", self.fast), ("Dwell", self.dwell), ("Settling", self.settle),
                         ("RX gain", self.gain),
                         ("FFT size", self.size), ("Window", self.window), ("FFTs per hop", self.frames),
                         ("Smoothing", self.avg), (None, self.hold), (None, self.show_max),
                         (None, self.hide_lo), (None, self.hide_spurs), (None, self.sub_spurs),
                         ("Waterfall", self.wf_src), ("  Colors", self.wfc_mode),
                         ("  Color min", self.wfc_min), ("  Color max", self.wfc_max), (None, reset),
                         (None, self.recal), (None, self.spur_btn), (None, self.start_btn)):
            if label is None:
                form.addRow(w)
            else:
                form.addRow(label, w)
        self.info = QtWidgets.QLabel()
        self.info.setWordWrap(True)
        form.addRow(self.info)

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
        for f, txt in ((1.3e9, "gain table"), (3e9, "RX band"), (4e9, "gain table")):
            self.spec.addItem(pg.InfiniteLine(
                f, pen=pg.mkPen((255, 255, 255, 40), style=QtCore.Qt.PenStyle.DotLine),
                label=txt, labelOpts=dict(position=0.95, color=(200, 200, 200, 120))))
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
        self.fast.toggled.connect(self.dwell.setDisabled)
        self.fast.toggled.connect(self._to_custom)
        self.fast.toggled.connect(self.restart_if_running)
        self.gain.valueChanged.connect(self._to_custom)
        self.gain.valueChanged.connect(lambda v: self.live(gain=v))
        for sig in (self.size.currentIndexChanged, self.frames.currentIndexChanged, self.window.toggled):
            sig.connect(self._to_custom)
            sig.connect(lambda _: self.live_fft())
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
        """-> (settings, None) or (None, reason)."""
        rate = self.rate.currentData()
        fa, fb, step = self.fa.value() * 1e6, self.fb.value() * 1e6, self.step.value() * 1e6
        nfft = self.size.currentData()
        if fb <= fa:
            return None, "Stop must be above start."
        if step > rate * (1 - 4.0 / nfft):
            return None, "The hop step must stay below the sample rate (the frame header takes the edge bins)."
        # max_step: the frame header's edge bins at the smallest FFT size
        freqs, step = hop_grid(fa, fb, step, rate, self.align.isChecked(), max_step=rate * (1 - 4.0 / 64))
        if not 2 <= len(freqs) <= HOP_MAX:
            return None, f"{len(freqs)} hops: must be 2 to {HOP_MAX}. Change the range or step."
        settle = int(self.settle.value() * 1e-6 * rate)
        if self.fast.isChecked():
            fr = self.frames.currentData() or 1
            win = fr * nfft
            est, _ = hop_timing(freqs, rate, settle, win, [TYPICAL_BYTES] * len(freqs))
            # fixed dwell, used if the bitstream has no per-hop timing
            dwell = max(settle + win + int(0.5e-6 * rate), int((busy_us(len(freqs)) + 1) * 1e-6 * rate))
            return dict(rate=rate, step=step, freqs=freqs, dwell=dwell, settle=settle, nfft=nfft,
                        frames=fr, window=self.window.isChecked(), gain=self.gain.value(),
                        auto=True, est_sweep=sum(est)), None
        dwell = int(self.dwell.value() * 1e-6 * rate)
        fit = (dwell - settle) // nfft
        need = busy_us(len(freqs)) + 1
        if self.dwell.value() < need or fit < 1:
            return None, (f"Dwell too short: it needs more than {need:.0f} us for the hop and room for "
                          f"the settling time plus one FFT ({nfft / rate * 1e6:.1f} us).")
        fr = fit if not self.frames.currentData() else min(self.frames.currentData(), fit)
        return dict(rate=rate, step=step, freqs=freqs, dwell=dwell, settle=settle, nfft=nfft,
                    frames=fr, window=self.window.isChecked(), gain=self.gain.value(),
                    auto=False, est_sweep=len(freqs) * dwell), None

    def update_info(self):
        c, err = self.config()
        if err:
            self.info.setText(f"<b>{err}</b>")
            return
        rate, n = c["rate"], len(c["freqs"])
        sweep = c["est_sweep"] / rate
        used = c["frames"] * c["nfft"] / rate
        usb = c["frames"] * c["nfft"] * 4 * n / sweep
        mode = "preload mode (profiles stay in the AD9361)" if n <= 8 else "profile reload per hop"
        if c["auto"]:
            mode += f", dwell per hop (about {sweep / n * 1e6:.1f} us)"
        self.info.setText(
            f"{n} hops of {c['step'] / 1e6:.2f} MHz, {mode}. Sweep {'about ' if c['auto'] else ''}{sweep * 1e3:.3f} ms "
            f"({1 / sweep:,.0f}/s). Each frequency is seen "
            f"{used * 1e6:.1f} us of every {sweep * 1e3:.3f} ms ({100 * used / sweep:.1f}%), "
            f"{c['frames']} FFT{'s' if c['frames'] > 1 else ''} of {c['nfft']} per hop on the FPGA, "
            f"bin {rate / c['nfft'] / 1e3:.0f} kHz. USB {usb / 1e6:.0f} MB/s. Levels are not calibrated.")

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
        _, fa, fb, step, dwell, settle, nfft, gain, desc = p
        self.preset_info.setText(desc)
        widgets = (self.fa, self.fb, self.step, self.rate, self.dwell, self.settle, self.size,
                   self.gain, self.frames, self.window)
        for w in widgets:
            w.blockSignals(True)
        self.fa.setValue(fa)
        self.fb.setValue(fb)
        self.step.setValue(step)
        self.rate.setCurrentIndex(self.rate.findData(61.44e6))
        self.dwell.setValue(dwell)
        self.settle.setValue(settle)
        self.size.setCurrentIndex(self.size.findData(nfft))
        self.gain.setValue(gain)
        self.frames.setCurrentIndex(0)
        self.window.setChecked(True)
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
        self.fpga = None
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
        self.peak = self.ema = self.wf = self.wf_lo = None

    def wfc_changed(self):
        for w in (self.wfc_min, self.wfc_max):
            w.setEnabled(self.wfc_mode.currentIndex() == 1)

    # ---- display
    def _status(self, st, c):
        now = time.time()
        t0, f0, h0, w0 = self.last_stats
        if now - t0 >= 1.0:
            dt = now - t0
            self.rates = ((st["frames"] - f0) / dt, (st["hops"] - h0) / dt, (st["words"] - w0) / dt)
            self.last_stats = (now, st["frames"], st["hops"], st["words"])
        fps, hps, wps = self.rates
        n = len(c["freqs"])
        bad = st["missed"] or st["gaps"] or st["dropped"] or st["bad"]
        b0, b1 = ("<b>", "</b>") if bad else ("", "")
        self.status.setText(
            f"{st['phase']}{' (preload)' if st['preload'] else ''} | {n} hops, {hps / n:,.0f} sweeps/s, "
            f"{fps:,.0f} frames/s, USB {wps * 4 / 1e6:.0f} MB/s | hops {st['hops']:,} "
            f"{b0}missed {st['missed']}  gaps {st['gaps']}  dropped {st['dropped']:,}  "
            f"bad hdr {st['bad']}{b1}  old-run frames {st['stale']}  late {st['late']} | hop sequence max "
            f"{st['busymax']:.1f} us | "
            f"{st['timing'] + ', sweep ' + format(st['sweep_us'] / 1e3, '.3f') + ' ms | ' if st['timing'] else ''}"
            f"host {100 * st['load']:.0f}%"
            f"{' | ' + st['fpga_note'] if st['fpga_note'] else ''}"
            f"{' | ' + self.spur_note if self.spur_note else ''}")

    @staticmethod
    def _hide_lo(a, off):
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
        acc, mx, cnt, proc = p
        with np.errstate(divide="ignore", invalid="ignore"):
            mean, peak = acc / cnt[:, None] / proc.ref, mx / proc.ref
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
        if key != self.layout_key:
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
        if self.show_max.isChecked():
            self.max_curve.setData(f, peak, connect="finite")
        else:
            self.max_curve.setData([], [])
        if self.hold.isChecked():
            self.peak = peak if self.peak is None or self.peak.shape != peak.shape else np.fmax(self.peak, peak)
            self.peak_curve.setData(f, self.peak, connect="finite")
        else:
            self.peak_curve.setData([], [])
        e = np.nan_to_num(self.ema, nan=-300.0)
        k = int(np.argmax(e))
        self.marker.setText(f"{f[k] / 1e6:.3f} MHz  {e[k]:.1f} dBFS")
        self.marker.setPos(f[k], e[k])

        row = mean if self.wf_src.currentIndex() == 0 else peak
        row = np.nan_to_num(row, nan=float(np.nanmin(row)) if np.isfinite(row).any() else -150.0)
        cols = min(WATERFALL_COLS, len(row))
        row = np.maximum.reduceat(row, np.linspace(0, len(row), cols + 1).astype(int)[:-1]).astype(np.float32)
        if self.wf is None or self.wf.shape[1] != len(row):
            self.wf = np.full((WATERFALL_ROWS, len(row)), float(np.median(row)), np.float32)
            self.wf_idx = 0
        lo5 = float(np.percentile(row, 5))
        self.wf_lo = lo5 if self.wf_lo is None else 0.95 * self.wf_lo + 0.05 * lo5
        self.wf[self.wf_idx] = row
        self.wf_idx = (self.wf_idx + 1) % WATERFALL_ROWS
        levels = (self.wfc_min.value(), self.wfc_max.value()) if self.wfc_mode.currentIndex() == 1 \
            else (self.wf_lo, self.wf_lo + 60)
        img = np.concatenate((self.wf[self.wf_idx:], self.wf[:self.wf_idx]))
        self.wfimg.setImage(img, levels=levels, autoLevels=False)
        self.wfimg.setRect(QtCore.QRectF(f[0], 0, f[-1] - f[0], WATERFALL_ROWS))

    def closeEvent(self, ev):
        self.stop()
        ev.accept()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--fpga", help="load this .rbf (scanfft revision) if the FPGA is not the scanfft revision")
    ap.add_argument("--range", metavar="A:B:STEP", default="2e9:6e9:50e6",
                    type=lambda v: tuple(float(x) for x in v.split(":")),
                    help="scan range and hop spacing in Hz (default 2e9:6e9:50e6)")
    ap.add_argument("--rate", type=float, default=61.44e6)
    ap.add_argument("--dwell", type=float, default=50, help="us per hop (default 50)")
    ap.add_argument("--settle", type=float, default=12, help="us dropped after each hop (default 12)")
    ap.add_argument("--fixed-dwell", action="store_true",
                    help="use --dwell for every hop instead of the fastest per-hop timing")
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
