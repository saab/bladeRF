#!/usr/bin/env python3
"""
bladerf_scan_view.py - live wideband spectrum / waterfall for the bladeRF 2.0
micro "scan" FPGA revision (rx_hop.vhd: the FPGA hops the RX LO through a
table of AD9361 fast lock profiles at exact timestamps, while RX streams).

Same hop setup as bladeRF-scan (C), through libbladeRF and ctypes; the stream
is cut into hops by timestamp and FFTed with numpy (scanproc.py), and plotted
with pyqtgraph. The common viewer functions (FPGA image, RX FIR, clock
spurs, display, presets) are in ../../viewer-common.

  python3 bladerf_scan_view.py [--fpga scanxA9.rbf] [--range 2e9:6e9:50e6]
                               [--dwell 100] [--gain 40] [--preset N] [--start]

If the FPGA is not the scan revision, the newest hdl/quartus/scanx*/*.rbf of
this tree is loaded (RAM only); --fpga loads the given one.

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
import ctypes as C
import os
import queue
import sys
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "..", "viewer-common"))
import scanproc  # noqa: E402
import bladerf_common as bc  # noqa: E402
from bladerf_common import BladeRFError, CH_RX0, check, lib, QtCore, QtWidgets, pg  # noqa: E402
from rx_hop_host import (BOUNDARIES, BUSY_US_NORMAL, CTRL_DELTA, HOP_MAX, INFO_DELTA,  # noqa: E402
                         POLLS, PROFILE_CACHE, R_BUSYMAX, R_CTRL, R_DWELL, R_HOPS, R_INFO,
                         R_LAST, R_MISSED, R_POLLS, Radio, fix_alc, hop_grid, lo_skip,
                         skip_masks, spur_key, write_table)

HOP_BUSY_US = BUSY_US_NORMAL       # hop sequence in the FPGA

# ---------------------------------------------------------------------------
# Acquisition: RX thread (stream into a pool of buffers) + this thread (hop
# processing, live commands, hopper status, which also feeds its watchdog)
# ---------------------------------------------------------------------------
RX_SAMPLES = 1 << 18           # samples per sync_rx call (4.3 ms at 61.44 MSPS)
POOL = 64                      # buffers between the RX thread and processing (280 ms)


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
                          fpga_note="", rxfir="")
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
        meta = bc.Meta()
        dump = np.zeros(2 * RX_SAMPLES, np.int16)
        while not self.stop_evt.is_set():
            try:
                buf = self.free.get_nowait()
            except queue.Empty:
                buf = None
            meta.flags, meta.actual_count, meta.status = bc.META_FLAG_RX_NOW, 0, 0
            tgt = dump if buf is None else buf
            st = lib.bladerf_sync_rx(dev, tgt.ctypes.data, RX_SAMPLES, C.addressof(meta), 2000)
            if st == bc.ERR_TIMEOUT:
                with self.lock:
                    self.stats["timeouts"] += 1
                if buf is not None:
                    self.free.put(buf)
                continue
            if st < 0:
                self.rx_err = f"sync_rx: {bc.strerror(st)}"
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
        self.fir_set, note = bc.set_rx_fir(dev, c["rx_fir"], rate)
        check(lib.bladerf_set_gain_mode(dev, CH_RX0, bc.GAIN_MGC), "set_gain_mode")
        check(lib.bladerf_sync_config(dev, bc.RX_X1, bc.FORMAT_SC16_Q11_META, 256, 32768, 32, 3000),
              "sync_config")
        # enabling RX resets the hopper, so it comes before the table
        check(lib.bladerf_enable_module(dev, CH_RX0, True), "enable RX")
        with self.lock:
            self.stats["rxfir"] = note

        freqs = c["freqs"]
        prof, port = radio.calibrate(dev, freqs, rate, self._phase, self.stop_evt)
        check(lib.bladerf_set_gain(dev, CH_RX0, int(c["gain"])), "set_gain")
        fix_alc(prof)
        self._phase("loading hop table")
        # delta loads (newer bitstreams): only the changed profile bytes
        self.ctrl = 1 | (CTRL_DELTA if radio.rd(R_INFO) & INFO_DELTA and len(freqs) > 8 else 0)
        write_table(radio, freqs, prof, port, skip_masks(prof) if self.ctrl & CTRL_DELTA else None)
        radio.wr(R_LAST, len(freqs) - 1)
        radio.wr(R_DWELL, c["dwell"])
        radio.wr(R_POLLS, POLLS)

    def _hopper_start(self, radio):
        start = radio.hopper_start(self.ctrl, self.cfg["rate"])
        self.start_wall = time.time()
        return start

    def _new_proc(self, start):
        c = self.cfg
        return scanproc.ScanProcessor(c["freqs"], c["rate"], c["step"], c["dwell"], c["settle"],
                                      c["nfft"], c["frames"], start, c.get("window", True))

    def run(self):
        dev = None
        radio = None
        rx = None
        prepared = running = False
        self.fir_set = False
        try:
            dev, note = bc.open_device("scan", self.fpga, self._phase)
            with self.lock:
                self.stats["fpga_note"] = note
            radio = Radio(dev)
            self._configure(dev, radio)
            radio.fastlock(True)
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
                        radio.hopper_stop()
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
                        radio.hopper_stop()
                    if prepared:
                        radio.fastlock(False)
                except BladeRFError:
                    pass
                lib.bladerf_enable_module(dev, CH_RX0, False)
                if self.fir_set:
                    bc.restore_rx_fir(dev)
                lib.bladerf_close(dev)
            with self.lock:
                self.stats["running"] = False
                self.stats["phase"] = "stopped"


# ---------------------------------------------------------------------------
# GUI
# ---------------------------------------------------------------------------
RATES = [30.72e6, 40e6, 61.44e6]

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


class Viewer(bc.Display, QtWidgets.QMainWindow):
    def __init__(self, args):
        super().__init__()
        self.setWindowTitle("bladeRF wideband scan")
        self.fpga = args.fpga
        self.acq = None
        self.last_stats = (time.time(), 0, 0)
        self.rates = (0.0, 0.0)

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
        self._preset_widgets(PRESETS)
        self.fa = mhz(70, 6000, fa / 1e6)
        self.fb = mhz(70, 6000, fb / 1e6)
        self.step = mhz(1, 61.44, step / 1e6, 2)
        self.step.setToolTip("Hop spacing. Each hop shows only its own step around its LO;\n"
                             "must not exceed the sample rate (keep it inside the analog filter).")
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
        self._rx_fir_widget(args)
        self.size = QtWidgets.QComboBox()
        for k in range(6, 13):
            self.size.addItem(str(2 ** k), 2 ** k)
        self.size.setCurrentIndex(self.size.findData(args.nfft))
        self.window = QtWidgets.QCheckBox("Blackman-Harris")
        self.window.setChecked(True)
        self.window.setToolTip("Off: rectangular window. Leaks around strong signals, but with\n"
                               "aligned bins a clock spur stays in one bin.")
        self.frames = QtWidgets.QComboBox()
        for k in (1, 2, 4):
            self.frames.addItem(str(k), k)
        self.frames.addItem("all that fit", 0)
        self.frames.setToolTip("FFTs per hop, back to back after the settling time.")
        self._display_widgets("Every hop has its LO/DC residue in its middle: fill those bins\n"
                              "from their neighbours.")
        self.recal = QtWidgets.QPushButton("Recalibrate")
        self.recal.setToolTip("Measure the fast lock profiles again (they drift with temperature),\n"
                              "then restart the scan.")
        self.recal.clicked.connect(self.recalibrate)
        self.start_btn = QtWidgets.QPushButton("Start")
        self.start_btn.clicked.connect(self.toggle)

        bc.add_rows(form, [("Preset", self.preset), (None, self.preset_info),
                           ("Start", self.fa), ("Stop", self.fb), ("Hop step", self.step), (None, self.align),
                           ("Sample rate", self.rate), ("Dwell", self.dwell), ("Settling", self.settle),
                           ("RX gain", self.gain), (None, self.rx_fir),
                           ("FFT size", self.size), ("Window", self.window), ("FFTs per hop", self.frames)]
                    + self._display_rows() + [(None, self.recal), (None, self.start_btn)])
        self.info = QtWidgets.QLabel()
        self.info.setWordWrap(True)
        form.addRow(self.info)

        # ---- plots
        right = QtWidgets.QVBoxLayout()
        lay.addLayout(right, 1)
        self._build_spectrum(right)
        # boundaries of the AD9361 gain tables / RX band switch
        for f, txt in BOUNDARIES:
            ln = pg.InfiniteLine(f, pen=pg.mkPen((255, 255, 255, 40), style=QtCore.Qt.PenStyle.DotLine),
                                 label=txt, labelOpts=dict(position=0.95, color=(200, 200, 200, 120)))
            self.spec.addItem(ln)

        self.status = QtWidgets.QLabel("stopped")
        self.statusBar().addWidget(self.status, 1)

        for sig in (self.fa.valueChanged, self.fb.valueChanged, self.step.valueChanged,
                    self.rate.currentIndexChanged, self.dwell.valueChanged, self.settle.valueChanged,
                    self.align.toggled, self.rx_fir.toggled):
            sig.connect(self._to_custom)
            sig.connect(self.restart_if_running)
        self.gain.valueChanged.connect(self._to_custom)
        self.gain.valueChanged.connect(lambda v: self.live(gain=v))
        for sig in (self.size.currentIndexChanged, self.frames.currentIndexChanged, self.window.toggled):
            sig.connect(self._to_custom)
            sig.connect(lambda _: self.live_fft())
        self.wfc_changed()
        self.update_info()

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(40)
        self.resize(1600, 950)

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
                    window=self.window.isChecked(), rx_fir=self.rx_fir.isChecked()), None

    def spur_key(self, c):
        return spur_key(c)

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
        if self.live_running():
            self.stop()
        self.start()

    def live(self, **kw):
        self.reset_display()
        if self.live_running():
            self.acq.set_live(**kw)

    def live_fft(self):
        self.update_info()
        c, err = self.config()
        if err:
            return
        self.live(nfft=c["nfft"], frames=c["frames"], window=c["window"])

    def recalibrate(self):
        PROFILE_CACHE.clear()
        self.restart_if_running()

    def start(self):
        c, err = self.config()
        if err:
            self.status.setText(f"not started: {err}")
            return
        self.reset_display()
        self.acq = Acquisition(c, self.fpga)
        self.fpga = None                 # load the bitstream once
        self.acq.start()
        self.start_btn.setText("Stop")

    def stop(self):
        if self.acq:
            self.acq.stop()
            self.acq.join(timeout=8)
        self.start_btn.setText("Start")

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
            f"{'  timeouts ' + str(st['timeouts']) if st['timeouts'] else ''}{self.notes(st)}")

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
            mean, peak = self.apply_spurs(mean, peak, cnt, c)
            mean = 10 * np.log10(mean + 1e-30)
            peak = 10 * np.log10(peak + 1e-30)
        mean[cnt == 0] = np.nan
        peak[cnt == 0] = np.nan
        j0 = int(np.argmin(np.abs(proc.off)))
        mean, peak = self.clean(mean, peak, proc.freqs, proc.off, c.get("window", True), j0)
        f = proc.freq_axis
        self.set_span((f[0], f[-1], len(f)), f[0], f[-1])
        self.draw_spectrum(f, mean.ravel(), peak.ravel(), lo_skip(len(proc.freqs), proc.k, j0))

    def closeEvent(self, ev):
        self.stop()
        ev.accept()


def main():
    ap = bc.arg_parser(__doc__, "scan", gain=40)
    ap.add_argument("--range", metavar="A:B:STEP", default="2e9:6e9:50e6",
                    type=lambda v: tuple(float(x) for x in v.split(":")),
                    help="scan range and hop spacing in Hz (default 2e9:6e9:50e6)")
    ap.add_argument("--rate", type=float, default=61.44e6)
    ap.add_argument("--dwell", type=float, default=100, help="us per hop (default 100)")
    ap.add_argument("--settle", type=float, default=30, help="us dropped after each hop (default 30)")
    ap.add_argument("--nfft", type=int, default=1024, choices=[2 ** k for k in range(6, 13)])

    def check_args(args):
        if len(args.range) != 3:
            sys.exit("--range expects start:stop:step")
    bc.run(ap, PRESETS, Viewer, check_args)


if __name__ == "__main__":
    main()
