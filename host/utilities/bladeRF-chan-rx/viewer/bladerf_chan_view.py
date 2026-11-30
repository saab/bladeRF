#!/usr/bin/env python3
"""
bladerf_chan_view.py - live viewer for the bladeRF 2.0 micro "channelizer"
FPGA revision (RX mux mode 5, 2x oversampled polyphase channelizer).

Same layout as the FFT viewer (bladeRF-fft-rx/viewer): settings and presets
on the left, channel power spectrum and waterfall in the middle, channel
detail on the right.

  python3 bladerf_chan_view.py [--fpga channelizerxA9.rbf] [--preset N]
        [--freq 2440e6] [--rate 30.72e6] [-M 64] [--oversample] [--start]

Output modes:
  All channels   the FPGA sends every channel, frame by frame. The spectrum
                 shows the power of each channel; click a channel to watch
                 it (up to 8): its output stream is shown on the right
                 (continuous when no frames are decimated).
  Selected       the FPGA sends only the listed channels (up to 8) as
                 continuous streams, at any rate the USB link carries.

Integrity counters in the status bar must stay at 0 in a continuous setup:
  bad hdr  frame headers that did not match (resyncs)
  lost     frames missing from the frame counter beyond the decimation
  drop     FPGA drop flags / DROP counter (frames that did not fit)
"""
import argparse
import ctypes as C
import os
import queue
import sys
import threading
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import chan_host as ch  # noqa: E402
from chan_host import lib, check, RX  # noqa: E402

try:
    from PyQt6 import QtCore, QtGui, QtWidgets
except ImportError:                      # pragma: no cover
    from PyQt5 import QtCore, QtGui, QtWidgets
import pyqtgraph as pg

COLORS = ["#4fc3f7", "#ffb74d", "#e57373", "#81c784", "#ba68c8", "#fff176", "#4db6ac", "#f06292"]
RING = 1 << 15             # samples kept per watched channel
WATERFALL_ROWS = 300
ZOOM_N = 1024              # FFT size of the channel detail spectrum
IQ_BINS = 128              # constellation density grid
IQ_LIM = 1.6               # constellation half-width, in envelope-level units
IQ_MAX = 8192              # newest samples added to the constellation per refresh
NORMAL_MAX, OVER_MIN, OVER_MAX = 61.44e6, 61.44e6, 122.88e6
DB_FLOOR = -150.0


def default_outgain(over, M):
    """Output gain above unity. A channel carries only part of the input
    power, so unity gain wastes the output word: 16-bit output has 24 dB of
    headroom over the 12-bit ADC; 8-bit output is raised with the number of
    channels (about 10 log10 M - 6 dB, in 6 dB steps) so a noise-like input
    still spans a few LSB. SAT in the status bar counts clipping."""
    if not over:
        return 24
    return int(6 * round((10 * np.log10(M) - 6) / 6))


def full_scale(p):
    """Output amplitude of an ADC full-scale (2048 LSB) tone at a channel
    centre, for this plan's shift (dBFS below are relative to the ADC)."""
    return 2048.0 * 2.0 ** (ch.unity_shift(p.h) + (4 if p.eight else 0) - p.shift)

# Presets: (name, oversample, rate, centre Hz, gain dB, M, mode, watch MHz, description[, edge])
# Rates are picked so the channel grid (rate / M) matches the band's channel
# plan where one exists. Allocations are for Sweden / Europe.
PRESETS = [
    ("FM broadcast, all channels", False, 25.6e6, 98.0e6, 20, 256, "all", [92.4, 99.3, 106.3],
     "85-111 MHz on the 100 kHz FM grid: every station sits in one channel. Wide filter edge "
     "(0.9): each 200 kSPS channel stream carries a whole FM station. Click a station to watch it.",
     0.9),
    ("FM broadcast, 3 stations as streams", False, 25.6e6, 98.0e6, 20, 256, "sel", [92.4, 99.3, 106.3],
     "Selected-channel mode: only 3 channels cross USB, each a continuous 200 kSPS stream "
     "(edit the list for your stations; IQ shows the constant-envelope FM circle).", 0.9),
    ("Airband AM, 25 kHz grid (115-140 MHz)", False, 25.6e6, 127.5e6, 45, 1024, "all", [121.5],
     "1024 channels of exactly 25 kHz on the airband grid. Bursty voice: watch the waterfall. "
     "121.5 MHz (emergency) is watched."),
    ("Marine VHF, every channel (156-162 MHz)", False, 6.4e6, 159.0e6, 45, 256, "all",
     [156.8, 156.525, 161.975, 162.025],
     "25 kHz grid aligned with the maritime channels. Watched: ch 16 (156.8), DSC ch 70 "
     "(156.525) and AIS 1/2 (161.975/162.025)."),
    ("AIS 1 + 2 and ch 16 as streams", False, 6.4e6, 159.0e6, 45, 256, "sel",
     [161.975, 162.025, 156.8],
     "Selected-channel mode on the marine grid: the two AIS channels (GMSK bursts from "
     "ships) and the calling channel as continuous 50 kSPS streams."),
    ("PMR446, 12.5 kHz grid", False, 3.2e6, 446.10625e6, 50, 256, "all", [446.00625, 446.10625],
     "Licence-free walkie-talkies, 446.0-446.2 MHz, one channel per 12.5 kHz PMR channel."),
    ("ISM 433 MHz (433.05-434.79)", False, 2.0e6, 433.92e6, 50, 64, "all", [433.92],
     "Remote controls, weather sensors, car keys in 31.25 kHz channels: short bursts."),
    ("SRD 868 / LoRa (200 kHz grid)", False, 3.2e6, 868.3e6, 45, 16, "all", [868.1, 868.3, 868.5],
     "The three LoRaWAN default channels (868.1/.3/.5) each fall in one 200 kHz channel."),
    ("GSM 900 downlink, one channel per ARFCN", False, 25.6e6, 947.4e6, 35, 128, "all", [],
     "200 kHz grid aligned with the GSM ARFCNs (935.2 + 0.2 n MHz): each carrier sits in "
     "exactly one channel. LTE/UMTS carriers span many."),
    ("Bluetooth 2.4 GHz, 1 MHz channel grid", False, 32e6, 2441e6, 45, 32, "all", [],
     "32 channels of 1 MHz on the Bluetooth grid (2425-2457 MHz): hopping shows as short "
     "bursts jumping between channels in the waterfall."),
    ("Wi-Fi / Bluetooth 2.4 GHz, whole band", True, 122.88e6, 2442e6, 40, 64, "all", [],
     "The whole ISM band in 64 channels of 1.92 MHz (OVERSAMPLE 122.88 MSPS, frames decimated "
     "to fit USB)."),
    ("LTE 1800 downlink, 75 MHz", True, 122.88e6, 1842.5e6, 35, 256, "all", [],
     "4G downlink carriers in 480 kHz channels (OVERSAMPLE 122.88 MSPS)."),
    ("Maximum: 1024 channels at 122.88 MSPS", True, 122.88e6, 2442e6, 40, 1024, "all", [],
     "The largest configuration: 1024 channels of 120 kHz over 122.88 MHz."),
    ("Internal test source", False, 30.72e6, 2440e6, 30, 64, "all", [],
     "The FPGA's xorshift32 test source instead of the ADC: white, full scale. Every channel "
     "shows the same flat level (bladeRF-chan-rx -t + hw_check.py compare it bit for bit)."),
]


def chan_of(freq_hz, centre, rate, M):
    """Channel index k (0..M-1) whose centre is nearest freq_hz, or None."""
    k = int(round((freq_hz - centre) * M / rate))
    if abs(k) > M // 2 - 1:
        return None
    return k % M


def chan_freq(k, centre, rate, M):
    return centre + ((k + M // 2) % M - M // 2) * rate / M


# ---------------------------------------------------------------------------
# Acquisition
# ---------------------------------------------------------------------------
class Acquisition(threading.Thread):
    def __init__(self, cfg, fpga=None):
        super().__init__(daemon=True)
        self.cfg = dict(cfg)
        self.fpga = fpga
        self.cmds = queue.Queue()
        self.stop_evt = threading.Event()
        self.lock = threading.Lock()
        self.plan = None
        self.acc = None           # all mode: summed power per frame position
        self.nacc = 0
        self.rings = {}           # k -> complex ring (newest last after take)
        self.wpos = {}
        self.count = {}           # k -> samples written in total
        self.stats = dict(frames=0, bad=0, lost=0, drop=0, fpga_drop=0, fpga_sat=0, words=0,
                          timeouts=0, error=None, running=False, phase="starting")

    def set_live(self, **kw):
        self.cmds.put(kw)

    def stop(self):
        self.stop_evt.set()

    def take(self):
        with self.lock:
            st = dict(self.stats)
            acc, n = self.acc, self.nacc
            self.acc, self.nacc = None, 0
            rings = {k: np.roll(r, -self.wpos[k]) for k, r in self.rings.items()}
            st["count"] = dict(self.count)
        return (None if acc is None or n == 0 else acc / n), rings, st

    def _phase(self, t):
        with self.lock:
            self.stats["phase"] = t

    def _set_watch(self, ks):
        with self.lock:
            self.rings = {k: self.rings.get(k, np.zeros(RING, np.complex64)) for k in ks}
            self.wpos = {k: self.wpos.get(k, 0) for k in ks}
            self.count = {k: self.count.get(k, 0) for k in ks}

    def _rf(self, dev, chans, what):
        c = self.cfg
        for k in chans:
            if what in ("all", "freq"):
                check(lib.bladerf_set_frequency(dev, RX(k), int(c["freq"])), "set_frequency")
            if what in ("all", "gain"):
                check(lib.bladerf_set_gain_mode(dev, RX(k), ch.GAIN_MGC), "set_gain_mode")
                check(lib.bladerf_set_gain(dev, RX(k), int(c["gain"])), "set_gain")

    def run(self):
        dev = C.c_void_p()
        c = self.cfg
        try:
            p = ch.plan(c["M"], c["sel"], c["rate"], eight=c["oversample"], over=c["oversample"],
                        decim=c["decim"], gain_db=c["gain_db"], edge=c["edge"])
            with self.lock:
                self.plan = p
            self._set_watch(c["sel"] if c["sel"] else c["watch"])
            self._phase("opening device")
            check(lib.bladerf_open(C.byref(dev), None), "open")
            if self.fpga:
                self._phase("loading FPGA image")
                check(lib.bladerf_load_fpga(dev, self.fpga.encode()), f"load_fpga {self.fpga}")
                lib.bladerf_close(dev)
                dev = C.c_void_p()
                check(lib.bladerf_open(C.byref(dev), None), "reopen")
            self._phase("configuring radio")
            if p.over:
                check(lib.bladerf_enable_feature(dev, ch.FEATURE_OVERSAMPLE, True), "OVERSAMPLE")
            rxch = 1 if c["rx2"] and not p.pair else 0
            chans = [0, 1] if p.pair else [rxch]
            for k in chans:
                check(lib.bladerf_set_sample_rate(dev, RX(k), int(p.rate), None), "set_sample_rate")
                if not p.over:
                    bw = int(min(56e6, max(1.5e6, 0.9 * p.rate)))
                    check(lib.bladerf_set_bandwidth(dev, RX(k), bw, None), "set_bandwidth")
            self._rf(dev, chans, "all")
            fmt = ch.FORMAT_SC8_Q7 if p.eight else ch.FORMAT_SC16_Q11
            # deep buffering so a slow repaint does not overflow the stream
            check(lib.bladerf_sync_config(dev, ch.RX_X2 if p.pair else ch.RX_X1, fmt,
                                          256, 65536, 32, 3500), "sync_config")
            if not ch.wb_present(dev):
                raise ch.BladeRFError("this bitstream has no channelizer (load the channelizer "
                                      "FPGA image, --fpga)")
            ch.load(dev, p, lambda f: self._phase(f"loading taps {100 * f:.0f}%"))
            ch.set_mux(dev, True)
            check(lib.bladerf_enable_module(dev, RX(rxch), True), "enable RX")
            ch.wb_write(dev, ch.REG_CTRL, p.ctrl(rx2=c["rx2"], test=c["test"]))

            M = p.M
            nsamp = 1 << 17
            buf = np.zeros(nsamp * 2, np.int8 if p.eight else np.int16)
            parser = ch.FrameParser(p)
            settle = time.time() + 0.3
            last_poll = 0.0
            with self.lock:
                self.stats.update(running=True, phase="waiting for frames")
            while not self.stop_evt.is_set():
                while not self.cmds.empty():
                    kw = self.cmds.get()
                    self.cfg.update(kw)
                    if "freq" in kw:
                        self._rf(dev, chans, "freq")
                        settle = time.time() + 0.3
                    if "gain" in kw:
                        self._rf(dev, chans, "gain")
                    if "watch" in kw and p.sel is None:
                        self._set_watch(kw["watch"])
                st = lib.bladerf_sync_rx(dev, buf.ctypes.data, nsamp, None, 2000)
                if st < 0:
                    if "timed out" in lib.bladerf_strerror(st).decode().lower():
                        with self.lock:
                            self.stats["timeouts"] += 1
                        continue
                    check(st, "sync_rx")
                v = buf.astype(np.int32)
                if p.eight:
                    v <<= 4
                m, fr = parser.feed(v[0::2], v[1::2])
                now = time.time()
                regs = None
                if now - last_poll > 1.0:
                    last_poll = now
                    regs = (ch.wb_read(dev, ch.REG_DROP), ch.wb_read(dev, ch.REG_SAT))
                with self.lock:
                    self.stats["words"] += nsamp
                    if len(m):
                        self.stats["phase"] = "streaming"
                        if p.sel is None:
                            pw = np.abs(fr) ** 2
                            s = pw.sum(0)
                            s[0] = np.nan                        # header slot (channel M/2)
                            self.acc = s if self.acc is None else self.acc + s
                            self.nacc += len(m)
                            cols = {k: (k + M // 2) % M for k in self.rings}
                        else:
                            cols = {k: 1 + i for i, k in enumerate(p.sel)}
                        for k, col in cols.items():
                            if col == 0:
                                continue
                            x = fr[:, col]
                            r = self.rings[k]
                            n = len(x)
                            self.count[k] += n
                            if n >= RING:
                                r[:] = x[-RING:]
                                self.wpos[k] = 0
                            else:
                                idx = (self.wpos[k] + np.arange(n)) % RING
                                r[idx] = x
                                self.wpos[k] = (self.wpos[k] + n) % RING
                    if now < settle:
                        parser.bad = parser.lost = parser.dropflags = 0
                    self.stats.update(frames=parser.frames, bad=parser.bad, lost=parser.lost,
                                      drop=parser.dropflags)
                    if regs:
                        self.stats.update(fpga_drop=regs[0], fpga_sat=regs[1])
        except Exception as e:      # report to the GUI
            with self.lock:
                self.stats["error"] = str(e)
        finally:
            if dev:
                try:
                    if ch.wb_present(dev):
                        ch.wb_write(dev, ch.REG_CTRL, 0)
                    ch.set_mux(dev, False)
                except ch.BladeRFError:
                    pass
                lib.bladerf_enable_module(dev, RX(0), False)
                lib.bladerf_enable_module(dev, RX(1), False)
                lib.bladerf_close(dev)
            with self.lock:
                self.stats.update(running=False, phase="stopped")


# ---------------------------------------------------------------------------
# GUI
# ---------------------------------------------------------------------------
class TableModel(QtCore.QAbstractTableModel):
    def __init__(self, headers):
        super().__init__()
        self.headers = headers
        self.rows = []
        self.colors = []

    def set_rows(self, rows, colors=None):
        self.beginResetModel()
        self.rows = rows
        self.colors = colors or []
        self.endResetModel()

    def rowCount(self, parent=None):
        return len(self.rows)

    def columnCount(self, parent=None):
        return len(self.headers)

    def data(self, idx, role=QtCore.Qt.ItemDataRole.DisplayRole):
        if role == QtCore.Qt.ItemDataRole.DisplayRole:
            return self.rows[idx.row()][idx.column()]
        if role == QtCore.Qt.ItemDataRole.ForegroundRole and idx.column() == 0 and self.colors:
            return QtGui.QBrush(QtGui.QColor(self.colors[idx.row()]))
        if role == QtCore.Qt.ItemDataRole.TextAlignmentRole:
            return int(QtCore.Qt.AlignmentFlag.AlignRight | QtCore.Qt.AlignmentFlag.AlignVCenter)
        return None

    def headerData(self, s, orient, role=QtCore.Qt.ItemDataRole.DisplayRole):
        if role == QtCore.Qt.ItemDataRole.DisplayRole and orient == QtCore.Qt.Orientation.Horizontal:
            return self.headers[s]
        return None


class Viewer(QtWidgets.QMainWindow):
    def __init__(self, args):
        super().__init__()
        self.setWindowTitle("bladeRF polyphase channelizer")
        self.fpga = args.fpga
        self.acq = None
        self.ema = None
        self.peak = None
        self.wf = None
        self.zoom_ema = {}
        self.zoom_wf = None
        self.watch = []                      # channel indices k (all mode)
        self.regions = []
        self.last_stats = (time.time(), 0, 0)
        self.fs = 2048.0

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

        self.preset = QtWidgets.QComboBox()
        self.preset.addItem("Custom", None)
        for p in PRESETS:
            self.preset.addItem(p[0], p)
        self.preset_info = QtWidgets.QLabel()
        self.preset_info.setWordWrap(True)
        self.mode = QtWidgets.QComboBox()
        self.mode.addItems(["Normal (16-bit)", "Oversample (8-bit)"])
        self.mode.setCurrentIndex(1 if args.oversample else 0)
        self.rate = QtWidgets.QDoubleSpinBox()
        self.rate.setDecimals(3)
        self.rate.setSuffix(" MSPS")
        self.rate.setKeyboardTracking(False)
        self.input = QtWidgets.QComboBox()
        self.input.addItems(["RX1", "RX2"])
        self.freq = QtWidgets.QDoubleSpinBox()
        self.freq.setRange(70.0, 6000.0)
        self.freq.setDecimals(5)
        self.freq.setSuffix(" MHz")
        self.freq.setValue(args.freq / 1e6)
        self.freq.setKeyboardTracking(False)
        self.gain = QtWidgets.QSpinBox()
        self.gain.setRange(-15, 60)
        self.gain.setValue(args.gain)
        self.gain.setSuffix(" dB")
        self.gain.setKeyboardTracking(False)
        self.mbox = QtWidgets.QComboBox()
        for lm in range(3, 11):
            self.mbox.addItem(str(1 << lm), 1 << lm)
        self.mbox.setCurrentIndex(max(0, self.mbox.findData(args.M)))
        self.outmode = QtWidgets.QComboBox()
        self.outmode.addItems(["All channels", "Selected channels (streams)"])
        self.chans = QtWidgets.QLineEdit()
        self.chans.setPlaceholderText("MHz, comma separated (up to 8)")
        self.chans.setToolTip("Selected mode: channel centre frequencies in MHz (the nearest\n"
                              "channel is used), or channel indices prefixed with k, e.g. k3,k-5")
        self.decim = QtWidgets.QComboBox()
        self.decim.addItem("auto (smallest that fits)", None)
        for d in range(9):
            self.decim.addItem(f"keep 1/{1 << d}", d)
        self.outgain = QtWidgets.QSpinBox()
        self.outgain.setRange(-24, 48)
        self.outgain.setValue(default_outgain(args.oversample, args.M))
        self.outgain.setSingleStep(6)
        self.outgain.setSuffix(" dB")
        self.outgain.setToolTip("Output scaling in 6 dB steps above unity channel gain.\n"
                                "dBFS readings stay relative to the ADC full scale.")
        self.edge = QtWidgets.QDoubleSpinBox()
        self.edge.setRange(0.3, 0.9)
        self.edge.setSingleStep(0.05)
        self.edge.setValue(0.5)
        self.edge.setSuffix(" ch")
        self.edge.setToolTip("Prototype filter -6 dB edge, in channel spacings from the centre.\n"
                             "0.5: adjacent channels cross at -6 dB (flat when summed).")
        self.test = QtWidgets.QCheckBox("Internal test source")
        self.avg = QtWidgets.QSlider(QtCore.Qt.Orientation.Horizontal)
        self.avg.setRange(0, 95)
        self.avg.setValue(70)
        self.hold = QtWidgets.QCheckBox("Peak hold")
        self.hold.setChecked(True)
        reset = QtWidgets.QPushButton("Reset peak / watch list")
        reset.clicked.connect(self.reset_all)
        self.start_btn = QtWidgets.QPushButton("Start")
        self.start_btn.clicked.connect(self.toggle)

        form.addRow("Preset", self.preset)
        form.addRow(self.preset_info)
        form.addRow("Mode", self.mode)
        form.addRow("Sample rate", self.rate)
        form.addRow("Input", self.input)
        form.addRow("Center freq", self.freq)
        form.addRow("RX gain", self.gain)
        form.addRow("Channels (M)", self.mbox)
        form.addRow("Output", self.outmode)
        form.addRow("  Selected", self.chans)
        form.addRow("Frame decimation", self.decim)
        form.addRow("Output gain", self.outgain)
        form.addRow("Filter edge", self.edge)
        form.addRow(self.test)
        form.addRow("Smoothing", self.avg)
        form.addRow(self.hold)
        form.addRow(reset)
        form.addRow(self.start_btn)
        self.info = QtWidgets.QLabel()
        self.info.setWordWrap(True)
        form.addRow(self.info)

        # ---- plots
        mid = QtWidgets.QVBoxLayout()
        lay.addLayout(mid, 1)
        self.spec = pg.PlotWidget()
        self.spec.setLabel("left", "Channel power", units="dBFS")
        self.spec.setLabel("bottom", "Frequency", units="Hz")
        self.spec.showGrid(x=True, y=True, alpha=0.3)
        self.spec.setYRange(-110, 0)
        self.curve = self.spec.plot(pen=pg.mkPen("#4fc3f7", width=1), stepMode="center",
                                    fillLevel=-200, brush=(79, 195, 247, 40))
        self.peak_curve = self.spec.plot(pen=pg.mkPen((255, 255, 255, 90), width=1), stepMode="center")
        self.sel_curves = []
        self.marker = pg.TextItem(anchor=(0.5, 1.2), color="w")
        self.spec.addItem(self.marker)
        self.spec.scene().sigMouseClicked.connect(self.spec_clicked)
        mid.addWidget(self.spec, 2)

        self.wfplot = pg.PlotWidget()
        self.wfplot.setLabel("bottom", "Frequency", units="Hz")
        self.wfplot.setLabel("left", "Time (newest at top)")
        self.wfimg = pg.ImageItem(axisOrder="row-major")
        self.wfimg.setColorMap(pg.colormap.get("inferno"))
        self.wfplot.addItem(self.wfimg)
        self.wfplot.setXLink(self.spec)
        mid.addWidget(self.wfplot, 2)

        self._build_detail_panel(lay)

        self.status = QtWidgets.QLabel("stopped")
        self.statusBar().addWidget(self.status, 1)

        self.mode.currentIndexChanged.connect(self.mode_changed)
        self.preset.currentIndexChanged.connect(lambda _: self.apply_preset())
        for sig in (self.mode.currentIndexChanged, self.rate.valueChanged, self.freq.valueChanged,
                    self.gain.valueChanged, self.mbox.currentIndexChanged,
                    self.outmode.currentIndexChanged, self.chans.editingFinished):
            sig.connect(self._to_custom)
        self.mode_changed()
        self.rate.setValue(min(max(args.rate, self.rate.minimum() * 1e6), self.rate.maximum() * 1e6) / 1e6)
        for sig in (self.rate.valueChanged, self.input.currentIndexChanged, self.mbox.currentIndexChanged,
                    self.outmode.currentIndexChanged, self.chans.editingFinished,
                    self.decim.currentIndexChanged, self.outgain.valueChanged, self.edge.valueChanged,
                    self.test.toggled):
            sig.connect(self.restart_if_running)
        self.outmode.currentIndexChanged.connect(lambda _: self.chans.setEnabled(self.outmode.currentIndex() == 1))
        self.chans.setEnabled(False)
        self.freq.valueChanged.connect(lambda v: self.live(freq=v * 1e6))
        self.gain.valueChanged.connect(lambda v: self.live(gain=v))

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(40)
        self.resize(1920, 950)
        if args.preset is not None:
            self.preset.setCurrentIndex(args.preset + 1)      # starts it
        elif args.start:
            self.toggle()

    # ---- channel detail panel
    def _build_detail_panel(self, lay):
        box = QtWidgets.QGroupBox("Channel detail")
        box.setFixedWidth(600)
        v = QtWidgets.QVBoxLayout(box)
        v.setSpacing(4)
        lay.addWidget(box)

        g = QtWidgets.QGridLayout()
        g.addWidget(QtWidgets.QLabel("Channel"), 0, 0)
        self.detail = QtWidgets.QComboBox()
        g.addWidget(self.detail, 0, 1)
        clear = QtWidgets.QPushButton("Clear watch list")
        clear.clicked.connect(self.clear_watch)
        g.addWidget(clear, 0, 2)
        g.setColumnStretch(1, 1)
        v.addLayout(g)
        self.detail_info = QtWidgets.QLabel("All channels: click a channel in the spectrum to watch it.")
        self.detail_info.setWordWrap(True)
        self.detail_info.setStyleSheet("color: #9e9e9e;")
        v.addWidget(self.detail_info)

        def plot(title, bottom, bunits=None, left=None, lunits=None):
            w = pg.PlotWidget()
            w.setTitle(title, size="9pt", color="#bdbdbd")
            w.setLabel("bottom", bottom, units=bunits)
            if left:
                w.setLabel("left", left, units=lunits)
            w.showGrid(x=True, y=True, alpha=0.25)
            w.setMenuEnabled(False)
            return w

        self.zoom = plot("Channel spectrum (dashed: channel edges)", "Offset from centre", "Hz",
                         "Power", "dBFS")
        self.zoom.getAxis("bottom").enableAutoSIPrefix(True)
        self.zoom_curve = self.zoom.plot(pen=pg.mkPen("#4fc3f7", width=1))
        edge_pen = pg.mkPen((255, 255, 255, 90), style=QtCore.Qt.PenStyle.DashLine)
        self.zoom_edges = [pg.InfiniteLine(angle=90, pen=edge_pen) for _ in range(2)]
        for ln in self.zoom_edges:
            self.zoom.addItem(ln)
        self.zoom.setMouseEnabled(x=True, y=False)
        v.addWidget(self.zoom, 3)

        self.zwfplot = plot("", "Offset from centre", "Hz")
        self.zwfplot.getPlotItem().setTitle(None)
        self.zwfimg = pg.ImageItem(axisOrder="row-major")
        self.zwfimg.setColorMap(pg.colormap.get("inferno"))
        self.zwfplot.addItem(self.zwfimg)
        self.zwfplot.setXLink(self.zoom)
        self.zwfplot.hideAxis("bottom")
        self.zwfplot.getAxis("left").setStyle(showValues=False)
        self.zwfplot.setLabel("left", "time ↓")
        self.zwfplot.setMouseEnabled(x=True, y=False)
        self.zwfplot.showGrid(x=False, y=False)
        v.addWidget(self.zwfplot, 3)
        # keep the waterfall's left edge aligned with the spectrum above
        self.zoom.getAxis("left").setWidth(56)
        self.zwfplot.getAxis("left").setWidth(56)

        roww = QtWidgets.QWidget()
        roww.setFixedHeight(250)
        row = QtWidgets.QHBoxLayout(roww)
        row.setContentsMargins(0, 0, 0, 0)
        self.iq = plot("Constellation", "I (normalised)", None, "Q (normalised)")
        self.iq.setAspectLocked(True)
        self.iq.setMouseEnabled(x=False, y=False)
        self.iq.getAxis("left").setWidth(40)
        self.iq_img = pg.ImageItem(axisOrder="row-major")
        lut = pg.colormap.get("inferno").getLookupTable(0.0, 1.0, 256)
        lut[0] = (0, 0, 0)                          # empty cells black
        self.iq_img.setLookupTable(lut)
        self.iq.addItem(self.iq_img)
        self.iq_img.setRect(QtCore.QRectF(-IQ_LIM, -IQ_LIM, 2 * IQ_LIM, 2 * IQ_LIM))
        ref = pg.mkPen((255, 255, 255, 70), style=QtCore.Qt.PenStyle.DashLine)
        th = np.linspace(0, 2 * np.pi, 181)
        self.iq.plot(np.cos(th), np.sin(th), pen=ref)          # envelope level
        self.iq.addItem(pg.InfiniteLine(0, angle=90, pen=pg.mkPen((255, 255, 255, 40))))
        self.iq.addItem(pg.InfiniteLine(0, angle=0, pen=pg.mkPen((255, 255, 255, 40))))
        self.iq.setRange(xRange=(-IQ_LIM, IQ_LIM), yRange=(-IQ_LIM, IQ_LIM), padding=0)
        self.iq.setFixedSize(250, 250)
        self.iq_hist = None
        self.iq_rms = None
        row.addWidget(self.iq)
        self.mag = plot("Envelope", "Time", "s", "|x|", "dBFS")
        self.mag.setMouseEnabled(x=True, y=False)
        self.mag_curve = self.mag.plot(pen=pg.mkPen("#4fc3f7", width=1))
        row.addWidget(self.mag, 1)
        v.addWidget(roww)

        self.table = TableModel(["k", "Centre MHz", "Power dBFS", "Peak dBFS", "Crest dB", "Stream"])
        tv = QtWidgets.QTableView()
        tv.setModel(self.table)
        tv.verticalHeader().setVisible(False)
        tv.verticalHeader().setDefaultSectionSize(18)
        tv.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.ResizeMode.Stretch)
        tv.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectionBehavior.SelectRows)
        tv.setFixedHeight(18 * 8 + 28)
        tv.clicked.connect(lambda idx: self.detail.setCurrentIndex(idx.row()))
        v.addWidget(tv)

    # ---- configuration
    def _to_custom(self, *_):
        if self.preset.currentIndex() != 0:
            self.preset.blockSignals(True)
            self.preset.setCurrentIndex(0)
            self.preset.blockSignals(False)
            self.preset_info.setText("")

    def mode_changed(self):
        over = self.mode.currentIndex() == 1
        self.rate.blockSignals(True)
        if over:
            self.rate.setRange(OVER_MIN / 1e6, OVER_MAX / 1e6)
            self.rate.setValue(OVER_MAX / 1e6)
        else:
            self.rate.setRange(0.6, NORMAL_MAX / 1e6)
            self.rate.setValue(min(max(self.rate.value(), 0.6), 30.72))
        self.rate.blockSignals(False)
        self.outgain.blockSignals(True)
        self.outgain.setValue(default_outgain(over, self.mbox.currentData()))
        self.outgain.blockSignals(False)
        self.restart_if_running()

    def apply_preset(self):
        p = self.preset.currentData()
        if p is None:
            self.preset_info.setText("")
            return
        name, over, rate, freq, gain, M, mode, watch, desc = p[:9]
        edge = p[9] if len(p) > 9 else 0.5
        self.preset_info.setText(desc)
        widgets = (self.mode, self.rate, self.freq, self.gain, self.mbox, self.outmode, self.chans,
                   self.decim, self.test, self.input, self.outgain, self.edge)
        for w in widgets:                 # set everything, then restart once
            w.blockSignals(True)
        self.mode.setCurrentIndex(1 if over else 0)
        if over:
            self.rate.setRange(OVER_MIN / 1e6, OVER_MAX / 1e6)
        else:
            self.rate.setRange(0.6, NORMAL_MAX / 1e6)
        self.rate.setValue(rate / 1e6)
        self.freq.setValue(freq / 1e6)
        self.gain.setValue(gain)
        self.mbox.setCurrentIndex(max(0, self.mbox.findData(M)))
        self.outmode.setCurrentIndex(1 if mode == "sel" else 0)
        self.chans.setEnabled(mode == "sel")
        self.chans.setText(", ".join(f"{f:g}" for f in watch) if mode == "sel" else "")
        self.decim.setCurrentIndex(0)
        self.test.setChecked(name.startswith("Internal test"))
        self.input.setCurrentIndex(0)
        self.outgain.setValue(default_outgain(over, M))
        self.edge.setValue(edge)
        for w in widgets:
            w.blockSignals(False)
        self.watch = [k for k in (chan_of(f * 1e6, freq, rate, M) for f in watch) if k is not None] \
            if mode == "all" else []
        if self.acq and self.acq.is_alive():
            self.stop()
        self.start()

    def parse_sel(self, centre, rate, M):
        """Selected-channel list from the text box: MHz values or kN indices."""
        out = []
        for tok in self.chans.text().replace(";", ",").split(","):
            tok = tok.strip()
            if not tok:
                continue
            if tok[0] in "kK":
                k = int(tok[1:]) % M
            else:
                k = chan_of(float(tok) * 1e6, centre, rate, M)
                if k is None:
                    raise ValueError(f"{tok} MHz is outside the {rate / 1e6:g} MHz span")
            out.append(k)
        if not 1 <= len(out) <= ch.KMAX:
            raise ValueError("selected mode needs 1 to 8 channels")
        return out

    def config(self):
        over = self.mode.currentIndex() == 1
        rate = self.rate.value() * 1e6
        M = self.mbox.currentData()
        centre = self.freq.value() * 1e6
        sel = self.parse_sel(centre, rate, M) if self.outmode.currentIndex() == 1 else None
        return dict(oversample=over, rate=rate, freq=centre, gain=self.gain.value(), M=M, sel=sel,
                    watch=[k for k in self.watch if k != M // 2 and k < M][:ch.KMAX],
                    decim=self.decim.currentData(), gain_db=self.outgain.value(),
                    edge=self.edge.value(), rx2=self.input.currentIndex() == 1,
                    test=self.test.isChecked())

    def live(self, **kw):
        if self.acq and self.acq.is_alive():
            self.acq.set_live(**kw)

    def restart_if_running(self, *_):
        if self.acq and self.acq.is_alive():
            self.stop()
            self.start()

    def start(self):
        try:
            c = self.config()
            ch.plan(c["M"], c["sel"], c["rate"], eight=c["oversample"], over=c["oversample"],
                    decim=c["decim"])
        except ValueError as e:
            self.status.setText(f"cannot start: {e}")
            return
        self.reset_peak()
        self.acq = Acquisition(c, self.fpga)
        self.fpga = None                 # load the bitstream once
        self.acq.start()
        self.start_btn.setText("Stop")
        self._layout_for(c)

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
        self.zoom_ema = {}
        self.zoom_wf = None

    def reset_all(self):
        self.reset_peak()
        if self.outmode.currentIndex() == 0:
            self.clear_watch()

    # ---- watch list (all-channel mode)
    def clear_watch(self):
        if self.acq and self.acq.cfg["sel"] is None:
            self.watch = []
            self.live(watch=[])
            self._update_detail_list(self.acq.cfg)

    def spec_clicked(self, ev):
        if not self.acq or self.acq.cfg["sel"] is not None:
            return
        if ev.button() != QtCore.Qt.MouseButton.LeftButton:
            return
        c = self.acq.cfg
        x = self.spec.plotItem.vb.mapSceneToView(ev.scenePos()).x()
        k = chan_of(x, c["freq"], c["rate"], c["M"])
        if k is None or k == c["M"] // 2:
            return
        if k in self.watch:
            self.watch.remove(k)
        else:
            self.watch = (self.watch + [k])[-ch.KMAX:]
        self.live(watch=list(self.watch))
        self._update_detail_list(c)
        if k in self.watch:
            self.detail.setCurrentIndex(self.watch.index(k))

    def _watched(self, c):
        return c["sel"] if c["sel"] is not None else self.watch

    def _update_detail_list(self, c):
        cur = self.detail.currentData()
        self.detail.blockSignals(True)
        self.detail.clear()
        ks = self._watched(c)
        for i, k in enumerate(ks):
            kk = k - c["M"] if k >= c["M"] // 2 else k
            self.detail.addItem(f"k={kk:+d}   {chan_freq(k, c['freq'], c['rate'], c['M']) / 1e6:.5f} MHz", k)
            self.detail.setItemData(i, QtGui.QColor(COLORS[i % 8]), QtCore.Qt.ItemDataRole.ForegroundRole)
        if cur in ks:
            self.detail.setCurrentIndex(ks.index(cur))
        self.detail.blockSignals(False)
        self.zoom_wf = None
        # shaded channel regions on the spectrum
        for r in self.regions:
            self.spec.removeItem(r)
        self.regions = []
        sp = c["rate"] / c["M"]
        for i, k in enumerate(ks):
            fc = chan_freq(k, c["freq"], c["rate"], c["M"])
            col = QtGui.QColor(COLORS[i % 8])
            col.setAlpha(50)
            r = pg.LinearRegionItem((fc - sp / 2, fc + sp / 2), movable=False, brush=col,
                                    pen=pg.mkPen(COLORS[i % 8]))
            r.setZValue(-10)
            self.spec.addItem(r)
            self.regions.append(r)

    def _layout_for(self, c):
        """Spectrum plot style for the output mode."""
        for cur in self.sel_curves:
            self.spec.removeItem(cur)
        self.sel_curves = []
        sel = c["sel"] is not None
        self.curve.setVisible(not sel)
        self.peak_curve.setVisible(not sel)
        if sel:
            self.spec.setLabel("left", "Power", units="dBFS/bin")
            for i in range(len(c["sel"])):
                self.sel_curves.append(self.spec.plot(pen=pg.mkPen(COLORS[i % 8], width=1)))
            self.detail_info.setText("Selected channels: each is a continuous stream.")
        else:
            self.spec.setLabel("left", "Channel power", units="dBFS")
            self.detail_info.setText("All channels: click a channel in the spectrum to watch it "
                                     "(click again to remove).")
        self.span = None
        self._update_detail_list(c)

    # ---- display
    def tick(self):
        if not self.acq:
            return
        pw, rings, st = self.acq.take()
        c = self.acq.cfg
        p = self.acq.plan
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
        if p is not None:
            self.fs = full_scale(p)
        if p is None:
            self.status.setText(st["phase"])
            return
        hint = ""
        if st["running"] and st["frames"] == 0 and st["words"] > 4e6:
            hint = "  — no frames: is the channelizer FPGA image loaded? (use --fpga)"
        self.status.setText(
            f"{st['phase']} | {c['rate'] / 1e6:g} MSPS {'oversample 8-bit' if p.eight else '16-bit'} "
            f"{'RX2' if c['rx2'] else 'RX1'}{'  TEST SOURCE' if c['test'] else ''} | M={p.M} "
            f"{'all' if p.sel is None else f'{len(p.sel)} selected'}, "
            f"{'2-sample' if p.pair else '1-sample'} words | {fps:,.0f} frames/s, "
            f"USB {wps / 1e6:.2f} Msample/s | frames {st['frames']:,}  bad hdr {st['bad']}  "
            f"lost {st['lost']}  drop {st['drop']} | FPGA DROP {st['fpga_drop']}  SAT {st['fpga_sat']}"
            f"{'  timeouts ' + str(st['timeouts']) if st['timeouts'] else ''}{hint}")
        sp = c["rate"] / p.M
        chrate = 2 * c["rate"] / p.M
        bps = 2 if p.eight else 4
        mbs = p.frame_rate * p.spf * bps / 1e6
        note = f"\n{p.note}" if p.note else ""
        if p.sel is None and p.decim:
            note += (f"\nOnly 1 of {1 << p.decim} frames is sent (USB / FPGA output limit), "
                     "so watched channel streams have gaps.")
        self.info.setText(
            f"{p.M} channels of {sp / 1e3:,.2f} kHz, each sampled at {chrate / 1e3:,.1f} kSPS. "
            f"FPGA computes {c['rate'] / (p.M // 2):,.0f} frames/s; {p.frame_rate:,.0f}/s sent "
            f"({mbs:.0f} MB/s, {'2' if p.pair else '1'} sample/word, shift {p.shift}).{note}")

        if p.sel is None and pw is not None:
            self._draw_all(c, p, pw)
        if p.sel is not None:
            self._draw_sel(c, p, rings)
        self._draw_detail(c, p, rings, st.get("count", {}))

    def _draw_all(self, c, p, pw):
        M = p.M
        db = np.maximum(10 * np.log10(pw / self.fs ** 2 + 1e-30), DB_FLOOR)
        a = self.avg.value() / 100.0
        if self.ema is None or self.ema.shape != db.shape:
            self.ema = db
        else:
            self.ema = np.where(np.isnan(db), db, a * self.ema + (1 - a) * db)
        f = ch.natural_freqs(p, c["freq"])            # channel centres, natural order
        sp = c["rate"] / M
        edges = np.r_[f - sp / 2, f[-1] + sp / 2]
        span = (c["freq"], c["rate"], M)
        if span != getattr(self, "span", None):
            self.span = span
            self.spec.setXRange(edges[0], edges[-1], padding=0)
            self.wfplot.setYRange(0, WATERFALL_ROWS, padding=0)
        y = np.nan_to_num(self.ema, nan=-200.0)
        self.curve.setData(edges, y)
        if self.hold.isChecked():
            self.peak = y if self.peak is None or self.peak.shape != y.shape else np.fmax(self.peak, y)
            self.peak_curve.setData(edges, self.peak)
        else:
            self.peak_curve.setData([], [])
        e = y.copy()
        e[M // 2] = -300.0                            # DC channel: LO residue
        k = int(np.argmax(e))
        self.marker.setText(f"{f[k] / 1e6:.4f} MHz  {e[k]:.1f} dBFS")
        # keep the label inside the plot at the band edges
        frac = k / max(M - 1, 1)
        self.marker.setAnchor((0.0 if frac < 0.15 else 1.0 if frac > 0.85 else 0.5, 1.2))
        self.marker.setPos(f[k], e[k])
        row = np.nan_to_num(db, nan=np.nanmin(db) if np.isfinite(db).any() else -120)
        if self.wf is None or self.wf.shape[1] != len(row):
            self.wf = np.full((WATERFALL_ROWS, len(row)), float(np.median(row)), np.float32)
            live = row[row > DB_FLOOR]
            self.wf_idx, self.wf_lo = 0, float(np.percentile(live if len(live) else row, 5))
        self.wf[self.wf_idx] = row
        self.wf_idx = (self.wf_idx + 1) % WATERFALL_ROWS
        live = row[row > DB_FLOOR]
        self.wf_lo = 0.95 * self.wf_lo + 0.05 * float(np.percentile(live if len(live) else row, 5))
        img = np.concatenate((self.wf[self.wf_idx:], self.wf[:self.wf_idx]))
        self.wfimg.setImage(img, levels=(self.wf_lo, self.wf_lo + 60), autoLevels=False)
        self.wfimg.setRect(QtCore.QRectF(edges[0], 0, edges[-1] - edges[0], WATERFALL_ROWS))

    def _chan_spectrum(self, k, x, fs):
        """Smoothed spectrum (dBFS per bin) of the newest ZOOM_N samples."""
        n = ZOOM_N
        w = np.hanning(n)
        s = np.abs(np.fft.fftshift(np.fft.fft(x[-n:] * w))) ** 2
        db = np.maximum(10 * np.log10(s / (self.fs * w.sum()) ** 2 + 1e-30), DB_FLOOR)
        a = self.avg.value() / 100.0
        prev = self.zoom_ema.get(k)
        self.zoom_ema[k] = db if prev is None or prev.shape != db.shape else a * prev + (1 - a) * db
        return self.zoom_ema[k], (np.arange(n) - n / 2) * fs / n

    def _draw_sel(self, c, p, rings):
        """Selected mode: each channel's own spectrum at its absolute frequency
        (output rate 2 * spacing: the centre half is the channel's pass band)."""
        fs = 2 * c["rate"] / p.M
        lo, hi = np.inf, -np.inf
        rows = []
        for i, k in enumerate(p.sel):
            x = rings.get(k)
            if x is None or i >= len(self.sel_curves):
                continue
            db, off = self._chan_spectrum(k, x, fs)
            fc = chan_freq(k, c["freq"], c["rate"], p.M)
            # only the pass band (+-0.5 spacing) is unique to this channel
            m = np.abs(off) <= fs / 4
            self.sel_curves[i].setData(fc + off[m], db[m])
            lo, hi = min(lo, fc - fs / 4), max(hi, fc + fs / 4)
            rows.append((fc + off[m], db[m]))
        span = (c["freq"], c["rate"], p.M, tuple(p.sel))
        if rows and span != getattr(self, "span", None):
            self.span = span
            pad = (hi - lo) * 0.05 + fs / 4
            self.spec.setXRange(lo - pad, hi + pad, padding=0)
            self.wfplot.setYRange(0, WATERFALL_ROWS, padding=0)
            self.wf = None
        if not rows:
            return
        # waterfall: the channels' pass bands on a common frequency grid
        ncol = 1024
        x0, x1 = self.spec.plotItem.vb.viewRange()[0]
        grid = np.linspace(x0, x1, ncol)
        row = np.full(ncol, np.nan)
        for f, d in rows:
            msk = (grid >= f[0]) & (grid <= f[-1])
            row[msk] = np.interp(grid[msk], f, d)
        floor = np.nanpercentile(row, 5) if np.isfinite(row).any() else -120
        row = np.nan_to_num(row, nan=floor - 20)
        if self.wf is None or self.wf.shape[1] != ncol:
            self.wf = np.full((WATERFALL_ROWS, ncol), floor - 20, np.float32)
            self.wf_idx, self.wf_lo = 0, floor
        self.wf[self.wf_idx] = row
        self.wf_idx = (self.wf_idx + 1) % WATERFALL_ROWS
        self.wf_lo = 0.95 * self.wf_lo + 0.05 * floor
        img = np.concatenate((self.wf[self.wf_idx:], self.wf[:self.wf_idx]))
        self.wfimg.setImage(img, levels=(self.wf_lo, self.wf_lo + 60), autoLevels=False)
        self.wfimg.setRect(QtCore.QRectF(x0, 0, x1 - x0, WATERFALL_ROWS))

    def _draw_detail(self, c, p, rings, counts):
        ks = self._watched(c)
        fs = 2 * c["rate"] / p.M
        gaps = p.sel is None and p.decim > 0
        rows, colors = [], []
        for i, k in enumerate(ks):
            x = rings.get(k)
            if x is None:
                continue
            seg = x[-ZOOM_N * 4:]
            pw = np.mean(np.abs(seg) ** 2)
            pk = np.max(np.abs(seg) ** 2)
            kk = k - p.M if k >= p.M // 2 else k
            rows.append((f"{kk:+d}", f"{chan_freq(k, c['freq'], c['rate'], p.M) / 1e6:.5f}",
                         f"{10 * np.log10(pw / self.fs ** 2 + 1e-30):.1f}",
                         f"{10 * np.log10(pk / self.fs ** 2 + 1e-30):.1f}",
                         f"{10 * np.log10(max(pk, 1e-30) / max(pw, 1e-30)):.1f}",
                         "gaps (decimated)" if gaps else f"{fs / 1e3:,.1f} kSPS"))
            colors.append(COLORS[i % 8])
        self.table.set_rows(rows, colors)
        k = self.detail.currentData()
        x = rings.get(k) if k is not None else None
        if x is None:
            self.zoom_curve.setData([], [])
            self.mag_curve.setData([], [])
            self.iq_img.clear()
            self.iq_hist = None
            return
        i = ks.index(k) if k in ks else 0
        col = COLORS[i % 8]
        pen = pg.mkPen(col, width=1)
        sp = c["rate"] / p.M
        off = (np.arange(ZOOM_N) - ZOOM_N / 2) * fs / ZOOM_N
        pas = np.abs(off) <= sp / 2                  # this channel's own pass band
        key = (k, c["freq"], c["rate"], p.M)
        total = counts.get(k, 0)
        if getattr(self, "zoom_key", None) != key or self.zoom_wf is None:
            self.zoom_key = key
            self.zoom.setXRange(off[0], off[-1], padding=0)
            self.zoom_wf = np.zeros((WATERFALL_ROWS, ZOOM_N), np.float32)
            self.zoom_idx, self.zoom_rows, self.zoom_levels = 0, 0, None
            self.zoom_seen = total - min(total, len(x))
            self.iq_hist, self.iq_rms = None, None
            self.zoom_ema.pop(("detail", k), None)

        # waterfall rows: one per ZOOM_N new samples (no repeats, at most 8 per tick)
        new = min(total - self.zoom_seen, len(x))
        self.zoom_seen = total
        w = np.hanning(ZOOM_N)
        norm = (self.fs * w.sum()) ** 2
        nrow = min(new // ZOOM_N, 8)
        for j in range(nrow, 0, -1):
            blk = x[len(x) - j * ZOOM_N: len(x) - (j - 1) * ZOOM_N]
            s = np.abs(np.fft.fftshift(np.fft.fft(blk * w))) ** 2
            self.zoom_wf[self.zoom_idx] = np.maximum(10 * np.log10(s / norm + 1e-30), DB_FLOOR)
            self.zoom_idx = (self.zoom_idx + 1) % WATERFALL_ROWS
            self.zoom_rows = min(self.zoom_rows + 1, WATERFALL_ROWS)
        if self.zoom_rows:
            # colour levels from this channel's own pass-band history: noise
            # floor at the 5th percentile, top just above the strongest signal
            n = self.zoom_rows
            hist = self.zoom_wf[:n] if n < WATERFALL_ROWS else self.zoom_wf
            hb = hist[::max(1, n // 64)][:, pas]
            lo = float(np.percentile(hb, 5))
            hi = max(float(np.percentile(hb, 99.9)) + 3, lo + 25)
            if self.zoom_levels is None:
                self.zoom_levels = (lo, hi)
            else:
                a = 0.9
                self.zoom_levels = (a * self.zoom_levels[0] + (1 - a) * lo,
                                    a * self.zoom_levels[1] + (1 - a) * hi)
            lo, hi = self.zoom_levels
            img = np.concatenate((self.zoom_wf[self.zoom_idx:], self.zoom_wf[:self.zoom_idx]))[::-1]
            img = img[:n]                             # newest on top, only filled rows
            self.zwfimg.setImage(img, levels=(lo - 3, hi), autoLevels=False)
            self.zwfimg.setRect(QtCore.QRectF(off[0], 0, off[-1] - off[0], n))
            self.zwfplot.setYRange(0, WATERFALL_ROWS, padding=0)
            self.zwfplot.invertY(True)
            self.zoom.setYRange(lo - 10, hi + 5, padding=0)

        # smoothed spectrum (live, even with no new block yet)
        db, _ = self._chan_spectrum(("detail", k), x, fs) if p.sel is None or new else \
            (self.zoom_ema.get(("detail", k)), None)
        if db is None:
            db, _ = self._chan_spectrum(("detail", k), x, fs)
        self.zoom_curve.setData(off, db, pen=pen)
        self.zoom_edges[0].setValue(-sp / 2)
        self.zoom_edges[1].setValue(sp / 2)

        # constellation: 2-D density of the new samples with persistence. The
        # scale follows the signal envelope (98th percentile of |x|): fast
        # attack, ~2 s release, so bursts keep their size between bursts.
        seg = x[-max(min(new, IQ_MAX), 256):]
        lvl = float(np.percentile(np.abs(seg), 98))
        if lvl > 0:
            r = self.iq_rms
            self.iq_rms = lvl if r is None or lvl > r else max(0.98 * r, lvl)
        if self.iq_rms:
            z = seg / self.iq_rms
            h, _, _ = np.histogram2d(z.imag, z.real, bins=IQ_BINS,
                                     range=[[-IQ_LIM, IQ_LIM], [-IQ_LIM, IQ_LIM]])
            h *= IQ_BINS ** 2 / max(len(z), 1) / 50.0      # comparable at any rate
            self.iq_hist = h if self.iq_hist is None else 0.92 * self.iq_hist + h
            d = np.log1p(self.iq_hist)
            nz = d[d > 0]
            top = max(float(np.percentile(nz, 99)) if len(nz) else 1.0, 1e-6)
            self.iq_img.setImage(d, levels=(0, top), autoLevels=False)
            self.iq_img.setRect(QtCore.QRectF(-IQ_LIM, -IQ_LIM, 2 * IQ_LIM, 2 * IQ_LIM))
            self.iq.setTitle(f"Constellation (circle = {20 * np.log10(self.iq_rms / self.fs + 1e-12):.1f} dBFS)",
                             size="9pt", color="#bdbdbd")

        t = (np.arange(len(x)) - len(x)) / fs
        env = np.maximum(20 * np.log10(np.abs(x[::4]) / self.fs + 1e-12), DB_FLOOR)
        self.mag_curve.setData(t[::4], env, pen=pen)
        top = float(np.max(env)) + 3
        bot = min(float(np.percentile(env, 1)) - 3, top - 30)   # at least 30 dB shown
        self.mag.setYRange(bot, top, padding=0)
        lv = f", waterfall {self.zoom_levels[0]:.0f}..{self.zoom_levels[1]:.0f} dBFS" \
            if self.zoom_levels else ""
        self.detail_info.setText(
            f"k={k - p.M if k >= p.M // 2 else k:+d} at {chan_freq(k, c['freq'], c['rate'], p.M) / 1e6:.5f} MHz · "
            f"{sp / 1e3:,.2f} kHz channel · {fs / 1e3:,.1f} kSPS stream · "
            f"{len(x) / fs * 1e3:,.1f} ms shown{lv}"
            + (" · frames decimated, stream has gaps" if gaps else ""))

    def closeEvent(self, ev):
        self.stop()
        ev.accept()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--fpga", help="load this .rbf (channelizer revision) into the FPGA first")
    ap.add_argument("--freq", type=float, default=2440e6)
    ap.add_argument("--rate", type=float, default=30.72e6)
    ap.add_argument("--gain", type=int, default=30)
    ap.add_argument("-M", type=int, default=64)
    ap.add_argument("--oversample", action="store_true", help="start in 122.88 MSPS 8-bit mode")
    ap.add_argument("--preset", type=int, help="start with preset N (0-based, see --list-presets)")
    ap.add_argument("--list-presets", action="store_true")
    ap.add_argument("--start", action="store_true", help="start streaming immediately")
    args = ap.parse_args()
    if args.list_presets:
        for i, p in enumerate(PRESETS):
            print(f"{i:2d}  {p[0]}")
        return
    if args.fpga and not os.path.isfile(args.fpga):
        sys.exit(f"no such file: {args.fpga}")
    app = QtWidgets.QApplication(sys.argv)
    pg.setConfigOption("background", "#121212")
    v = Viewer(args)
    v.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
