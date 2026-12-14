"""
bladerf_common.py - shared by the viewers of the bladeRF 2.0 micro custom FPGA
revisions (fft, channelizer, scan, scanfft), so they offer the same common
functions:

  libbladeRF      ctypes bindings (no Python bindings needed), error checks
  FPGA image      revision detection from the wishbone ID registers, and
                  loading of --fpga or of the newest bitstream built in this
                  tree (hdl/quartus/<rev>x*/<rev>x*.rbf) when the FPGA runs
                  another revision (RAM only, as bladeRF-cli -l)
  RX FIR          the AD9361 RX FIR bypassed during a run (flat band edges),
                  libbladeRF's default (DEC1) restored at the end
  clock spurs     the board's 38.4 MHz reference leaks into the RX input:
                  hide its harmonics, subtract a measured spur map, or put
                  them on FFT bin centres (align_unit)
  display         spectrum (mean, max per update, peak hold, marker) and
                  waterfall (mean or peak rows, auto/manual colours), the
                  controls for them, presets and the command line
"""
import argparse
import ctypes as C
import ctypes.util
import glob
import hashlib
import os
import sys
import time

import numpy as np

# ---------------------------------------------------------------------------
# libbladeRF via ctypes
# ---------------------------------------------------------------------------
FORMAT_SC16_Q11 = 0
FORMAT_SC16_Q11_META = 2      # enum: SC16_Q11, SC16_Q11_PACKED, SC16_Q11_META, ...
FORMAT_SC8_Q7 = 4
RX_X1, RX_X2 = 0, 2
DIR_RX = 0
GAIN_MGC = 1
FEATURE_OVERSAMPLE = 1
ERR_TIMEOUT = -6
META_FLAG_RX_NOW = 1 << 31
META_STATUS_OVERRUN = 1 << 0
CH_RX0 = 0

# AD9361 RX FIR. libbladeRF's default (DEC1) lifts the band edges: on hardware a
# tone at +-24 MHz (61.44 MSPS) read +4.4 dB and the noise floor +6.3 dB.
# Bypassed, the response is within 1.5 dB (the analog filter's droop) and the
# floor within 0.7 dB across the band, with the same SNR; the half-band
# filters still do the anti-aliasing. Below RXFIR_MIN_RATE libbladeRF needs
# the FIR to decimate by 4 (DEC4) and keeps it. With OVERSAMPLE (122.88 MSPS)
# the FIR is left alone: bypassing it changed nothing on hardware, and the
# AD9361 then fails to enable it again at that clock.
RXFIR_BYPASS, RXFIR_DEC1 = 0, 2
RXFIR_MIN_RATE = 2083334


def RX(ch):
    return (ch << 1) | 0


class Meta(C.Structure):
    _fields_ = [("timestamp", C.c_uint64), ("flags", C.c_uint32), ("status", C.c_uint32),
                ("actual_count", C.c_uint), ("reserved", C.c_uint8 * 32)]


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
    "bladerf_set_rfic_rx_fir": [C.c_void_p, C.c_int],
    "bladerf_set_gain_mode": [C.c_void_p, C.c_int, C.c_int],
    "bladerf_set_gain": [C.c_void_p, C.c_int, C.c_int],
    "bladerf_sync_config": [C.c_void_p, C.c_int, C.c_int, C.c_uint, C.c_uint, C.c_uint, C.c_uint],
    "bladerf_config_gpio_read": [C.c_void_p, C.POINTER(C.c_uint32)],
    "bladerf_config_gpio_write": [C.c_void_p, C.c_uint32],
    "bladerf_enable_module": [C.c_void_p, C.c_int, C.c_bool],
    "bladerf_sync_rx": [C.c_void_p, C.c_void_p, C.c_uint, C.c_void_p, C.c_uint],
    "bladerf_get_timestamp": [C.c_void_p, C.c_int, C.POINTER(C.c_uint64)],
    "bladerf_get_rfic_register": [C.c_void_p, C.c_uint16, C.POINTER(C.c_uint8)],
    "bladerf_set_rfic_register": [C.c_void_p, C.c_uint16, C.c_uint8],
    "bladerf_wishbone_master_read": [C.c_void_p, C.c_uint32, C.POINTER(C.c_uint32)],
    "bladerf_wishbone_master_write": [C.c_void_p, C.c_uint32, C.c_uint32],
}
for _name, _args in _sig.items():
    getattr(lib, _name).argtypes = _args
    getattr(lib, _name).restype = C.c_int


class BladeRFError(RuntimeError):
    pass


def strerror(status):
    return lib.bladerf_strerror(status).decode()


def check(status, what):
    if status < 0:
        raise BladeRFError(f"{what}: {strerror(status)}")
    return status


def gpio_read(dev):
    g = C.c_uint32()
    check(lib.bladerf_config_gpio_read(dev, C.byref(g)), "config_gpio_read")
    return g.value


def gpio_write(dev, v):
    check(lib.bladerf_config_gpio_write(dev, v & 0xFFFFFFFF), "config_gpio_write")


def wb_read(dev, adr):
    """Wishbone register at byte address adr (4 x word number)."""
    v = C.c_uint32()
    check(lib.bladerf_wishbone_master_read(dev, adr, C.byref(v)), f"wishbone read {adr:#x}")
    return v.value


def wb_write(dev, adr, val):
    check(lib.bladerf_wishbone_master_write(dev, adr, int(val) & 0xFFFFFFFF), f"wishbone write {adr:#x}")


# ---------------------------------------------------------------------------
# FPGA revisions
# ---------------------------------------------------------------------------
# config_gpio readback bit 6: a wishbone slave sits behind the Nios bridge.
# Never touch the bus without it (no slave = Nios stall).
GPIO_WB_PRESENT = 1 << 6
GPIO_RX_MUX_SHIFT, GPIO_RX_MUX_MASK = 8, 0x7 << 8
RX_MUX_CUSTOM = 5                  # fft / channelizer output on the RX stream
ID_FFT_BPF = 0x42504631            # "BPF1": fft revision (band-pass registers)
ID_CHANNELIZER = 0x50464231        # "PFB1"
ID_HOP = 0x484F5031                # "HOP1": scan and scanfft (rx_hop)
# scan and scanfft carry the same rx_hop (same ID and INFO) and the same
# readback: the host cannot tell them apart. A viewer of either accepts both;
# the scanfft viewer reloads its image when no FFT frames come.
HOP_REVS = ("scan", "scanfft")
REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))


def revision(dev):
    """'fft', 'channelizer', 'scan/scanfft' (rx_hop), or None (another image)."""
    if not gpio_read(dev) & GPIO_WB_PRESENT:
        return None
    ident = wb_read(dev, 0)
    if ident == ID_FFT_BPF:
        return "fft"
    if ident == ID_CHANNELIZER:
        return "channelizer"
    if ident == ID_HOP:
        return "scan/scanfft"
    return None


def _matches(got, rev):
    return got == rev or (got == "scan/scanfft" and rev in HOP_REVS)


def find_bitstream(rev):
    """Newest <rev> bitstream built in this tree, or None."""
    found = glob.glob(os.path.join(REPO, "hdl", "quartus", f"{rev}x*", f"{rev}x*.rbf"))
    return max(found, key=os.path.getmtime) if found else None


def open_device(rev, fpga=None, phase=None):
    """Open the bladeRF running FPGA revision `rev` -> (dev, note). An explicit
    `fpga` is always loaded; otherwise the newest <rev>x*.rbf of this tree is
    loaded if the FPGA runs another revision. Loading is RAM only, and the
    device is reopened so libbladeRF initializes the RFIC for the new image."""
    phase = phase or (lambda _: None)
    dev = C.c_void_p()
    phase("opening device")
    check(lib.bladerf_open(C.byref(dev), None), "open")
    try:
        if not fpga and _matches(revision(dev), rev):
            return dev, ""
        path = fpga or find_bitstream(rev)
        if not path:
            raise BladeRFError(f'the FPGA is not the "{rev}" revision and no {rev}x*.rbf was '
                               "found in hdl/quartus: use --fpga")
        phase(f"loading FPGA image {os.path.basename(path)}")
        check(lib.bladerf_load_fpga(dev, path.encode()), f"load_fpga {path}")
        lib.bladerf_close(dev)
        dev = C.c_void_p()
        check(lib.bladerf_open(C.byref(dev), None), "reopen")
        got = revision(dev)
        if not _matches(got, rev):
            raise BladeRFError(f"{os.path.basename(path)} is not the {rev} revision"
                               f"{f' ({got})' if got else ''}")
        return dev, f"loaded {os.path.basename(path)} (RAM only)"
    except Exception:
        if dev:
            lib.bladerf_close(dev)
        raise


def set_rx_fir(dev, bypass, rate, oversample=False):
    """AD9361 RX FIR, after the sample rate is set (a rate change may reset
    it) -> (changed, note). changed: restore_rx_fir() is due at the end."""
    if oversample:
        return False, "RX FIR unchanged (oversample)"
    if rate < RXFIR_MIN_RATE:
        return False, "RX FIR DEC4 (rate < 2.08 MSPS)"
    st = lib.bladerf_set_rfic_rx_fir(dev, RXFIR_BYPASS if bypass else RXFIR_DEC1)
    if st < 0:
        return False, f"RX FIR n/a ({strerror(st)})"
    return bypass, "RX FIR bypassed" if bypass else "RX FIR DEC1"


def restore_rx_fir(dev):
    lib.bladerf_set_rfic_rx_fir(dev, RXFIR_DEC1)     # libbladeRF's default


# ---------------------------------------------------------------------------
# Clock spurs and LO leakage
# ---------------------------------------------------------------------------
REF_HZ = 38.4e6                # the board's reference clock: its harmonics show as spurs
ALIGN_MIN_N = 64               # smallest FFT size: an aligned grid suits every size above
LO_HIDE_BINS = 3               # bins each side of the LO replaced (Blackman-Harris main lobe)
SPUR_HIDE_BINS = 3             # bins each side of a clock harmonic replaced
SPUR_CAL_S = 5.0               # averaging time of a spur map
SPUR_DIR = os.path.join(os.path.expanduser("~"), ".cache", "bladerf-scan")


def align_unit(rate):
    """LO frequencies on multiples of this put every multiple of REF_HZ on an
    FFT bin centre for every FFT size >= ALIGN_MIN_N (sample clock and LO
    both come from REF_HZ, so the spurs are coherent with the bins); None
    if the rate does not allow it."""
    u = rate / ALIGN_MIN_N
    h = REF_HZ / u
    return u if abs(h - round(h)) < 1e-9 else None


def align_freq(freq, rate):
    """freq moved to the nearest multiple of align_unit(rate) (unchanged if
    the rate has none)."""
    u = align_unit(rate)
    return freq if u is None else round(freq / u) * u


def _fill(a, lo, hi):
    """Replace columns lo+1 .. hi-1 of every row by a straight line between
    columns lo and hi (or by the one neighbour inside the array)."""
    k = a.shape[1]
    if lo < 0 and hi >= k:
        return
    if lo < 0:
        a[:, :hi] = a[:, hi:hi + 1]
    elif hi >= k:
        a[:, lo + 1:] = a[:, lo:lo + 1]
    else:
        w = np.linspace(0, 1, hi - lo + 1)[1:-1]
        a[:, lo + 1:hi] = a[:, lo:lo + 1] * (1 - w) + a[:, hi:hi + 1] * w


def hide_lo(a, j0, half=LO_HIDE_BINS):
    """a: (rows, k) dB; fill the bins around column j0 (each row's LO / DC
    residue) from their neighbours."""
    a = a.copy()
    _fill(a, j0 - half - 1, j0 + half + 1)
    return a


def hide_clock_spurs(a, freqs, off, window=True, half=SPUR_HIDE_BINS):
    """a: (rows, k) dB, row e centred on freqs[e], column j at freqs[e] +
    off[j]; fill the bins around every multiple of REF_HZ linearly from
    their neighbours. A spur exactly on a bin centre (aligned LO) without a
    window is one bin wide: only that bin is filled."""
    a = a.copy()
    step = off[1] - off[0]
    for e, fe in enumerate(freqs):
        lo_f, hi_f = fe + off[0], fe + off[-1]
        for m in range(int(np.ceil(lo_f / REF_HZ)), int(np.floor(hi_f / REF_HZ)) + 1):
            jx = (m * REF_HZ - fe - off[0]) / step
            j = int(round(jx))
            h = 0 if not window and abs(jx - j) < 1e-3 else half
            _fill(a[e:e + 1], j - h - 1, j + h + 1)
    return a


class SpurMap:
    """Spur power above the noise floor, per row and bin, measured with the RX
    input terminated (50 ohm). Valid for the settings in its key (each
    viewer's spur_key()); stored in SPUR_DIR."""

    def __init__(self, excess, floor):
        self.excess, self.floor = excess, floor

    @staticmethod
    def path(key):
        return os.path.join(SPUR_DIR, "spurmap_" + hashlib.sha1(repr(key).encode()).hexdigest()[:16] + ".npz")

    @classmethod
    def measure(cls, p):
        """p: (rows, k) linear mean power: keep what stands 3 dB or more
        above the local floor (running median over up to 31 bins)."""
        from scipy.ndimage import median_filter
        w = max(3, min(31, p.shape[1] // 2 * 2 - 1))
        floor = median_filter(np.nan_to_num(p), size=(1, w), mode="nearest")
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


# ---------------------------------------------------------------------------
# GUI
# ---------------------------------------------------------------------------
try:
    from PyQt6 import QtCore, QtGui, QtWidgets
except ImportError:                      # pragma: no cover
    from PyQt5 import QtCore, QtGui, QtWidgets
import pyqtgraph as pg

WATERFALL_ROWS = 300
WATERFALL_COLS = 2048      # max-pooled to at most this many columns
WF_SPAN = 60.0             # dB, automatic colour range
DB_FLOOR = -150.0
COLORS = ["#4fc3f7", "#ffb74d", "#e57373", "#81c784", "#ba68c8", "#fff176", "#4db6ac", "#f06292"]
MAX_PEN = "#ffb74d"
PEAK_PEN = (255, 255, 255, 90)
WFC_AUTO, WFC_MANUAL = 0, 1


class TableModel(QtCore.QAbstractTableModel):
    """Read-only table of preformatted strings; optional colour per row
    (first column)."""

    def __init__(self, headers):
        super().__init__()
        self.headers, self.rows, self.colors = headers, [], []

    def set_rows(self, rows, colors=None):
        self.beginResetModel()
        self.rows, self.colors = rows, colors or []
        self.endResetModel()

    def rowCount(self, parent=QtCore.QModelIndex()):
        return len(self.rows)

    def columnCount(self, parent=QtCore.QModelIndex()):
        return len(self.headers)

    def data(self, idx, role=QtCore.Qt.ItemDataRole.DisplayRole):
        if role == QtCore.Qt.ItemDataRole.DisplayRole:
            return self.rows[idx.row()][idx.column()]
        if role == QtCore.Qt.ItemDataRole.ForegroundRole and idx.column() == 0 and self.colors:
            return QtGui.QBrush(QtGui.QColor(self.colors[idx.row()]))
        if role == QtCore.Qt.ItemDataRole.TextAlignmentRole:
            return int(QtCore.Qt.AlignmentFlag.AlignRight | QtCore.Qt.AlignmentFlag.AlignVCenter)
        return None

    def headerData(self, sec, orient, role=QtCore.Qt.ItemDataRole.DisplayRole):
        if role == QtCore.Qt.ItemDataRole.DisplayRole and orient == QtCore.Qt.Orientation.Horizontal:
            return self.headers[sec]
        return None


def table_view(model):
    v = QtWidgets.QTableView()
    v.setModel(model)
    v.verticalHeader().setVisible(False)
    v.verticalHeader().setDefaultSectionSize(18)
    v.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.ResizeMode.Stretch)
    v.setSelectionMode(QtWidgets.QAbstractItemView.SelectionMode.NoSelection)
    return v


def add_rows(form, rows):
    """rows: (label or None, widget) pairs."""
    for label, w in rows:
        if label is None:
            form.addRow(w)
        else:
            form.addRow(label, w)


class Display:
    """Mixin for the viewers' main windows: presets, the common display
    controls, spur options, the spectrum plot and the waterfall.

    The viewer provides: self.acq (its Acquisition thread or None), start(),
    stop(), toggle(), apply_preset(), spur_key(cfg) (settings a spur map is
    valid for, or None where maps do not apply) and optionally update_info().
    """

    # ---- widgets
    def _preset_widgets(self, presets):
        self.preset = QtWidgets.QComboBox()
        self.preset.addItem("Custom", None)
        for p in presets:
            self.preset.addItem(p[0], p)
        self.preset_info = QtWidgets.QLabel()
        self.preset_info.setWordWrap(True)
        self.preset.currentIndexChanged.connect(lambda _: self.apply_preset())

    def _to_custom(self, *_):
        """A manual change leaves the preset: show "Custom" (no restart)."""
        if self.preset.currentIndex() != 0:
            self.preset.blockSignals(True)
            self.preset.setCurrentIndex(0)
            self.preset.blockSignals(False)
            self.preset_info.setText("")
        if hasattr(self, "update_info"):
            self.update_info()

    def _rx_fir_widget(self, args):
        self.rx_fir = QtWidgets.QCheckBox("Bypass AD9361 RX FIR")
        self.rx_fir.setChecked(getattr(args, "rx_fir", "bypass") == "bypass")
        self.rx_fir.setToolTip("libbladeRF's default RX FIR (DEC1) lifts the band edges by 4-6 dB\n"
                               "(signals and noise). Bypassed, the band is flat within 1.5 dB; the\n"
                               "half-band filters still do the anti-aliasing. Restored at stop.\n"
                               "Below 2.08 MSPS the FIR must decimate (DEC4) and stays on;\n"
                               "in oversample mode (122.88 MSPS) it is left as it is.")
        return self.rx_fir

    def _display_widgets(self, lo_tip="Fill the LO / DC residue in the middle of the band\n"
                                      "from its neighbours."):
        self.avg = QtWidgets.QSlider(QtCore.Qt.Orientation.Horizontal)
        self.avg.setRange(0, 95)
        self.avg.setValue(70)
        self.hold = QtWidgets.QCheckBox("Peak hold")
        self.hold.setChecked(True)
        self.hold.setToolTip("Strongest FFT frame of each bin since the last reset.")
        self.show_max = QtWidgets.QCheckBox("Max per update")
        self.show_max.setToolTip("Strongest FFT frame of each bin since the last screen update.")
        self.hide_lo = QtWidgets.QCheckBox("Hide LO leakage")
        self.hide_lo.setChecked(True)
        self.hide_lo.setToolTip(lo_tip)
        self.hide_spurs = QtWidgets.QCheckBox("Hide clock spurs")
        self.hide_spurs.setToolTip("Fill the bins at multiples of 38.4 MHz (the board's reference\n"
                                   "clock, which leaks into the RX input) from their neighbours.\n"
                                   "Cosmetic: a signal on such a bin is hidden too.")
        self.sub_spurs = QtWidgets.QCheckBox("Subtract spur map")
        self.sub_spurs.setToolTip("Subtract the spur power measured with the input terminated\n"
                                  "(Measure spur map), so a signal on a spur shows as what is\n"
                                  "above it. Needs a map for these settings (frequency, rate,\n"
                                  "FFT size, gain, ...).")
        self.spur_btn = QtWidgets.QPushButton("Measure spur map...")
        self.spur_btn.setToolTip(f"Average {SPUR_CAL_S:.0f} s with the antenna replaced by a 50 ohm "
                                 "load and store\nthe spurs for the current settings.")
        self.spur_btn.clicked.connect(self.measure_spurs)
        self.wf_src = QtWidgets.QComboBox()
        self.wf_src.addItems(["Mean", "Peak"])
        self.wf_src.setToolTip("Mean: average power per update. Peak: strongest frame per update,\n"
                               "shows short bursts.")
        self.wfc_mode = QtWidgets.QComboBox()
        self.wfc_mode.addItems(["Auto", "Manual"])
        self.wfc_mode.setToolTip(f"Auto: from the noise floor up {WF_SPAN:.0f} dB.\n"
                                 "Manual: the limits below.")
        self.wfc_min, self.wfc_max = QtWidgets.QDoubleSpinBox(), QtWidgets.QDoubleSpinBox()
        for w, val in ((self.wfc_min, -100.0), (self.wfc_max, -40.0)):
            w.setRange(-200.0, 50.0)
            w.setDecimals(1)
            w.setSuffix(" dBFS")
            w.setKeyboardTracking(False)
            w.setValue(val)
        self.wfc_fit = QtWidgets.QPushButton("Fit colors")
        self.wfc_fit.setToolTip("Take the automatic limits in use now and hold them (Manual).")
        self.reset_btn = QtWidgets.QPushButton("Reset peak / counters")
        self.reset_btn.clicked.connect(self.reset_display)
        self.wfc_mode.currentIndexChanged.connect(lambda _: self.wfc_changed())
        self.wfc_min.valueChanged.connect(lambda _: self.wfc_edited(self.wfc_min))
        self.wfc_max.valueChanged.connect(lambda _: self.wfc_edited(self.wfc_max))
        self.wfc_fit.clicked.connect(self.wfc_fit_now)
        self.spur_maps = {}
        self.spur_cal = None
        self.spur_note = ""
        self.wf_auto = None
        self.reset_display()

    def _display_rows(self):
        """(label, widget) rows of the common display controls."""
        return [("Smoothing", self.avg), (None, self.hold), (None, self.show_max),
                (None, self.hide_lo), (None, self.hide_spurs), (None, self.sub_spurs),
                ("Waterfall", self.wf_src), ("  Colors", self.wfc_mode),
                ("  Color min", self.wfc_min), ("  Color max", self.wfc_max), (None, self.wfc_fit),
                (None, self.reset_btn), (None, self.spur_btn)]

    def _build_spectrum(self, lay, ylabel="Power", step=False, yrange=(-120, 0)):
        """Spectrum plot (mean, max per update, peak hold, marker) above the
        waterfall, added to the layout `lay`. step: bins drawn as steps (x
        given as bin edges)."""
        self.step_plot = step
        self.spec = pg.PlotWidget()
        self.spec.setLabel("left", ylabel, units="dBFS")
        self.spec.setLabel("bottom", "Frequency", units="Hz")
        self.spec.showGrid(x=True, y=True, alpha=0.3)
        self.spec.setYRange(*yrange)
        kw = dict(stepMode="center") if step else {}
        self.max_curve = self.spec.plot(pen=pg.mkPen(MAX_PEN, width=1), **kw)
        if step:
            self.curve = self.spec.plot(pen=pg.mkPen(COLORS[0], width=1), fillLevel=-200,
                                        brush=(79, 195, 247, 40), **kw)
        else:
            self.curve = self.spec.plot(pen=pg.mkPen(COLORS[0], width=1))
        self.peak_curve = self.spec.plot(pen=pg.mkPen(PEAK_PEN, width=1), **kw)
        if not step:
            for cv in (self.curve, self.max_curve, self.peak_curve):
                cv.setDownsampling(auto=True, method="peak")
                cv.setClipToView(True)
        self.marker = pg.TextItem(anchor=(0.5, 1.2), color="w")
        self.spec.addItem(self.marker)
        lay.addWidget(self.spec, 2)

        self.wfplot = pg.PlotWidget()
        self.wfplot.setLabel("bottom", "Frequency", units="Hz")
        self.wfplot.setLabel("left", "Time (newest at top)")
        self.wfimg = pg.ImageItem(axisOrder="row-major")
        self.wfimg.setColorMap(pg.colormap.get("inferno"))
        self.wfplot.addItem(self.wfimg)
        self.wfplot.setXLink(self.spec)
        lay.addWidget(self.wfplot, 2)
        self.span_key = None

    # ---- state
    def reset_display(self):
        self.ema = self.peak = self.wf = self.wf_lo = None
        self.wf_idx = 0

    def set_span(self, key, x0, x1):
        """New frequency span (retune, size, range): start over."""
        if key == self.span_key:
            return
        self.span_key = key
        self.reset_display()
        self.spec.setXRange(x0, x1, padding=0)
        self.wfplot.setYRange(0, WATERFALL_ROWS, padding=0)

    def live_running(self):
        return self.acq is not None and self.acq.is_alive()

    def restart_if_running(self, *_):
        if self.live_running():
            self.stop()
            self.start()

    def toggle(self):
        if self.live_running():
            self.stop()
        else:
            self.start()

    def notes(self, st):
        """Common status bar tail: FPGA image, RX FIR, spur map."""
        parts = [st.get("fpga_note"), st.get("rxfir"), self.spur_note]
        return "".join(f" | {p}" for p in parts if p)

    # ---- waterfall colours
    def wfc_changed(self):
        manual = self.wfc_mode.currentIndex() == WFC_MANUAL
        for w in (self.wfc_min, self.wfc_max):
            w.setEnabled(manual)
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
        if self.wf_auto:
            self.wfc_set(*self.wf_auto)
            self.wfc_mode.setCurrentIndex(WFC_MANUAL)
            self.wfc_paint()

    def wf_levels(self):
        """Colour limits (dBFS); viewers may override the automatic ones."""
        if self.wfc_mode.currentIndex() == WFC_MANUAL:
            return self.wfc_min.value(), self.wfc_max.value()
        return self.wf_auto_levels()

    def wf_auto_levels(self):
        lo = self.wf_lo if self.wf_lo is not None else -100.0
        self.wf_auto = (lo, lo + WF_SPAN)
        return self.wf_auto

    def wfc_paint(self):
        if self.wf is not None:
            self.wfimg.setLevels(self.wf_levels())

    # ---- drawing
    def draw_spectrum(self, x, mean, peak, skip=(), edges=None):
        """x: bin centres (Hz); mean, peak: dB per bin (NaN = no data), peak
        = strongest frame per update; skip: bins the marker ignores (LO);
        edges: bin edges for a stepped plot."""
        a = self.avg.value() / 100.0
        if self.ema is None or self.ema.shape != mean.shape:
            self.ema = mean.copy()
        else:
            self.ema = np.where(np.isnan(mean), self.ema, a * self.ema + (1 - a) * mean)
        if self.hold.isChecked():
            self.peak = peak.copy() if self.peak is None or self.peak.shape != peak.shape \
                else np.fmax(self.peak, peak)
        if self.step_plot:
            xs = edges
            put = lambda cv, y: cv.setData(xs, np.nan_to_num(y, nan=DB_FLOOR))  # noqa: E731
        else:
            xs = x
            put = lambda cv, y: cv.setData(xs, y, connect="finite")  # noqa: E731
        put(self.curve, self.ema)
        put(self.max_curve, peak) if self.show_max.isChecked() else self.max_curve.setData([], [])
        put(self.peak_curve, self.peak) if self.hold.isChecked() else self.peak_curve.setData([], [])
        e = np.nan_to_num(self.ema, nan=-300.0)
        if len(skip):
            e[np.asarray(skip)] = -300.0
        k = int(np.argmax(e))
        self.marker.setText(f"{x[k] / 1e6:.4f} MHz  {e[k]:.1f} dBFS")
        frac = k / max(len(x) - 1, 1)               # keep the label inside the plot
        self.marker.setAnchor((0.0 if frac < 0.1 else 1.0 if frac > 0.9 else 0.5, 1.2))
        self.marker.setPos(x[k], e[k])
        row = mean if self.wf_src.currentIndex() == 0 else peak
        lo_x, hi_x = (edges[0], edges[-1]) if edges is not None else (x[0], x[-1])
        self.push_waterfall(row, lo_x, hi_x)

    def push_waterfall(self, row, x0, x1):
        """One waterfall row (dB per bin over x0..x1), newest at the top."""
        ok = np.isfinite(row) & (row > DB_FLOOR)
        row = np.where(np.isfinite(row), row, float(np.min(row[ok])) if ok.any() else -150.0)
        cols = min(WATERFALL_COLS, len(row))
        if cols < len(row):
            row = np.maximum.reduceat(row, np.linspace(0, len(row), cols + 1).astype(int)[:-1])
        row = row.astype(np.float32)
        live = row[row > DB_FLOOR]
        lo5 = float(np.percentile(live if len(live) else row, 5))
        if self.wf is None or self.wf.shape[1] != len(row):
            self.wf = np.full((WATERFALL_ROWS, len(row)), float(np.median(row)), np.float32)
            self.wf_idx, self.wf_lo = 0, lo5
        self.wf_lo = 0.95 * self.wf_lo + 0.05 * lo5
        self.wf[self.wf_idx] = row
        self.wf_idx = (self.wf_idx + 1) % WATERFALL_ROWS
        self.wf_row(row)
        img = np.concatenate((self.wf[self.wf_idx:], self.wf[:self.wf_idx]))
        self.wfimg.setImage(img, levels=self.wf_levels(), autoLevels=False)
        self.wfimg.setRect(QtCore.QRectF(x0, 0, x1 - x0, WATERFALL_ROWS))

    def wf_row(self, row):
        """Hook: called with each new (pooled) waterfall row."""

    # ---- spur map
    def spur_key(self, c):
        return None

    def _spur_map(self, c):
        key = self.spur_key(c)
        if key is None:
            return None
        if key not in self.spur_maps:
            self.spur_maps[key] = SpurMap.load(key)
        return self.spur_maps[key]

    def measure_spurs(self):
        r = QtWidgets.QMessageBox.question(
            self, "Spur map",
            "Replace the antenna with a 50 ohm load (or terminate the RX input), then press OK.\n\n"
            f"The spectrum is averaged for {SPUR_CAL_S:.0f} s at the current settings (frequency, "
            "sample rate, FFT size, gain, ...); a map is needed for each such setting.",
            QtWidgets.QMessageBox.StandardButton.Ok | QtWidgets.QMessageBox.StandardButton.Cancel)
        if r != QtWidgets.QMessageBox.StandardButton.Ok:
            return
        if not self.live_running():
            self.start()
        self.spur_cal = dict(until=None, acc=None, cnt=None)

    def apply_spurs(self, mean, peak, cnt, c):
        """mean, peak: (rows, k) linear power, cnt: frames per row. Spur map
        calibration while measuring, else subtraction when enabled."""
        cal = self.spur_cal
        if cal is not None:
            if self.spur_key(c) is None:
                self.spur_cal = None
                self.spur_note = "no spur map in this mode"
                return mean, peak
            if cal["until"] is None:
                cal["until"] = time.time() + SPUR_CAL_S        # from the first data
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
                    self.spur_note = "spur map failed: not every row had data"
                else:
                    m = SpurMap.measure(cal["acc"] / cal["cnt"])
                    key = self.spur_key(c)
                    m.save(key)
                    self.spur_maps[key] = m
                    self.sub_spurs.setChecked(True)
                    self.reset_display()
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

    def clean(self, mean, peak, freqs, off, window, lo_col, lo_half=LO_HIDE_BINS,
              spur_half=SPUR_HIDE_BINS):
        """dB arrays (rows, k): hide the LO bins (column lo_col) and the clock
        spurs as the checkboxes say."""
        if self.hide_lo.isChecked() and lo_col is not None:
            mean, peak = hide_lo(mean, lo_col, lo_half), hide_lo(peak, lo_col, lo_half)
        if self.hide_spurs.isChecked():
            mean = hide_clock_spurs(mean, freqs, off, window, spur_half)
            peak = hide_clock_spurs(peak, freqs, off, window, spur_half)
        return mean, peak


# ---------------------------------------------------------------------------
# Command line
# ---------------------------------------------------------------------------
def arg_parser(doc, rev, gain):
    """Options every viewer has."""
    ap = argparse.ArgumentParser(description=doc, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--fpga", metavar="RBF",
                    help=f"load this bitstream first; without it the newest {rev}x*.rbf built in "
                         f"hdl/quartus is loaded if the FPGA is not the {rev} revision")
    ap.add_argument("--gain", type=int, default=gain, help=f"RX gain in dB (default {gain})")
    ap.add_argument("--rx-fir", choices=["bypass", "default"], default="bypass",
                    help="AD9361 RX FIR during a run: bypass (flat band edges, default) or "
                         "libbladeRF's default DEC1")
    ap.add_argument("--preset", type=int, metavar="N", help="start with preset N (see --list-presets)")
    ap.add_argument("--list-presets", action="store_true", help="list the presets and exit")
    ap.add_argument("--start", action="store_true", help="start immediately")
    return ap


def run(ap, presets, viewer_cls, check_args=None):
    args = ap.parse_args()
    if args.list_presets:
        for i, p in enumerate(presets):
            print(f"{i:2d}  {p[0]}")
        return
    if args.fpga and not os.path.isfile(args.fpga):
        sys.exit(f"no such file: {args.fpga}")
    if args.preset is not None and not 0 <= args.preset < len(presets):
        sys.exit(f"--preset: 0 to {len(presets) - 1} (see --list-presets)")
    if check_args:
        check_args(args)
    app = QtWidgets.QApplication(sys.argv)
    pg.setConfigOption("background", "#121212")
    pg.setConfigOptions(antialias=False)
    v = viewer_cls(args)
    v.show()
    if args.preset is not None:
        v.preset.setCurrentIndex(args.preset + 1)      # applies and starts it
    elif args.start:
        v.toggle()
    sys.exit(app.exec())
