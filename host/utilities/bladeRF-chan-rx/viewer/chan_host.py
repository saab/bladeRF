"""Host-side helpers for the bladeRF 2.0 micro "channelizer" FPGA revision.

libbladeRF through ctypes (no Python bindings needed), prototype design,
bandwidth rules and a vectorized frame parser. Same rules and register map as
bladeRF-chan-rx (src/bladerf_chan_rx.c) and DESIGN.md.
"""
import ctypes as C
import ctypes.util
import math
import sys
from dataclasses import dataclass, field

import numpy as np

# ---------------------------------------------------------------------------
# libbladeRF
# ---------------------------------------------------------------------------
FORMAT_SC16_Q11 = 0
FORMAT_SC8_Q7 = 4
RX_X1, RX_X2 = 0, 2
GAIN_MGC = 1
FEATURE_OVERSAMPLE = 1


def RX(ch):
    return (ch << 1) | 0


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
for _n, _a in _sig.items():
    getattr(lib, _n).argtypes = _a
    getattr(lib, _n).restype = C.c_int


class BladeRFError(RuntimeError):
    pass


def check(status, what):
    if status < 0:
        raise BladeRFError(f"{what}: {lib.bladerf_strerror(status).decode()}")
    return status


# ---------------------------------------------------------------------------
# Gateware interface (DESIGN.md §4)
# ---------------------------------------------------------------------------
RX_MUX_CHAN = 5
GPIO_RX_MUX_SHIFT, GPIO_RX_MUX_MASK = 8, 0x7 << 8
GPIO_WB_PRESENT = 1 << 6
REG_ID, REG_INFO, REG_CTRL, REG_STATUS = 0x000, 0x004, 0x008, 0x00C
REG_DROP, REG_SAT, REG_OUT = 0x010, 0x014, 0x018
REG_LIST0, REG_TAPS = 0x020, 0x8000
CHAN_ID = 0x50464231
T = 8
KMAX = 8
MAGIC = 0xC5
KAISER_BETA = 8.0
USB_BUDGET = 300e6        # bytes/s
CORE_CLOCK = 124.8e6


def fits(words, in_per_frame, rate):
    """A frame of `words` FIFO words every `in_per_frame` input samples:
    the output FIFO drains one word per input sample, and the reader writes
    one word per core clock (plus a few clocks per frame)."""
    return words <= in_per_frame and words + 8 <= in_per_frame * CORE_CLOCK / rate


def design(M, edge=0.5, beta=KAISER_BETA):
    """Q15 prototype, identical to bladerf_chan_rx.c and pfb_model.design()."""
    L = T * M
    n = np.arange(L) - (L - 1) / 2.0
    fc = edge / M
    lp = 2 * fc * np.sinc(2 * fc * n)
    r = 2 * np.arange(L) / (L - 1) - 1
    win = np.i0(beta * np.sqrt(np.maximum(0.0, 1 - r * r))) / np.i0(beta)
    p = lp * win
    p /= np.abs(p).reshape(T, M).sum(0).max()
    sc = 1.0
    while True:
        hq = np.clip(np.floor(p * sc * 32768 + 0.5), -32768, 32767).astype(np.int64)
        if np.abs(hq).reshape(T, M).sum(0).max() <= 32768:
            return hq
        sc *= 0.9999


def unity_shift(h):
    return max(0, min(15, int(round(math.log2(4.0 * float(np.sum(h)) / 32768.0)))))


@dataclass
class Plan:
    M: int
    sel: list            # None = all channels
    eight: bool
    over: bool
    rate: float
    decim: int = 0
    pair: bool = False
    spf: int = 0         # samples per frame on the wire
    shift: int = 0
    note: str = ""
    h: np.ndarray = field(default=None, repr=False)

    @property
    def log2m(self):
        return self.M.bit_length() - 1

    @property
    def frame_rate(self):
        return self.rate / (self.M // 2) / (1 << self.decim)

    def ctrl(self, rx2=False, test=False):
        K = len(self.sel) if self.sel else 1
        return (1 | ((self.log2m - 3) << 1) | ((self.sel is not None) << 4) | (self.pair << 5)
                | (rx2 << 6) | (test << 7) | (self.shift << 8) | (self.decim << 12) | ((K - 1) << 16))


def plan(M, sel, rate, eight=False, over=False, decim=None, gain_db=0, edge=0.5, shift=None):
    """Packing / decimation per the bandwidth rules. Raises ValueError if a
    selected-channel configuration cannot be continuous."""
    eight = eight or over
    p = Plan(M=M, sel=sel, eight=eight, over=over, rate=rate)
    D = M // 2
    spf = M if sel is None else len(sel) + 1
    bps = 2 if eight else 4
    d = 0 if decim is None else decim
    while True:
        kept = rate / D / ((1 << d) if sel is None else 1)
        in_per_frame = rate / kept
        fit1 = fits(spf, in_per_frame, rate)
        fit2 = (not over) and rate <= 61.44e6 and fits((spf + 1) // 2, in_per_frame, rate)
        usb = kept * (spf + (spf & 1)) * bps
        if usb <= USB_BUDGET and (fit1 or fit2):
            p.pair = not fit1
            break
        if sel is not None:
            raise ValueError(f"{len(sel)} channels at M={M}, {rate / 1e6:.2f} MSPS do not fit: "
                             f"{spf} samples per {in_per_frame:.0f} input samples, "
                             f"{usb / 1e6:.0f} MB/s (USB budget {USB_BUDGET / 1e6:.0f}); "
                             "use a larger M, fewer channels or SC8")
        if decim is not None:
            p.pair = (not over) and rate <= 61.44e6
            p.note = "decimation too low: the FPGA drops frames"
            break
        d += 1
        if d > 15:
            raise ValueError("no decimation fits")
    p.decim = d if sel is None else 0
    p.spf = spf + (spf & 1) if p.pair else spf
    p.h = design(M, edge)
    if shift is None:
        shift = unity_shift(p.h) - int(gain_db) // 6 + (4 if eight else 0)
    p.shift = max(0, min(15, shift))
    return p


def wb_present(dev):
    g = C.c_uint32()
    check(lib.bladerf_config_gpio_read(dev, C.byref(g)), "config_gpio_read")
    if not g.value & GPIO_WB_PRESENT:
        return False
    v = C.c_uint32()
    check(lib.bladerf_wishbone_master_read(dev, REG_ID, C.byref(v)), "wishbone read")
    return v.value == CHAN_ID


def wb_read(dev, adr):
    v = C.c_uint32()
    check(lib.bladerf_wishbone_master_read(dev, adr, C.byref(v)), "wishbone read")
    return v.value


def wb_write(dev, adr, val):
    check(lib.bladerf_wishbone_master_write(dev, adr, int(val) & 0xFFFFFFFF), "wishbone write")


def load(dev, p, progress=None):
    """Hold the core, write list and taps, clear counters (core stays held)."""
    wb_write(dev, REG_CTRL, 0)
    sel = p.sel or []
    for i in range(KMAX):
        wb_write(dev, REG_LIST0 + 4 * i, sel[i] if i < len(sel) else 0)
    h = p.h & 0xFFFF
    D = p.M // 2
    n = 2 * T * ((D + 1) // 2)
    k = 0
    for j in range(2 * T):
        for r in range(0, D, 2):
            hi = int(h[r + 1 + j * D]) if r + 1 < D else 0
            wb_write(dev, REG_TAPS + 4 * (256 * j + r // 2), (hi << 16) | int(h[r + j * D]))
            k += 1
            if progress and k % 64 == 0:
                progress(k / n)
    for a in (REG_DROP, REG_SAT, REG_OUT):
        wb_write(dev, a, 0)


def set_mux(dev, on):
    g = C.c_uint32()
    check(lib.bladerf_config_gpio_read(dev, C.byref(g)), "config_gpio_read")
    v = g.value & ~GPIO_RX_MUX_MASK
    if on:
        v |= RX_MUX_CHAN << GPIO_RX_MUX_SHIFT
    check(lib.bladerf_config_gpio_write(dev, v), "config_gpio_write")


# ---------------------------------------------------------------------------
# Frame parser
# ---------------------------------------------------------------------------
class FrameParser:
    """Splits the received sample stream into frames, validates every header
    and unwraps the frame counter. feed() returns (m[n], frames[n, spf])
    (complex, header column included)."""

    def __init__(self, p):
        self.p = p
        self.rest = np.zeros(0, np.complex64)
        self.prev = None
        self.frames = self.bad = self.lost = self.dropflags = 0

    def _is_hdr(self, i):
        if self.p.eight:
            return i == (MAGIC - 256) << 4
        return ((i >> 8) & 0xFF == MAGIC) & ((i & 7) == self.p.log2m - 3)

    def feed(self, i, q):
        """i, q: int arrays (SC8 values already << 4)."""
        s = np.concatenate([self.rest, (i + 1j * q).astype(np.complex64)])
        F = self.p.spf
        out_m, out_f = [], []
        pos = 0
        while True:
            if self.prev is None:          # hunt
                cand = np.nonzero(self._is_hdr(s[pos:].real.astype(np.int64)))[0]
                if not len(cand):
                    pos = max(pos, len(s) - F)
                    break
                pos += int(cand[0])
            n = (len(s) - pos) // F
            if n == 0:
                break
            blk = s[pos:pos + n * F].reshape(n, F)
            hi = blk[:, 0].real.astype(np.int64)
            hq = blk[:, 0].imag.astype(np.int64)
            ok = self._is_hdr(hi)
            nok = n if ok.all() else int(np.argmin(ok))
            if nok:
                if self.p.eight:
                    c = (hq[:nok] >> 4) & 0xFF
                    w = 256
                else:
                    c = hq[:nok] & 0xFFFF
                    w = 65536
                base = c[0] if self.prev is None else self.prev + ((c[0] - self.prev) % w)
                m = base + np.concatenate([[0], np.cumsum((np.diff(c)) % w)])
                step = 1 if self.p.sel is not None else 1 << self.p.decim
                gaps = np.diff(np.concatenate([[m[0] - step if self.prev is None else self.prev], m]))
                if np.any(gaps <= 0) or np.any(gaps % step):
                    self.bad += 1
                    self.prev = None
                    pos += F
                    continue
                self.lost += int(np.sum(gaps // step - 1))
                if not self.p.eight:
                    self.dropflags += int(np.sum((hi[:nok] >> 7) & 1))
                self.prev = int(m[-1])
                self.frames += nok
                out_m.append(m)
                out_f.append(blk[:nok])
                pos += nok * F
            if nok < n:                    # broken header: resync
                self.bad += 1
                self.prev = None
                pos += 1
                continue
            break
        self.rest = s[pos:]
        if not out_m:
            return np.zeros(0, np.int64), np.zeros((0, F), np.complex64)
        return np.concatenate(out_m), np.concatenate(out_f)


def natural_freqs(p, freq):
    """Channel centre frequencies in the all-channel frame order
    (k = M/2 .. M-1, 0 .. M/2-1)."""
    M = p.M
    k = np.r_[np.arange(M // 2, M), np.arange(0, M // 2)]
    kk = np.where(k >= M // 2, k - M, k)
    return freq + kk * p.rate / M
