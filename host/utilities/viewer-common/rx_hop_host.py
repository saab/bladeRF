"""
rx_hop_host.py - host side of rx_hop (hdl/fpga/ip/nuand/synthesis/rx_hop), the
RX LO hopper of the "scan" and "scanfft" revisions: hop grid, AD9361 fast lock
profiles, hop table and hopper control. Shared by bladerf_scan_view.py and
bladerf_scanfft_view.py; same table layout as bladeRF-scan (C).
"""
import ctypes as C
import time

import numpy as np

from bladerf_common import (CH_RX0, DIR_RX, LO_HIDE_BINS, REF_HZ, BladeRFError, align_unit,  # noqa: F401
                            check, lib)

# rx_hop registers (word numbers; the wishbone byte address is 4 x word)
HOP_MAX = 256
R_ID, R_INFO, R_CTRL, R_LAST, R_DWELL, R_START_LO, R_START_HI = 0x000, 0x001, 0x002, 0x003, 0x004, 0x005, 0x006
R_POLLS, R_HOPS, R_MISSED, R_BUSYMAX, R_SETTLE, R_WINLEN, R_TABLE = 0x007, 0x008, 0x009, 0x00B, 0x00C, 0x00D, 0x800
POLLS = 1
# rx_hop features (INFO bits) and their CTRL enables, see rx_hop.vhd
INFO_GATE, INFO_DELTA, INFO_PE = 1 << 17, 1 << 18, 1 << 19
CTRL_DELTA, CTRL_PE = 1 << 8, 1 << 9
BUSY_US_NORMAL = 22 + 0.75 * POLLS     # hop sequence, profile reload per hop
BUSY_US_PRELOAD = 2.1 + 0.75 * POLLS   # up to 8 hops (scanfft): profiles stay in the AD9361
LO_MIN, LO_MAX = 70e6, 6e9             # AD9361 RX LO range (libbladeRF)

# fast lock profile registers, as ad9361_fastlock_store()
PROFILE_REGS = (0x231, 0x232, 0x233, 0x234, 0x235, 0x236, 0x237, 0x238,
                0x239, 0x23B, 0x23E, 0x23F, 0x240, 0x242, 0x250, 0x251, 0x005)
PROFILE_CACHE = {}             # (freq, rate) -> (profile bytes, register 0x004)


def hop_freqs(fa, fb, step):
    n = int(np.ceil((fb - fa) / step - 1e-9))
    return fa + (np.arange(n) + 0.5) * step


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
    """Hopper registers and AD9361 SPI access."""

    def __init__(self, dev):
        self.dev = dev
        self.saved = None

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

    def fastlock(self, on):
        if on:      # as ad9361_fastlock_prepare(): no VCO calibration
            self.saved = (self.rr(0x004), self.rr(0x015), self.rr(0x230))
            self.rw(0x25B, 0)
            self.rw(0x25F, 0)
            self.rw(0x015, self.saved[1] | 0x02)
            self.rw(0x230, self.saved[2] | 0x01)
        elif self.saved:      # as ad9361_fastlock_prepare(false)
            r004, r015, r230 = self.saved
            self.rw(0x25A, 0)
            a, t = self.rr(0x236), self.rr(0x238)
            self.rw(0x236, a | 0x80)
            self.rw(0x238, t | 0x01)
            self.rw(0x236, a & 0x7F)
            self.rw(0x238, t & 0xFE)
            self.rw(0x230, r230)
            self.rw(0x015, r015)
            self.rw(0x004, r004)
            self.saved = None

    def hopper_stop(self):
        self.wr(R_CTRL, 0)
        for _ in range(100):
            if not self.rd(R_CTRL) & 2:       # SPI released
                return
            time.sleep(0.001)

    def hopper_start(self, ctrl, rate):
        """Run from a timestamp 0.1 s ahead -> start timestamp."""
        start = self.timestamp() + int(rate) // 10
        self.wr(R_START_LO, start & 0xFFFFFFFF)
        self.wr(R_START_HI, start >> 32)
        self.wr(R_CTRL, ctrl)
        return start

    def calibrate(self, dev, freqs, rate, phase, stop_evt):
        """Fast lock profiles of every hop frequency (cached) -> (profiles,
        register 0x004 values). Ends tuned to freqs[0]."""
        prof, port = [], []
        for i, f in enumerate(freqs):
            key = (int(f), int(rate))
            if key not in PROFILE_CACHE:
                phase(f"calibrating {i + 1}/{len(freqs)} ({f / 1e6:.0f} MHz)")
                check(lib.bladerf_set_frequency(dev, CH_RX0, int(f)), "set_frequency")
                PROFILE_CACHE[key] = (self.read_profile(), self.rr(0x004))
                if stop_evt.is_set():
                    raise BladeRFError("stopped")
            p, r4 = PROFILE_CACHE[key]
            prof.append(list(p))
            port.append(r4)
        check(lib.bladerf_set_frequency(dev, CH_RX0, int(freqs[0])), "set_frequency")
        return prof, port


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


def lo_skip(nhops, k, j0, half=LO_HIDE_BINS):
    """Flattened bin indices of every hop's LO (j0 +- half), for the marker."""
    j = np.clip(j0 + np.arange(-half, half + 1), 0, k - 1)
    return (np.arange(nhops)[:, None] * k + j[None, :]).ravel()


def spur_key(c):
    """Settings a spur map of the scan viewers is valid for (both viewers
    share their maps)."""
    return (tuple(int(f) for f in c["freqs"]), int(c["rate"]), int(c["nfft"]),
            int(c["gain"]), bool(c.get("window", True)))


# Gain table boundaries / RX band switch, drawn on the wideband spectra
BOUNDARIES = ((1.3e9, "gain table"), (3e9, "RX band"), (4e9, "gain table"))
