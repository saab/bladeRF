"""Bit-exact model of the bladeRF 2.0 micro polyphase channelizer.

See ../DESIGN.md. All arithmetic is on Python/numpy integers and matches the
RTL bit for bit: fold (chan_fold), cross-lane butterfly (chan_bfly), two
lockstep R2SDF lanes (fft_r2sdf_stage, LOG2N_MAX = 9) and output scaling /
framing (chan_out).
"""
import math
import numpy as np

T = 8                    # taps per branch
LOG2M_MIN, LOG2M_MAX = 3, 10
COEF_FRAC = 17           # twiddle Q17
Z_W = 14                 # fold output width
MAGIC = 0xC5
SEED = 0x2545F491


# ----------------------------------------------------------------- helpers
def rnd(v, s):
    """Round half up, arithmetic shift (fft_pkg.round_shift)."""
    v = np.asarray(v, dtype=np.int64)
    return v if s == 0 else (v + (1 << (s - 1))) >> s


def sat(v, w):
    """Saturate to w-bit signed; returns (value, any_saturated)."""
    lo, hi = -(1 << (w - 1)), (1 << (w - 1)) - 1
    v = np.asarray(v, dtype=np.int64)
    c = np.clip(v, lo, hi)
    return c, bool(np.any(c != v))


def q17(x):
    """VHDL integer(round(x * 2^17)) (half away from zero), clamped."""
    i = int(math.floor(abs(x) * 2**COEF_FRAC + 0.5)) * (1 if x >= 0 else -1)
    return max(min(i, 2**COEF_FRAC - 1), -(2**COEF_FRAC))


def gen_cos(depth):
    return np.array([q17(math.cos(math.pi * n / depth)) for n in range(depth)], dtype=np.int64)


def gen_msin(depth):
    return np.array([q17(-math.sin(math.pi * n / depth)) for n in range(depth)], dtype=np.int64)


def bitrev(i, bits):
    r = 0
    for b in range(bits):
        r |= ((i >> b) & 1) << (bits - 1 - b)
    return r


def xorshift(n, seed=SEED):
    """Test source: n complex samples, I = s[11:0], Q = s[27:16] (signed)."""
    s = seed
    out = np.empty(n, dtype=np.complex128)
    m32 = 0xFFFFFFFF
    for k in range(n):
        s ^= (s << 13) & m32
        s ^= s >> 17
        s ^= (s << 5) & m32
        i, q = s & 0xFFF, (s >> 16) & 0xFFF
        out[k] = complex(i - 4096 * (i >> 11), q - 4096 * (q >> 11))
    return out


# --------------------------------------------------------------- datapath
def fold(x, h, log2m):
    """Polyphase fold. Returns (z[frames, M] complex int, sat[frames] bool)."""
    M = 1 << log2m
    D = M // 2
    L = T * M
    xr = np.real(x).astype(np.int64)
    xi = np.imag(x).astype(np.int64)
    h = np.asarray(h, dtype=np.int64)
    assert len(h) == L
    nfr = (len(x) - L) // D + 1
    z = np.zeros((max(nfr, 0), M), dtype=np.complex128)
    zs = np.zeros(max(nfr, 0), dtype=bool)
    for m in range(nfr):
        seg = slice(m * D, m * D + L)
        ar = (h * xr[seg]).reshape(T, M).sum(0)
        ai = (h * xi[seg]).reshape(T, M).sum(0)
        zr, s1 = sat(rnd(ar, 13), Z_W)
        zi, s2 = sat(rnd(ai, 13), Z_W)
        z[m] = zr + 1j * zi
        zs[m] = s1 or s2
    return z, zs


def _cmul_q17(re, im, c, s):
    """(re + j im) * (c + j s), Q17 coefficient, round_shift 17."""
    return rnd(re * c - im * s, COEF_FRAC), rnd(re * s + im * c, COEF_FRAC)


_TW = {}


def _tw(depth):
    if depth not in _TW:
        _TW[depth] = (gen_cos(depth), gen_msin(depth))
    return _TW[depth]


def bfly(z, m_idx, log2m):
    """Cross-lane DIF butterfly with frame-parity sign. Returns lanes a, b."""
    M = 1 << log2m
    D = M // 2
    zr = np.real(z).astype(np.int64)
    zi = np.imag(z).astype(np.int64)
    ar, ai = zr[:D] + zr[D:], zi[:D] + zi[D:]
    if m_idx & 1:
        dr, di = zr[D:] - zr[:D], zi[D:] - zi[:D]
    else:
        dr, di = zr[:D] - zr[D:], zi[:D] - zi[D:]
    c, s = _tw(512)
    idx = np.arange(D) << (LOG2M_MAX - log2m)
    br, bi = _cmul_q17(dr, di, c[idx], s[idx])
    br[0], bi[0] = dr[0], di[0]          # W^0 = 1 exactly
    return (ar, ai), (br, bi)


def sdf_lane(re, im):
    """R2SDF DIF FFT of one lane (natural-order input).
    Returns the output in the hardware (bit-reversed) order."""
    re = np.array(re, dtype=np.int64)
    im = np.array(im, dtype=np.int64)
    N = len(re)
    h = N // 2
    while h >= 1:
        r = re.reshape(-1, 2, h)
        i = im.reshape(-1, 2, h)
        sr, si = r[:, 0] + r[:, 1], i[:, 0] + i[:, 1]
        dr, di = r[:, 0] - r[:, 1], i[:, 0] - i[:, 1]
        if h == 2:      # W_4^1 = -j: (re + j im)(-j) = im - j re
            dr[:, 1], di[:, 1] = di[:, 1].copy(), -dr[:, 1]
        elif h > 2:
            c, s = _tw(h)
            tr, ti = _cmul_q17(dr, di, c[None, :], s[None, :])
            tr[:, 0], ti[:, 0] = dr[:, 0], di[:, 0]
            dr, di = tr, ti
        re = np.stack([sr, dr], 1).reshape(-1)
        im = np.stack([si, di], 1).reshape(-1)
        h //= 2
    return re, im


def channelize(x, h, log2m):
    """Full-precision channel outputs Y[frame, k] (25-bit ints, natural k)
    and per-frame fold saturation flags."""
    M = 1 << log2m
    D = M // 2
    z, zs = fold(x, h, log2m)
    Y = np.zeros(z.shape, dtype=np.complex128)
    br = np.array([bitrev(i, log2m - 1) for i in range(D)], dtype=np.int64)
    for m in range(len(z)):
        (ar, ai), (bR, bI) = bfly(z[m], m, log2m)
        lr, li = sdf_lane(ar, ai)
        mr, mi = sdf_lane(bR, bI)
        for v in (lr, li, mr, mi):
            assert np.all(np.abs(v) < (1 << 24)), "lane overflow"
        Y[m, 2 * br] = lr + 1j * li
        Y[m, 2 * br + 1] = mr + 1j * mi
    return Y, zs


# ----------------------------------------------------------------- output
def scale(Y, shift, eight):
    """Output scaling. Returns (16-bit word values, saturated flag)."""
    w = 8 if eight else 16
    yr, s1 = sat(rnd(np.real(Y).astype(np.int64), shift), w)
    yi, s2 = sat(rnd(np.imag(Y).astype(np.int64), shift), w)
    if eight:
        yr, yi = yr << 4, yi << 4
    return yr + 1j * yi, (s1 or s2)


def header(m_idx, log2m, drop, satf, eight):
    if eight:
        hi = (MAGIC - 256) << 4                         # 0xC5 sign-extended, bits 11..4
        b = m_idx & 0xFF
        return complex(hi, (b - 256 * (b >> 7)) << 4)
    i = (MAGIC << 8) | (drop << 7) | (satf << 6) | (log2m - 3)
    i -= 65536 if i & 0x8000 else 0
    q = m_idx & 0xFFFF
    q -= 65536 if q & 0x8000 else 0
    return complex(i, q)


def frame_samples(Ym, m_idx, log2m, shift, eight, sel, zsat, drop=0, pair=False):
    """Samples (16-bit words) the FPGA emits for frame m_idx."""
    M = 1 << log2m
    v, osat = scale(Ym, shift, eight)
    hdr = header(m_idx, log2m, drop, int(osat or zsat), eight)
    if sel is None:
        order = np.r_[np.arange(M // 2, M), np.arange(0, M // 2)]
        s = v[order].copy()
        s[0] = hdr
    else:
        s = np.r_[hdr, v[np.asarray(sel, dtype=np.int64)]]
        if pair and len(s) % 2:
            s = np.r_[s, 0]
    return s


def model_frames(x, h, log2m, shift=0, eight=False, sel=None, pair=False):
    """Dict m -> emitted samples, assuming no drops."""
    Y, zs = channelize(x, h, log2m)
    return {m: frame_samples(Y[m], m, log2m, shift, eight, sel, zs[m], 0, pair)
            for m in range(len(Y))}


# ----------------------------------------------------------- host helpers
def bessel_i0(x):
    s, t = 1.0, 1.0
    for k in range(1, 60):
        t *= (x / (2 * k)) ** 2
        s += t
        if t < 1e-14 * s:
            break
    return s


def design(log2m, edge=0.5, beta=8.0):
    """Prototype: Kaiser windowed sinc, length 8M, -6 dB edge at +-edge
    channel spacings. Q15, normalized so every 8-tap branch has
    sum|h| <= 32768. Same algorithm as the host tool."""
    M = 1 << log2m
    L = T * M
    n = np.arange(L) - (L - 1) / 2.0
    fc = edge / M                                     # cycles/sample
    lp = 2 * fc * np.sinc(2 * fc * n)
    r = 2 * np.arange(L) / (L - 1) - 1
    win = np.array([bessel_i0(beta * math.sqrt(max(0.0, 1 - v * v))) for v in r]) / bessel_i0(beta)
    p = lp * win
    p /= np.abs(p).reshape(T, M).sum(0).max()          # largest branch sum = 1
    hq = np.clip(np.floor(p * 32768 + 0.5), -32768, 32767).astype(np.int64)
    while np.abs(hq).reshape(T, M).sum(0).max() > 32768:
        p *= 0.9999
        hq = np.clip(np.floor(p * 32768 + 0.5), -32768, 32767).astype(np.int64)
    return hq


def unity_shift(h):
    """Shift for ~unity channel gain (input LSB -> output LSB)."""
    g = 4.0 * float(np.sum(h)) / 32768.0
    return max(0, min(15, int(round(math.log2(g)))))


def tap_words(h, log2m):
    """(byte address, value) wishbone writes for the coefficient RAMs."""
    M = 1 << log2m
    D = M // 2
    h = np.asarray(h, dtype=np.int64) & 0xFFFF
    out = []
    for j in range(2 * T):
        for r in range(0, D, 2):
            lo = int(h[r + j * D])
            hi = int(h[r + 1 + j * D]) if r + 1 < D else 0
            out.append((0x8000 + 4 * (256 * j + r // 2), (hi << 16) | lo))
    return out


# --------------------------------------------------------------- self-test
def _ideal(x, h, log2m, nfr):
    M = 1 << log2m
    D = M // 2
    L = T * M
    out = np.zeros((nfr, M), dtype=np.complex128)
    for m in range(nfr):
        n = m * D + np.arange(L)
        for k in range(M):
            out[m, k] = np.sum(h * x[n] * np.exp(-2j * np.pi * k * n / M))
    return out * 4 / 2**15                     # z has 2 fractional bits, h Q15


def selftest():
    rng = np.random.default_rng(1)
    for log2m in (3, 4, 6, 10):
        M = 1 << log2m
        D = M // 2
        h = design(log2m)
        nfr = 6
        x = xorshift((nfr - 1) * D + T * M)
        Y, zs = channelize(x, h, log2m)
        ref = _ideal(x, h.astype(float), log2m, nfr)
        err = Y - ref
        sqnr = 10 * np.log10(np.sum(abs(ref) ** 2) / np.sum(abs(err) ** 2))
        print(f"M={M:5d}: frames={len(Y)} SQNR vs float PFB = {sqnr:.1f} dB, fold sat={zs.any()}")
        assert sqnr > 60, sqnr
    # tone placement: a tone at channel c lands in channel c, continuous phase
    log2m = 6
    M = 64
    D = 32
    h = design(log2m)
    c = 5
    nfr = 40
    n = np.arange((nfr - 1) * D + T * M)
    x = np.round(1500 * np.exp(2j * np.pi * (c + 0.1) * n / M))
    Y, _ = channelize(x, h, log2m)
    p = np.mean(abs(Y) ** 2, 0)
    assert np.argmax(p) == c, np.argmax(p)
    # continuity: channel c output rotates by a constant step 2*pi*0.1*D/M per frame
    ph = np.angle(Y[1:, c] / Y[:-1, c])
    assert np.allclose(ph, 2 * np.pi * 0.1 * D / M, atol=1e-2), ph[:4]
    gain = np.sqrt(p[c]) / 1500 / 2 ** unity_shift(h)
    print(f"tone in channel {c}: adjacent rejection {10*np.log10(p[c]/p[c+2]):.1f} dB, "
          f"unity-shift gain {gain:.3f}, phase step ok")
    print("model self-test passed")


if __name__ == "__main__":
    selftest()
