#include "scan_acq.h"

#include <cmath>
#include <map>

namespace bv {

// rx_hop registers (word numbers; the wishbone byte address is 4 x word)
enum {
    R_ID = 0x000, R_INFO = 0x001, R_CTRL = 0x002, R_LAST = 0x003, R_DWELL = 0x004, R_START_LO = 0x005,
    R_START_HI = 0x006, R_POLLS = 0x007, R_HOPS = 0x008, R_MISSED = 0x009, R_BUSYMAX = 0x00B,
    R_SETTLE = 0x00C, R_WINLEN = 0x00D, R_TABLE = 0x800
};
constexpr int POLLS = 1;
constexpr uint32_t INFO_DELTA = 1u << 18, INFO_PE = 1u << 19;
constexpr uint32_t CTRL_DELTA = 1u << 8, CTRL_PE = 1u << 9;
constexpr double BUSY_US_NORMAL = 22 + 0.75 * POLLS;     // hop sequence, profile reload per hop
constexpr double BUSY_US_PRELOAD = 2.1 + 0.75 * POLLS;   // up to 8 hops: profiles stay in the AD9361
// fastest timing: a profile load costs ~1.24 us per written byte
constexpr double BYTE_US = 1.24, MARGIN_US = 1.5, JUMP_HZ = 500e6, JUMP_EXTRA_US = 10.0;
constexpr size_t RX_WORDS = 1 << 18;
constexpr int POOL = 32;
constexpr double BUDGET_MIN = 16e6;          // automatic USB back-off stops here
const char *NO_FFT = "no FFT frames";
constexpr double NO_FFT_S = 1.5;
constexpr int HDR = 2;

static const uint16_t PROFILE_REGS[17] = {0x231, 0x232, 0x233, 0x234, 0x235, 0x236, 0x237, 0x238, 0x239,
                                          0x23B, 0x23E, 0x23F, 0x240, 0x242, 0x250, 0x251, 0x005};
// (freq, rate) -> (profile bytes, register 0x004)
static std::mutex cache_lock;
static std::map<std::pair<int64_t, int64_t>, std::pair<std::vector<uint8_t>, uint8_t>> PROFILE_CACHE;

void clear_profile_cache() {
    std::lock_guard<std::mutex> g(cache_lock);
    PROFILE_CACHE.clear();
}

double busy_us(int nhops) { return nhops <= 8 ? BUSY_US_PRELOAD : BUSY_US_NORMAL; }

static double load_us(int nbytes, int nhops) {
    if (nhops <= 8) return BUSY_US_PRELOAD;
    return BUSY_US_NORMAL - (16 - nbytes) * BYTE_US;
}

void hop_timing(const std::vector<double> &freqs, double rate, int settle, int window, const std::vector<int> &nbytes,
                std::vector<int> &dwells, std::vector<int> &settles) {
    const int n = (int)freqs.size();
    const double us = rate * 1e-6;
    dwells.resize(n), settles.resize(n);
    for (int e = 0; e < n; e++) {
        int s = settle + (std::fabs(freqs[e] - freqs[(e + n - 1) % n]) > JUMP_HZ ? (int)std::ceil(JUMP_EXTRA_US * us) : 0);
        int d = std::max(s + window + (int)std::ceil(0.5 * us),
                         (int)std::ceil((load_us(nbytes[(e + 1) % n], n) + MARGIN_US) * us));
        settles[e] = s, dwells[e] = d;
    }
}

static void fix_alc(std::vector<std::vector<uint8_t>> &prof) {
    // the PLL may not lock when two consecutive profiles have the same ALC
    // word: make neighbours differ, including the wrap from last to first
    const int n = (int)prof.size();
    for (int i = 1; i <= n; i++) {
        int prev = prof[i - 1][15] >> 1, nxt = prof[(i + 1) % n][15] >> 1;
        auto &p = prof[i % n];
        int w = p[15] >> 1;
        if (w == prev) {
            int up = w < 0x7F ? w + 1 : w - 2;
            if (i == n && up == nxt) up = w > 0 ? w - 1 : w + 2;
            p[15] = uint8_t(up << 1 | (p[15] & 1));
        }
    }
}

static std::vector<uint32_t> skip_masks(const std::vector<std::vector<uint8_t>> &prof) {
    const int n = (int)prof.size();
    std::vector<uint32_t> m(n, 0);
    if (n <= 8) return m;
    for (int e = 0; e < n; e++)
        for (int w = 0; w < 16; w++)
            if (prof[e][w] == prof[(e - 2 + n) % n][w]) m[e] |= 1u << w;
    return m;
}

// ---------------------------------------------------------------------------
// FrameScan
// ---------------------------------------------------------------------------
FrameScan::FrameScan(const std::vector<double> &fr, double rate, double step, int n_, int frames_, bool window)
    : nh((int)fr.size()), n(n_), F(frames_), freqs(fr) {
    log2n = 0;
    while ((1 << log2n) < n) log2n++;
    for (int j = 0; j < n; j++) {
        double o = (j - n / 2) * rate / n;
        if (o >= -step / 2 && o < step / 2) {
            if (j < HDR) throw BladeError("hop step reaches the header bins: it must be below the sample rate");
            sel.push_back(j);
            off.push_back(o);
        }
    }
    k = (int)sel.size();
    double cg = window ? BH_GAIN : 1.0;
    ref = std::pow(2048.0 * n * cg, 2);
    clear();
}

void FrameScan::clear() {
    acc.assign((size_t)nh * k, 0.0);
    mx.assign((size_t)nh * k, 0.0);
    cnt.assign(nh, 0);
}

bool FrameScan::any() const {
    for (auto c : cnt)
        if (c) return true;
    return false;
}

void FrameScan::set_run(int t) {
    tag = t & 0xF;
    have_abs = false;
    abs_min = 0, abs_max = -1;
    frames = 0, gaps = 0;
    clear();
}

bool FrameScan::header(const int32_t *i, const int32_t *q, bool &magic, int &seq, int &l2n, int &tg, int &exp) const {
    magic = (i[0] & 0xFFFF) == 0xF00F;
    seq = q[0] & 0xFFFF;
    int h1 = i[1] & 0xFFFF;
    l2n = (h1 >> 8) & 0xF, tg = h1 >> 12, exp = h1 & 0x1F;
    return magic && ((~(seq ^ h1)) & 0xFFFF) == (q[1] & 0xFFFF);
}

void FrameScan::frame(const int32_t *i, const int32_t *q, int seq, int tg, int exp) {
    if (tag < 0 || tg != tag) {
        stale++;
        return;
    }
    // absolute frame number in the run: steps taken signed (+-32768): a whole
    // USB buffer was seen to arrive a few buffers late, its frames still
    // belong to their own hops
    int64_t a;
    if (!have_abs) {
        a = seq;
        abs_min = a;
        have_abs = true;
    } else {
        a = abs_last + (((seq - seq_last + 32768) & 0xFFFF) - 32768);
    }
    if (a <= abs_max) late++;
    abs_last = a, seq_last = seq;
    abs_min = std::min(abs_min, a), abs_max = std::max(abs_max, a);
    frames++;
    gaps = (uint64_t)std::max<int64_t>(0, abs_max - abs_min + 1 - (int64_t)frames);
    int64_t hop = a >= 0 ? a / F : -((-a + F - 1) / F);
    if (hop < nh) return;                    // the first sweep primes the tracking loops
    int e = int(((hop % nh) + nh) % nh);
    const float sc = std::ldexp(1.0f, 2 * (exp - FRAC_BITS));
    double *ac = &acc[(size_t)e * k], *m = &mx[(size_t)e * k];
    for (int c = 0; c < k; c++) {
        int j = sel[c];
        float p = (float(i[j]) * i[j] + float(q[j]) * q[j]) * sc;
        ac[c] += p;
        if (p > m[c]) m[c] = p;
    }
    cnt[e]++;
    used++;
}

void FrameScan::feed(const int16_t *iq, size_t words) {
    size_t base = ci.size();
    ci.resize(base + words), cq.resize(base + words);
    for (size_t w = 0; w < words; w++) ci[base + w] = iq[2 * w], cq[base + w] = iq[2 * w + 1];
    const int32_t *i = ci.data(), *q = cq.data();
    const size_t L = ci.size();
    size_t pos = 0, carry = 0;
    bool magic;
    int seq, l2n, tg, exp;
    for (;;) {
        if (!locked) {
            bool found = false, partial = false;
            for (size_t kk = pos; kk < L; kk++) {
                if ((i[kk] & 0xFFFF) != 0xF00F) continue;
                if (kk + HDR > L) {
                    carry = kk;
                    partial = true;
                    break;
                }
                bool ok = header(i + kk, q + kk, magic, seq, l2n, tg, exp);
                if (ok && l2n == log2n) {
                    pos = kk;
                    found = true;
                    break;
                }
                if (!ok) bad++;
            }
            if (!found) {
                if (!partial) carry = std::max(pos, L - (HDR - 1));
                break;
            }
            locked = true;
        }
        if (L - pos < size_t(n)) {
            carry = pos;
            break;
        }
        bool ok = header(i + pos, q + pos, magic, seq, l2n, tg, exp);
        if (!(ok && l2n == log2n)) {
            // lost alignment: a frame cut short when a run stopped, or garbage
            bad++;
            locked = false;
            pos += 1;
            continue;
        }
        frame(i + pos, q + pos, seq, tg, exp);
        pos += n;
    }
    ci.erase(ci.begin(), ci.begin() + std::min(carry, L));
    cq.erase(cq.begin(), cq.begin() + std::min(carry, L));
}

// ---------------------------------------------------------------------------
// ScanAcq
// ---------------------------------------------------------------------------
ScanAcq::ScanAcq(int fd_, std::string fpga_, bool force_, const ScanCfg &c)
    : fd(fd_), fpga(std::move(fpga_)), force(force_), cfg(c) {
    th = std::thread(&ScanAcq::run, this);
}

ScanAcq::~ScanAcq() {
    stop();
    if (th.joinable()) th.join();
}

void ScanAcq::set_gain(int g) {
    std::lock_guard<std::mutex> l(lock);
    Cmd c;
    c.gain = true, c.g = g;
    cmds.push_back(c);
}

void ScanAcq::set_fft(int nfft, bool window, int fr) {
    std::lock_guard<std::mutex> l(lock);
    Cmd c;
    c.fft = true, c.nfft = nfft, c.window = window, c.frames = fr;
    cmds.push_back(c);
}

void ScanAcq::set_phase(const std::string &s) {
    std::lock_guard<std::mutex> l(lock);
    phase = s;
}

void ScanAcq::wr(int word, uint32_t v) {
    check(bladerf_wishbone_master_write(dev, 4 * word, v), fmt("hop reg %#x", word));
}

uint32_t ScanAcq::rd(int word) {
    uint32_t v = 0;
    check(bladerf_wishbone_master_read(dev, 4 * word, &v), fmt("hop reg %#x", word));
    return v;
}

uint8_t ScanAcq::rr(uint16_t a) {
    uint8_t v = 0;
    check(bladerf_get_rfic_register(dev, a, &v), fmt("rfic %#x", a));
    return v;
}

void ScanAcq::rw(uint16_t a, uint8_t v) { check(bladerf_set_rfic_register(dev, a, v), fmt("rfic %#x", a)); }

uint64_t ScanAcq::timestamp() {
    uint64_t t = 0;
    check(bladerf_get_timestamp(dev, BLADERF_RX, &t), "get_timestamp");
    return t;
}

std::vector<uint8_t> ScanAcq::read_profile() {
    // fast lock profile of the current RX tuning, as ad9361_fastlock_store()
    int r[17];
    for (int j = 0; j < 17; j++) r[j] = rr(PROFILE_REGS[j]);
    int I0 = r[0], I1 = r[1], F0 = r[2], F1 = r[3], F2 = r[4], ALC = r[5], VT0 = r[6], VT1 = r[7], AVAR = r[8];
    int CP = r[9], LF1 = r[10], LF2 = r[11], LF3 = r[12], BIAS = r[13], VAR0 = r[14], VAR1 = r[15], DIV = r[16];
    int cp = CP & 0x3F, r3 = LF3 & 0xF, c3 = LF2 & 0xF, r1 = LF2 >> 4;
    int v[16] = {I0, I1, F0, F1, F2,
                 (BIAS & 7) << 4 | (AVAR & 0xF),
                 ((BIAS >> 3) & 3) << 3 | cp,
                 cp, r3 << 4 | r3, c3 << 4 | c3,
                 (LF1 & 0xF) << 4 | LF1 >> 4,
                 r1 << 4 | r1,
                 ((VAR0 >> 4) & 7) << 4 | (DIV & 0xF),
                 ((VT1 >> 3) & 0xF) << 4 | (VAR1 & 0xF),
                 VT0,
                 (ALC & 0x7F) << 1 | (VT1 & 1)};
    std::vector<uint8_t> p(16);
    for (int j = 0; j < 16; j++) p[j] = uint8_t(v[j]);
    return p;
}

void ScanAcq::fastlock(bool on) {
    if (on) {       // as ad9361_fastlock_prepare(): no VCO calibration
        saved[0] = rr(0x004), saved[1] = rr(0x015), saved[2] = rr(0x230);
        saved_ok = true;
        rw(0x25B, 0);
        rw(0x25F, 0);
        rw(0x015, saved[1] | 0x02);
        rw(0x230, saved[2] | 0x01);
    } else if (saved_ok) {
        rw(0x25A, 0);
        uint8_t a = rr(0x236), t = rr(0x238);
        rw(0x236, a | 0x80);
        rw(0x238, t | 0x01);
        rw(0x236, a & 0x7F);
        rw(0x238, t & 0xFE);
        rw(0x230, saved[2]);
        rw(0x015, saved[1]);
        rw(0x004, saved[0]);
        saved_ok = false;
    }
}

void ScanAcq::hopper_stop() {
    wr(R_CTRL, 0);
    for (int k = 0; k < 100; k++) {
        if (!(rd(R_CTRL) & 2)) return;      // SPI released
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

int ScanAcq::hopper_start() {
    // run from a timestamp 0.1 s ahead; the FFT restarts with the run
    uint64_t start = timestamp() + uint64_t(cfg.rate) / 10;
    wr(R_START_LO, uint32_t(start & 0xFFFFFFFF));
    wr(R_START_HI, uint32_t(start >> 32));
    wr(R_CTRL, ctrl);
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    uint32_t c = rd(R_CTRL);
    start_wall = now_s();
    std::lock_guard<std::mutex> l(lock);
    preload = c & 8;
    tag = (c >> 4) & 0xF;
    return tag;
}

void ScanAcq::gpio_fft(bladerf *d, bool on) {
    uint32_t v = gpio_read(d) & ~(GPIO_RX_MUX_MASK | GPIO_FFT_MASK | GPIO_FFT_WB);
    if (on) {
        int log2n = 0;
        while ((1 << log2n) < cfg.nfft) log2n++;
        v |= RX_MUX_CUSTOM << GPIO_RX_MUX_SHIFT;
        v |= uint32_t((LOG2N_MAX - log2n) | (int(cfg.window) << 3)) << GPIO_FFT_SHIFT;
    }
    gpio_write(d, v);
}

void ScanAcq::configure(bladerf *d) {
    const uint32_t rate = (uint32_t)cfg.rate;
    set_phase("configuring radio");
    check(bladerf_set_sample_rate(d, BLADERF_CHANNEL_RX(0), rate, nullptr), "set_sample_rate");
    check(bladerf_set_bandwidth(d, BLADERF_CHANNEL_RX(0), (uint32_t)std::min(56e6, 0.9 * rate), nullptr),
          "set_bandwidth");
    std::string note;
    fir_set = set_rx_fir(d, cfg.rx_fir, rate, false, note);
    {
        std::lock_guard<std::mutex> l(lock);
        rxfir = note;
    }
    check(bladerf_set_gain_mode(d, BLADERF_CHANNEL_RX(0), BLADERF_GAIN_MGC), "set_gain_mode");
    check(bladerf_sync_config(d, BLADERF_RX_X1, BLADERF_FORMAT_SC16_Q11, 128, 65536, 32, 3500), "sync_config");
    // enabling RX resets the hopper (FPGA reset), so it comes before the table
    check(bladerf_enable_module(d, BLADERF_CHANNEL_RX(0), true), "enable RX");
    uint64_t t0 = timestamp();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    if (timestamp() == t0)
        throw BladeError(std::string(NO_FFT) + ": the RX timestamp stands still, so the FPGA runs the scan "
                                               "revision, not scanfft");
    gpio_fft(d, true);
    // fast lock profiles of every hop frequency (cached); ends tuned to freqs[0]
    const int n = (int)cfg.freqs.size();
    std::vector<std::vector<uint8_t>> prof;
    std::vector<uint8_t> port;
    for (int i = 0; i < n; i++) {
        auto key = std::make_pair((int64_t)cfg.freqs[i], (int64_t)cfg.rate);
        bool have;
        {
            std::lock_guard<std::mutex> g(cache_lock);
            have = PROFILE_CACHE.count(key);
        }
        if (!have) {
            set_phase(fmt("calibrating %d/%d (%.0f MHz)", i + 1, n, cfg.freqs[i] / 1e6));
            check(bladerf_set_frequency(d, BLADERF_CHANNEL_RX(0), (uint64_t)cfg.freqs[i]), "set_frequency");
            auto p = read_profile();
            uint8_t r4 = rr(0x004);
            std::lock_guard<std::mutex> g(cache_lock);
            PROFILE_CACHE[key] = {p, r4};
            if (stop_flag) throw BladeError("stopped");
        }
        std::lock_guard<std::mutex> g(cache_lock);
        prof.push_back(PROFILE_CACHE[key].first);
        port.push_back(PROFILE_CACHE[key].second);
    }
    check(bladerf_set_frequency(d, BLADERF_CHANNEL_RX(0), (uint64_t)cfg.freqs[0]), "set_frequency");
    check(bladerf_set_gain(d, BLADERF_CHANNEL_RX(0), cfg.gain), "set_gain");
    fix_alc(prof);
    set_phase("loading hop table");
    uint32_t info = rd(R_INFO);
    bool delta = (info & INFO_DELTA) && n > 8;
    std::vector<uint32_t> masks = delta ? skip_masks(prof) : std::vector<uint32_t>(n, 0);
    ctrl = 1 | (delta ? CTRL_DELTA : 0);
    nbytes.resize(n);
    for (int i = 0; i < n; i++) nbytes[i] = 16 - __builtin_popcount(masks[i]);
    pe_ok = info & INFO_PE;
    // hop table: profile words 0..3, port/SPDT word 4, skip mask word 5
    for (int i = 0; i < n; i++) {
        for (int w = 0; w < 4; w++)
            wr(R_TABLE + 8 * i + w, prof[i][4 * w] | prof[i][4 * w + 1] << 8 | prof[i][4 * w + 2] << 16 |
                                        uint32_t(prof[i][4 * w + 3]) << 24);
        // RX1 only; low band (< 3 GHz) = 2, high band = 1, RX2 switch off
        wr(R_TABLE + 8 * i + 4, port[i] | (cfg.freqs[i] < 3e9 ? 2 : 1) << 8);
        if (delta) wr(R_TABLE + 8 * i + 5, masks[i]);
    }
    wr(R_LAST, n - 1);
    wr(R_POLLS, POLLS);
    wr(R_SETTLE, cfg.settle);
    wr(R_WINLEN, cfg.frames * cfg.nfft);
    write_timing();
}

void ScanAcq::write_timing() {
    // per-entry dwell / settle (table words 6, 7) for the fastest timing. On
    // the phone the USB link may be USB 2: every dwell is at least as long
    // as sending its FFT frames takes within the USB budget.
    const int n = (int)cfg.freqs.size();
    const int dmin = (int)std::ceil(cfg.frames * cfg.nfft * 4.0 / budget * cfg.rate);
    bool usb_limited = false;
    int sweep = 0;
    std::string t;
    if (cfg.autotime && pe_ok) {
        std::vector<int> dwells, settles;
        hop_timing(cfg.freqs, cfg.rate, cfg.settle, cfg.frames * cfg.nfft, nbytes, dwells, settles);
        for (int i = 0; i < n; i++) {
            if (dwells[i] < dmin) dwells[i] = dmin, usb_limited = true;
            wr(R_TABLE + 8 * i + 6, dwells[i]);
            wr(R_TABLE + 8 * i + 7, settles[i]);
            sweep += dwells[i];
        }
        wr(R_DWELL, std::max(cfg.dwell, dmin));
        ctrl |= CTRL_PE;
        int lo = *std::min_element(dwells.begin(), dwells.end()), hi = *std::max_element(dwells.begin(), dwells.end());
        t = fmt("dwell per hop %.1f-%.1f us", lo / cfg.rate * 1e6, hi / cfg.rate * 1e6);
    } else {
        int dw = cfg.dwell;
        if (dw < dmin) dw = dmin, usb_limited = true;
        wr(R_DWELL, dw);
        ctrl &= ~CTRL_PE;
        sweep = n * dw;
        t = fmt("dwell %.1f us", dw / cfg.rate * 1e6) +
            (cfg.autotime ? " (bitstream without per-hop timing)" : "");
    }
    if (ctrl & CTRL_DELTA) t += ", delta loads";
    if (usb_limited)
        t += fmt(", lengthened for %s (%.0f MB/s%s)", usb.c_str(), budget / 1e6,
                 budget_cuts ? fmt(", lowered %d x: the phone lost data", budget_cuts).c_str() : "");
    std::lock_guard<std::mutex> l(lock);
    timing = t;
    sweep_us = sweep / cfg.rate * 1e6;
}

void ScanAcq::rx_loop(bladerf *d) {
    boost_thread();
    std::vector<int16_t> dump(2 * RX_WORDS);
    while (!stop_flag) {
        std::vector<int16_t> *buf = nullptr;
        {
            std::lock_guard<std::mutex> g(plock);
            if (!freeq.empty()) buf = freeq.front(), freeq.pop_front();
        }
        int st = bladerf_sync_rx(d, (buf ? buf : &dump)->data(), RX_WORDS, nullptr, 1000);
        if (st == BLADERF_ERR_TIMEOUT) {        // no frames while the hopper is paused
            timeouts++;
            if (buf) {
                std::lock_guard<std::mutex> g(plock);
                freeq.push_back(buf);
            }
            continue;
        }
        if (st < 0) {
            std::lock_guard<std::mutex> g(plock);
            rx_err = "sync_rx: " + bv::strerror(st);
            rx_done = true;
            pcv.notify_all();
            return;
        }
        if (!buf) {
            dropped += RX_WORDS;
            continue;
        }
        std::lock_guard<std::mutex> g(plock);
        full.push_back(buf);
        pcv.notify_all();
    }
    std::lock_guard<std::mutex> g(plock);
    rx_done = true;
    pcv.notify_all();
}

bool ScanAcq::take(std::vector<float> &mean, std::vector<float> &peak, std::vector<double> &cnt,
                   std::vector<double> &freqs, std::vector<double> &off) {
    std::lock_guard<std::mutex> l(lock);
    if (!have_pending) return false;
    mean.resize(p_acc.size()), peak.resize(p_acc.size()), cnt.resize(p_nh);
    for (int e = 0; e < p_nh; e++) {
        cnt[e] = double(p_cnt[e]);
        for (int c = 0; c < p_k; c++) {
            size_t s = (size_t)e * p_k + c;
            mean[s] = p_cnt[e] ? float(p_acc[s] / p_cnt[e] / p_ref) : NAN;
            peak[s] = float(p_mx[s] / p_ref);
        }
    }
    freqs = p_freqs, off = p_off;
    have_pending = false;
    return true;
}

std::string ScanAcq::stats_json() {
    std::lock_guard<std::mutex> l(lock);
    return fmt("{\"running\":%s,\"hops\":%llu,\"missed\":%llu,\"gaps\":%llu,\"bad\":%llu,\"stale\":%llu,"
               "\"late\":%llu,\"frames\":%llu,\"used\":%llu,\"dropped\":%llu,\"busymax\":%.2f,\"words\":%llu,"
               "\"load\":%.4f,\"timeouts\":%llu,\"preload\":%s,\"tag\":%d,\"sweep_us\":%.3f,",
               run_flag ? "true" : "false", (unsigned long long)hops, (unsigned long long)missed,
               (unsigned long long)gaps, (unsigned long long)bad, (unsigned long long)stale,
               (unsigned long long)late, (unsigned long long)frames, (unsigned long long)used,
               (unsigned long long)dropped.load(), busymax, (unsigned long long)words, load,
               (unsigned long long)timeouts.load(), preload ? "true" : "false", tag, sweep_us) +
           "\"phase\":\"" + json_escape(phase) + "\",\"error\":\"" + json_escape(error) + "\",\"fpga_note\":\"" +
           json_escape(fpga_note) + "\",\"timing\":\"" + json_escape(timing) + "\",\"rxfir\":\"" +
           json_escape(rxfir) + "\",\"usb\":\"" + json_escape(usb) + "\"}";
}

void ScanAcq::run() {
    bool prepared = false, running = false;
    boost_thread();
    try {
        std::string note;
        dev = open_device(fd, "scanfft", fpga, force, [this](const std::string &s) { set_phase(s); }, note);
        budget = usb_budget(dev);
        {
            std::lock_guard<std::mutex> l(lock);
            fpga_note = note;
            usb = usb_speed_name(dev);
        }
        configure(dev);
        fastlock(true);
        prepared = true;
        pool.assign(POOL, std::vector<int16_t>(2 * RX_WORDS));
        for (auto &b : pool) freeq.push_back(&b);
        rx = std::thread(&ScanAcq::rx_loop, this, dev);
        running = true;
        auto new_parser = [&](int t) {
            auto p = std::make_unique<FrameScan>(cfg.freqs, cfg.rate, cfg.step, cfg.nfft, cfg.frames, cfg.window);
            p->set_run(t);
            return p;
        };
        auto parser = new_parser(hopper_start());
        {
            std::lock_guard<std::mutex> l(lock);
            run_flag = true;
            phase = "scanning";
        }
        uint64_t b_hops = 0, b_missed = 0, b_gaps = 0, b_stale = 0, b_frames = 0, b_used = 0, b_late = 0;
        double quiet_until = now_s() + 0.5;      // frames cut by a stop / restart
        uint64_t lost_ref = 0;
        double lost_t = 0;
        double last_poll = 0, busy = 0, t_run = now_s();
        while (!stop_flag) {
            for (;;) {
                Cmd c;
                {
                    std::lock_guard<std::mutex> l(lock);
                    if (cmds.empty()) break;
                    c = cmds.front();
                    cmds.pop_front();
                }
                // the hopper owns the AD9361 SPI and the FFT window: pause, change, rerun
                b_hops += rd(R_HOPS);
                b_missed += rd(R_MISSED);
                b_gaps += parser->gaps, b_stale += parser->stale, b_frames += parser->frames;
                b_used += parser->used, b_late += parser->late;
                hopper_stop();
                if (c.gain) {
                    cfg.gain = c.g;
                    check(bladerf_set_gain(dev, BLADERF_CHANNEL_RX(0), cfg.gain), "set_gain");
                }
                if (c.fft) {
                    cfg.nfft = c.nfft, cfg.window = c.window, cfg.frames = c.frames;
                    wr(R_WINLEN, cfg.frames * cfg.nfft);
                    write_timing();          // the window is part of each dwell
                    gpio_fft(dev, true);
                }
                uint64_t bad0 = parser->bad;
                parser = new_parser(hopper_start());
                parser->bad = bad0;
                quiet_until = now_s() + 0.5;
                std::lock_guard<std::mutex> l(lock);
                have_pending = false;
            }
            double now = now_s();
            if (now - last_poll > 0.25) {       // also feeds the hopper's watchdog
                last_poll = now;
                uint32_t c = rd(R_CTRL);
                if (!(c & 1)) throw BladeError("hopper stopped (watchdog or FPGA reset)");
                if (!(c & 4) && now - start_wall > 1.0) throw BladeError("hopper did not start");
                uint32_t h = rd(R_HOPS), ms = rd(R_MISSED), bm = rd(R_BUSYMAX);
                if (b_frames + parser->frames == 0 && h && now - start_wall > NO_FFT_S)
                    throw BladeError(std::string(NO_FFT) + ": the FPGA is not the scanfft revision (the scan "
                                                           "revision looks the same to the host)");
                if (now < quiet_until) parser->bad = 0;
                {
                    std::lock_guard<std::mutex> l(lock);
                    hops = b_hops + h, missed = b_missed + ms, busymax = bm / 80.0;
                    gaps = b_gaps + parser->gaps, bad = parser->bad, stale = b_stale + parser->stale;
                    late = b_late + parser->late, frames = b_frames + parser->frames, used = b_used + parser->used;
                }
                // Data lost on the way (the phone's USB stack or CPU did not
                // keep up): lower the USB budget, which lengthens the dwells,
                // and rerun. Checked over 1 s windows once the run is settled.
                const uint64_t lost = dropped.load() + b_gaps + parser->gaps + parser->bad;
                if (now < quiet_until + 0.5) {
                    lost_ref = lost, lost_t = now;
                } else if (now - lost_t >= 1.0) {
                    if (lost > lost_ref && budget > BUDGET_MIN) {
                        budget = std::max(BUDGET_MIN, budget * 0.7);
                        budget_cuts++;
                        b_hops += rd(R_HOPS);
                        b_missed += rd(R_MISSED);
                        b_gaps += parser->gaps, b_stale += parser->stale, b_frames += parser->frames;
                        b_used += parser->used, b_late += parser->late;
                        hopper_stop();
                        write_timing();
                        parser = new_parser(hopper_start());
                        quiet_until = now_s() + 0.5;
                        lost_ref = dropped.load() + b_gaps, lost_t = now_s();
                        std::lock_guard<std::mutex> l(lock);
                        have_pending = false;
                    } else {
                        lost_ref = lost, lost_t = now;
                    }
                }
            }
            std::vector<int16_t> *buf = nullptr;
            {
                std::unique_lock<std::mutex> g(plock);
                pcv.wait_for(g, std::chrono::milliseconds(100), [&] { return !full.empty() || rx_done; });
                if (!full.empty()) buf = full.front(), full.pop_front();
                else if (rx_done) throw BladeError(rx_err.empty() ? "RX stopped" : rx_err);
            }
            if (!buf) continue;
            double t0 = now_s();
            parser->feed(buf->data(), RX_WORDS);
            {
                std::lock_guard<std::mutex> g(plock);
                freeq.push_back(buf);
            }
            if (parser->any()) {
                std::lock_guard<std::mutex> l(lock);
                if (!have_pending || p_nh != parser->nh || p_k != parser->k) {
                    p_acc = parser->acc, p_mx = parser->mx, p_cnt = parser->cnt;
                    p_nh = parser->nh, p_k = parser->k;
                    p_freqs = parser->freqs, p_off = parser->off, p_ref = parser->ref;
                    have_pending = true;
                } else {
                    for (size_t s = 0; s < p_acc.size(); s++) {
                        p_acc[s] += parser->acc[s];
                        p_mx[s] = std::max(p_mx[s], parser->mx[s]);
                    }
                    for (int e = 0; e < p_nh; e++) p_cnt[e] += parser->cnt[e];
                    p_ref = parser->ref;
                }
                parser->clear();
            }
            busy += now_s() - t0;
            std::lock_guard<std::mutex> l(lock);
            words += RX_WORDS;
            if (now_s() - t_run > 1.0) {
                load = busy / (now_s() - t_run);
                busy = 0, t_run = now_s();
            }
        }
    } catch (const std::exception &e) {
        std::lock_guard<std::mutex> l(lock);
        error = e.what();
    }
    stop_flag = true;
    if (rx.joinable()) rx.join();
    if (dev) {
        try {
            if (running) hopper_stop();
            if (prepared) fastlock(false);
            gpio_fft(dev, false);
        } catch (const std::exception &) {
        }
        bladerf_enable_module(dev, BLADERF_CHANNEL_RX(0), false);
        if (fir_set) restore_rx_fir(dev);
        bladerf_close(dev);
        dev = nullptr;
    }
    std::lock_guard<std::mutex> l(lock);
    run_flag = false;
    phase = "stopped";
}

}  // namespace bv
