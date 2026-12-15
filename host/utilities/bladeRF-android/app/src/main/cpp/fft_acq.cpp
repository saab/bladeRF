#include "fft_acq.h"

#include <cmath>
#include <cstring>

namespace bv {

constexpr size_t RX_WORDS = 262144;      // complex words per sync_rx call
// FFT band-pass registers (hdl/fpga/ip/nuand/synthesis/fft/fft_bpf_regs.vhd)
constexpr uint32_t BPF_REG_ID = 0x000, BPF_REG_INFO = 0x004, BPF_REG_CTRL = 0x008, BPF_REG_COMMIT = 0x00C;
constexpr uint32_t BPF_REG_COEF0 = 0x400;
constexpr double BPF_KAISER_BETA = 7.0;

static double bessel_i0(double x) {
    double s = 1, t = 1, y = x * x / 4;
    for (int k = 1; k < 200; k++) {
        t *= y / (double(k) * k);
        s += t;
        if (t < 1e-17 * s) break;
    }
    return s;
}

static double sinc(double x) { return x == 0 ? 1.0 : std::sin(M_PI * x) / (M_PI * x); }

// Q15 tap pairs for the gateware band-pass (same as bladeRF-fft-rx and the
// Python viewer): Kaiser-windowed sinc of width bw at f0 (cycles/sample)
static std::vector<uint32_t> bpf_design(double f0, double bw, int half) {
    std::vector<double> lp(half + 1);
    double fc = std::min(bw / 2.0, 0.5), norm = 0;
    for (int m = 0; m <= half; m++) {
        double u = double(m) / (half + 1);
        lp[m] = 2 * fc * sinc(2 * fc * m) * bessel_i0(BPF_KAISER_BETA * std::sqrt(1 - u * u)) /
                bessel_i0(BPF_KAISER_BETA);
        norm += m ? 2 * lp[m] : lp[m];
    }
    auto q = [](double v) {
        double r = std::nearbyint(v * 32768.0);
        return (int64_t)std::min(32767.0, std::max(-32768.0, r));
    };
    std::vector<uint32_t> w(half + 1);
    for (int m = 0; m <= half; m++) {
        double g = lp[m] / norm;
        int64_t gr = q(g * std::cos(2 * M_PI * f0 * m)), gi = m ? q(g * std::sin(2 * M_PI * f0 * m)) : 0;
        w[m] = uint32_t(((gi & 0xFFFF) << 16) | (gr & 0xFFFF));
    }
    return w;
}

static double usb_bytes(double rate, int nch, bool over, int decim) {
    return rate * nch * (over ? 2 : 4) / std::pow(4.0, decim);
}

// ---------------------------------------------------------------------------
// FrameParser
// ---------------------------------------------------------------------------
FrameParser::FrameParser(int n_, bool eight_) : n(n_), hdr(eight_ ? 4 : 2), log2n(0), eight(eight_) {
    while ((1 << log2n) < n) log2n++;
}

bool FrameParser::is_magic(int32_t i, int32_t q) const {
    return eight ? ((i & 0xFF) == 0xF0 && (q & 0xFF) == 0x0F) : ((i & 0xFFFF) == 0xF00F);
}

bool FrameParser::header(const int32_t *i, const int32_t *q, bool &magic, int &seq, int &l2n, int &exp) const {
    if (!eight) {
        magic = (i[0] & 0xFFFF) == 0xF00F;
        seq = q[0] & 0xFFFF;
        int h1 = i[1] & 0xFFFF;
        l2n = (h1 >> 8) & 0xF;
        exp = h1 & 0x1F;
        return magic && ((~(seq ^ h1)) & 0xFFFF) == (q[1] & 0xFFFF) && (h1 >> 12) == 0xA;
    }
    magic = (i[0] & 0xFF) == 0xF0 && (q[0] & 0xFF) == 0x0F;
    int s0 = i[1] & 0xFF, s1 = q[1] & 0xFF, i2 = i[2] & 0xFF, q2 = q[2] & 0xFF;
    seq = s0 | (s1 << 8);
    l2n = i2 >> 4;
    exp = q2 & 0x1F;
    return magic && ((~(s0 ^ i2)) & 0xFF) == (i[3] & 0xFF) && ((~(s1 ^ q2)) & 0xFF) == (q[3] & 0xFF) &&
           (q2 >> 5) == 0x5;
}

int FrameParser::feed(const int32_t *ni, const int32_t *nq, size_t nlen, int step,
                      std::vector<double> &psum, std::vector<double> &pmax, int &exp_last) {
    ci.insert(ci.end(), ni, ni + nlen);
    cq.insert(cq.end(), nq, nq + nlen);
    const int32_t *i = ci.data(), *q = cq.data();
    const size_t L = ci.size();
    size_t pos = 0, carry = 0;
    int nfr = 0;
    bool magic;
    int seq, l2n, exp;
    const int nb = n - hdr;
    for (;;) {
        if (!locked) {
            bool found = false;
            bool partial = false;
            for (size_t k = pos; k < L; k++) {
                if (!is_magic(i[k], q[k])) continue;
                if (k + hdr > L) {
                    carry = k;
                    partial = true;
                    break;
                }
                bool ok = header(i + k, q + k, magic, seq, l2n, exp);
                if (ok && l2n == log2n) {
                    pos = k;
                    found = true;
                    break;
                }
                if (!ok) bad++;
            }
            if (!found) {
                if (!partial) carry = std::max(pos, L >= size_t(hdr - 1) ? L - (hdr - 1) : 0);
                break;
            }
            locked = true;
        }
        if (L - pos < size_t(n)) {
            carry = pos;
            break;
        }
        bool ok = header(i + pos, q + pos, magic, seq, l2n, exp);
        if (!(ok && l2n == log2n)) {
            // lost alignment: a corrupted header, or frames of another size
            if (magic && !ok) bad++;
            locked = false;
            pos += 1;
            continue;
        }
        const float sc = std::ldexp(1.0f, 2 * (exp - FRAC_BITS));
        const int32_t *fi = i + pos + hdr, *fq = q + pos + hdr;
        for (int b = 0; b < nb; b++) {
            float p = (float(fi[b]) * fi[b] + float(fq[b]) * fq[b]) * sc;
            psum[b] += p;
            if (p > pmax[b]) pmax[b] = p;
        }
        if (last_seq >= 0) {
            int miss = (((seq - last_seq) & 0xFFFF) / step) - 1;
            if (miss > 0) gaps += miss;
        }
        last_seq = seq;
        exp_last = exp;
        nfr++;
        pos += n;
    }
    ci.erase(ci.begin(), ci.begin() + std::min(carry, L));
    cq.erase(cq.begin(), cq.begin() + std::min(carry, L));
    return nfr;
}

// ---------------------------------------------------------------------------
// FftAcq
// ---------------------------------------------------------------------------
FftAcq::FftAcq(int fd_, std::string fpga_, const FftCfg &c) : fd(fd_), fpga(std::move(fpga_)), cfg(c) {
    th = std::thread(&FftAcq::run, this);
}

FftAcq::~FftAcq() {
    stop();
    if (th.joinable()) th.join();
}

void FftAcq::stop() { stop_flag = true; }

void FftAcq::set_freq(double f) {
    std::lock_guard<std::mutex> g(lock);
    Live l;
    l.freq = f;
    cmds.push_back(l);
}

void FftAcq::set_gain(int v) {
    std::lock_guard<std::mutex> g(lock);
    Live l;
    l.gain = v;
    cmds.push_back(l);
}

void FftAcq::set_fft(int n, bool window, int decim) {
    std::lock_guard<std::mutex> g(lock);
    Live l;
    l.fft = true, l.n = n, l.window = window, l.decim = decim;
    cmds.push_back(l);
}

void FftAcq::set_bpf(bool on, double off, double bw) {
    std::lock_guard<std::mutex> g(lock);
    Live l;
    l.bpf = true, l.bpf_on = on, l.bpf_off = off, l.bpf_bw = bw;
    cmds.push_back(l);
}

int FftAcq::eff_decim() const {
    int md = 3;
    for (int d = 0; d < 4; d++)
        if (usb_bytes(cfg.rate, cfg.nch, cfg.oversample, d) <= budget) {
            md = d;
            break;
        }
    return std::max(cfg.decim, md);
}

bool FftAcq::take(std::vector<float> &mean, std::vector<float> &peak, std::vector<double> &cnt, int &nch, int &n) {
    std::lock_guard<std::mutex> g(lock);
    bool any = false;
    for (double v : nacc) any |= v > 0;
    if (acc.empty() || !any) return false;
    nch = (int)nacc.size(), n = acc_n;
    double cg = cfg.window ? BH_GAIN : 1.0, ref = std::pow(2048.0 * n * cg, 2);
    mean.resize(acc.size());
    peak.resize(acc.size());
    for (int k = 0; k < nch; k++)
        for (int b = 0; b < n; b++) {
            size_t s = (size_t)k * n + b;
            mean[s] = float(acc[s] / std::max(nacc[k], 1.0) / ref);
            peak[s] = float(mx[s] / ref);
        }
    cnt = nacc;
    acc.clear(), mx.clear(), nacc.clear();
    return true;
}

std::string FftAcq::stats_json() {
    std::lock_guard<std::mutex> g(lock);
    return fmt("{\"frames\":%llu,\"bad\":%llu,\"gaps\":%llu,\"exp\":%d,\"words\":%llu,\"timeouts\":%llu,"
               "\"running\":%s,\"alive\":%s,\"decim\":%d,\"budget\":%.0f,",
               (unsigned long long)frames, (unsigned long long)bad, (unsigned long long)gaps, exp,
               (unsigned long long)words, (unsigned long long)timeouts, run_flag ? "true" : "false",
               alive ? "true" : "false", decim_eff, budget) +
           "\"error\":\"" + json_escape(error) + "\",\"phase\":\"" + json_escape(phase) + "\",\"bpf\":\"" +
           json_escape(bpf_state) + "\",\"fpga_note\":\"" + json_escape(fpga_note) + "\",\"rxfir\":\"" +
           json_escape(rxfir) + "\",\"usb\":\"" + json_escape(usb) + "\"}";
}

void FftAcq::gpio_fft(bladerf *dev) {
    uint32_t v = gpio_read(dev) & ~(GPIO_RX_MUX_MASK | GPIO_FFT_MASK | GPIO_FFT_WB);
    int log2n = 0;
    while ((1 << log2n) < cfg.n) log2n++;
    v |= RX_MUX_CUSTOM << GPIO_RX_MUX_SHIFT;
    v |= uint32_t((LOG2N_MAX - log2n) | (int(cfg.window) << 3) | (decim_eff << 4)) << GPIO_FFT_SHIFT;
    gpio_write(dev, v);
}

void FftAcq::bpf(bladerf *dev) {
    bpf_active = false;
    auto set = [&](const std::string &s) {
        std::lock_guard<std::mutex> g(lock);
        bpf_state = s;
    };
    if (!(gpio_read(dev) & GPIO_WB_PRESENT)) return set("n/a (bitstream)");
    uint32_t id = wb_read(dev, BPF_REG_ID);
    if (id != ID_FFT_BPF) return set(fmt("n/a (id %#x)", id));
    int half = wb_read(dev, BPF_REG_INFO) & 0xFF;
    if (cfg.bpf_on) {
        auto w = bpf_design(cfg.bpf_off / cfg.rate, cfg.bpf_bw / cfg.rate, half);
        for (size_t m = 0; m < w.size(); m++) wb_write(dev, BPF_REG_COEF0 + 4 * m, w[m]);
        wb_write(dev, BPF_REG_COMMIT, 1);
    }
    wb_write(dev, BPF_REG_CTRL, cfg.bpf_on ? 1 : 0);
    bpf_active = cfg.bpf_on;
    bpf_act_off = cfg.bpf_off, bpf_act_bw = cfg.bpf_bw;
    set(cfg.bpf_on ? fmt("%+.3f MHz, %.3f MHz wide", cfg.bpf_off / 1e6, cfg.bpf_bw / 1e6) : "off");
}

void FftAcq::rf(bladerf *dev, bool freq, bool gain) {
    for (int ch = 0; ch < cfg.nch; ch++) {
        if (freq) check(bladerf_set_frequency(dev, RX(ch), (uint64_t)cfg.freq), "set_frequency");
        if (gain) {
            check(bladerf_set_gain_mode(dev, RX(ch), BLADERF_GAIN_MGC), "set_gain_mode");
            check(bladerf_set_gain(dev, RX(ch), cfg.gain), "set_gain");
        }
    }
}

void FftAcq::run() {
    boost_thread();
    bladerf *dev = nullptr;
    bool fir_set = false;
    auto set_phase = [&](const std::string &s) {
        std::lock_guard<std::mutex> g(lock);
        phase = s;
    };
    try {
        std::string note;
        dev = open_device(fd, "fft", fpga, false, set_phase, note);
        const bool over = cfg.oversample;
        budget = usb_budget(dev);
        {
            std::lock_guard<std::mutex> g(lock);
            usb = usb_speed_name(dev);
            decim_eff = eff_decim();
        }
        // low sample rates take several seconds (AD9361 filter tuning)
        set_phase("configuring radio");
        if (over) check(bladerf_enable_feature(dev, BLADERF_FEATURE_OVERSAMPLE, true), "enable OVERSAMPLE");
        for (int ch = 0; ch < cfg.nch; ch++) {
            check(bladerf_set_sample_rate(dev, RX(ch), (uint32_t)cfg.rate, nullptr), "set_sample_rate");
            if (!over) {
                uint32_t bw = (uint32_t)std::min(56e6, std::max(1.5e6, 0.9 * cfg.rate));
                check(bladerf_set_bandwidth(dev, RX(ch), bw, nullptr), "set_bandwidth");
            }
        }
        std::string fir_note;
        fir_set = set_rx_fir(dev, cfg.rx_fir, cfg.rate, over, fir_note);
        {
            std::lock_guard<std::mutex> g(lock);
            fpga_note = note, rxfir = fir_note;
        }
        rf(dev, true, true);
        // deep buffering so a slow repaint does not overflow the USB stream
        check(bladerf_sync_config(dev, cfg.nch == 2 ? BLADERF_RX_X2 : BLADERF_RX_X1,
                                  over ? BLADERF_FORMAT_SC8_Q7 : BLADERF_FORMAT_SC16_Q11, 128, 65536, 32, 3500),
              "sync_config");
        gpio_fft(dev);
        check(bladerf_enable_module(dev, RX(0), true), "enable RX");
        // after the enable: it pulses the FPGA reset, which clears the band-pass enable
        bpf(dev);

        // sync_rx counts samples across all channels (interleaved per sample)
        const size_t nsamp = RX_WORDS;
        std::vector<int16_t> buf16(over ? 0 : nsamp * 2);
        std::vector<int8_t> buf8(over ? nsamp * 2 : 0);
        void *buf = over ? (void *)buf8.data() : (void *)buf16.data();
        const int nch = cfg.nch;
        std::vector<std::unique_ptr<FrameParser>> parsers;
        for (int k = 0; k < nch; k++) parsers.push_back(std::make_unique<FrameParser>(cfg.n, over));
        std::vector<int32_t> wi(nsamp / nch), wq(nsamp / nch);
        double settle_until = now_s() + 0.5;
        {
            std::lock_guard<std::mutex> g(lock);
            run_flag = true;
            phase = "waiting for FFT frames";
        }
        while (!stop_flag) {
            // live changes between buffers
            bool restart_parsers = false;
            for (;;) {
                Live l;
                {
                    std::lock_guard<std::mutex> g(lock);
                    if (cmds.empty()) break;
                    l = cmds.front();
                    cmds.pop_front();
                }
                if (l.freq) cfg.freq = *l.freq, rf(dev, true, false);
                if (l.gain) cfg.gain = *l.gain, rf(dev, false, true);
                if (l.fft) {
                    cfg.n = l.n, cfg.window = l.window, cfg.decim = l.decim;
                    {
                        std::lock_guard<std::mutex> g(lock);
                        decim_eff = eff_decim();
                    }
                    gpio_fft(dev);
                    restart_parsers = true;
                }
                if (l.bpf) {        // taps depend on offset/rate only, not freq
                    cfg.bpf_on = l.bpf_on, cfg.bpf_off = l.bpf_off, cfg.bpf_bw = l.bpf_bw;
                    bpf(dev);       // restarts the FFT core like a config change
                }
                // the FFT core restarts mid-frame and the RF retunes: let the
                // stream settle before counting errors
                settle_until = now_s() + 0.5;
            }
            if (restart_parsers) {
                parsers.clear();
                for (int k = 0; k < nch; k++) parsers.push_back(std::make_unique<FrameParser>(cfg.n, over));
                std::lock_guard<std::mutex> g(lock);    // frames in flight still carry the old size
                acc.clear(), mx.clear(), nacc.clear();
                frames = bad = gaps = 0;
            }

            int st = bladerf_sync_rx(dev, buf, nsamp, nullptr, 2000);
            if (st < 0) {
                if (st == BLADERF_ERR_TIMEOUT) {
                    std::lock_guard<std::mutex> g(lock);
                    timeouts++;
                    continue;       // e.g. heavy decimation at a low rate
                }
                check(st, "sync_rx");
            }
            const int step = 1 << (2 * decim_eff);
            const int n = cfg.n;
            const int nb = n - parsers[0]->hdr;
            std::vector<std::vector<double>> psum(nch, std::vector<double>(nb, 0.0)), pmax = psum;
            std::vector<int> nfr(nch, 0), expl(nch, -1);
            const size_t per = nsamp / nch;
            for (int k = 0; k < nch; k++) {
                for (size_t j = 0; j < per; j++) {
                    size_t s = 2 * (j * nch + k);
                    wi[j] = over ? buf8[s] : buf16[s];
                    wq[j] = over ? buf8[s + 1] : buf16[s + 1];
                }
                nfr[k] = parsers[k]->feed(wi.data(), wq.data(), per, step, psum[k], pmax[k], expl[k]);
            }
            std::lock_guard<std::mutex> g(lock);
            words += nsamp;
            bool anyf = false;
            for (int k = 0; k < nch; k++) anyf |= nfr[k] > 0;
            if (anyf) {
                const int h = parsers[0]->hdr;
                if (acc.size() != size_t(nch) * n || acc_n != n) {
                    acc.assign((size_t)nch * n, 0.0);
                    for (int k = 0; k < nch; k++)
                        for (int b = 0; b < h; b++) acc[(size_t)k * n + b] = NAN;
                    mx = acc;
                    nacc.assign(nch, 0.0);
                    acc_n = n;
                }
                for (int k = 0; k < nch; k++) {
                    if (!nfr[k]) continue;
                    for (int b = 0; b < nb; b++) {
                        size_t s = (size_t)k * n + h + b;
                        acc[s] += psum[k][b];
                        mx[s] = std::max(mx[s], pmax[k][b]);
                    }
                    nacc[k] += nfr[k];
                }
                frames += nfr[0];
                phase = "streaming";
                if (expl[0] >= 0) exp = expl[0];
            }
            if (now_s() < settle_until)
                for (auto &p : parsers) p->bad = p->gaps = 0;
            bad = gaps = 0;
            for (auto &p : parsers) bad += p->bad, gaps += p->gaps;
        }
    } catch (const std::exception &e) {
        std::lock_guard<std::mutex> g(lock);
        error = e.what();
    }
    if (dev) {
        uint32_t gv;
        if (bladerf_config_gpio_read(dev, &gv) == 0)
            bladerf_config_gpio_write(dev, gv & ~(GPIO_RX_MUX_MASK | GPIO_FFT_MASK | GPIO_FFT_WB));
        bladerf_enable_module(dev, RX(0), false);
        if (bpf_active) bladerf_wishbone_master_write(dev, BPF_REG_CTRL, 0);    // bypass
        if (fir_set) restore_rx_fir(dev);
        bladerf_close(dev);
    }
    {
        std::lock_guard<std::mutex> g(lock);
        run_flag = false;
        phase = "stopped";
    }
    alive = false;
}

}  // namespace bv
