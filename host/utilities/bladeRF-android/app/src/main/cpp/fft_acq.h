// "fft" revision acquisition: port of the Acquisition and FrameParser of host/utilities/bladeRF-fft-rx/viewer/bladerf_fft_view.py.
#pragma once

#include "common.h"

#include <atomic>
#include <deque>
#include <mutex>
#include <optional>
#include <thread>
#include <vector>

namespace bv {

struct FftCfg {
    bool oversample = false;
    double rate = 30.72e6;
    int nch = 1;
    double freq = 2440e6;
    int gain = 30;
    int n = 4096;
    bool window = true;
    int decim = 0;              // requested; the USB budget may raise it
    bool bpf_on = false;
    double bpf_off = 0, bpf_bw = 5e6;
    bool rx_fir = true;
};

// Parses one stream of FFT frames (hunts for a valid header once, then steps
// through whole frames).
class FrameParser {
public:
    FrameParser(int n, bool eight);
    // i, q: words of this channel; psum/pmax: n - hdr bins, added to
    int feed(const int32_t *i, const int32_t *q, size_t len, int decim_step,
             std::vector<double> &psum, std::vector<double> &pmax, int &exp_last);
    int n, hdr, log2n;
    bool eight;
    uint64_t bad = 0, gaps = 0;
private:
    std::vector<int32_t> ci, cq;
    bool locked = false;
    int last_seq = -1;
    bool header(const int32_t *i, const int32_t *q, bool &magic, int &seq, int &l2n, int &exp) const;
    bool is_magic(int32_t i, int32_t q) const;
};

class FftAcq {
public:
    FftAcq(int fd, std::string fpga, const FftCfg &cfg);
    ~FftAcq();
    // live changes between buffers
    void set_freq(double f);
    void set_gain(int g);
    void set_fft(int n, bool window, int decim);
    void set_bpf(bool on, double off, double bw);
    // -> mean, peak (nch x n, linear power re full scale, NaN in the header
    // bins), frames per stream; false when nothing new
    bool take(std::vector<float> &mean, std::vector<float> &peak, std::vector<double> &cnt, int &nch, int &n);
    std::string stats_json();
    void stop();
    bool running() const { return alive.load(); }
private:
    void run();
    void gpio_fft(bladerf *dev);
    void bpf(bladerf *dev);
    void rf(bladerf *dev, bool freq, bool gain);
    int eff_decim() const;
    struct Live {
        std::optional<double> freq;
        std::optional<int> gain;
        bool fft = false;
        int n = 0, decim = 0;
        bool window = true;
        bool bpf = false, bpf_on = false;
        double bpf_off = 0, bpf_bw = 0;
    };
    int fd;
    std::string fpga;
    FftCfg cfg;
    std::thread th;
    std::atomic<bool> stop_flag{false}, alive{true};
    std::mutex lock;
    std::deque<Live> cmds;
    // accumulation since the last take()
    std::vector<double> acc, mx, nacc;
    int acc_n = 0;
    // stats
    uint64_t frames = 0, bad = 0, gaps = 0, words = 0, timeouts = 0;
    int exp = 0, decim_eff = 0;
    bool run_flag = false;
    std::string error, phase = "starting", bpf_state = "?", fpga_note, rxfir, usb;
    double budget = 330e6;
    bool bpf_active = false;
    double bpf_act_off = 0, bpf_act_bw = 0;
};

}  // namespace bv
