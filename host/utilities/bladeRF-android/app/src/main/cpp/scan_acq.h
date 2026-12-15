// "scanfft" revision acquisition: port of host/utilities/viewer-common/
// rx_hop_host.py (hopper host side), host/utilities/bladeRF-scanfft/viewer/
// scanfft_proc.py (frame sorting) and the Acquisition of
// bladerf_scanfft_view.py.
#pragma once

#include "common.h"

#include <atomic>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <thread>
#include <vector>

namespace bv {

constexpr int HOP_MAX = 256;
constexpr int TYPICAL_BYTES = 11;     // profile bytes per delta load, measured median over 2-6 GHz

struct ScanCfg {
    std::vector<double> freqs;
    double rate = 61.44e6, step = 50e6;
    int settle = 0;             // samples
    int nfft = 1024;
    bool window = true;
    int gain = 40;
    bool rx_fir = true;
    int dwell = 0;              // samples (fixed dwell, or fallback)
    int frames = 1;             // FFT frames per hop
    bool autotime = true;       // fastest: dwell per hop
};

// Per-entry (dwell, settle) in samples for the fastest timing
void hop_timing(const std::vector<double> &freqs, double rate, int settle, int window, const std::vector<int> &nbytes,
                std::vector<int> &dwells, std::vector<int> &settles);
double busy_us(int nhops);
void clear_profile_cache();

class FrameScan {
public:
    FrameScan(const std::vector<double> &freqs, double rate, double step, int n, int frames, bool window);
    void set_run(int tag);
    void feed(const int16_t *iq, size_t words);       // interleaved I, Q
    void clear();
    int nh, k, n, F, log2n;
    std::vector<double> freqs, off;
    std::vector<int> sel;
    double ref;
    std::vector<double> acc, mx;
    std::vector<int64_t> cnt;
    uint64_t bad = 0, gaps = 0, late = 0, stale = 0, frames = 0, used = 0;
    bool any() const;
private:
    std::vector<int32_t> ci, cq;
    bool locked = false;
    int tag = -1;
    bool have_abs = false;
    int64_t abs_last = 0, abs_min = 0, abs_max = -1;
    int seq_last = 0;
    bool header(const int32_t *i, const int32_t *q, bool &magic, int &seq, int &l2n, int &tg, int &exp) const;
    void frame(const int32_t *i, const int32_t *q, int seq, int tg, int exp);
};

class ScanAcq {
public:
    ScanAcq(int fd, std::string fpga, bool force, const ScanCfg &cfg);
    ~ScanAcq();
    void set_gain(int g);
    void set_fft(int nfft, bool window, int frames);
    // -> mean, peak (nh x k, linear power re full scale), frames per hop and
    // the geometry (hop frequencies, bin offsets); false when nothing new
    bool take(std::vector<float> &mean, std::vector<float> &peak, std::vector<double> &cnt,
              std::vector<double> &freqs, std::vector<double> &off);
    std::string stats_json();
    void stop() { stop_flag = true; }
private:
    void run();
    void rx_loop(bladerf *dev);
    void configure(bladerf *dev);
    void write_timing();
    int hopper_start();
    void gpio_fft(bladerf *dev, bool on);
    void set_phase(const std::string &s);
    // hopper registers / AD9361
    void wr(int word, uint32_t v);
    uint32_t rd(int word);
    uint8_t rr(uint16_t a);
    void rw(uint16_t a, uint8_t v);
    uint64_t timestamp();
    std::vector<uint8_t> read_profile();
    void fastlock(bool on);
    void hopper_stop();

    int fd;
    std::string fpga;
    bool force;
    ScanCfg cfg;
    bladerf *dev = nullptr;
    std::thread th, rx;
    std::atomic<bool> stop_flag{false};
    std::mutex lock;
    struct Cmd {
        bool gain = false, fft = false;
        int g = 0, nfft = 0, frames = 0;
        bool window = true;
    };
    std::deque<Cmd> cmds;
    // RX buffer pool
    std::mutex plock;
    std::condition_variable pcv;
    std::deque<std::vector<int16_t> *> full, freeq;
    std::vector<std::vector<int16_t>> pool;
    bool rx_done = false;
    std::string rx_err;
    std::atomic<uint64_t> dropped{0}, timeouts{0};
    // hopper state
    uint32_t ctrl = 1;
    std::vector<int> nbytes;
    bool pe_ok = false, fir_set = false, saved_ok = false;
    uint8_t saved[3] = {0, 0, 0};
    double start_wall = 0, budget = 330e6;
    int budget_cuts = 0;                  // times the budget was lowered after data loss
    // pending spectra for take()
    bool have_pending = false;
    std::vector<double> p_acc, p_mx;
    std::vector<int64_t> p_cnt;
    std::vector<double> p_freqs, p_off;
    double p_ref = 1;
    int p_nh = 0, p_k = 0;
    // stats
    std::string phase = "starting", error, fpga_note, timing, rxfir, usb;
    bool run_flag = false, preload = false;
    int tag = -1;
    uint64_t hops = 0, missed = 0, gaps = 0, bad = 0, stale = 0, late = 0, frames = 0, used = 0, words = 0;
    double busymax = 0, load = 0, sweep_us = 0;
};

}  // namespace bv
