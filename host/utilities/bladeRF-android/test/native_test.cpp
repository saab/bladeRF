// C ABI over the app's native processing (the FrameParser of fft_acq.cpp,
// the FrameScan of scan_acq.cpp), built for the PC so
// compare.py can run them side by side with the Python viewers' code.
#include "../app/src/main/cpp/fft_acq.h"
#include "../app/src/main/cpp/scan_acq.h"

#include <cstring>

using namespace bv;

extern "C" void bladerf_set_android_usb_fd(intptr_t) {}

extern "C" {

// ---- FrameParser (fft revision)
void *fp_new(int n, int eight) { return new FrameParser(n, eight); }
void fp_free(void *p) { delete (FrameParser *)p; }
// -> frames; psum/pmax: n - hdr, added to; stats: bad, gaps, exp_last
int fp_feed(void *pp, const int32_t *i, const int32_t *q, int len, int step, double *psum, double *pmax, int64_t *stats) {
    auto *p = (FrameParser *)pp;
    std::vector<double> s(psum, psum + p->n - p->hdr), mx(pmax, pmax + p->n - p->hdr);
    int e = -1;
    int nfr = p->feed(i, q, len, step, s, mx, e);
    std::memcpy(psum, s.data(), s.size() * sizeof(double));
    std::memcpy(pmax, mx.data(), mx.size() * sizeof(double));
    stats[0] = (int64_t)p->bad, stats[1] = (int64_t)p->gaps, stats[2] = e;
    return nfr;
}

// ---- FrameScan (scanfft revision)
void *fs_new(const double *freqs, int nh, double rate, double step, int n, int frames, int window) {
    return new FrameScan(std::vector<double>(freqs, freqs + nh), rate, step, n, frames, window);
}
void fs_free(void *p) { delete (FrameScan *)p; }
void fs_set_run(void *p, int tag) { ((FrameScan *)p)->set_run(tag); }
void fs_feed(void *p, const int16_t *iq, int words) { ((FrameScan *)p)->feed(iq, words); }
int fs_k(void *p) { return ((FrameScan *)p)->k; }
// acc, mx: nh x k; cnt: nh; stats: bad, gaps, late, stale, frames, used; then clears
void fs_take(void *pp, double *acc, double *mx, int64_t *cnt, int64_t *stats) {
    auto *p = (FrameScan *)pp;
    std::memcpy(acc, p->acc.data(), p->acc.size() * sizeof(double));
    std::memcpy(mx, p->mx.data(), p->mx.size() * sizeof(double));
    std::memcpy(cnt, p->cnt.data(), p->cnt.size() * sizeof(int64_t));
    int64_t s[6] = {(int64_t)p->bad, (int64_t)p->gaps, (int64_t)p->late, (int64_t)p->stale, (int64_t)p->frames,
                    (int64_t)p->used};
    std::memcpy(stats, s, sizeof s);
    p->clear();
}
}
