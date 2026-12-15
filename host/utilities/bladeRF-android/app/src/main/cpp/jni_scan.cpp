// JNI bridge of the scan app (bladerf.viewer.Native). Handles are heap pointers as jlong.
#include "jni_common.h"
#include "scan_acq.h"

#include <memory>

using namespace bv;

namespace {
struct ScanHandle {
    std::unique_ptr<ScanAcq> acq;
    std::vector<double> freqs, off;
};
}  // namespace

// ---- scanfft ---------------------------------------------------------------
// p: rate, step, settle, nfft, window, gain, rx_fir, dwell, frames, autotime
FN(jlong, scanStart)(JNIEnv *env, jobject, jint fd, jstring fpga, jboolean force, jdoubleArray freqs,
                    jdoubleArray pa) {
    auto p = dvec(env, pa);
    ScanCfg c;
    c.freqs = dvec(env, freqs);
    c.rate = p[0], c.step = p[1], c.settle = (int)p[2], c.nfft = (int)p[3], c.window = p[4] != 0;
    c.gain = (int)p[5], c.rx_fir = p[6] != 0, c.dwell = (int)p[7], c.frames = (int)p[8], c.autotime = p[9] != 0;
    auto *h = new ScanHandle();
    h->acq = std::make_unique<ScanAcq>(fd, str(env, fpga), force, c);
    return (jlong)h;
}

FN(void, scanGain)(JNIEnv *, jobject, jlong h, jint g) { ((ScanHandle *)h)->acq->set_gain(g); }
FN(void, scanFft)(JNIEnv *, jobject, jlong h, jint n, jboolean w, jint fr) {
    ((ScanHandle *)h)->acq->set_fft(n, w, fr);
}

// -> [hops, bins per hop, frames per hop..., mean..., peak...] or null; the
// geometry of the last take is in scanGeom
FN(jfloatArray, scanTake)(JNIEnv *env, jobject, jlong hh) {
    auto *h = (ScanHandle *)hh;
    std::vector<float> mean, peak;
    std::vector<double> cnt;
    if (!h->acq->take(mean, peak, cnt, h->freqs, h->off)) return nullptr;
    return pack(env, (int)h->freqs.size(), (int)h->off.size(), cnt, mean, peak);
}

// -> [hops, bins, hop frequencies..., bin offsets...]
FN(jdoubleArray, scanGeom)(JNIEnv *env, jobject, jlong hh) {
    auto *h = (ScanHandle *)hh;
    std::vector<double> d = {double(h->freqs.size()), double(h->off.size())};
    d.insert(d.end(), h->freqs.begin(), h->freqs.end());
    d.insert(d.end(), h->off.begin(), h->off.end());
    jdoubleArray out = env->NewDoubleArray((jsize)d.size());
    env->SetDoubleArrayRegion(out, 0, (jsize)d.size(), d.data());
    return out;
}

FN(jstring, scanStats)(JNIEnv *env, jobject, jlong h) {
    return env->NewStringUTF(((ScanHandle *)h)->acq->stats_json().c_str());
}
FN(void, scanStop)(JNIEnv *, jobject, jlong h) { ((ScanHandle *)h)->acq->stop(); }
FN(void, scanFree)(JNIEnv *, jobject, jlong h) { delete (ScanHandle *)h; }
FN(void, clearProfileCache)(JNIEnv *, jobject) { clear_profile_cache(); }

// fastest timing estimate with `nbytes` profile bytes per load -> dwells
FN(jintArray, hopTiming)(JNIEnv *env, jobject, jdoubleArray freqs, jdouble rate, jint settle, jint window,
                        jint nbytes) {
    auto f = dvec(env, freqs);
    std::vector<int> d, s, nb(f.size(), nbytes);
    hop_timing(f, rate, settle, window, nb, d, s);
    jintArray out = env->NewIntArray((jsize)d.size());
    env->SetIntArrayRegion(out, 0, (jsize)d.size(), d.data());
    return out;
}

FN(jdouble, busyUs)(JNIEnv *, jobject, jint nhops) { return busy_us(nhops); }
