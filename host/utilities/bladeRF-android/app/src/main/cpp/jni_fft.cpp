// JNI bridge of the FFT app (bladerf.viewer.Native). Handles are heap pointers as jlong.
#include "fft_acq.h"
#include "jni_common.h"

using namespace bv;

// ---- fft -------------------------------------------------------------------
// cfg: oversample, rate, nch, freq, gain, n, window, decim, bpf_on, bpf_off, bpf_bw, rx_fir
FN(jlong, fftStart)(JNIEnv *env, jobject, jint fd, jstring fpga, jdoubleArray cfga) {
    auto a = dvec(env, cfga);
    FftCfg c;
    c.oversample = a[0] != 0, c.rate = a[1], c.nch = (int)a[2], c.freq = a[3], c.gain = (int)a[4];
    c.n = (int)a[5], c.window = a[6] != 0, c.decim = (int)a[7], c.bpf_on = a[8] != 0;
    c.bpf_off = a[9], c.bpf_bw = a[10], c.rx_fir = a[11] != 0;
    return (jlong) new FftAcq(fd, str(env, fpga), c);
}

FN(void, fftFreq)(JNIEnv *, jobject, jlong h, jdouble f) { ((FftAcq *)h)->set_freq(f); }
FN(void, fftGain)(JNIEnv *, jobject, jlong h, jint g) { ((FftAcq *)h)->set_gain(g); }
FN(void, fftFft)(JNIEnv *, jobject, jlong h, jint n, jboolean w, jint d) { ((FftAcq *)h)->set_fft(n, w, d); }
FN(void, fftBpf)(JNIEnv *, jobject, jlong h, jboolean on, jdouble off, jdouble bw) {
    ((FftAcq *)h)->set_bpf(on, off, bw);
}

// -> [nch, n, frames per stream..., mean..., peak...] or null
FN(jfloatArray, fftTake)(JNIEnv *env, jobject, jlong h) {
    std::vector<float> mean, peak;
    std::vector<double> cnt;
    int nch, n;
    if (!((FftAcq *)h)->take(mean, peak, cnt, nch, n)) return nullptr;
    return pack(env, nch, n, cnt, mean, peak);
}

FN(jstring, fftStats)(JNIEnv *env, jobject, jlong h) { return env->NewStringUTF(((FftAcq *)h)->stats_json().c_str()); }
FN(void, fftStop)(JNIEnv *, jobject, jlong h) { ((FftAcq *)h)->stop(); }
FN(void, fftFree)(JNIEnv *, jobject, jlong h) { delete (FftAcq *)h; }

