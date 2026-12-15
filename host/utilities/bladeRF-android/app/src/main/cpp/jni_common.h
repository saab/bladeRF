// Helpers shared by the two JNI bridges (jni_fft.cpp, jni_scan.cpp).
#pragma once
#include <jni.h>

#include <string>
#include <vector>

#define FN(ret, name) extern "C" JNIEXPORT ret JNICALL Java_bladerf_viewer_Native_##name

namespace bv {

inline std::string str(JNIEnv *env, jstring s) {
    if (!s) return {};
    const char *c = env->GetStringUTFChars(s, nullptr);
    std::string o(c);
    env->ReleaseStringUTFChars(s, c);
    return o;
}

inline std::vector<double> dvec(JNIEnv *env, jdoubleArray a) {
    std::vector<double> v(env->GetArrayLength(a));
    env->GetDoubleArrayRegion(a, 0, (jsize)v.size(), v.data());
    return v;
}

// -> [rows, k, count per row..., mean..., peak...]
inline jfloatArray pack(JNIEnv *env, int rows, int k, const std::vector<double> &cnt, const std::vector<float> &mean,
                        const std::vector<float> &peak) {
    const jsize len = jsize(2 + rows + 2 * mean.size());
    jfloatArray out = env->NewFloatArray(len);
    std::vector<float> head(2 + rows);
    head[0] = float(rows), head[1] = float(k);
    for (int r = 0; r < rows; r++) head[2 + r] = float(cnt[r]);
    env->SetFloatArrayRegion(out, 0, (jsize)head.size(), head.data());
    env->SetFloatArrayRegion(out, (jsize)head.size(), (jsize)mean.size(), mean.data());
    env->SetFloatArrayRegion(out, jsize(head.size() + mean.size()), (jsize)peak.size(), peak.data());
    return out;
}

}  // namespace bv
