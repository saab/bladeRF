package bladerf.viewer

/** JNI bridge to the native acquisition (app/src/main/cpp, jni_fft.cpp). A
 *  handle from fftStart must go to fftFree (which joins the acquisition
 *  thread: call it off the main thread). */
object Native {
    init {
        System.loadLibrary("bladerfviewer")
    }

    /** Record native crashes to this file (see crash.cpp). */
    external fun crashFile(path: String)

    /** cfg: oversample, rate, nch, freq, gain, n, window, decim, bpfOn, bpfOff, bpfBw, rxFir */
    external fun fftStart(fd: Int, fpga: String, cfg: DoubleArray): Long
    external fun fftFreq(h: Long, freq: Double)
    external fun fftGain(h: Long, gain: Int)
    external fun fftFft(h: Long, n: Int, window: Boolean, decim: Int)
    external fun fftBpf(h: Long, on: Boolean, offHz: Double, bwHz: Double)
    /** [nch, n, frames per stream..., mean..., peak...] (linear, re full scale) or null */
    external fun fftTake(h: Long): FloatArray?
    external fun fftStats(h: Long): String
    external fun fftStop(h: Long)
    external fun fftFree(h: Long)
}
