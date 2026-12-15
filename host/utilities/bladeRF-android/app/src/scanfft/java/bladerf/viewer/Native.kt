package bladerf.viewer

/** JNI bridge to the native acquisition (app/src/main/cpp, jni_scan.cpp). A
 *  handle from scanStart must go to scanFree (which joins the acquisition
 *  thread: call it off the main thread). */
object Native {
    init {
        System.loadLibrary("bladerfviewer")
    }

    /** Record native crashes to this file (see crash.cpp). */
    external fun crashFile(path: String)

    /** p: rate, step, settle, nfft, window, gain, rxFir, dwell, frames, autotime */
    external fun scanStart(fd: Int, fpga: String, force: Boolean, freqs: DoubleArray, p: DoubleArray): Long
    external fun scanGain(h: Long, gain: Int)
    external fun scanFft(h: Long, nfft: Int, window: Boolean, frames: Int)
    /** [hops, bins per hop, frames per hop..., mean..., peak...] or null */
    external fun scanTake(h: Long): FloatArray?
    /** [hops, bins, hop frequencies..., bin offsets...] of the last take */
    external fun scanGeom(h: Long): DoubleArray
    external fun scanStats(h: Long): String
    external fun scanStop(h: Long)
    external fun scanFree(h: Long)
    external fun clearProfileCache()
    external fun hopTiming(freqs: DoubleArray, rate: Double, settle: Int, window: Int, nbytes: Int): IntArray
    external fun busyUs(nhops: Int): Double
}
