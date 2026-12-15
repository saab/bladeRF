package bladerf.viewer

import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.withContext
import org.json.JSONObject
import java.io.File
import kotlin.math.abs
import kotlin.math.ceil
import kotlin.math.floor
import kotlin.math.log10
import kotlin.math.max
import kotlin.math.min

const val HOP_MAX = 256
const val LO_MIN = 70e6
const val LO_MAX = 6e9
const val TYPICAL_BYTES = 11
const val NO_FFT = "no FFT frames"
val SCAN_RATES = listOf(30.72e6, 40e6, 61.44e6)
/** Gain table boundaries / RX band switch, drawn on the wideband spectra */
val BOUNDARIES = listOf(1.3e9 to "gain table", 3e9 to "RX band", 4e9 to "gain table")

/** scanfft preset: name, start / stop / step MHz, dwell us, settle us, FFT size, gain dB, description */
class ScanPreset(val name: String, val fa: Double, val fb: Double, val step: Double, val dwell: Double,
                 val settle: Double, val n: Int, val gain: Int, val desc: String)

val SCAN_PRESETS = listOf(
    ScanPreset("Full range 2-6 GHz", 2000.0, 6000.0, 50.0, 50.0, 12.0, 1024, 40, "80 hops, one 1024-point FFT per hop."),
    ScanPreset("Full range 2-6 GHz, fast", 2000.0, 6000.0, 50.0, 50.0, 12.0, 512, 40,
        "80 hops, one 512-point FFT per hop (120 kHz bins): the fastest full sweep."),
    ScanPreset("Wi-Fi / Bluetooth 2.4 GHz", 2400.0, 2500.0, 50.0, 35.0, 12.0, 512, 40, "2 hops, preload mode."),
    ScanPreset("LTE 2600 (2.5-2.7 GHz)", 2500.0, 2700.0, 50.0, 35.0, 12.0, 512, 35, "4 hops, preload mode: band 7."),
    ScanPreset("S-band radar (2.7-3.1 GHz)", 2700.0, 3100.0, 50.0, 35.0, 12.0, 512, 45,
        "8 hops, preload mode. Pulses show in the peak waterfall."),
    ScanPreset("5G NR n78 (3.4-3.8 GHz)", 3400.0, 3800.0, 50.0, 35.0, 12.0, 512, 45, "8 hops, preload mode."),
    ScanPreset("Wi-Fi 5 GHz (5.15-5.85 GHz)", 5150.0, 5850.0, 50.0, 50.0, 12.0, 1024, 50, "14 hops: the 5 GHz Wi-Fi band."),
)

fun hopFreqs(fa: Double, fb: Double, step: Double): DoubleArray {
    val n = ceil((fb - fa) / step - 1e-9).toInt()
    return DoubleArray(n) { fa + (it + 0.5) * step }
}

/** -> (hop centres, step), as rx_hop_host.hop_grid: with align the step is a
 *  multiple of alignUnit(rate) and the centres sit on multiples of it, the
 *  reference harmonics as far from every hop centre as the grid allows. */
fun hopGrid(fa: Double, fb: Double, step: Double, rate: Double, align: Boolean, maxStep: Double?): Pair<DoubleArray, Double> {
    val u = if (align) alignUnit(rate) else null
    if (u == null) return hopFreqs(fa, fb, step) to step
    var n = ceil((fb - fa) / step - 1e-9).toInt()
    val suUp = ceil((fb - fa) / (n * u) - 1e-9).toInt()
    val suDn = floor(step / u).toInt()
    val h = Math.rint(REF_HZ / u).toInt()
    for (su in listOf(suUp, suDn)) {
        if (su < 1 || (maxStep != null && su * u > maxStep)) continue
        n = ceil((fb - fa) / (su * u) - 1e-9).toInt()
        val lo = max(ceil(fb / u - n * su + su / 2.0 - 1e-9).toInt(), ceil(LO_MIN / u - 1e-9).toInt())
        val hi = min(floor(fa / u + su / 2.0 + 1e-9).toInt(), floor(LO_MAX / u + 1e-9).toInt() - su * (n - 1))
        if (lo > hi) continue
        val mid = (lo + hi) / 2.0
        var best: Int? = null
        var bestKey = Pair(Int.MIN_VALUE, Double.NEGATIVE_INFINITY)
        for (c0 in lo..hi) {
            var clear = Int.MAX_VALUE
            for (i in 0 until n) {
                val r = Math.floorMod(c0 + su * i, h)
                clear = min(clear, min(r, h - r))
            }
            val key = Pair(clear, -abs(c0 - mid))     // clearance, then centred
            if (best == null || key.first > bestKey.first ||
                (key.first == bestKey.first && key.second > bestKey.second)) { best = c0; bestKey = key }
        }
        val b = best!!
        return DoubleArray(n) { (b + su * it) * u } to su * u
    }
    return hopFreqs(fa, fb, step) to step
}

data class ScanConfig(val rate: Double, val step: Double, val freqs: DoubleArray, val settle: Int, val nfft: Int,
                      val window: Boolean, val gain: Int, val rxFir: Boolean, val dwell: Int, val frames: Int,
                      val auto: Boolean, val estSweep: Int)

class ScanModel(private val engine: Engine) {
    private val ctx = engine.ctx
    private val prefs = Prefs(ctx, "scan")
    val display = DisplayState(prefs, "scan", File(ctx.filesDir, "spurmaps"))

    var presetIdx by mutableIntStateOf(-1)
    var faMHz by prefs.double("fa", 2000.0)
    var fbMHz by prefs.double("fb", 6000.0)
    var stepMHz by prefs.double("step", 50.0)
    var align by prefs.bool("align", true)
    var rate by prefs.double("rate", 61.44e6)
    var fast by prefs.bool("fast", true)
    var dwellUs by prefs.double("dwell", 50.0)
    var settleUs by prefs.double("settle", 12.0)
    var gain by prefs.int("gain", 40)
    var rxFir by prefs.bool("rxFir", true)
    var nfft by prefs.int("nfft", 1024)
    var window by prefs.bool("window", true)
    var framesSel by prefs.int("frames", 0)      // 0: all that fit

    private var handle = 0L
    private var reloaded = false                 // scanfft image reloaded after NO_FFT
    var runCfg: ScanConfig? = null
        private set
    var running by mutableStateOf(false)
        private set
    var status by mutableStateOf("stopped")
        private set
    var statusLong by mutableStateOf("")
        private set
    private var lastStats = doubleArrayOf(0.0, 0.0, 0.0, 0.0)
    private var rates = doubleArrayOf(0.0, 0.0, 0.0)

    /** -> (settings, null) or (null, reason) */
    fun config(): Pair<ScanConfig?, String?> {
        val fa = faMHz * 1e6
        val fb = fbMHz * 1e6
        val step0 = stepMHz * 1e6
        if (fb <= fa) return null to "Stop must be above start."
        if (step0 > rate * (1 - 4.0 / nfft))
            return null to "The hop step must stay below the sample rate (the frame header takes the edge bins)."
        // max step: the frame header's edge bins at the smallest FFT size
        val (freqs, step) = hopGrid(fa, fb, step0, rate, align, rate * (1 - 4.0 / 64))
        if (freqs.size !in 2..HOP_MAX) return null to "${freqs.size} hops: must be 2 to $HOP_MAX. Change the range or step."
        val settle = (settleUs * 1e-6 * rate).toInt()
        val busy = Native.busyUs(freqs.size)
        if (fast) {
            val fr = if (framesSel == 0) 1 else framesSel
            val win = fr * nfft
            val est = Native.hopTiming(freqs, rate, settle, win, TYPICAL_BYTES).sum()
            // fixed dwell, used if the bitstream has no per-hop timing
            val dwell = max(settle + win + (0.5e-6 * rate).toInt(), ((busy + 1) * 1e-6 * rate).toInt())
            return ScanConfig(rate, step, freqs, settle, nfft, window, gain, rxFir, dwell, fr, true, est) to null
        }
        val dwell = (dwellUs * 1e-6 * rate).toInt()
        val fit = (dwell - settle) / nfft
        val need = busy + 1
        if (dwellUs < need || fit < 1)
            return null to "Dwell too short: it needs more than %.0f us for the hop and room for the settling time plus one FFT (%.1f us).".format(
                need, nfft / rate * 1e6)
        val fr = if (framesSel == 0) fit else min(framesSel, fit)
        return ScanConfig(rate, step, freqs, settle, nfft, window, gain, rxFir, dwell, fr, false, freqs.size * dwell) to null
    }

    fun spurKey(c: ScanConfig) = "scan|${c.freqs.joinToString(",") { it.toLong().toString() }}|${c.rate.toLong()}|" +
        "${c.nfft}|${c.gain}|${c.window}"

    fun info(): String {
        val (c, err) = config()
        if (c == null) return err ?: ""
        val n = c.freqs.size
        val sweep = c.estSweep / c.rate
        val used = c.frames * c.nfft / c.rate
        val usb = c.frames * c.nfft * 4.0 * n / sweep
        var mode = if (n <= 8) "preload mode (profiles stay in the AD9361)" else "profile reload per hop"
        if (c.auto) mode += ", dwell per hop (about %.1f us)".format(sweep / n * 1e6)
        return "$n hops of %.2f MHz, $mode. Sweep ${if (c.auto) "about " else ""}%.3f ms (%,.0f/s). Each frequency is seen %.1f us of every %.3f ms (%.1f%%), %d FFT%s of %d per hop on the FPGA, bin %.0f kHz. USB %.0f MB/s. Levels are not calibrated.".format(
            c.step / 1e6, sweep * 1e3, 1 / sweep, used * 1e6, sweep * 1e3, 100 * used / sweep, c.frames,
            if (c.frames > 1) "s" else "", c.nfft, c.rate / c.nfft / 1e3, usb / 1e6)
    }

    private fun custom() { presetIdx = -1 }

    fun applyPreset(i: Int) {
        val p = SCAN_PRESETS[i]
        presetIdx = i
        faMHz = p.fa; fbMHz = p.fb; stepMHz = p.step; rate = 61.44e6; dwellUs = p.dwell; settleUs = p.settle
        nfft = p.n; gain = p.gain; framesSel = 0; window = true
        restart(force = true)
    }

    /** settings that restart the scan */
    fun changed(f: () -> Unit) { f(); custom(); restart() }

    fun setGainV(g: Int) {
        gain = g; custom()
        display.reset()
        if (running && handle != 0L) Native.scanGain(handle, g)
        runCfg = runCfg?.copy(gain = g)
    }

    fun setFft(n: Int = nfft, w: Boolean = window, fr: Int = framesSel) {
        nfft = n; window = w; framesSel = fr; custom()
        val (c, _) = config()
        display.reset()
        if (c != null && running && handle != 0L) {
            Native.scanFft(handle, c.nfft, c.window, c.frames)
            runCfg = runCfg?.copy(nfft = c.nfft, window = c.window, frames = c.frames)
        }
    }

    fun recalibrate() {
        Native.clearProfileCache()
        restart()
    }

    fun toggle(): Job = if (running) stop() else start()
    fun restart(force: Boolean = false) { if (running || force) start() }

    fun start(forceLoad: Boolean = false): Job = engine.run {
        val (c, err) = config()
        if (c == null) {
            status = "not started: $err"
            return@run
        }
        val fd = engine.usb.fd { start(forceLoad) } ?: return@run
        val path = withContext(Dispatchers.IO) { Bitstreams.path(ctx, "scanfft") }
        stopNow()
        display.reset()
        handle = Native.scanStart(fd, path, forceLoad, c.freqs, doubleArrayOf(
            c.rate, c.step, c.settle.toDouble(), c.nfft.toDouble(), if (c.window) 1.0 else 0.0, c.gain.toDouble(),
            if (c.rxFir) 1.0 else 0.0, c.dwell.toDouble(), c.frames.toDouble(), if (c.auto) 1.0 else 0.0))
        runCfg = c
        running = true
        status = "starting"
    }

    fun stop(): Job = engine.run { stopNow() }

    /** At exit, blocking (the coroutine scope is going away). */
    fun shutdown() {
        val h = handle
        if (h == 0L) return
        handle = 0L
        running = false
        Native.scanStop(h)
        Native.scanFree(h)
    }

    private suspend fun stopNow() {
        val h = handle
        if (h == 0L) return
        handle = 0L
        running = false
        Native.scanStop(h)
        withContext(Dispatchers.IO) { Native.scanFree(h) }
        status = "stopped"
    }

    fun tick() {
        val h = handle
        if (h == 0L) return
        val st = JSONObject(Native.scanStats(h))
        val c = runCfg ?: return
        val err = st.optString("error")
        if (err.isNotEmpty()) {
            if (!running) return
            running = false
            if (err.startsWith(NO_FFT) && !reloaded) {
                // the scan image was running: load scanfft (once) and start over
                reloaded = true
                status = "scan image found: loading scanfft"
                start(forceLoad = true)
                return
            }
            status = "ERROR: $err"
            return
        }
        if (st.optString("phase") == "stopped" && running) {
            running = false
            status = "stopped"
            return
        }
        statusText(st, c)
        val data = Native.scanTake(h) ?: return
        val g = Native.scanGeom(h)
        val nh = g[0].toInt()
        val k = g[1].toInt()
        val freqs = g.copyOfRange(2, 2 + nh)
        val off = g.copyOfRange(2 + nh, 2 + nh + k)
        val cnt = DoubleArray(nh) { data[2 + it].toDouble() }
        val o = 2 + nh
        val mean = data.copyOfRange(o, o + nh * k)
        val peak = data.copyOfRange(o + nh * k, o + 2 * nh * k)
        for (i in mean.indices) if (mean[i].isNaN()) mean[i] = 0f
        display.applySpurs(mean, peak, cnt, nh, k, spurKey(c))
        for (i in mean.indices) {
            val r = i / k
            mean[i] = if (cnt[r] == 0.0) Float.NaN else (10 * log10(mean[i] + 1e-30)).toFloat()
            peak[i] = if (cnt[r] == 0.0) Float.NaN else (10 * log10(peak[i] + 1e-30)).toFloat()
        }
        var j0 = 0
        for (j in 1 until k) if (abs(off[j]) < abs(off[j0])) j0 = j
        display.clean(mean, peak, nh, k, freqs, off, c.window, j0)
        val f = DoubleArray(nh * k) { freqs[it / k] + off[it % k] }
        display.setSpan(Triple(f[0], f[f.size - 1], f.size))
        // every hop's LO bins, for the marker
        val skip = IntArray(nh * (2 * LO_HIDE_BINS + 1)) {
            val e = it / (2 * LO_HIDE_BINS + 1)
            val j = (j0 - LO_HIDE_BINS + it % (2 * LO_HIDE_BINS + 1)).coerceIn(0, k - 1)
            e * k + j
        }
        display.drawSpectrum(f, mean, peak, skip)
    }

    private fun statusText(st: JSONObject, c: ScanConfig) {
        val now = System.nanoTime() / 1e9
        val frames = st.optLong("frames").toDouble()
        val hops = st.optLong("hops").toDouble()
        val words = st.optLong("words").toDouble()
        if (now - lastStats[0] >= 1.0) {
            val dt = now - lastStats[0]
            rates = doubleArrayOf((frames - lastStats[1]) / dt, (hops - lastStats[2]) / dt, (words - lastStats[3]) / dt)
            lastStats = doubleArrayOf(now, frames, hops, words)
        }
        val (fps, hps, wps) = Triple(rates[0], rates[1], rates[2])
        val n = c.freqs.size
        val missed = st.optLong("missed")
        val gaps = st.optLong("gaps")
        val dropped = st.optLong("dropped")
        val bad = st.optLong("bad")
        val phase = st.optString("phase") + if (st.optBoolean("preload")) " (preload)" else ""
        status = "$phase | %,.0f sweeps/s | missed %d gaps %d drop %,d bad %d".format(hps / n, missed, gaps, dropped, bad)
        val timing = st.optString("timing")
        val notes = listOf(st.optString("usb"), st.optString("fpga_note"), st.optString("rxfir"), display.spurNote)
            .filter { it.isNotEmpty() }.joinToString(" | ")
        statusLong = "$phase | $n hops, %,.0f sweeps/s, %,.0f frames/s, USB %.0f MB/s | hops %,d missed %d  gaps %d  dropped %,d  bad hdr %d  old-run frames %d  late %d | hop sequence max %.1f us | ".format(
            hps / n, fps, wps * 4 / 1e6, st.optLong("hops"), missed, gaps, dropped, bad, st.optLong("stale"),
            st.optLong("late"), st.optDouble("busymax")) +
            (if (timing.isNotEmpty()) "$timing, sweep %.3f ms | ".format(st.optDouble("sweep_us") / 1e3) else "") +
            "host %.0f%%".format(100 * st.optDouble("load")) + (if (notes.isNotEmpty()) " | $notes" else "")
    }
}
