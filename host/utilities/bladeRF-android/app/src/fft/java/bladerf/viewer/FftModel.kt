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
import kotlin.math.log10
import kotlin.math.max
import kotlin.math.min
import kotlin.math.pow

const val USB3_BUDGET = 330e6

/** fft revision preset: name, oversample, rate, centre Hz, gain dB, FFT size, description.
 *  Allocations are for Sweden / Europe. Spans > 56 MHz use OVERSAMPLE (122.88 MSPS). */
class FftPreset(val name: String, val over: Boolean, val rate: Double, val freq: Double, val gain: Int,
                val n: Int, val desc: String)

val FFT_PRESETS = listOf(
    FftPreset("FM broadcast (88-108 MHz)", false, 30.72e6, 98.0e6, 20, 4096,
        "Wideband FM stations, 200 kHz wide, steady carriers. Strong signals: low gain."),
    FftPreset("Airband AM (118-137 MHz)", false, 30.72e6, 127.5e6, 45, 4096,
        "Aircraft voice, AM. Bursty: watch the waterfall for short transmissions."),
    FftPreset("DAB+ Band III (174-240 MHz)", false, 61.44e6, 207.0e6, 30, 4096,
        "Digital radio: 1.5 MHz wide flat-topped OFDM blocks."),
    FftPreset("ISM 433 MHz", false, 5e6, 433.92e6, 50, 4096,
        "Remote controls, weather sensors, car keys: short bursts in the waterfall."),
    FftPreset("LTE 800 downlink (791-821 MHz)", false, 30.72e6, 806.0e6, 35, 2048,
        "4G base stations: 5-20 MHz wide flat OFDM carriers."),
    FftPreset("GSM/LTE 900 downlink (925-960 MHz)", false, 61.44e6, 942.5e6, 35, 4096,
        "Mix of narrow 200 kHz GSM carriers and wide LTE/UMTS carriers."),
    FftPreset("ADS-B 1090 MHz", false, 10e6, 1090.0e6, 55, 1024,
        "Aircraft transponder replies: 1 MHz wide pulses, bursty."),
    FftPreset("LTE 1800 downlink (1805-1880 MHz)", true, 122.88e6, 1842.5e6, 35, 4096,
        "75 MHz of 4G downlink in one view (OVERSAMPLE 122.88 MSPS)."),
    FftPreset("UMTS/LTE 2100 downlink (2110-2170 MHz)", false, 61.44e6, 2140.0e6, 35, 4096,
        "3G/4G downlink carriers, 5-20 MHz wide."),
    FftPreset("Wi-Fi / Bluetooth 2.4 GHz (whole ISM band)", true, 122.88e6, 2441.75e6, 40, 4096,
        "All 2.4 GHz Wi-Fi channels plus Bluetooth hops (OVERSAMPLE 122.88 MSPS)."),
    FftPreset("LTE 2600 downlink (2620-2690 MHz)", true, 122.88e6, 2655.0e6, 35, 4096,
        "Wideband 4G carriers (OVERSAMPLE 122.88 MSPS)."),
    FftPreset("5G NR n78 (3.4-3.8 GHz, part)", true, 122.88e6, 3560.0e6, 45, 4096,
        "5G mid-band, up to 100 MHz carriers; time-division, so watch the waterfall."),
    FftPreset("Wi-Fi 5 GHz UNII-1 (ch 36-48)", true, 122.88e6, 5210.0e6, 50, 4096,
        "5 GHz Wi-Fi channels 36-48 (OVERSAMPLE 122.88 MSPS)."),
)

val NORMAL_RATES = listOf(5e6, 10e6, 20e6, 30.72e6, 40e6, 61.44e6)
val OVER_RATES = listOf(61.44e6, 92.16e6, 122.88e6)
const val WFC_MIN_SPAN = 15.0f      // dB, smallest automatic colour range in the pass band

fun usbBytes(rate: Double, nch: Int, over: Boolean, decim: Int = 0) =
    rate * nch * (if (over) 2 else 4) / 4.0.pow(decim)

/** Smallest frame decimation that fits the USB budget (0 = keep all). */
fun minDecim(rate: Double, nch: Int, over: Boolean, budget: Double): Int {
    for (d in 0 until 4) if (usbBytes(rate, nch, over, d) <= budget) return d
    return 3
}

data class FftConfig(val oversample: Boolean, val rate: Double, val nch: Int, val freq: Double, val gain: Int,
                     val n: Int, val window: Boolean, val decim: Int, val bpf: Pair<Double, Double>?,
                     val rxFir: Boolean)

/** (low, high) dB colour limits for the pass band of one waterfall row. f0,
 *  bw: band offset and width / sample rate. Leaves out the filter skirts, the
 *  header bins and the LO/DC residue. null if nothing is left. */
fun bandLevels(row: FloatArray, n: Int, hdr: Int, f0: Double, bw: Double): Pair<Float, Float>? {
    val cols = row.size
    val step = n / cols
    val lim = maxOf(bw / 2 - 0.035, bw / 8, 0.5 / cols)
    val skipHdr = (hdr + step - 1) / step
    val dc0 = (n / 2 - 2) / step
    val dc1 = (n / 2 + 2) / step
    val v = FloatArray(cols)
    var m = 0
    for (j in 0 until cols) {
        val x = (j + 0.5) / cols - 0.5
        if (kotlin.math.abs(x - f0) > lim || j < skipHdr || j in dc0..dc1) continue
        v[m++] = row[j]
    }
    if (m == 0) return null
    var mx = v[0]
    for (i in 0 until m) mx = max(mx, v[i])
    return percentile(v, 5.0, m) to mx
}

class FftDisplay(prefs: Prefs, spurDir: File, val model: FftModel) : DisplayState(prefs, "fft", spurDir) {
    var band: Pair<Float, Float>? = null      // tracked (low, high) inside the pass band
    var inUse by mutableStateOf<Pair<Float, Float>?>(null)

    override fun wfRow(row: FloatArray) {
        val c = model.runCfg
        val lv = if (c?.bpf != null && model.bpfLive) bandLevels(row, c.n, if (c.oversample) 4 else 2,
            c.bpf.first / c.rate, c.bpf.second / c.rate) else null
        val b = band
        band = when {
            lv == null -> null
            b == null -> lv
            // smoothed floor, fast-attack peak
            else -> (0.9f * b.first + 0.1f * lv.first) to max(lv.second, 0.97f * b.second + 0.03f * lv.second)
        }
    }

    override fun levels(): Pair<Float, Float> {
        if (wfcMode == WFC_MANUAL) return wfcMin.toFloat() to wfcMax.toFloat()
        val b = band
        val lv = if (wfcMode == WFC_AUTO && model.bpfOn && b != null) {
            (b.first to max(b.second, b.first + WFC_MIN_SPAN)).also { autoLevels = it }
        } else wfAutoLevels()
        inUse = lv
        return lv
    }
}

class FftModel(private val engine: Engine) {
    private val ctx = engine.ctx
    private val prefs = Prefs(ctx, "fft")
    val display = FftDisplay(prefs, File(ctx.filesDir, "spurmaps"), this)

    // ---- settings
    var presetIdx by mutableIntStateOf(-1)          // -1: custom
    var oversample by prefs.bool("over", false)
    var rate by prefs.double("rate", 30.72e6)
    var nch by prefs.int("nch", 1)
    var freqMHz by prefs.double("freq", 2440.0)
    var align by prefs.bool("align", false)
    var gain by prefs.int("gain", 30)
    var rxFir by prefs.bool("rxFir", true)
    var nfft by prefs.int("nfft", 4096)
    var window by prefs.bool("window", true)
    var decim by prefs.int("decim", 0)
    var bpfOn by prefs.bool("bpfOn", false)
    var bpfOffMHz by prefs.double("bpfOff", 0.0)
    var bpfBwMHz by prefs.double("bpfBw", 5.0)

    // ---- runtime
    private var handle = 0L
    var runCfg: FftConfig? = null
        private set
    var running by mutableStateOf(false)
        private set
    var status by mutableStateOf("stopped")
        private set
    var statusLong by mutableStateOf("")
        private set
    var info by mutableStateOf("")
        private set
    var bpfLive = false                 // the gateware filters as configured
        private set
    var budget = USB3_BUDGET            // of the last run's USB link
        private set
    private var lastStats = Triple(0.0, 0L, 0L)
    private var fps = 0.0
    private var wps = 0.0
    private var ema2: FloatArray? = null

    init {
        display.repaint()
    }

    val rates get() = if (oversample) OVER_RATES else NORMAL_RATES

    // ---- configuration
    /** Centre frequency (Hz): the entry, on the clock grid with Align. */
    fun center(r: Double = rate): Double = if (align) alignFreq(freqMHz * 1e6, r) else freqMHz * 1e6

    /** (offset_hz, bw_hz) clamped to the sample rate, or null when off. */
    fun bpfValue(r: Double = rate): Pair<Double, Double>? {
        if (!bpfOn) return null
        val off = (bpfOffMHz * 1e6).coerceIn(-r / 2, r / 2)
        val bw = (bpfBwMHz * 1e6).coerceIn(1e3, r)
        return off to bw
    }

    fun config(): FftConfig {
        val n = if (oversample) 1 else nch
        return FftConfig(oversample, rate, n, center(), gain, nfft, window, decim, bpfValue(), rxFir)
    }

    fun spurKey(c: FftConfig) = "fft|${c.freq.toLong()}|${c.rate.toLong()}|${c.n}|${c.gain}|${c.window}|${c.nch}|" +
        "${c.oversample}|${c.bpf}"

    private fun custom() { presetIdx = -1 }

    fun applyPreset(i: Int) {
        val p = FFT_PRESETS[i]
        presetIdx = i
        oversample = p.over
        rate = p.rate
        nch = 1
        freqMHz = p.freq / 1e6
        gain = p.gain
        nfft = p.n
        window = true
        restart(force = true)
    }

    // setters with the desktop viewer's reactions: live change or restart
    fun setMode(over: Boolean) {
        if (over == oversample) return
        oversample = over
        rate = if (over) OVER_RATES.last() else NORMAL_RATES[3]
        if (over) nch = 1
        custom(); restart()
    }
    fun setRateV(r: Double) { rate = r; custom(); restart() }
    fun setNchV(n: Int) { nch = n; restart() }
    fun setRxFirV(b: Boolean) { rxFir = b; custom(); restart() }
    fun setFreq(mhz: Double) {
        freqMHz = mhz.coerceIn(70.0, 6000.0); custom()
        live { Native.fftFreq(it, center()) }
        if (running) runCfg = runCfg?.copy(freq = center())
    }
    fun setAlignV(b: Boolean) { align = b; custom(); live { Native.fftFreq(it, center()) }; runCfg = runCfg?.copy(freq = center()) }
    fun setGainV(g: Int) { gain = g; custom(); live { Native.fftGain(it, g) }; runCfg = runCfg?.copy(gain = g) }
    fun setFft(n: Int = nfft, w: Boolean = window, d: Int = decim) {
        if (n != nfft) custom()
        nfft = n; window = w; decim = d
        display.reset()
        live { Native.fftFft(it, n, w, d) }
        runCfg = runCfg?.copy(n = n, window = w, decim = d)
    }
    fun setBpf(on: Boolean = bpfOn, offMHz: Double = bpfOffMHz, bwMHz: Double = bpfBwMHz) {
        bpfOn = on; bpfOffMHz = offMHz; bpfBwMHz = bwMHz
        display.band = null
        val v = bpfValue()
        live { Native.fftBpf(it, v != null, v?.first ?: 0.0, v?.second ?: 0.0) }
        runCfg = runCfg?.copy(bpf = v)
    }

    private fun live(f: (Long) -> Unit) {
        if (running && handle != 0L) f(handle)
    }

    // ---- start / stop
    fun toggle(): Job = if (running) stop() else start()

    fun restart(force: Boolean = false) {
        if (running || force) start()
    }

    fun start(): Job = engine.run {
        val fd = engine.usb.fd { start() } ?: return@run
        val path = withContext(Dispatchers.IO) { Bitstreams.path(ctx, "fft") }
        stopNow()
        val c = config()
        display.reset()
        display.band = null
        ema2 = null
        val bp = c.bpf
        handle = Native.fftStart(fd, path, doubleArrayOf(
            if (c.oversample) 1.0 else 0.0, c.rate, c.nch.toDouble(), c.freq, c.gain.toDouble(), c.n.toDouble(),
            if (c.window) 1.0 else 0.0, c.decim.toDouble(), if (bp != null) 1.0 else 0.0, bp?.first ?: 0.0,
            bp?.second ?: 0.0, if (c.rxFir) 1.0 else 0.0))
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
        Native.fftStop(h)
        Native.fftFree(h)
    }

    private suspend fun stopNow() {
        val h = handle
        if (h == 0L) return
        handle = 0L
        running = false
        Native.fftStop(h)
        withContext(Dispatchers.IO) { Native.fftFree(h) }
        status = "stopped"
    }

    /** Device gone: stop at once (from the USB receiver). */
    fun detached() { stop() }

    // ---- 25 Hz update
    fun tick() {
        val h = handle
        if (h == 0L) return
        val st = JSONObject(Native.fftStats(h))
        val data = Native.fftTake(h)
        val c = runCfg ?: return
        val err = st.optString("error")
        budget = st.optDouble("budget", budget)
        if (err.isNotEmpty() || !st.optBoolean("alive", true)) {
            if (running) {
                running = false
                status = if (err.isNotEmpty()) "ERROR: $err" else "stopped"
            }
            return
        }
        val now = System.nanoTime() / 1e9
        val frames = st.optLong("frames")
        val words = st.optLong("words")
        val (t0, f0, w0) = lastStats
        if (now - t0 >= 1.0) {
            fps = (frames - f0) / (now - t0)
            wps = (words - w0) / (now - t0)
            lastStats = Triple(now, frames, words)
        }
        val dEff = st.optInt("decim", c.decim)
        val bpfState = st.optString("bpf", "?")
        bpfLive = bpfState.endsWith("wide")
        val hint = if (st.optBoolean("running") && frames == 0L && words > 4e6)
            " — no FFT frames: is the fft FPGA image loaded?" else ""
        val bad = st.optLong("bad")
        val gaps = st.optLong("gaps")
        status = "${st.optString("phase")} | %,.0f fr/s | bad %d gaps %d".format(fps, bad, gaps) +
            (if (hint.isNotEmpty()) " | no FFT frames" else "")
        val notes = listOf(st.optString("usb"), st.optString("fpga_note"), st.optString("rxfir"), display.spurNote)
            .filter { it.isNotEmpty() }.joinToString(" | ")
        statusLong = "${st.optString("phase")} | ${"%g".format(c.rate / 1e6)} MSPS " +
            "${if (c.oversample) "oversample 8-bit" else "16-bit"} x${c.nch} | N=${c.n} decim 1/${1 shl (2 * dEff)} | " +
            "%,.0f frames/s, USB %.2f Mword/s | frames %,d  bad hdr %d  gaps %d  exp %d | band-pass %s".format(
                fps, wps / 1e6, frames, bad, gaps, st.optInt("exp"), bpfState) +
            (if (st.optLong("timeouts") > 0) "  timeouts ${st.optLong("timeouts")}" else "") + hint +
            (if (notes.isNotEmpty()) " | $notes" else "")
        info = infoText(c, dEff)
        if (data == null) return
        // [nch, n, cnt..., mean..., peak...]
        val rows = data[0].toInt()
        val n = data[1].toInt()
        val cnt = DoubleArray(rows) { data[2 + it].toDouble() }
        val o = 2 + rows
        val mean = data.copyOfRange(o, o + rows * n)
        val peak = data.copyOfRange(o + rows * n, o + 2 * rows * n)
        if (n != c.n) return                 // frames of the previous size
        display.applySpurs(mean, peak, cnt, rows, n, spurKey(c))
        for (i in mean.indices) {
            val r = i / n
            mean[i] = if (cnt[r] == 0.0) Float.NaN else (10 * log10(mean[i] + 1e-30)).toFloat()
            peak[i] = if (cnt[r] == 0.0) Float.NaN else (10 * log10(peak[i] + 1e-30)).toFloat()
        }
        val off = DoubleArray(n) { (it - n / 2.0) * c.rate / n }
        display.clean(mean, peak, rows, n, DoubleArray(rows) { c.freq }, off, c.window, n / 2)
        val f = DoubleArray(n) { c.freq + off[it] }
        display.setSpan(Triple(c.freq, c.rate, n))
        val skip = IntArray(2 * LO_HIDE_BINS + 1) { n / 2 - LO_HIDE_BINS + it }
        display.drawSpectrum(f, mean.copyOfRange(0, n), peak.copyOfRange(0, n), skip)
        if (rows > 1) {                      // RX2, smoothed the same way
            val a = display.avg / 100f
            val m1 = mean.copyOfRange(n, 2 * n)
            val e = ema2
            ema2 = if (e == null || e.size != n) m1 else FloatArray(n) { if (m1[it].isNaN()) e[it] else a * e[it] + (1 - a) * m1[it] }
            display.spec.second = ema2
        } else display.spec.second = null
    }

    private fun infoText(c: FftConfig, dEff: Int): String {
        val md = minDecim(c.rate, c.nch, c.oversample, budget)
        var note = ""
        if (md > 0 && dEff == md && c.decim < md)
            note = "\nUSB limit: %.0f MB/s exceeds %.0f MB/s, so 1/%d of the frames are sent.".format(
                usbBytes(c.rate, c.nch, c.oversample) / 1e6, budget / 1e6, 1 shl (2 * md))
        if (align) note += "\nTuned to %.4f MHz (clock grid).".format(c.freq / 1e6)
        return "FPGA processes %,.0f frames/s; %,.0f/s sent to the host (%.0f MB/s).%s".format(
            c.rate / c.n, c.rate / c.n / (1 shl (2 * dEff)), usbBytes(c.rate, c.nch, c.oversample, dEff) / 1e6, note)
    }

    /** Info for the settings panel when not running. */
    fun idleInfo(): String = infoText(config(), max(decim, minDecim(rate, if (oversample) 1 else nch, oversample, budget)))
}
