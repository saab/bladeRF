package bladerf.viewer

import android.graphics.Bitmap
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import java.io.DataInputStream
import java.io.DataOutputStream
import java.io.File
import java.security.MessageDigest
import kotlin.math.abs
import kotlin.math.ceil
import kotlin.math.floor
import kotlin.math.max
import kotlin.math.min

// Port of the common display functions of host/utilities/viewer-common/
// bladerf_common.py: clock spurs and LO leakage, spur maps, spectrum
// smoothing / peak hold / marker, and the waterfall.

const val REF_HZ = 38.4e6          // the board's reference clock: its harmonics show as spurs
const val ALIGN_MIN_N = 64         // smallest FFT size: an aligned grid suits every size above
const val LO_HIDE_BINS = 3         // bins each side of the LO replaced
const val SPUR_HIDE_BINS = 3       // bins each side of a clock harmonic replaced
const val SPUR_CAL_S = 5.0         // averaging time of a spur map
const val WATERFALL_ROWS = 300
const val WATERFALL_COLS = 2048    // max-pooled to at most this many columns
const val WF_SPAN = 60.0f          // dB, automatic colour range
const val DB_FLOOR = -150f
const val WFC_AUTO = 0
const val WFC_MANUAL = 1
const val WFC_FULL = 2             // fft viewer: "Full span"

/** LO frequencies on multiples of this put every multiple of REF_HZ on an FFT
 *  bin centre for every FFT size >= ALIGN_MIN_N; null if the rate does not allow it. */
fun alignUnit(rate: Double): Double? {
    val u = rate / ALIGN_MIN_N
    val h = REF_HZ / u
    return if (abs(h - Math.rint(h)) < 1e-9) u else null
}

fun alignFreq(freq: Double, rate: Double): Double = alignUnit(rate)?.let { Math.rint(freq / it) * it } ?: freq

/** Replace columns lo+1 .. hi-1 of one row (offset o, k columns) by a straight
 *  line between columns lo and hi (or by the one neighbour inside the row). */
fun fillRow(a: FloatArray, o: Int, k: Int, lo: Int, hi: Int) {
    if (lo < 0 && hi >= k) return
    when {
        lo < 0 -> { val v = a[o + hi]; for (j in 0 until hi) a[o + j] = v }
        hi >= k -> { val v = a[o + lo]; for (j in lo + 1 until k) a[o + j] = v }
        else -> {
            val a0 = a[o + lo]
            val a1 = a[o + hi]
            val d = (hi - lo).toFloat()
            for (j in lo + 1 until hi) {
                val w = (j - lo) / d
                a[o + j] = a0 * (1 - w) + a1 * w
            }
        }
    }
}

/** a: (rows x k) dB; fill the bins around column j0 of every row. */
fun hideLo(a: FloatArray, rows: Int, k: Int, j0: Int, half: Int = LO_HIDE_BINS) {
    for (r in 0 until rows) fillRow(a, r * k, k, j0 - half - 1, j0 + half + 1)
}

/** a: (rows x k) dB, row e centred on freqs[e], column j at freqs[e] + off[j]:
 *  fill the bins around every multiple of REF_HZ. A spur exactly on a bin
 *  centre without a window is one bin wide: only that bin is filled. */
fun hideClockSpurs(a: FloatArray, rows: Int, k: Int, freqs: DoubleArray, off: DoubleArray, window: Boolean,
                   half: Int = SPUR_HIDE_BINS) {
    val step = off[1] - off[0]
    for (e in 0 until rows) {
        val fe = freqs[e]
        val m0 = ceil((fe + off[0]) / REF_HZ).toInt()
        val m1 = floor((fe + off[k - 1]) / REF_HZ).toInt()
        for (m in m0..m1) {
            val jx = (m * REF_HZ - fe - off[0]) / step
            val j = Math.rint(jx).toInt()
            val h = if (!window && abs(jx - j) < 1e-3) 0 else half
            fillRow(a, e * k, k, j - h - 1, j + h + 1)
        }
    }
}

/** numpy.percentile (linear interpolation) of the values where keep(v). */
fun percentile(v: FloatArray, q: Double, n: Int = v.size): Float {
    if (n == 0) return Float.NaN
    val s = v.copyOf(n)
    s.sort()
    val pos = q / 100.0 * (n - 1)
    val i = floor(pos).toInt()
    val f = (pos - i).toFloat()
    return if (i + 1 < n) s[i] + (s[i + 1] - s[i]) * f else s[i]
}

/** Spur power above the noise floor, per row and bin, measured with the RX
 *  input terminated. Valid for the settings in its key. */
class SpurMap(val excess: FloatArray, val floor: FloatArray) {
    val count: Int
        get() = excess.indices.count { excess[it] > 0 && excess[if (it == 0) excess.size - 1 else it - 1] == 0f }

    /** Subtract the spur power; a bin keeps at least half the calibration floor. */
    fun apply(p: FloatArray) {
        if (p.size != excess.size) return
        for (i in p.indices) if (excess[i] > 0) p[i] = max(p[i] - excess[i], 0.5f * floor[i])
    }

    fun save(dir: File, key: String) {
        dir.mkdirs()
        DataOutputStream(File(dir, file(key)).outputStream().buffered()).use { o ->
            o.writeUTF(key)
            o.writeInt(excess.size)
            for (v in excess) o.writeFloat(v)
            for (v in floor) o.writeFloat(v)
        }
    }

    companion object {
        private fun file(key: String) = "spurmap_" + MessageDigest.getInstance("SHA-1")
            .digest(key.toByteArray()).joinToString("") { "%02x".format(it) }.take(16) + ".bin"

        fun load(dir: File, key: String): SpurMap? = try {
            DataInputStream(File(dir, file(key)).inputStream().buffered()).use { i ->
                if (i.readUTF() != key) return null
                val n = i.readInt()
                val e = FloatArray(n) { i.readFloat() }
                val f = FloatArray(n) { i.readFloat() }
                SpurMap(e, f)
            }
        } catch (_: Exception) {
            null
        }

        /** p: (rows x k) linear mean power: keep what stands 3 dB or more above
         *  the local floor (running median over up to 31 bins, edges nearest). */
        fun measure(p: FloatArray, rows: Int, k: Int): SpurMap {
            val w = max(3, min(31, k / 2 * 2 - 1))
            val h = w / 2
            val fl = FloatArray(p.size)
            val win = FloatArray(w)
            for (r in 0 until rows) {
                val o = r * k
                for (j in 0 until k) {
                    for (t in 0 until w) {
                        val v = p[o + (j - h + t).coerceIn(0, k - 1)]
                        win[t] = if (v.isNaN()) 0f else v
                    }
                    win.sort()
                    fl[o + j] = win[h]
                }
            }
            val ex = FloatArray(p.size) { if (p[it] > 2 * fl[it]) p[it] - fl[it] else 0f }
            return SpurMap(ex, fl)
        }
    }
}

/** What the spectrum view draws (main thread only). */
class SpectrumData {
    var x = DoubleArray(0)
    var mean: FloatArray? = null
    var max: FloatArray? = null
    var peak: FloatArray? = null
    var second: FloatArray? = null          // RX2 (MIMO)
    var markerX = Double.NaN
    var markerY = Float.NaN
    var markerText = ""
    fun clear() {
        x = DoubleArray(0); mean = null; max = null; peak = null; second = null
        markerX = Double.NaN; markerText = ""
    }
}

/** Waterfall image: newest row on top. Rows are kept in dB so colour changes
 *  repaint the whole image. */
class WaterfallData {
    var cols = 0
        private set
    var rowsDb = FloatArray(0)
        private set
    var bitmap: Bitmap? = null
        private set
    var top = 0                     // bitmap row holding the newest line
        private set
    var x0 = 0.0
    var x1 = 1.0
    private var painted: Pair<Float, Float>? = null

    fun reset(cols: Int, fill: Float) {
        this.cols = cols
        rowsDb = FloatArray(cols * WATERFALL_ROWS) { fill }
        // cols = 0: cleared (no data yet), no image
        if (cols <= 0) bitmap = null
        else if (bitmap?.width != cols) bitmap = Bitmap.createBitmap(cols, WATERFALL_ROWS, Bitmap.Config.ARGB_8888)
        top = 0
        painted = null
    }

    fun push(row: FloatArray, lo: Float, hi: Float) {
        top = (top - 1 + WATERFALL_ROWS) % WATERFALL_ROWS
        System.arraycopy(row, 0, rowsDb, top * cols, cols)
        val p = painted
        if (p == null || abs(p.first - lo) > 0.25f || abs(p.second - hi) > 0.25f) repaint(lo, hi)
        else paintRow(top, lo, hi)
    }

    fun repaint(lo: Float, hi: Float) {
        for (r in 0 until WATERFALL_ROWS) paintRow(r, lo, hi)
        painted = lo to hi
    }

    private val line = IntArray(WATERFALL_COLS)
    private fun paintRow(r: Int, lo: Float, hi: Float) {
        val bm = bitmap ?: return
        val lut = ColorMaps.inferno
        val s = 255f / max(hi - lo, 1e-3f)
        val o = r * cols
        for (j in 0 until cols) {
            val v = ((rowsDb[o + j] - lo) * s).toInt()
            line[j] = lut[v.coerceIn(0, 255)]
        }
        bm.setPixels(line, 0, cols, 0, r, cols, 1)
    }
}

/** The common display state and processing of every viewer (bladerf_common.Display). */
open class DisplayState(prefs: Prefs, prefix: String, private val spurDir: File) {
    var avg by prefs.int("$prefix.avg", 70)
    var hold by prefs.bool("$prefix.hold", true)
    var showMax by prefs.bool("$prefix.showMax", false)
    var hideLo by prefs.bool("$prefix.hideLo", true)
    var hideSpurs by prefs.bool("$prefix.hideSpurs", false)
    var subSpurs by prefs.bool("$prefix.subSpurs", false)
    var wfSrc by prefs.int("$prefix.wfSrc", 0)            // 0 mean, 1 peak
    var wfcMode by prefs.int("$prefix.wfcMode", WFC_AUTO)
    var wfcMin by prefs.double("$prefix.wfcMin", -100.0)
    var wfcMax by prefs.double("$prefix.wfcMax", -40.0)

    var spurNote by mutableStateOf("")
    /** set when a spur map was stored or failed: shown once, then cleared */
    var spurMessage by mutableStateOf<String?>(null)
    var autoLevels: Pair<Float, Float>? = null
        protected set

    val spec = SpectrumData()
    val wf = WaterfallData()
    val xr = AxisRange()                         // frequency axis of spectrum and waterfall
    val yr = AxisRange(-120.0, 0.0)              // dBFS axis of the spectrum
    var version by mutableStateOf(0L)            // bumped per drawn update
    private var ema: FloatArray? = null
    private var peakHold: FloatArray? = null
    private var wfLo = Float.NaN
    private var spanKey: Any? = null
    var spanChanged = false                      // views go to the new full span

    private val spurMaps = HashMap<String, SpurMap?>()
    private class Cal(var until: Double = Double.NaN, var acc: FloatArray? = null, var cnt: DoubleArray? = null)
    private var cal: Cal? = null
    val measuring get() = cal != null

    open fun reset() {
        ema = null
        peakHold = null
        wfLo = Float.NaN
        wf.reset(0, 0f)
    }

    /** New frequency span (retune, size, range): start over. */
    fun setSpan(key: Any) {
        if (key == spanKey) return
        spanKey = key
        reset()
        spanChanged = true
    }

    // ---- waterfall colours
    fun wfcSet(lo: Double, hi: Double) {
        wfcMin = lo
        wfcMax = hi
    }

    /** keep max above min: the limit being edited pushes the other one */
    fun wfcEdited(lo: Double, hi: Double, editedMin: Boolean) {
        if (hi < lo + 1.0) {
            if (editedMin) wfcSet(lo, lo + 1.0) else wfcSet(hi - 1.0, hi)
        } else wfcSet(lo, hi)
        repaint()
    }

    fun fitColors() {
        autoLevels?.let {
            wfcSet(it.first.toDouble(), it.second.toDouble())
            wfcMode = WFC_MANUAL
            repaint()
        }
    }

    fun repaint() {
        if (wf.cols > 0) {
            val (lo, hi) = levels()
            wf.repaint(lo, hi)
            version++
        }
    }

    /** Colour limits (dBFS); viewers may override the automatic ones. */
    open fun levels(): Pair<Float, Float> {
        if (wfcMode == WFC_MANUAL) return wfcMin.toFloat() to wfcMax.toFloat()
        return wfAutoLevels()
    }

    fun wfAutoLevels(): Pair<Float, Float> {
        val lo = if (wfLo.isNaN()) -100f else wfLo
        return (lo to lo + WF_SPAN).also { autoLevels = it }
    }

    /** Hook: each new pooled waterfall row. */
    open fun wfRow(row: FloatArray) {}

    // ---- spur map
    fun startSpurMap() {
        cal = Cal()
    }

    fun spurMap(key: String): SpurMap? = spurMaps.getOrPut(key) { SpurMap.load(spurDir, key) }

    /** mean, peak: (rows x k) linear power, cnt: frames per row. Spur map
     *  calibration while measuring, else subtraction when enabled. */
    fun applySpurs(mean: FloatArray, peak: FloatArray, cnt: DoubleArray, rows: Int, k: Int, key: String?) {
        val c = cal
        if (c != null) {
            if (key == null) {
                cal = null
                spurNote = "no spur map in this mode"
                return
            }
            val now = System.nanoTime() / 1e9
            if (c.until.isNaN()) c.until = now + SPUR_CAL_S             // from the first data
            if (c.acc?.size != mean.size) { c.acc = FloatArray(mean.size); c.cnt = DoubleArray(rows) }
            val acc = c.acc!!
            val cc = c.cnt!!
            for (r in 0 until rows) {
                if (cnt[r] <= 0) continue
                val w = cnt[r].toFloat()
                for (j in 0 until k) acc[r * k + j] += mean[r * k + j] * w
                cc[r] += cnt[r]
            }
            val left = c.until - now
            spurNote = "measuring spur map, %.0f s".format(max(0.0, left))
            if (left <= 0) {
                cal = null
                if (cc.any { it == 0.0 }) {
                    spurNote = "spur map failed: not every row had data"
                    spurMessage = spurNote
                } else {
                    for (r in 0 until rows) for (j in 0 until k) acc[r * k + j] = (acc[r * k + j] / cc[r]).toFloat()
                    val m = SpurMap.measure(acc, rows, k)
                    m.save(spurDir, key)
                    spurMaps[key] = m
                    subSpurs = true
                    reset()
                    spurNote = ""
                    spurMessage = "Stored: ${m.count} spurs above the noise floor. Reconnect the antenna."
                }
            }
            return
        }
        if (subSpurs) {
            val m = key?.let { spurMap(it) }
            if (m == null) spurNote = "no spur map for these settings"
            else {
                spurNote = "spur map: ${m.count} spurs subtracted"
                m.apply(mean)
                m.apply(peak)
            }
        } else spurNote = ""
    }

    /** dB arrays (rows x k): hide the LO bins (column loCol) and the clock spurs. */
    fun clean(mean: FloatArray, peak: FloatArray, rows: Int, k: Int, freqs: DoubleArray, off: DoubleArray,
              window: Boolean, loCol: Int?) {
        if (hideLo && loCol != null) {
            hideLo(mean, rows, k, loCol)
            hideLo(peak, rows, k, loCol)
        }
        if (hideSpurs) {
            hideClockSpurs(mean, rows, k, freqs, off, window)
            hideClockSpurs(peak, rows, k, freqs, off, window)
        }
    }

    /** x: bin centres (Hz); mean, peak: dB per bin (NaN = no data), peak =
     *  strongest frame per update; skip: bins the marker ignores (LO). */
    fun drawSpectrum(x: DoubleArray, mean: FloatArray, peak: FloatArray, skip: IntArray) {
        val a = avg / 100f
        val e0 = ema
        val e = if (e0 == null || e0.size != mean.size) mean.copyOf()
        else FloatArray(mean.size) { if (mean[it].isNaN()) e0[it] else a * e0[it] + (1 - a) * mean[it] }
        ema = e
        if (hold) {
            val p0 = peakHold
            peakHold = if (p0 == null || p0.size != peak.size) peak.copyOf()
            else FloatArray(peak.size) { fmax(p0[it], peak[it]) }
        }
        spec.x = x
        spec.mean = e
        spec.max = if (showMax) peak else null
        spec.peak = if (hold) peakHold else null
        // marker on the strongest bin of the smoothed spectrum, LO excluded
        var kmax = 0
        var vmax = -300f
        val skipSet = skip.toHashSet()
        for (i in e.indices) {
            val v = if (e[i].isNaN() || i in skipSet) -300f else e[i]
            if (v > vmax) { vmax = v; kmax = i }
        }
        spec.markerX = x[kmax]
        spec.markerY = vmax
        spec.markerText = "%.4f MHz  %.1f dBFS".format(x[kmax] / 1e6, vmax)
        pushWaterfall(if (wfSrc == 0) mean else peak, x[0], x[x.size - 1])
        if (spanChanged) {
            spanChanged = false
            fullSpan()
            fitPending = 5                   // fit the dB scale once smoothing has settled a little
        }
        if (fitPending > 0 && --fitPending == 0) fitY()
        version++
    }

    private var fitPending = 0

    /** dB scale fitted to the smoothed spectrum in view: noise floor - 15 dB
     *  up to the strongest signal + 10 dB, at least 40 dB. */
    fun fitY() {
        val x = spec.x
        val m = spec.mean ?: return
        val v = ArrayList<Float>()
        for (i in m.indices) if (x[i] in xr.lo..xr.hi && !m[i].isNaN() && m[i] > DB_FLOOR) v += m[i]
        if (v.size < 4) return
        val a = v.toFloatArray()
        val floor = percentile(a, 10.0)
        val top = a.max()
        var lo = floor - 15.0
        var hi = top + 10.0
        if (hi - lo < 40) hi = lo + 40
        yr.set(lo, hi)
    }

    /** Back to the whole span of the data. */
    fun fullSpan() {
        val x = spec.x
        if (x.size > 1) xr.set(x[0], x[x.size - 1])
    }

    private fun fmax(a: Float, b: Float) = if (a.isNaN()) b else if (b.isNaN()) a else max(a, b)

    /** One waterfall row (dB per bin over x0..x1), newest at the top. */
    private fun pushWaterfall(row0: FloatArray, x0: Double, x1: Double) {
        var mn = Float.POSITIVE_INFINITY
        for (v in row0) if (!v.isNaN() && v > DB_FLOOR && v < mn) mn = v
        val fillv = if (mn.isInfinite()) -150f else mn
        var row = FloatArray(row0.size) { if (row0[it].isNaN() || row0[it].isInfinite()) fillv else row0[it] }
        val cols = min(WATERFALL_COLS, row.size)
        if (cols < row.size) {
            val n = row.size
            val pooled = FloatArray(cols)
            for (c in 0 until cols) {
                val s = (c.toLong() * n / cols).toInt()
                val t = max(s + 1, ((c + 1).toLong() * n / cols).toInt())
                var m = row[s]
                for (j in s + 1 until t) if (row[j] > m) m = row[j]
                pooled[c] = m
            }
            row = pooled
        }
        val live = FloatArray(row.size)
        var nl = 0
        for (v in row) if (v > DB_FLOOR) live[nl++] = v
        val lo5 = if (nl > 0) percentile(live, 5.0, nl) else percentile(row, 5.0)
        if (wf.cols != row.size) {
            wf.reset(row.size, percentile(row, 50.0))
            wfLo = lo5
        }
        wfLo = 0.95f * wfLo + 0.05f * lo5
        wf.x0 = x0
        wf.x1 = x1
        wfRow(row)
        val (lo, hi) = levels()
        wf.push(row, lo, hi)
    }
}
