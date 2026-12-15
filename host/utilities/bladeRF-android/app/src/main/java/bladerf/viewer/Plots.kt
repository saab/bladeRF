package bladerf.viewer

import android.annotation.SuppressLint
import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.DashPathEffect
import android.graphics.Paint
import android.graphics.Path
import android.graphics.Rect
import android.graphics.RectF
import android.view.GestureDetector
import android.view.HapticFeedbackConstants
import android.view.MotionEvent
import android.view.ScaleGestureDetector
import android.view.View
import android.widget.OverScroller
import kotlin.math.abs
import kotlin.math.ceil
import kotlin.math.floor
import kotlin.math.log10
import kotlin.math.max
import kotlin.math.min
import kotlin.math.pow

/** An axis range with change listeners. */
class AxisRange(var lo: Double = 0.0, var hi: Double = 1.0) {
    private val listeners = ArrayList<() -> Unit>()
    fun listen(f: () -> Unit) { listeners += f }
    fun unlisten(f: () -> Unit) { listeners -= f }
    fun set(a: Double, b: Double, notify: Boolean = true) {
        if (b <= a) return
        lo = a; hi = b
        if (notify) listeners.forEach { it() }
    }
    val span get() = hi - lo
}

private const val TRACE = 0xFF4FC3F7.toInt()
private const val TRACE2 = 0xFFFFB74D.toInt()
private const val MAX_COLOR = 0xFFFFB74D.toInt()
private const val PEAK_COLOR = 0x90FFFFFF.toInt()
private const val CURSOR = 0xFFFFEB3B.toInt()

/** Tick positions for an axis span: about n ticks at 1/2/5 x 10^k. */
fun ticks(lo: Double, hi: Double, n: Int): DoubleArray {
    val raw = (hi - lo) / max(n, 1)
    if (raw <= 0 || raw.isNaN()) return DoubleArray(0)
    val p = 10.0.pow(floor(log10(raw)))
    val step = listOf(1.0, 2.0, 5.0, 10.0).map { it * p }.first { it >= raw }
    val a = ceil(lo / step) * step
    val out = ArrayList<Double>()
    var v = a
    while (v <= hi + step * 1e-9 && out.size < 50) { out += v; v += step }
    return out.toDoubleArray()
}

fun fmtFreq(hz: Double, step: Double): String {
    val mhz = hz / 1e6
    val s = step / 1e6
    val dec = when { s >= 1 -> 0; s >= 0.1 -> 1; s >= 0.01 -> 2; s >= 0.001 -> 3; else -> 4 }
    return "%.${dec}f".format(mhz)
}

fun nearestIndex(x: DoubleArray, v: Double): Int {
    var lo = 0
    var hi = x.size - 1
    if (hi < 0) return -1
    while (lo < hi) {
        val mid = (lo + hi) / 2
        if (x[mid] < v) lo = mid + 1 else hi = mid
    }
    return if (lo > 0 && abs(x[lo - 1] - v) < abs(x[lo] - v)) lo - 1 else lo
}

/**
 * The spectrum (traces against the dB axis) or the waterfall (newest line at
 * the top), one per tab; both share the frequency axis. Labels sit inside the
 * plot so it uses the whole width.
 *
 * Touch: one-finger drag pans the frequency (with fling) or, on the spectrum
 * and vertically, the dB scale; pinch zooms the frequency or, on the
 * spectrum and vertically, the dB scale; double tap: whole span (and dB scale
 * fitted to the data); tap: cursor (tap it again to clear); long press and
 * drag: moves the band-pass, where there is one.
 */
@SuppressLint("ViewConstructor")
class SpectrumWaterfallView(ctx: Context, private val d: DisplayState) : View(ctx) {
    private val dp = resources.displayMetrics.density
    private val xr get() = d.xr
    private val yr get() = d.yr
    private val plot = RectF()

    // ---- what the screen sets
    var waterfall = false                             // false: spectrum
    var band: Pair<Double, Double>? = null            // band-pass region (Hz)
    var boundaries: List<Pair<Double, String>> = emptyList()
    var cursorX = Double.NaN
    var onCursor: (Double) -> Unit = {}               // NaN: cleared
    var onLongPressX: ((Double) -> Unit)? = null
    var onLongDragX: ((Double) -> Unit)? = null
    var onLongDragEnd: (() -> Unit)? = null

    // ---- paints
    private val text = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = 0xFFE0E0E0.toInt(); textSize = 11 * dp; setShadowLayer(3 * dp, 0f, 0f, Color.BLACK)
    }
    private val grid = Paint().apply { color = 0x26FFFFFF; strokeWidth = 1f }
    private val path = Path()
    private val fillPath = Path()
    private val line = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE; strokeWidth = 1.6f * dp; strokeJoin = Paint.Join.ROUND
    }
    private val halo = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE; strokeWidth = 4f * dp; color = 0x99000000.toInt(); strokeJoin = Paint.Join.ROUND
    }
    private val fill = Paint().apply { style = Paint.Style.FILL; color = 0x304FC3F7 }
    private val dotted = Paint().apply {
        color = 0x60FFFFFF; strokeWidth = 1f; pathEffect = DashPathEffect(floatArrayOf(3 * dp, 3 * dp), 0f)
    }
    private val bandFill = Paint().apply { color = 0x304FC3F7 }
    private val bandEdge = Paint().apply { color = 0xA04FC3F7.toInt(); strokeWidth = 1.5f * dp }
    private val cursorPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = CURSOR; strokeWidth = 1.5f * dp }
    private val label = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = Color.WHITE; textSize = 13 * dp }
    private val labelBg = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = 0xD0202020.toInt() }
    private val bm = Paint().apply { isFilterBitmap = false }
    private val src = Rect()
    private val dst = RectF()
    private var colMax = FloatArray(0)

    private val redraw: () -> Unit = { postInvalidateOnAnimation() }

    init {
        setBackgroundColor(0xFF000000.toInt())
        isHapticFeedbackEnabled = true
    }

    override fun onAttachedToWindow() {
        super.onAttachedToWindow()
        xr.listen(redraw)
        yr.listen(redraw)
    }

    override fun onDetachedFromWindow() {
        xr.unlisten(redraw)
        yr.unlisten(redraw)
        super.onDetachedFromWindow()
    }

    override fun onSizeChanged(w: Int, h: Int, ow: Int, oh: Int) {
        plot.set(0f, 22 * dp, w.toFloat(), h - 20 * dp)      // top: under the status line
    }

    private fun xToPx(x: Double) = (plot.left + (x - xr.lo) / xr.span * plot.width()).toFloat()
    private fun pxToX(px: Float) = xr.lo + (px - plot.left) / plot.width() * xr.span
    private fun yToPx(y: Double) = (plot.bottom - (y - yr.lo) / yr.span * plot.height()).toFloat()

    // ---- x limits: the data's extent, at least ~4 bins wide
    private fun extent(): Pair<Double, Double>? {
        val x = d.spec.x
        return if (x.size > 1) x[0] to x[x.size - 1] else null
    }

    private fun setX(a: Double, b: Double) {
        var lo = a
        var hi = b
        val e = extent()
        if (e != null) {
            val full = e.second - e.first
            val minSpan = max(full / d.spec.x.size * 8, 1.0)
            var span = (hi - lo).coerceIn(minSpan, full)
            val c = ((lo + hi) / 2).coerceIn(e.first + span / 2, e.second - span / 2)
            lo = c - span / 2
            hi = c + span / 2
        }
        xr.set(lo, hi)
    }

    private fun setY(a: Double, b: Double) {
        if (b - a in 5.0..300.0 && a > -250 && b < 80) yr.set(a, b)
    }

    // ---- gestures
    private var dragging = false
    private var scaleAxisY = false
    private val scroller = OverScroller(ctx)
    private var flingLast = 0

    private val scale = ScaleGestureDetector(ctx, object : ScaleGestureDetector.SimpleOnScaleGestureListener() {
        override fun onScaleBegin(g: ScaleGestureDetector): Boolean {
            scroller.forceFinished(true)
            scaleAxisY = !waterfall && g.currentSpanY > 1.3f * g.currentSpanX
            return true
        }

        override fun onScale(g: ScaleGestureDetector): Boolean {
            if (scaleAxisY) {
                val f = g.previousSpanY.toDouble() / max(g.currentSpanY, 1f)
                val c = yr.lo + (plot.bottom - g.focusY) / plot.height() * yr.span
                setY(c - (c - yr.lo) * f, c + (yr.hi - c) * f)
            } else {
                val f = g.previousSpanX.toDouble() / max(g.currentSpanX, 1f)
                val c = pxToX(g.focusX)
                setX(c - (c - xr.lo) * f, c + (xr.hi - c) * f)
            }
            return true
        }
    })

    private var panAxisY: Boolean? = null
    private val gestures = GestureDetector(ctx, object : GestureDetector.SimpleOnGestureListener() {
        override fun onDown(e: MotionEvent): Boolean {
            scroller.forceFinished(true)
            panAxisY = null
            return true
        }

        override fun onScroll(e1: MotionEvent?, e2: MotionEvent, dx: Float, dy: Float): Boolean {
            if (dragging || scale.isInProgress || e2.pointerCount > 1) return true
            if (panAxisY == null) panAxisY = !waterfall && abs(dy) > abs(dx)
            if (panAxisY == true) {
                val v = -dy / plot.height() * yr.span
                setY(yr.lo - v, yr.hi - v)
            } else {
                val v = dx / plot.width() * xr.span
                setX(xr.lo + v, xr.hi + v)
            }
            return true
        }

        override fun onFling(e1: MotionEvent?, e2: MotionEvent, vx: Float, vy: Float): Boolean {
            if (dragging || panAxisY != false || scale.isInProgress) return false
            flingLast = 0
            scroller.fling(0, 0, -vx.toInt(), 0, Int.MIN_VALUE / 2, Int.MAX_VALUE / 2, 0, 0)
            postInvalidateOnAnimation()
            return true
        }

        override fun onDoubleTap(e: MotionEvent): Boolean {
            d.fullSpan()
            if (!waterfall) d.fitY()
            return true
        }

        override fun onSingleTapConfirmed(e: MotionEvent): Boolean {
            val x = pxToX(e.x)
            // tap near the cursor: clear it
            val near = !cursorX.isNaN() && abs(xToPx(cursorX) - e.x) < 24 * dp
            onCursor(if (near) Double.NaN else x)
            return true
        }

        override fun onLongPress(e: MotionEvent) {
            val f = onLongPressX ?: return
            dragging = true
            performHapticFeedback(HapticFeedbackConstants.LONG_PRESS)
            f(pxToX(e.x))
        }
    })

    override fun computeScroll() {
        if (scroller.computeScrollOffset()) {
            val dx = scroller.currX - flingLast
            flingLast = scroller.currX
            val v = dx / plot.width() * xr.span
            val lo0 = xr.lo
            setX(xr.lo + v, xr.hi + v)
            if (xr.lo == lo0 && dx != 0) scroller.forceFinished(true)       // at the edge
            postInvalidateOnAnimation()
        }
    }

    @SuppressLint("ClickableViewAccessibility")
    override fun onTouchEvent(e: MotionEvent): Boolean {
        parent?.requestDisallowInterceptTouchEvent(true)
        if (dragging) {
            when (e.actionMasked) {
                MotionEvent.ACTION_MOVE -> onLongDragX?.invoke(pxToX(e.x))
                MotionEvent.ACTION_UP, MotionEvent.ACTION_CANCEL -> { dragging = false; onLongDragEnd?.invoke() }
            }
            return true
        }
        scale.onTouchEvent(e)
        gestures.onTouchEvent(e)
        return true
    }

    // ---- drawing
    override fun onDraw(c: Canvas) {
        if (waterfall) drawWaterfall(c)
        c.save()
        c.clipRect(plot)
        drawGrid(c)
        band?.let { (a, b) ->
            val l = xToPx(a)
            val r = xToPx(b)
            if (!waterfall) c.drawRect(l, plot.top, r, plot.bottom, bandFill)
            c.drawLine(l, plot.top, l, plot.bottom, bandEdge)
            c.drawLine(r, plot.top, r, plot.bottom, bandEdge)
        }
        text.textAlign = Paint.Align.LEFT
        for ((f, name) in boundaries) {
            if (f < xr.lo || f > xr.hi) continue
            val x = xToPx(f)
            c.drawLine(x, plot.top, x, plot.bottom, dotted)
            c.drawText(name, x + 3 * dp, plot.top + 30 * dp, text)
        }
        val s = d.spec
        if (!waterfall) {
            s.peak?.let { curve(c, s.x, it, PEAK_COLOR, false) }
            s.max?.let { curve(c, s.x, it, MAX_COLOR, false) }
            s.second?.let { curve(c, s.x, it, TRACE2, false) }
            s.mean?.let { curve(c, s.x, it, TRACE, true) }
        }
        c.restore()
        drawLabels(c)
        if (!waterfall) drawMarker(c)
        drawCursor(c)
    }

    private fun drawWaterfall(c: Canvas) {
        val wf = d.wf
        val b = wf.bitmap ?: return
        if (wf.cols <= 0 || wf.x1 <= wf.x0) return
        c.save()
        c.clipRect(plot)
        // the image spans wf.x0..wf.x1, as the desktop viewers' setRect
        val l = xToPx(wf.x0)
        val r = xToPx(wf.x1)
        val rowH = plot.height() / WATERFALL_ROWS
        val n1 = WATERFALL_ROWS - wf.top           // rows top..end, then 0..top: newest first
        src.set(0, wf.top, wf.cols, WATERFALL_ROWS)
        dst.set(l, plot.top, r, plot.top + n1 * rowH)
        c.drawBitmap(b, src, dst, bm)
        if (wf.top > 0) {
            src.set(0, 0, wf.cols, wf.top)
            dst.set(l, plot.top + n1 * rowH, r, plot.bottom)
            c.drawBitmap(b, src, dst, bm)
        }
        c.restore()
    }

    private fun drawGrid(c: Canvas) {
        for (v in ticks(xr.lo, xr.hi, max(2, (plot.width() / (90 * dp)).toInt()))) {
            val x = xToPx(v)
            c.drawLine(x, plot.top, x, plot.bottom, grid)
        }
        if (!waterfall) for (v in ticks(yr.lo, yr.hi, max(2, (plot.height() / (60 * dp)).toInt()))) {
            val y = yToPx(v)
            c.drawLine(plot.left, y, plot.right, y, grid)
        }
    }

    private fun drawLabels(c: Canvas) {
        // dB on the left, inside the plot
        text.textAlign = Paint.Align.LEFT
        if (!waterfall) for (v in ticks(yr.lo, yr.hi, max(2, (plot.height() / (60 * dp)).toInt()))) {
            val y = yToPx(v)
            if (y < plot.top + 12 * dp || y > plot.bottom - 2 * dp) continue
            c.drawText("%.0f".format(v), 4 * dp, y - 3 * dp, text)
        }
        // MHz below the plot
        val t = ticks(xr.lo, xr.hi, max(2, (plot.width() / (90 * dp)).toInt()))
        val step = if (t.size > 1) t[1] - t[0] else xr.span
        text.textAlign = Paint.Align.CENTER
        for (v in t) {
            val x = xToPx(v)
            if (x < 24 * dp || x > width - 24 * dp) continue
            c.drawText(fmtFreq(v, step), x, height - 5 * dp, text)
        }
        text.textAlign = Paint.Align.LEFT
        c.drawText(if (waterfall) "now" else "dBFS", 4 * dp, plot.top + 12 * dp, text)
        text.textAlign = Paint.Align.RIGHT
        c.drawText("MHz", width - 4 * dp, height - 5 * dp, text)
    }

    private fun chip(c: Canvas, s: String, cx: Float, y: Float, color: Int = Color.WHITE) {
        val w = label.measureText(s)
        val x0 = (cx - w / 2).coerceIn(plot.left + 4 * dp, plot.right - w - 4 * dp)
        val top = y - 15 * dp
        c.drawRoundRect(x0 - 6 * dp, top, x0 + w + 6 * dp, y + 6 * dp, 6 * dp, 6 * dp, labelBg)
        label.color = color
        c.drawText(s, x0, y, label)
    }

    private fun drawMarker(c: Canvas) {
        val s = d.spec
        if (s.markerX.isNaN() || s.markerText.isEmpty() || s.markerX !in xr.lo..xr.hi) return
        val px = xToPx(s.markerX)
        val py = yToPx(s.markerY.toDouble()).coerceIn(plot.top + 40 * dp, plot.bottom)
        label.color = Color.WHITE
        c.drawCircle(px, py, 3.5f * dp, label)
        chip(c, s.markerText, px, py - 10 * dp)
    }

    private fun drawCursor(c: Canvas) {
        val s = d.spec
        val m = s.mean ?: return
        if (cursorX.isNaN() || s.x.isEmpty() || cursorX !in xr.lo..xr.hi) return
        val i = nearestIndex(s.x, cursorX)
        if (i < 0 || i >= m.size) return
        val px = xToPx(cursorX)
        c.drawLine(px, plot.top, px, plot.bottom, cursorPaint)
        val v = m[i]
        if (!v.isNaN() && !waterfall) c.drawCircle(px, yToPx(v.toDouble()), 4 * dp, cursorPaint)
        var txt = "%.4f MHz  %.1f dBFS".format(s.x[i] / 1e6, v)
        if (!s.markerX.isNaN() && !s.markerY.isNaN() && !v.isNaN())
            txt += "  (Δ %+.1f dB, %+.3f MHz)".format(v - s.markerY, (s.x[i] - s.markerX) / 1e6)
        chip(c, txt, px, plot.bottom - 10 * dp, CURSOR)
    }

    /** One curve, peak-decimated to the pixel columns; NaN breaks the line. */
    private fun curve(c: Canvas, x: DoubleArray, y: FloatArray, color: Int, filled: Boolean) {
        val n = min(x.size, y.size)
        if (n == 0) return
        path.reset()
        fillPath.reset()
        var i0 = nearestIndex(x, xr.lo)
        if (i0 > 0) i0--
        val w = plot.width().toInt() + 2
        if (colMax.size < w) colMax = FloatArray(w)
        var visible = 0
        run { var k = i0; while (k < n && x[k] <= xr.hi) k++; visible = k - i0 }
        var pen = false
        var firstX = 0f
        var lastX = 0f
        fun point(px: Float, py: Float) {
            if (pen) path.lineTo(px, py) else path.moveTo(px, py)
            if (filled) {
                if (!pen) { fillPath.moveTo(px, plot.bottom); firstX = px }
                fillPath.lineTo(px, py)
                lastX = px
            }
            pen = true
        }
        fun breakLine() {
            if (pen && filled) { fillPath.lineTo(lastX, plot.bottom); fillPath.lineTo(firstX, plot.bottom); fillPath.close() }
            pen = false
        }
        if (visible > w) {
            colMax.fill(Float.NaN, 0, w)
            var i = i0
            while (i < n && x[i] <= xr.hi) {
                val px = (xToPx(x[i]) - plot.left).toInt().coerceIn(0, w - 1)
                val v = y[i]
                if (!v.isNaN() && (colMax[px].isNaN() || v > colMax[px])) colMax[px] = v
                i++
            }
            for (px in 0 until w) {
                val v = colMax[px]
                if (v.isNaN()) { breakLine(); continue }
                point(plot.left + px, yToPx(v.toDouble()))
            }
        } else {
            var i = i0
            while (i < n) {
                val v = y[i]
                if (v.isNaN()) breakLine() else point(xToPx(x[i]), yToPx(v.toDouble()))
                if (x[i] > xr.hi) break
                i++
            }
        }
        breakLine()
        if (filled) c.drawPath(fillPath, fill)
        c.drawPath(path, halo)
        line.color = color
        c.drawPath(path, line)
    }
}
