package bladerf.viewer

import android.content.ClipData
import android.content.ClipboardManager
import android.content.Context
import android.os.Bundle
import android.view.WindowManager
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.compose.foundation.clickable
import androidx.compose.material3.FilledTonalButton
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.PaddingValues
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.safeDrawingPadding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.ExperimentalMaterial3Api
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.ModalBottomSheet
import androidx.compose.material3.Surface
import androidx.compose.material3.Tab
import androidx.compose.material3.TabRow
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.material3.darkColorScheme
import androidx.compose.material3.rememberModalBottomSheetState
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.compose.ui.viewinterop.AndroidView
import androidx.core.view.WindowCompat
import androidx.core.view.WindowInsetsCompat
import androidx.core.view.WindowInsetsControllerCompat
import androidx.lifecycle.lifecycleScope
import kotlinx.coroutines.delay

/** What the shared screen needs from an app's model (FftModel, ScanModel). */
interface Viewer {
    val display: DisplayState
    val running: Boolean
    val status: String
    val statusLong: String
    val info: String
    /** gain table / RX band boundaries drawn on the spectrum */
    val boundaries: List<Pair<Double, String>> get() = emptyList()
    /** band-pass region (Hz), drawn on the spectrum, or null */
    val band: Pair<Double, Double>? get() = null
    /** the band-pass can be moved by long-press and drag: to this centre (Hz) */
    val bandMovable: Boolean get() = false
    fun moveBand(center: Double) {}
    /** "Center here" on the cursor: retune to this frequency (Hz) */
    val canTune: Boolean get() = false
    fun tuneTo(f: Double) {}
    fun toggle()
    fun start()
    fun stop()
    fun tick()
    fun shutdown()

    @Composable
    fun Settings(onMeasureSpurs: () -> Unit)

    /** The bottom bar's quick controls (QuickChip each). */
    @Composable
    fun QuickControls()
}

/** The activity of both apps: the model comes from `create`. */
abstract class ViewerActivity : ComponentActivity() {
    private lateinit var usb: UsbLink
    private lateinit var viewer: Viewer
    private lateinit var engine: Engine

    abstract fun create(engine: Engine): Viewer

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        CrashLog.install(applicationContext)
        val crash = CrashLog.take()
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        // full screen: the system bars come back with a swipe from the edge
        WindowCompat.setDecorFitsSystemWindows(window, false)
        WindowCompat.getInsetsController(window, window.decorView).apply {
            hide(WindowInsetsCompat.Type.systemBars())
            systemBarsBehavior = WindowInsetsControllerCompat.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE
        }
        usb = UsbLink(this)
        engine = Engine(applicationContext, usb, lifecycleScope)
        viewer = create(engine)
        usb.onDetached = { viewer.stop() }
        setContent {
            MaterialTheme(colorScheme = darkColorScheme(
                primary = Color(0xFF4FC3F7), secondary = Color(0xFFFFB74D),
                background = Color(0xFF121212), surface = Color(0xFF1C1C1C))) {
                ViewerApp(viewer, engine, crash)
            }
        }
    }

    override fun onDestroy() {
        viewer.shutdown()
        usb.release()
        super.onDestroy()
    }
}

@OptIn(ExperimentalMaterial3Api::class)
@Composable
fun ViewerApp(v: Viewer, engine: Engine, crash0: String?) {
    val usb = engine.usb
    var settings by remember { mutableStateOf(false) }
    var details by remember { mutableStateOf(false) }
    var askSpurs by remember { mutableStateOf(false) }
    var cursor by remember { mutableStateOf(Double.NaN) }
    var tab by androidx.compose.runtime.saveable.rememberSaveable { mutableStateOf(0) }    // 0 spectrum, 1 waterfall
    var crash by remember { mutableStateOf(crash0) }
    var appError by remember { mutableStateOf<String?>(null) }
    val d = v.display

    // update loop, 25 Hz. An exception here stops the acquisition and is
    // shown (and recorded) instead of closing the app.
    LaunchedEffect(Unit) {
        while (true) {
            try {
                v.tick()
            } catch (e: Throwable) {
                CrashLog.record("update loop", e)
                appError = e.stackTraceToString()
                runCatching { v.stop() }
            }
            delay(40)
        }
    }

    Surface(Modifier.fillMaxSize(), color = Color.Black) {
        Column(Modifier.fillMaxSize().safeDrawingPadding()) {
            Box(Modifier.weight(1f).fillMaxWidth()) {
                PlotView(v, tab == 1, cursor, { cursor = it }, Modifier.fillMaxSize())
                // status, over the top of the plot; tap for details
                val note = usb.state.takeIf { !v.running && it.isNotEmpty() }
                Column(Modifier.align(Alignment.TopStart).fillMaxWidth()
                    .background(Color(if (details) 0xE0101010 else 0x80101010))
                    .clickable { details = !details }.padding(start = 10.dp, end = 10.dp, top = 3.dp, bottom = 3.dp)) {
                    Text(listOfNotNull(v.status, note, d.spurNote.ifEmpty { null }).joinToString(" | "),
                        fontSize = 12.sp, maxLines = if (details) 10 else 1, overflow = TextOverflow.Ellipsis,
                        color = if (v.status.startsWith("ERROR")) Color(0xFFE57373) else Color(0xFFDDDDDD))
                    if (details) {
                        Text(v.statusLong, fontSize = 11.sp, color = Muted)
                        Text(v.info, fontSize = 11.sp, color = Muted)
                        Text("Drag: pan (sideways) or dB (up/down, spectrum) · pinch: zoom · double tap: whole span · " +
                            "tap: cursor" + (if (v.bandMovable) " · long press + drag: move the band-pass" else ""),
                            fontSize = 11.sp, color = Muted)
                    }
                }
                // cursor actions
                if (!cursor.isNaN()) {
                    Row(Modifier.align(Alignment.TopEnd).padding(top = 26.dp, end = 6.dp),
                        horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                        if (v.canTune) SmallAction("Center here") { v.tuneTo(cursor); cursor = Double.NaN }
                        SmallAction("Clear cursor") { cursor = Double.NaN }
                    }
                }
            }
            TabRow(selectedTabIndex = tab, containerColor = Color(0xFF161616)) {
                Tab(tab == 0, { tab = 0 }, text = { Text("Spectrum", fontSize = 15.sp) })
                Tab(tab == 1, { tab = 1 }, text = { Text("Waterfall", fontSize = 15.sp) })
            }
            // bottom bar: settings, quick controls, start / stop
            Row(Modifier.fillMaxWidth().background(Color(0xFF161616)).padding(horizontal = 6.dp, vertical = 6.dp),
                verticalAlignment = Alignment.CenterVertically) {
                FilledTonalButton(onClick = { settings = true }, contentPadding = PaddingValues(horizontal = 12.dp)) {
                    Text("☰", fontSize = 18.sp)
                }
                Spacer(Modifier.width(6.dp))
                Row(Modifier.weight(1f).horizontalScroll(rememberScrollState()), verticalAlignment = Alignment.CenterVertically) {
                    v.QuickControls()
                }
                Spacer(Modifier.width(6.dp))
                Button(onClick = { v.toggle() }, modifier = Modifier.height(52.dp),
                    colors = if (v.running) ButtonDefaults.buttonColors(containerColor = Color(0xFFE57373))
                    else ButtonDefaults.buttonColors()) {
                    Text(if (v.running) "Stop" else "Start", fontSize = 17.sp, fontWeight = FontWeight.Bold)
                }
            }
        }

        if (settings) {
            ModalBottomSheet(onDismissRequest = { settings = false },
                sheetState = rememberModalBottomSheetState(skipPartiallyExpanded = true)) {
                Column(Modifier.verticalScroll(rememberScrollState()).padding(horizontal = 16.dp).padding(bottom = 32.dp)) {
                    v.Settings { askSpurs = true }
                }
            }
        }
        if (askSpurs) {
            AlertDialog(onDismissRequest = { askSpurs = false }, title = { Text("Spur map") },
                text = { Text("Replace the antenna with a 50 ohm load (or terminate the RX input), then press OK.\n\n" +
                    "The spectrum is averaged for ${SPUR_CAL_S.toInt()} s at the current settings (frequency, sample rate, " +
                    "FFT size, gain, ...); a map is needed for each such setting.") },
                confirmButton = { TextButton({
                    askSpurs = false
                    settings = false
                    d.startSpurMap()
                    if (!v.running) v.start()
                }) { Text("OK") } },
                dismissButton = { TextButton({ askSpurs = false }) { Text("Cancel") } })
        }
        d.spurMessage?.let { msg ->
            AlertDialog(onDismissRequest = { d.spurMessage = null }, title = { Text("Spur map") },
                text = { Text(msg) }, confirmButton = { TextButton({ d.spurMessage = null }) { Text("OK") } })
        }
        val report = crash ?: appError ?: engine.error
        if (report != null) {
            ReportDialog(if (crash != null) "The app crashed last time" else "Error", report) {
                when {
                    crash != null -> crash = null
                    appError != null -> appError = null
                    else -> engine.error = null
                }
            }
        }
    }
}

@Composable
private fun ReportDialog(title: String, report: String, dismiss: () -> Unit) {
    val ctx = androidx.compose.ui.platform.LocalContext.current
    AlertDialog(onDismissRequest = dismiss, title = { Text(title) },
        text = {
            Text(report, fontSize = 10.sp, fontFamily = FontFamily.Monospace, lineHeight = 12.sp,
                modifier = Modifier.verticalScroll(rememberScrollState()))
        },
        confirmButton = {
            TextButton({
                val cm = ctx.getSystemService(Context.CLIPBOARD_SERVICE) as ClipboardManager
                cm.setPrimaryClip(ClipData.newPlainText("bladeRF crash report", report))
                dismiss()
            }) { Text("Copy and close") }
        },
        dismissButton = { TextButton(dismiss) { Text("Close") } })
}

@Composable
private fun SmallAction(text: String, onClick: () -> Unit) {
    FilledTonalButton(onClick = onClick, contentPadding = PaddingValues(horizontal = 12.dp, vertical = 0.dp),
        modifier = Modifier.height(34.dp)) { Text(text, fontSize = 13.sp) }
}

/** The spectrum or waterfall tab, with the band-pass drag and the cursor. */
@Composable
fun PlotView(v: Viewer, waterfall: Boolean, cursor: Double, setCursor: (Double) -> Unit, modifier: Modifier) {
    val d = v.display
    val version = d.version
    var dragBand by remember { mutableStateOf<Pair<Double, Double>?>(null) }
    val band = dragBand ?: v.band
    AndroidView(factory = { ctx -> SpectrumWaterfallView(ctx, d) }, update = { sv ->
        sv.waterfall = waterfall
        sv.band = band
        sv.boundaries = v.boundaries
        sv.cursorX = cursor
        sv.onCursor = setCursor
        if (v.bandMovable) {
            // long-press and drag: move the pass band (applied on release)
            val shift = { x: Double -> v.band?.let { (a, b) -> dragBand = (x - (b - a) / 2) to (x + (b - a) / 2) } }
            sv.onLongPressX = { shift(it) }
            sv.onLongDragX = { shift(it) }
            sv.onLongDragEnd = {
                dragBand?.let { (a, b) -> v.moveBand((a + b) / 2) }
                dragBand = null
            }
        } else sv.onLongPressX = null
        sv.tag = version
        sv.invalidate()
    }, modifier = modifier)
}
