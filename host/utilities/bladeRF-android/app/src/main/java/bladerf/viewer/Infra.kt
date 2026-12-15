package bladerf.viewer

import android.app.PendingIntent
import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.content.SharedPreferences
import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbDeviceConnection
import android.hardware.usb.UsbManager
import android.os.Build
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Job
import kotlinx.coroutines.launch
import kotlinx.coroutines.sync.Mutex
import kotlinx.coroutines.sync.withLock
import androidx.compose.runtime.MutableState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import java.io.File
import kotlin.properties.ReadWriteProperty
import kotlin.reflect.KProperty

/** Serializes start / stop of the acquisition (one device). */
class Engine(val ctx: Context, val usb: UsbLink, val scope: CoroutineScope) {
    private val mutex = Mutex()
    /** an exception of the last start / stop, shown by the screen */
    var error by mutableStateOf<String?>(null)

    fun run(block: suspend () -> Unit): Job = scope.launch {
        mutex.withLock {
            try {
                block()
            } catch (e: kotlinx.coroutines.CancellationException) {
                throw e
            } catch (e: Throwable) {
                CrashLog.record("start / stop", e)
                error = e.stackTraceToString()
            }
        }
    }
}

// ---------------------------------------------------------------------------
// USB: the bladeRF through UsbManager (an app cannot open /dev/bus/usb
// itself). The connection stays open while the app runs; its file descriptor
// goes to libbladeRF (bladerf_set_android_usb_fd) for every open.
// ---------------------------------------------------------------------------
class UsbLink(private val ctx: Context) {
    private val manager = ctx.getSystemService(UsbManager::class.java)
    private val action = ctx.packageName + ".USB_PERMISSION"
    private var connection: UsbDeviceConnection? = null
    private var device: UsbDevice? = null
    private var waiting: (() -> Unit)? = null
    var state by mutableStateOf("")
        private set
    /** called when the device goes away (stop the acquisition first) */
    var onDetached: () -> Unit = {}

    private val receiver = object : BroadcastReceiver() {
        override fun onReceive(c: Context, intent: Intent) {
            when (intent.action) {
                action -> {
                    val cb = waiting
                    waiting = null
                    if (intent.getBooleanExtra(UsbManager.EXTRA_PERMISSION_GRANTED, false)) {
                        state = "permission granted"
                        cb?.invoke()
                    } else {
                        state = "USB permission denied"
                    }
                }
                UsbManager.ACTION_USB_DEVICE_DETACHED -> {
                    if (bladeRF(deviceExtra(intent))) {
                        onDetached()
                        close()
                        state = "bladeRF disconnected"
                    }
                }
            }
        }
    }

    init {
        val f = IntentFilter().apply {
            addAction(action)
            addAction(UsbManager.ACTION_USB_DEVICE_DETACHED)
        }
        if (Build.VERSION.SDK_INT >= 33) ctx.registerReceiver(receiver, f, Context.RECEIVER_NOT_EXPORTED)
        else @Suppress("UnspecifiedRegisterReceiverFlag") ctx.registerReceiver(receiver, f)
    }

    fun release() {
        ctx.unregisterReceiver(receiver)
        close()
    }

    @Suppress("DEPRECATION")
    private fun deviceExtra(i: Intent): UsbDevice? =
        if (Build.VERSION.SDK_INT >= 33) i.getParcelableExtra(UsbManager.EXTRA_DEVICE, UsbDevice::class.java)
        else i.getParcelableExtra(UsbManager.EXTRA_DEVICE)

    private fun bladeRF(d: UsbDevice?) = d != null && d.vendorId == VID && d.productId in PIDS

    fun close() {
        connection?.close()
        connection = null
        device = null
    }

    /** The open connection's file descriptor, or null: then `then` runs once
     *  the user has granted the permission (state tells what is missing). */
    fun fd(then: () -> Unit): Int? {
        connection?.let { return it.fileDescriptor }
        val d = manager.deviceList.values.firstOrNull { bladeRF(it) }
        if (d == null) {
            state = "no bladeRF: connect it to the USB-C port (OTG)"
            return null
        }
        if (!manager.hasPermission(d)) {
            state = "waiting for USB permission"
            waiting = then
            val pi = PendingIntent.getBroadcast(ctx, 0, Intent(action).setPackage(ctx.packageName),
                PendingIntent.FLAG_MUTABLE or PendingIntent.FLAG_UPDATE_CURRENT)
            manager.requestPermission(d, pi)
            return null
        }
        val c = manager.openDevice(d)
        if (c == null) {
            state = "could not open the bladeRF"
            return null
        }
        connection = c
        device = d
        state = "bladeRF ${d.serialNumber ?: ""}".trim()
        return c.fileDescriptor
    }

    companion object {
        const val VID = 0x2cf0
        val PIDS = setOf(0x5250, 0x5246)
    }
}

// ---------------------------------------------------------------------------
// Bundled FPGA images (assets/fpga, see app/build.gradle.kts), copied to the
// app's files once per APK: libbladeRF loads from a path.
// ---------------------------------------------------------------------------
object Bitstreams {
    fun sources(ctx: Context): String =
        ctx.assets.open("fpga/sources.txt").bufferedReader().readText().trim()

    /** Path of <rev>xA9.rbf (rev: fft, scanfft); blocking, call off the main thread. */
    fun path(ctx: Context, rev: String): String {
        val dir = File(ctx.filesDir, "fpga").apply { mkdirs() }
        val out = File(dir, "${rev}xA9.rbf")
        val stamp = File(dir, "$rev.stamp")
        val src = sources(ctx)
        if (!out.isFile || !stamp.isFile || stamp.readText() != src) {
            ctx.assets.open("fpga/${rev}xA9.rbf").use { i -> out.outputStream().use { i.copyTo(it) } }
            stamp.writeText(src)
        }
        return out.absolutePath
    }
}

// ---------------------------------------------------------------------------
// Settings that survive a restart of the app: Compose state backed by
// SharedPreferences.
// ---------------------------------------------------------------------------
class Prefs(ctx: Context, name: String) {
    val sp: SharedPreferences = ctx.getSharedPreferences(name, Context.MODE_PRIVATE)

    inner class Pref<T>(private val key: String, default: T, private val get: (SharedPreferences, String, T) -> T,
                        private val put: (SharedPreferences.Editor, String, T) -> Unit) : ReadWriteProperty<Any?, T> {
        val state: MutableState<T> = mutableStateOf(get(sp, key, default))
        override fun getValue(thisRef: Any?, property: KProperty<*>): T = state.value
        override fun setValue(thisRef: Any?, property: KProperty<*>, value: T) {
            state.value = value
            sp.edit().also { put(it, key, value) }.apply()
        }
    }

    fun bool(key: String, d: Boolean) = Pref(key, d, { s, k, v -> s.getBoolean(k, v) }, { e, k, v -> e.putBoolean(k, v) })
    fun int(key: String, d: Int) = Pref(key, d, { s, k, v -> s.getInt(k, v) }, { e, k, v -> e.putInt(k, v) })
    fun double(key: String, d: Double) = Pref(key, d,
        { s, k, v -> java.lang.Double.longBitsToDouble(s.getLong(k, java.lang.Double.doubleToRawLongBits(v))) },
        { e, k, v -> e.putLong(k, java.lang.Double.doubleToRawLongBits(v)) })
    fun string(key: String, d: String) = Pref(key, d, { s, k, v -> s.getString(k, v) ?: v }, { e, k, v -> e.putString(k, v) })
}
