package bladerf.viewer

import android.content.Context
import android.os.Build
import java.io.File

/** Crash record: Java exceptions (uncaught handler) and native crashes
 *  (crash.cpp) go to one file, shown at the next start. With the bladeRF in
 *  the phone's only USB port, adb logcat is usually out of reach. */
object CrashLog {
    private lateinit var file: File

    fun install(ctx: Context) {
        file = File(ctx.filesDir, "crash.txt")
        // libbladeRF looks for its files under $HOME, which an app does not have
        if (System.getenv("HOME").isNullOrEmpty())
            runCatching { android.system.Os.setenv("HOME", ctx.filesDir.absolutePath, true) }
        val prev = Thread.getDefaultUncaughtExceptionHandler()
        Thread.setDefaultUncaughtExceptionHandler { t, e ->
            runCatching { file.appendText(header() + "Java exception in thread ${t.name}:\n" + e.stackTraceToString() + "\n") }
            prev?.uncaughtException(t, e)
        }
        runCatching { Native.crashFile(file.absolutePath) }.onFailure { e ->
            // the native library itself did not load: that is the report
            file.appendText(header() + "native library: " + e.stackTraceToString() + "\n")
        }
    }

    private fun header() = "---- ${java.util.Date()} | ${Build.MANUFACTURER} ${Build.MODEL}, Android ${Build.VERSION.RELEASE} " +
        "(API ${Build.VERSION.SDK_INT})\n"

    /** A caught error, recorded the same way (the app keeps running). */
    fun record(what: String, e: Throwable) {
        runCatching { file.appendText(header() + "$what:\n" + e.stackTraceToString() + "\n") }
    }

    /** The report of the last crash, or null; cleared once read. */
    fun take(): String? {
        if (!file.isFile) return null
        val s = file.readText().trim()
        file.delete()
        return s.ifEmpty { null }
    }
}
