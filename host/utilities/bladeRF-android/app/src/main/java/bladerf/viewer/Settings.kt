package bladerf.viewer

import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.padding
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Modifier
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp

// The settings sheets: the controls of the desktop viewers' settings column,
// grouped into sections.

val SIZES = (6..12).map { 1 shl it }

@Composable
fun PresetRow(names: List<String>, idx: Int, desc: String, onSelect: (Int) -> Unit) {
    DropRow("Preset", listOf(-1) + names.indices.toList(), idx, { if (it < 0) "Custom" else names[it] },
        help = desc) { if (it >= 0) onSelect(it) }
}

@Composable
fun DisplaySettings(d: DisplayState, fullSpanMode: Boolean, onMeasureSpurs: () -> Unit, loHelp: String) {
    Section("Display") {
        SliderRow("Smoothing", d.avg, 0..95) { d.avg = it }
        SwitchRow("Peak hold", d.hold, help = "Strongest FFT frame of each bin since the last reset.") { d.hold = it }
        SwitchRow("Max per update", d.showMax, help = "Strongest FFT frame of each bin since the last screen update.") { d.showMax = it }
        SwitchRow("Hide LO leakage", d.hideLo, help = loHelp) { d.hideLo = it }
        SwitchRow("Hide clock spurs", d.hideSpurs,
            help = "Fill the bins at multiples of 38.4 MHz (the board's reference clock) from their neighbours. " +
                "Cosmetic: a signal on such a bin is hidden too.") { d.hideSpurs = it }
        SwitchRow("Subtract spur map", d.subSpurs,
            help = "Subtract the spur power measured with the input terminated, so a signal on a spur shows as " +
                "what is above it. Needs a map for these settings.") { d.subSpurs = it }
        Buttons("Reset peak" to { d.reset(); d.repaint() }, "Measure spur map…" to onMeasureSpurs)
        DropRow("Waterfall", listOf(0, 1), d.wfSrc, { if (it == 0) "Mean" else "Peak" },
            help = "Mean: average power per update. Peak: strongest frame per update, shows short bursts.") { d.wfSrc = it }
        val modes = if (fullSpanMode) listOf(WFC_AUTO, WFC_MANUAL, WFC_FULL) else listOf(WFC_AUTO, WFC_MANUAL)
        DropRow("Colors", modes, d.wfcMode, { listOf("Auto", "Manual", "Full span")[it] },
            help = if (fullSpanMode) "Auto: from the noise floor up 60 dB; with the band-pass on, the noise floor " +
                "and peak inside the pass band. Full span: as Auto without the band-pass."
            else "Auto: from the noise floor up 60 dB. Manual: the limits below.") { d.wfcMode = it; d.repaint() }
        val manual = d.wfcMode == WFC_MANUAL
        NumberRow("Color min", d.wfcMin, "dBFS", 1, -200.0, 50.0, enabled = manual) { d.wfcEdited(it, d.wfcMax, true) }
        NumberRow("Color max", d.wfcMax, "dBFS", 1, -200.0, 50.0, enabled = manual) { d.wfcEdited(d.wfcMin, it, false) }
        Buttons("Fit colors" to { d.fitColors() })
        Help("Fit colors takes the automatic limits in use now and holds them (Manual).")
    }
}

