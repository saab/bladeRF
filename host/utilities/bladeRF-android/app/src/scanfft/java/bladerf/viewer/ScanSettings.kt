package bladerf.viewer

import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Modifier
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp

@Composable
fun ScanSettings(m: ScanModel, onMeasureSpurs: () -> Unit, sources: String) {
    Column {
        PresetRow(SCAN_PRESETS.map { it.name }, m.presetIdx, SCAN_PRESETS.getOrNull(m.presetIdx)?.desc ?: "") {
            m.applyPreset(it)
        }
        Section("Range") {
            NumberRow("Start", m.faMHz, "MHz", 1, 70.0, 6000.0) { v -> m.changed { m.faMHz = v } }
            NumberRow("Stop", m.fbMHz, "MHz", 1, 70.0, 6000.0) { v -> m.changed { m.fbMHz = v } }
            NumberRow("Hop step", m.stepMHz, "MHz", 2, 1.0, 61.44,
                help = "Each hop shows its own step around its LO. Up to 8 hops use the fast preload mode.") { v ->
                m.changed { m.stepMHz = v }
            }
            SwitchRow("Align bins to clock spurs", m.align,
                help = "Hop centres on multiples of rate/64, the step rounded up: every multiple of the 38.4 MHz " +
                    "reference falls on an FFT bin centre.") { v -> m.changed { m.align = v } }
            DropRow("Sample rate", SCAN_RATES, m.rate, { "%g MSPS".format(it / 1e6) }) { v -> m.changed { m.rate = v } }
        }
        Section("Timing") {
            SwitchRow("Fastest (dwell per hop)", m.fast,
                help = "Each hop lasts its settling time plus the FFT window, or as long as loading the next LO " +
                    "profile takes. On a USB 2 link every dwell is lengthened to fit the link.") { v -> m.changed { m.fast = v } }
            NumberRow("Dwell", m.dwellUs, "us", 1, 5.0, 100000.0, enabled = !m.fast,
                help = "Time per hop: the hop sequence takes ~23 us, or ~3 us with up to 8 hops.") { v ->
                m.changed { m.dwellUs = v }
            }
            NumberRow("Settling", m.settleUs, "us", 1, 0.0, 10000.0,
                help = "Dropped after each hop while the LO settles, before the FFT window.") { v ->
                m.changed { m.settleUs = v }
            }
            Buttons("Recalibrate" to { m.recalibrate() })
            Help("Measure the fast lock profiles again (they drift with temperature), then restart the scan.")
        }
        Section("Radio and FFT") {
            SliderRow("RX gain", m.gain, -15..60, " dB") { m.setGainV(it) }
            SwitchRow("Bypass AD9361 RX FIR", m.rxFir) { v -> m.changed { m.rxFir = v } }
            DropRow("FFT size", SIZES, m.nfft, { "$it" }) { m.setFft(n = it) }
            SwitchRow("Blackman-Harris window", m.window,
                help = "Off: rectangular window. Leaks around strong signals, but with aligned bins a clock spur " +
                    "stays in one bin.") { m.setFft(w = it) }
            DropRow("FFTs per hop", listOf(0, 1, 2, 4, 8), m.framesSel, { if (it == 0) "all that fit" else "$it" }) {
                m.setFft(fr = it)
            }
        }
        DisplaySettings(m.display, false, onMeasureSpurs,
            "Every hop has its LO/DC residue in its middle: fill those bins from their neighbours.")
        Section("Info") {
            Text(m.info(), fontSize = 13.sp)
            Text("Bundled FPGA images: $sources", fontSize = 12.sp, color = Muted, modifier = Modifier.padding(top = 6.dp))
        }
    }
}

/** Bottom bar: preset, range, gain, FFT size. */
@Composable
fun ScanQuickControls(m: ScanModel) {
    QuickChip("Preset", if (m.presetIdx < 0) "Custom" else SCAN_PRESETS[m.presetIdx].name.substringBefore(" (")) {
        SCAN_PRESETS.forEachIndexed { i, p ->
            androidx.compose.material3.TextButton(onClick = { m.applyPreset(i) }, modifier = Modifier.fillMaxWidth()) {
                Column(Modifier.fillMaxWidth()) {
                    Text(p.name, fontSize = 15.sp)
                    Text(p.desc, fontSize = 12.sp, color = Muted)
                }
            }
        }
    }
    QuickChip("Range", "%.0f–%.0f MHz".format(m.faMHz, m.fbMHz)) {
        NumberRow("Start", m.faMHz, "MHz", 1, 70.0, 6000.0) { v -> m.changed { m.faMHz = v } }
        NumberRow("Stop", m.fbMHz, "MHz", 1, 70.0, 6000.0) { v -> m.changed { m.fbMHz = v } }
        NumberRow("Hop step", m.stepMHz, "MHz", 2, 1.0, 61.44) { v -> m.changed { m.stepMHz = v } }
        Help(m.info())
    }
    QuickChip("Gain", "${m.gain} dB") {
        SliderRow("RX gain", m.gain, -15..60, " dB") { m.setGainV(it) }
        StepRow(listOf(-10.0, -1.0, 1.0, 10.0), "dB") { m.setGainV((m.gain + it.toInt()).coerceIn(-15, 60)) }
    }
    QuickChip("FFT", "${m.nfft}") {
        ChoiceRow(SIZES, m.nfft, { "$it" }) { m.setFft(n = it) }
        Help("Bin width %.1f kHz.".format(m.rate / m.nfft / 1e3))
    }
}
