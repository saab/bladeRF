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
fun FftSettings(m: FftModel, onMeasureSpurs: () -> Unit, sources: String) {
    Column {
        PresetRow(FFT_PRESETS.map { it.name }, m.presetIdx, FFT_PRESETS.getOrNull(m.presetIdx)?.desc ?: "") {
            m.applyPreset(it)
        }
        Section("Radio") {
            DropRow("Mode", listOf(false, true), m.oversample, { if (it) "Oversample (8-bit)" else "Normal (16-bit)" }) {
                m.setMode(it)
            }
            DropRow("Sample rate", m.rates, m.rate, { "%g MSPS".format(it / 1e6) }) { m.setRateV(it) }
            DropRow("Channels", listOf(1, 2), if (m.oversample) 1 else m.nch, { if (it == 1) "1 (RX1)" else "2 (MIMO)" },
                enabled = !m.oversample) { m.setNchV(it) }
            NumberRow("Center frequency", m.freqMHz, "MHz", 3, 70.0, 6000.0) { m.setFreq(it) }
            SwitchRow("Align bins to clock spurs", m.align,
                help = "Tune to the nearest multiple of rate/64: every multiple of the 38.4 MHz reference then " +
                    "falls exactly on an FFT bin centre. Not every rate allows it.") { m.setAlignV(it) }
            SliderRow("RX gain", m.gain, -15..60, " dB") { m.setGainV(it) }
            SwitchRow("Bypass AD9361 RX FIR", m.rxFir,
                help = "libbladeRF's default RX FIR (DEC1) lifts the band edges by 4-6 dB. Bypassed, the band is " +
                    "flat within 1.5 dB. Restored at stop.") { m.setRxFirV(it) }
        }
        Section("FFT") {
            DropRow("FFT size", SIZES, m.nfft, { "$it" }) { m.setFft(n = it) }
            SwitchRow("Blackman-Harris window", m.window) { m.setFft(w = it) }
            DropRow("Frame decimation", (0..3).toList(), m.decim, { "keep 1/${1 shl (2 * it)}" },
                help = "The USB link may force more decimation (see the info below).") { m.setFft(d = it) }
        }
        Section("Band-pass (FPGA, before the FFT)") {
            SwitchRow("Band-pass", m.bpfOn,
                help = "Long-press the spectrum and drag to move the pass band.") { m.setBpf(on = it) }
            NumberRow("Offset", m.bpfOffMHz, "MHz", 3, -61.44, 61.44, enabled = m.bpfOn) { m.setBpf(offMHz = it) }
            NumberRow("Width", m.bpfBwMHz, "MHz", 3, 0.01, 122.88, enabled = m.bpfOn) { m.setBpf(bwMHz = it) }
        }
        DisplaySettings(m.display, true, onMeasureSpurs, "Fill the LO / DC residue in the middle of the band from its neighbours.")
        Section("Info") {
            Text(m.info.ifEmpty { m.idleInfo() }, fontSize = 13.sp)
            Text("Bundled FPGA images: $sources", fontSize = 12.sp, color = Muted, modifier = Modifier.padding(top = 6.dp))
        }
    }
}


/** Bottom bar: frequency, rate, gain, FFT size, band-pass. */
@Composable
fun FftQuickControls(m: FftModel) {
    QuickChip("Frequency", "%.3f MHz".format(m.center() / 1e6)) {
        NumberRow("Center frequency", m.freqMHz, "MHz", 3, 70.0, 6000.0) { m.setFreq(it) }
        StepRow(listOf(-10.0, -1.0, -0.1, 0.1, 1.0, 10.0), "MHz") {
            m.setFreq((m.freqMHz + it).coerceIn(70.0, 6000.0))
        }
        StepRow(listOf(-1.0, -0.5, 0.5, 1.0), "spans (sample rate)") {
            m.setFreq((m.freqMHz + it * m.rate / 1e6).coerceIn(70.0, 6000.0))
        }
        Help("Tip: tap the spectrum for a cursor, then \"Center here\".")
    }
    QuickChip("Span", "%g MHz".format(m.rate / 1e6)) {
        ChoiceRow(listOf(false, true), m.oversample, { if (it) "Oversample 8-bit" else "Normal 16-bit" }) { m.setMode(it) }
        ChoiceRow(m.rates, m.rate, { "%g".format(it / 1e6) }) { m.setRateV(it) }
        Help("Sample rate in MSPS: the span shown.")
    }
    QuickChip("Gain", "${m.gain} dB") {
        SliderRow("RX gain", m.gain, -15..60, " dB") { m.setGainV(it) }
        StepRow(listOf(-10.0, -1.0, 1.0, 10.0), "dB") { m.setGainV((m.gain + it.toInt()).coerceIn(-15, 60)) }
    }
    QuickChip("FFT", "${m.nfft}") {
        ChoiceRow(SIZES, m.nfft, { "$it" }) { m.setFft(n = it) }
        Help("Bin width %.1f kHz.".format(m.rate / m.nfft / 1e3))
    }
    QuickChip("Band-pass", if (m.bpfOn) "%.2f MHz".format(m.bpfBwMHz) else "off") {
        SwitchRow("Band-pass", m.bpfOn, help = "Long-press the spectrum and drag to move the pass band.") { m.setBpf(on = it) }
        NumberRow("Width", m.bpfBwMHz, "MHz", 3, 0.01, 122.88, enabled = m.bpfOn) { m.setBpf(bwMHz = it) }
    }
}
