package bladerf.viewer

import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.text.KeyboardActions
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.material3.DropdownMenu
import androidx.compose.material3.DropdownMenuItem
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Slider
import androidx.compose.material3.Switch
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableFloatStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.focus.onFocusChanged
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.platform.LocalFocusManager
import androidx.compose.ui.text.input.ImeAction
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import kotlin.math.abs
import kotlin.math.roundToInt

// Small settings widgets for the phone: one row each, label on the left.

val Muted = Color(0xFF9E9E9E)

@Composable
fun Section(title: String, content: @Composable () -> Unit) {
    Column(Modifier.fillMaxWidth().padding(top = 14.dp)) {
        Text(title, style = MaterialTheme.typography.titleSmall, color = MaterialTheme.colorScheme.primary)
        content()
    }
}

@Composable
fun Help(text: String) {
    if (text.isNotEmpty()) Text(text, fontSize = 12.sp, color = Muted, modifier = Modifier.padding(bottom = 4.dp))
}

@Composable
fun SwitchRow(label: String, checked: Boolean, enabled: Boolean = true, help: String = "", onChange: (Boolean) -> Unit) {
    Column {
        Row(Modifier.fillMaxWidth().clickable(enabled) { onChange(!checked) }.padding(vertical = 2.dp),
            verticalAlignment = Alignment.CenterVertically) {
            Text(label, Modifier.weight(1f), color = if (enabled) Color.Unspecified else Muted)
            Switch(checked, onChange, enabled = enabled)
        }
        Help(help)
    }
}

@Composable
fun <T> DropRow(label: String, options: List<T>, selected: T, text: (T) -> String, enabled: Boolean = true,
                help: String = "", onSelect: (T) -> Unit) {
    var open by remember { mutableStateOf(false) }
    Column {
        Row(Modifier.fillMaxWidth().padding(vertical = 2.dp), verticalAlignment = Alignment.CenterVertically) {
            Text(label, Modifier.weight(1f), color = if (enabled) Color.Unspecified else Muted)
            Box {
                OutlinedButton(onClick = { open = true }, enabled = enabled) {
                    Text(text(selected), maxLines = 1, overflow = TextOverflow.Ellipsis)
                }
                DropdownMenu(open, { open = false }) {
                    options.forEach { o ->
                        DropdownMenuItem(text = { Text(text(o)) }, onClick = { open = false; onSelect(o) })
                    }
                }
            }
        }
        Help(help)
    }
}

/** A number entry, applied on Done or when it loses focus (out of range: clamped). */
@Composable
fun NumberRow(label: String, value: Double, suffix: String, decimals: Int, min: Double, max: Double,
              enabled: Boolean = true, help: String = "", onCommit: (Double) -> Unit) {
    val fmt = { v: Double -> "%.${decimals}f".format(v) }
    var text by remember(value) { mutableStateOf(fmt(value)) }
    val focus = LocalFocusManager.current
    fun commit() {
        val v = text.replace(',', '.').toDoubleOrNull()?.coerceIn(min, max)
        if (v != null && fmt(v) != fmt(value)) onCommit(v)
        text = fmt(v ?: value)
    }
    Column {
        OutlinedTextField(
            value = text, onValueChange = { text = it }, enabled = enabled, singleLine = true,
            label = { Text(label) }, suffix = { Text(suffix) },
            keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Decimal, imeAction = ImeAction.Done),
            keyboardActions = KeyboardActions(onDone = { commit(); focus.clearFocus() }),
            modifier = Modifier.fillMaxWidth().padding(vertical = 2.dp).onFocusChanged { if (!it.isFocused) commit() })
        Help(help)
    }
}

/** A slider applied when released (live changes are not flooded). */
@Composable
fun SliderRow(label: String, value: Int, range: IntRange, suffix: String = "", help: String = "", onCommit: (Int) -> Unit) {
    var v by remember(value) { mutableFloatStateOf(value.toFloat()) }
    Column {
        Row(verticalAlignment = Alignment.CenterVertically) {
            Text(label, Modifier.weight(1f))
            Text("${v.roundToInt()}$suffix")
        }
        Slider(value = v, onValueChange = { v = it }, valueRange = range.first.toFloat()..range.last.toFloat(),
            steps = range.last - range.first - 1, onValueChangeFinished = { onCommit(v.roundToInt()) })
        Help(help)
    }
}

@Composable
fun Buttons(vararg items: Pair<String, () -> Unit>, enabled: Boolean = true) {
    Row(Modifier.fillMaxWidth().padding(vertical = 4.dp), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        items.forEach { (t, f) -> OutlinedButton(onClick = f, enabled = enabled) { Text(t) } }
        Spacer(Modifier.width(1.dp))
    }
}

// ---- quick controls on the main screen

/** A chip in the bottom bar: label and value; tapping opens `content` in a sheet. */
@OptIn(androidx.compose.material3.ExperimentalMaterial3Api::class)
@Composable
fun QuickChip(label: String, value: String, content: @Composable () -> Unit) {
    var open by remember { mutableStateOf(false) }
    androidx.compose.material3.Surface(
        onClick = { open = true }, shape = androidx.compose.foundation.shape.RoundedCornerShape(12.dp),
        color = Color(0xFF2A2A2A), modifier = Modifier.padding(end = 6.dp)) {
        Column(Modifier.padding(horizontal = 12.dp, vertical = 6.dp)) {
            Text(label, fontSize = 10.sp, color = Muted, maxLines = 1)
            Text(value, fontSize = 15.sp, maxLines = 1)
        }
    }
    if (open) {
        androidx.compose.material3.ModalBottomSheet(onDismissRequest = { open = false }) {
            Column(Modifier.padding(horizontal = 16.dp).padding(bottom = 28.dp)) {
                Text(label, style = MaterialTheme.typography.titleMedium, modifier = Modifier.padding(bottom = 8.dp))
                content()
            }
        }
    }
}

/** Buttons that step a value: e.g. -10 -1 -0.1 +0.1 +1 +10. */
@Composable
fun StepRow(steps: List<Double>, unit: String, onStep: (Double) -> Unit) {
    Row(Modifier.fillMaxWidth().padding(vertical = 6.dp), horizontalArrangement = Arrangement.spacedBy(6.dp)) {
        steps.forEach { s ->
            OutlinedButton(onClick = { onStep(s) }, modifier = Modifier.weight(1f),
                contentPadding = androidx.compose.foundation.layout.PaddingValues(horizontal = 2.dp)) {
                Text((if (s > 0) "+" else "−") + "%g".format(abs(s)), fontSize = 13.sp, maxLines = 1)
            }
        }
    }
    Help("Steps in $unit.")
}

/** Choice buttons, the selected one filled. */
@Composable
fun <T> ChoiceRow(options: List<T>, selected: T, text: (T) -> String, onSelect: (T) -> Unit) {
    androidx.compose.foundation.layout.FlowRow(Modifier.fillMaxWidth().padding(vertical = 4.dp),
        horizontalArrangement = Arrangement.spacedBy(6.dp)) {
        options.forEach { o ->
            if (o == selected) androidx.compose.material3.Button(onClick = { onSelect(o) }) { Text(text(o)) }
            else OutlinedButton(onClick = { onSelect(o) }) { Text(text(o)) }
        }
    }
}
