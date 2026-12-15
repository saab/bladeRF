package bladerf.viewer

import androidx.compose.runtime.Composable

class MainActivity : ViewerActivity() {
    override fun create(engine: Engine): Viewer = object : Viewer {
        private val m = FftModel(engine)
        private val sources = runCatching { Bitstreams.sources(engine.ctx) }.getOrDefault("none")
        override val display get() = m.display
        override val running get() = m.running
        override val status get() = m.status
        override val statusLong get() = m.statusLong
        override val info get() = m.info.ifEmpty { m.idleInfo() }
        override val band get() = m.bpfValue()?.let { (o, w) -> val c = m.center() + o; (c - w / 2) to (c + w / 2) }
        override val bandMovable get() = m.bpfOn
        override fun moveBand(center: Double) = m.setBpf(offMHz = (center - m.center()) / 1e6)
        override val canTune get() = true
        override fun tuneTo(f: Double) = m.setFreq(f / 1e6)
        override fun toggle() { m.toggle() }
        override fun start() { m.start() }
        override fun stop() { m.stop() }
        override fun tick() = m.tick()
        override fun shutdown() = m.shutdown()

        @Composable
        override fun Settings(onMeasureSpurs: () -> Unit) = FftSettings(m, onMeasureSpurs, sources)

        @Composable
        override fun QuickControls() = FftQuickControls(m)
    }
}
