package bladerf.viewer

import androidx.compose.runtime.Composable

class MainActivity : ViewerActivity() {
    override fun create(engine: Engine): Viewer = object : Viewer {
        private val m = ScanModel(engine)
        private val sources = runCatching { Bitstreams.sources(engine.ctx) }.getOrDefault("none")
        override val display get() = m.display
        override val running get() = m.running
        override val status get() = m.status
        override val statusLong get() = m.statusLong
        override val info get() = m.info()
        override val boundaries get() = BOUNDARIES
        override fun toggle() { m.toggle() }
        override fun start() { m.start() }
        override fun stop() { m.stop() }
        override fun tick() = m.tick()
        override fun shutdown() = m.shutdown()

        @Composable
        override fun Settings(onMeasureSpurs: () -> Unit) = ScanSettings(m, onMeasureSpurs, sources)

        @Composable
        override fun QuickControls() = ScanQuickControls(m)
    }
}
