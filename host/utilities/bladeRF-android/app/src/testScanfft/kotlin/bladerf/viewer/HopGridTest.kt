package bladerf.viewer

import org.junit.Assert.assertEquals
import org.junit.Test

/** Against rx_hop_host.hop_grid / bladerf_common.align_freq (values printed by the Python code). */
class HopGridTest {
    private fun grid(fa: Double, fb: Double, step: Double, rate: Double, align: Boolean,
                     n: Int, first: Double, last: Double, stepOut: Double) {
        val (f, s) = hopGrid(fa, fb, step, rate, align, if (align) rate * (1 - 4.0 / 64) else null)
        assertEquals(n, f.size)
        assertEquals(first, f[0], 1e-3)
        assertEquals(last, f[f.size - 1], 1e-3)
        assertEquals(stepOut, s, 1e-3)
    }

    @Test fun full() = grid(2e9, 6e9, 50e6, 61.44e6, true, 79, 2015040000.0, 5983680000.0, 50880000.0)
    @Test fun wifi24() = grid(2.4e9, 2.5e9, 50e6, 61.44e6, true, 2, 2424960000.0, 2475840000.0, 50880000.0)
    @Test fun wifi5() = grid(5150e6, 5850e6, 50e6, 61.44e6, true, 14, 5166720000.0, 5828160000.0, 50880000.0)
    @Test fun rate3072() = grid(2e9, 6e9, 50e6, 30.72e6, true, 80, 2025000000.0, 5975000000.0, 50000000.0)
    @Test fun rate40() = grid(100e6, 400e6, 35e6, 40e6, true, 9, 117500000.0, 397500000.0, 35000000.0)
    @Test fun noAlign() = grid(2e9, 3e9, 20e6, 61.44e6, false, 50, 2010000000.0, 2990000000.0, 20000000.0)
    @Test fun lowEdge() = grid(70e6, 200e6, 30e6, 61.44e6, true, 5, 80640000.0, 188160000.0, 26880000.0)

    @Test fun align() {
        assertEquals(2439840000.0, alignFreq(2440e6, 30.72e6), 1e-3)
        assertEquals(97920000.0, alignFreq(98e6, 61.44e6), 1e-3)
        assertEquals(1090000000.0, alignFreq(1090e6, 10e6), 1e-3)
    }
}
