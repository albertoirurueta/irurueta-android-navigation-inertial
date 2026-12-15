/*
 * Copyright (C) 2026 Alberto Irurueta Carro (alberto@irurueta.com)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *         http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
package com.irurueta.android.navigation.inertial.simulation.scenarios

import com.irurueta.android.navigation.inertial.processors.external.PositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.covarianceMatrix
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Fix
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotSame
import org.junit.Assert.assertSame
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs

class FixCorruptionsTest {

    @Test
    fun outlier_movesOnlyFirstFixAtOrAfterTime() {
        val fixes = clean()

        val result = FixCorruptions.outlier(fixes, 5.5, 20.0, -5.0)

        assertEquals(fixes.size, result.size)
        for (i in fixes.indices) {
            if (i == 3) {
                assertEquals(fixes[i].measurement.x + 20.0, result[i].measurement.x, 0.0)
                assertEquals(fixes[i].measurement.y - 5.0, result[i].measurement.y, 0.0)
                assertNotSame(fixes[i], result[i])
                assertEquals(
                    fixes[i].measurement.covariance.getElementAt(0, 0),
                    result[i].measurement.covariance.getElementAt(0, 0),
                    0.0
                )
            } else {
                assertSame(fixes[i], result[i])
            }
        }
        // the input is not modified
        assertEquals(fixes[3].measurement.x, 3.0, 0.0)
    }

    @Test
    fun outlier_afterLastFix_leavesFixesUnchanged() {
        val fixes = clean()

        val result = FixCorruptions.outlier(fixes, 100.0, 20.0, 0.0)

        for (i in fixes.indices) {
            assertSame(fixes[i], result[i])
        }
    }

    @Test
    fun burst_movesConsecutiveFixes() {
        val fixes = clean()

        val result = FixCorruptions.burst(fixes, 3.0, 3, 10.0, 0.0)

        for (i in fixes.indices) {
            val moved = i in 2..4
            assertEquals(
                fixes[i].measurement.x + if (moved) 10.0 else 0.0, result[i].measurement.x, 0.0
            )
        }
    }

    @Test
    fun burst_beyondEnd_movesWhatRemains() {
        val fixes = clean()

        val result = FixCorruptions.burst(fixes, 8.0, 10, 1.0, 1.0)

        assertEquals(fixes[3].measurement.x, result[3].measurement.x, 0.0)
        assertEquals(fixes[4].measurement.x + 1.0, result[4].measurement.x, 0.0)
        assertEquals(fixes[5].measurement.x + 1.0, result[5].measurement.x, 0.0)
    }

    @Test
    fun burst_withInvalidCount_throws() {
        assertThrows(IllegalArgumentException::class.java) {
            FixCorruptions.burst(clean(), 0.0, 0, 1.0, 1.0)
        }
    }

    @Test
    fun nonLineOfSightBias_offsetsOnlyTheInterval() {
        val fixes = clean()

        val result = FixCorruptions.nonLineOfSightBias(fixes, 4.0, 6.0, 5.0, 0.0, 1, sigmaMeters = 0.0)

        for (i in fixes.indices) {
            val t = 2.0 * i
            if (t >= 4.0 && t < 10.0) {
                assertEquals(fixes[i].measurement.x + 5.0, result[i].measurement.x, 1e-12)
            } else {
                assertSame(fixes[i], result[i])
            }
        }
    }

    @Test
    fun nonLineOfSightBias_isDeterministicAndCorrelatedInTime() {
        val fixes = clean(60)

        val a = FixCorruptions.nonLineOfSightBias(fixes, 0.0, 100.0, 0.0, 0.0, 3)
        val b = FixCorruptions.nonLineOfSightBias(fixes, 0.0, 100.0, 0.0, 0.0, 3)
        val c = FixCorruptions.nonLineOfSightBias(fixes, 0.0, 100.0, 0.0, 0.0, 4)

        var different = false
        var sumSquares = 0.0
        var sumProducts = 0.0
        for (i in fixes.indices) {
            assertEquals(a[i].measurement.x, b[i].measurement.x, 0.0)
            assertEquals(a[i].measurement.y, b[i].measurement.y, 0.0)
            if (abs(a[i].measurement.x - c[i].measurement.x) > 1e-9) {
                different = true
            }
            val bias = a[i].measurement.x - fixes[i].measurement.x
            sumSquares += bias * bias
            if (i > 0) {
                sumProducts += bias * (a[i - 1].measurement.x - fixes[i - 1].measurement.x)
            }
        }
        assertTrue(different)
        // successive errors are positively correlated
        assertTrue(sumProducts / sumSquares > 0.2)
    }

    @Test
    fun nonLineOfSightBias_withInvalidArguments_throws() {
        val fixes = clean()
        assertThrows(IllegalArgumentException::class.java) {
            FixCorruptions.nonLineOfSightBias(fixes, 0.0, 0.0, 1.0, 1.0, 1)
        }
        assertThrows(IllegalArgumentException::class.java) {
            FixCorruptions.nonLineOfSightBias(fixes, 0.0, 1.0, 1.0, 1.0, 1, correlationSeconds = 0.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            FixCorruptions.nonLineOfSightBias(fixes, 0.0, 1.0, 1.0, 1.0, 1, sigmaMeters = -1.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            FixCorruptions.nonLineOfSightBias(fixes, 0.0, 1.0, 1.0, 1.0, 0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            FixCorruptions.nonLineOfSightBias(
                fixes, 0.0, 1.0, 1.0, 1.0, HeadingAidingFixture.SEED_COUNT + 1L
            )
        }
    }

    @Test
    fun delayed_delaysDeliveryButNotTimestamp() {
        val fixes = clean()

        val result = FixCorruptions.delayed(fixes)

        for (i in fixes.indices) {
            assertEquals(
                fixes[i].deliveryNs + 500_000_000L, result[i].deliveryNs
            )
            assertEquals(fixes[i].deliverySeconds + 0.5, result[i].deliverySeconds, 1e-12)
            assertEquals(fixes[i].measurement.timestampNs, result[i].measurement.timestampNs)
            assertEquals(fixes[i].measurement.x, result[i].measurement.x, 0.0)
            assertNotSame(fixes[i].measurement, result[i].measurement)
        }
    }

    @Test
    fun delayed_withNegativeLatency_throws() {
        assertThrows(IllegalArgumentException::class.java) {
            FixCorruptions.delayed(clean(), -0.1)
        }
    }

    @Test
    fun corruptions_applyToRealFixturesAtEveryScenarioSeed() {
        val streams = HeadingAidingFixture.streams(50, 1L, idealSensors = true)
        val fixes = streams.fixes(HeadingAidingFixture.FixNoise.INDEPENDENT)

        val outlier = FixCorruptions.outlier(fixes, 10.0, 20.0, 0.0)
        val nlos = FixCorruptions.nonLineOfSightBias(fixes, 10.0, 8.0, 3.0, 0.0, 1)
        val late = FixCorruptions.delayed(fixes)

        assertEquals(fixes.size, outlier.size)
        assertEquals(fixes.size, nlos.size)
        assertEquals(fixes.size, late.size)
        assertTrue(outlier.indices.count { outlier[it] !== fixes[it] } == 1)
        assertTrue(nlos.indices.count { nlos[it] !== fixes[it] } >= 1)
    }

    private fun clean(count: Int = 6): List<Fix> = List(count) { i ->
        val measurement = PositionFixMeasurement()
        measurement.set(
            SensorStreamSimulator.START_TIMESTAMP_NS + 2_000_000_000L * i,
            HeadingAidingFixture.FIX_SOURCE_ID, i.toDouble(), 0.0, Double.NaN,
            covarianceMatrix(16.0, 0.0, 0.0, 0.0, 16.0, 0.0, 0.0, 0.0, 25.0)
        )
        Fix(
            SensorStreamSimulator.START_TIMESTAMP_NS + 2_000_000_000L * i + 100_000_000L,
            2.0 * i + 0.1, measurement
        )
    }
}
