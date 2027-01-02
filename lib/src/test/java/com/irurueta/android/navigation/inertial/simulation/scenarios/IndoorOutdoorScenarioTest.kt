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

import com.irurueta.android.navigation.inertial.simulation.MapOffset
import com.irurueta.android.navigation.inertial.simulation.SimulatedPositionFix
import com.irurueta.android.navigation.inertial.simulation.SyntheticFixSettings
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs
import kotlin.math.sqrt

/**
 * Tests of the streams of [IndoorOutdoorScenario].
 */
class IndoorOutdoorScenarioTest {

    @Test
    fun standard_exposesTheInstantsAndTheDefaults() {
        val data = IndoorOutdoorScenario.standard(RATE_HZ)

        val exit = requireNotNull(data.exitSeconds)
        val entry = requireNotNull(data.entrySeconds)
        val gapStart = requireNotNull(data.gapStartSeconds)
        val gapEnd = requireNotNull(data.gapEndSeconds)
        assertEquals(31.0, exit, 1.0)
        assertEquals(150.0, entry, 1.0)
        assertEquals(60.0, gapEnd - gapStart, 1e-9)
        assertEquals(gapStart - exit, entry - gapEnd, 1e-9)
        assertEquals(MapOffset.NONE, data.options.offset)
        assertEquals(10.0, data.options.degradedRadiusMeters, 0.0)
        assertEquals(3.0, data.options.degradedErrorFactor, 0.0)
        assertEquals(1.5, data.options.degradedReportedAccuracyFactor, 0.0)
        assertEquals(
            data.trajectory.durationSeconds, data.secondsOf(data.samples.last().timestampNs), 0.1
        )
    }

    @Test
    fun degradedZone_isLeftAfterExitAndEnteredBeforeEntry() {
        val data = IndoorOutdoorScenario.standard(RATE_HZ)

        val exit = requireNotNull(data.exitSeconds)
        val left = requireNotNull(data.degradedZoneLeftSeconds)
        val entered = requireNotNull(data.degradedZoneEnteredSeconds)
        val entry = requireNotNull(data.entrySeconds)
        assertTrue(exit < left && left < entered && entered < entry)
        for (t in listOf(left, entered)) {
            assertEquals(
                data.options.degradedRadiusMeters,
                IndoorOutdoorWalk.doorDistance(data.trajectory.truthAt(t).positionEnu),
                0.05
            )
        }
        assertNull(IndoorOutdoorScenario.outdoor(RATE_HZ).degradedZoneLeftSeconds)
        assertNull(IndoorOutdoorScenario.outdoor(RATE_HZ).degradedZoneEnteredSeconds)
    }

    @Test
    fun standard_rejectsInvalidOptions() {
        assertThrows(IllegalArgumentException::class.java) {
            IndoorOutdoorScenario.Options(gapSeconds = -1.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            IndoorOutdoorScenario.Options(degradedRadiusMeters = Double.NaN)
        }
        assertThrows(IllegalArgumentException::class.java) {
            IndoorOutdoorScenario.Options(degradedErrorFactor = 0.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            IndoorOutdoorScenario.standard(
                RATE_HZ, options = IndoorOutdoorScenario.Options(gapSeconds = 130.0)
            )
        }
    }

    @Test
    fun standard_hasNoOutdoorFixIndoorsAndNoRangeOutdoors() {
        for (seed in 1L..10L) {
            val data = IndoorOutdoorScenario.standard(RATE_HZ, seed)

            assertTrue(data.ranges.isNotEmpty())
            assertTrue(data.rangeFixes.isNotEmpty())
            assertTrue(data.outdoorFixes.isNotEmpty())
            for (range in data.ranges) {
                val truth = data.trajectory.truthAt(data.secondsOf(range.timestampNs))
                assertTrue(IndoorOutdoorWalk.isIndoors(truth.positionEnu))
            }
            data.rangeFixes.forEach {
                assertTrue(IndoorOutdoorWalk.isIndoors(it.truePositionMap))
            }
            data.outdoorFixes.forEach {
                assertTrue(!IndoorOutdoorWalk.isIndoors(it.truePositionMap))
            }
        }
    }

    @Test
    fun standard_hasNoMeasurementInsideTheGap() {
        for (gap in doubleArrayOf(60.0, 0.0)) {
            val data = IndoorOutdoorScenario.standard(
                RATE_HZ, options = IndoorOutdoorScenario.Options(gapSeconds = gap)
            )
            val start = requireNotNull(data.gapStartSeconds)
            val end = requireNotNull(data.gapEndSeconds)
            val times = data.ranges.map { data.secondsOf(it.timestampNs) } +
                (data.rangeFixes + data.outdoorFixes).map { data.secondsOf(it.timestampNs) }

            assertTrue(times.none { it >= start && it < end })
            // the outdoor fixes stop just before the gap and resume just after it
            val outdoor = data.outdoorFixes.map { data.secondsOf(it.timestampNs) }
            val largestStep = outdoor.zipWithNext { a, b -> b - a }.max()
            assertEquals(gap, largestStep, 1.5)
        }
    }

    @Test
    fun outdoor_hasOnlyOutdoorFixesEverySecond() {
        val data = IndoorOutdoorScenario.outdoor(RATE_HZ)

        assertNull(data.exitSeconds)
        assertNull(data.entrySeconds)
        assertNull(data.gapStartSeconds)
        assertNull(data.gapEndSeconds)
        assertTrue(data.ranges.isEmpty())
        assertTrue(data.rangeFixes.isEmpty())
        assertEquals(data.trajectory.durationSeconds.toInt() + 1, data.outdoorFixes.size)
        // never within the degraded zone
        val variance = data.outdoorFixes.map { it.covariance[0] }.distinct()
        assertEquals(1, variance.size)
        assertEquals(10.0, variance[0], 1e-9)
    }

    @Test
    fun standard_degradedFixesAreWorseThanTheyReport() {
        val degraded = DoubleArray(2)
        val nominal = DoubleArray(2)
        var degradedCount = 0
        var nominalCount = 0
        for (seed in 1L..SEEDS) {
            val data = IndoorOutdoorScenario.standard(RATE_HZ, seed)
            for (fix in data.outdoorFixes) {
                val near = IndoorOutdoorWalk.doorDistance(fix.truePositionMap) <=
                    data.options.degradedRadiusMeters
                val sum = if (near) degraded else nominal
                for (axis in 0..1) {
                    val error = fix.positionMap[axis] - fix.truePositionMap[axis]
                    sum[axis] += error * error / fix.covariance[4 * axis]
                }
                if (near) degradedCount++ else nominalCount++
            }
        }

        assertTrue(degradedCount > 0 && nominalCount > 0)
        for (axis in 0..1) {
            assertEquals(3.0 / 1.5, sqrt(degraded[axis] / degradedCount), 0.1)
            assertEquals(1.0, sqrt(nominal[axis] / nominalCount), 0.05)
        }
    }

    @Test
    fun outdoorFixes_withoutErrorDifferFromTheIndoorFrameByExactlyTheOffset() {
        val noError = SyntheticFixSettings(
            periodSeconds = 1.0, horizontalStdMeters = 0.0, verticalStdMeters = 0.0
        )
        forEachOffset { offset ->
            val data = IndoorOutdoorScenario.standard(
                RATE_HZ, options = IndoorOutdoorScenario.Options(offset = offset)
            )
            val shifted = data.outdoorFixes(offset, noError)
            val indoorFrame = data.outdoorFixes(MapOffset.NONE, noError, INDOOR_FRAME_STREAM)

            assertDifferenceIsTheOffset(offset, shifted, indoorFrame)
            // and the errors of a run do not depend on the offset
            assertDifferenceIsTheOffset(
                offset, data.outdoorFixes, data.outdoorFixes(MapOffset.NONE)
            )
        }
    }

    @Test
    fun outdoorFixes_meanDifferenceFromTheIndoorFrameIsTheOffset() {
        forEachOffset { offset ->
            val sum = DoubleArray(3)
            var count = 0
            for (seed in 1L..SEEDS) {
                val data = IndoorOutdoorScenario.standard(
                    RATE_HZ, seed, IndoorOutdoorScenario.Options(offset = offset, gapSeconds = 0.0)
                )
                val indoorFrame = data.outdoorFixes(
                    MapOffset.NONE, streamName = INDOOR_FRAME_STREAM
                )
                assertEquals(indoorFrame.size, data.outdoorFixes.size)
                for ((fix, reference) in data.outdoorFixes.zip(indoorFrame)) {
                    val expected = offset.apply(fix.truePositionMap)
                    for (axis in 0..2) {
                        sum[axis] += fix.positionMap[axis] - reference.positionMap[axis] -
                            (expected[axis] - fix.truePositionMap[axis])
                    }
                    count++
                }
            }

            for (axis in 0..2) {
                assertEquals(0.0, sum[axis] / count, MEAN_TOLERANCE_METERS)
            }
        }
    }

    @Test
    fun standard_errorsOfTheSourcesAreNotCorrelated() {
        val correlated = SyntheticFixSettings(
            periodSeconds = 1.0, horizontalStdMeters = 3.0, verticalStdMeters = 4.5,
            correlationSeconds = 30.0
        )
        val white = SyntheticFixSettings(
            periodSeconds = 1.0, horizontalStdMeters = 0.0, verticalStdMeters = 0.0,
            horizontalWhiteStdMeters = 1.0, verticalWhiteStdMeters = 1.5
        )
        val values = Array(4) { DoubleArray(SEEDS.toInt()) }
        for (seed in 1L..SEEDS) {
            val i = (seed - 1).toInt()
            // 1 Hz: the noise of the first sample does not depend on the rate
            val data = IndoorOutdoorScenario.standard(1, seed)
            val outdoorCorrelated = data.outdoorFixes(MapOffset.NONE, correlated).first()
            val outdoorWhite = data.outdoorFixes(MapOffset.NONE, white).first()
            val range = data.ranges.first()
            values[0][i] = outdoorCorrelated.positionMap[0] - outdoorCorrelated.truePositionMap[0]
            values[1][i] = outdoorWhite.positionMap[0] - outdoorWhite.truePositionMap[0]
            values[2][i] = range.distanceMeters - range.trueDistanceMeters
            // the truth of the first sample is the same in every run
            values[3][i] = data.samples.first().accelerometer[0]
        }

        for (a in values.indices) {
            assertNotEquals(values[a][0], values[a][1], 0.0)
            for (b in a + 1 until values.size) {
                val r = correlation(values[a], values[b])
                assertTrue("sources $a and $b: r=$r", abs(r) < 0.1)
            }
        }
    }

    /**
     * Calls [action] with offsets of 0, 1, 3 and 5 m, without and with a rotation of 2°.
     */
    private fun forEachOffset(action: (MapOffset) -> Unit) {
        for (meters in doubleArrayOf(0.0, 1.0, 3.0, 5.0)) {
            for (degrees in doubleArrayOf(0.0, 2.0)) {
                action(MapOffset(0.6 * meters, 0.8 * meters, Math.toRadians(degrees)))
            }
        }
    }

    /**
     * Asserts that fix by fix the difference is `Rz p + t − p`, with `p` the true position.
     */
    private fun assertDifferenceIsTheOffset(
        offset: MapOffset,
        shifted: List<SimulatedPositionFix>,
        indoorFrame: List<SimulatedPositionFix>
    ) {
        assertTrue(shifted.isNotEmpty())
        assertEquals(indoorFrame.size, shifted.size)
        for ((fix, reference) in shifted.zip(indoorFrame)) {
            assertEquals(reference.timestampNs, fix.timestampNs)
            val expected = offset.apply(fix.truePositionMap)
            for (axis in 0..2) {
                assertEquals(
                    expected[axis] - fix.truePositionMap[axis],
                    fix.positionMap[axis] - reference.positionMap[axis],
                    EXACT_TOLERANCE_METERS
                )
            }
        }
    }

    /**
     * Pearson correlation coefficient of two series of the same length.
     */
    private fun correlation(a: DoubleArray, b: DoubleArray): Double {
        val meanA = a.average()
        val meanB = b.average()
        var ab = 0.0
        var aa = 0.0
        var bb = 0.0
        for (i in a.indices) {
            ab += (a[i] - meanA) * (b[i] - meanB)
            aa += (a[i] - meanA) * (a[i] - meanA)
            bb += (b[i] - meanB) * (b[i] - meanB)
        }
        return ab / sqrt(aa * bb)
    }

    private companion object {
        /** Rate of the inertial samples, in hertz. */
        const val RATE_HZ = 50

        /** Runs of the statistical tests. */
        const val SEEDS = 1000L

        /** Random stream of the fixes that stand for the indoor frame. */
        const val INDOOR_FRAME_STREAM = "indoor frame"

        /** Tolerance of a difference without error, in meters. */
        const val EXACT_TOLERANCE_METERS = 1e-9

        /** Tolerance of the mean difference over [SEEDS] runs, in meters. */
        const val MEAN_TOLERANCE_METERS = 0.35
    }
}
