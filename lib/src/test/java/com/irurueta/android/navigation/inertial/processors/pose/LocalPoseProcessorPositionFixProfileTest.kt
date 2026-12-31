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

package com.irurueta.android.navigation.inertial.processors.pose

import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorCoordinateSystem
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
import com.irurueta.android.navigation.inertial.processors.external.PositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.covarianceMatrix
import com.irurueta.android.navigation.inertial.processors.external.minAllocatedBytes
import com.irurueta.geometry.Quaternion
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Assume
import org.junit.Test
import java.lang.management.ManagementFactory

/**
 * Settings and counters per profile of the position fixes applied by the built-in updater of
 * [LocalPoseProcessor] (issue #115).
 *
 * The device is at rest at the origin of the start frame with a known identity alignment, as in
 * [LocalPoseProcessorPositionFixGatingTest].
 */
class LocalPoseProcessorPositionFixProfileTest {

    @Test
    fun twoProfiles_countTheirOwnFixesAndAddUpToTheGlobalOnes() {
        val processor = processor(
            // profile 1: long interval; profile 2: short interval, inflated noise and action
            PositionFixProfileSettings(minPositionFixIntervalSeconds = 5.0),
            PositionFixProfileSettings(
                positionFixGateAction = PositionFixGateAction.INFLATE,
                positionFixNoiseInflation = 4.0,
                minPositionFixIntervalSeconds = 0.5
            )
        )

        run(
            processor, 500,
            mapOf(
                // profile 0, and one beyond the list, which is counted and treated as it
                21 to Fix(0.0, source = 3),
                31 to Fix(0.0, profile = 3, source = 4),
                51 to Fix(0.1, profile = 1),
                101 to Fix(0.1, profile = 1),
                151 to Fix(0.1, profile = 2, source = 2),
                161 to Fix(0.1, profile = 2, source = 2),
                201 to Fix(MODERATE_OUTLIER, profile = 2, source = 2),
                351 to Fix(FAR, profile = 1),
                401 to Fix(FAR, profile = 1),
                451 to Fix(FAR, profile = 1)
            )
        )

        assertCounts(processor, 0, applied = 2)
        assertCounts(processor, 1, applied = 1, skipped = 1, rejected = 2, reinitialisations = 1)
        assertCounts(processor, 2, applied = 2, skipped = 1, inflated = 1)
        assertEquals(5, processor.appliedFixCount)
        assertEquals(2, processor.skippedFixCount)
        assertEquals(2, processor.rejectedFixCount)
        assertEquals(1, processor.inflatedFixCount)
        assertEquals(1, processor.reinitialisationCount)
    }

    @Test
    fun noiseInflation_isThatOfTheProfileOfTheFix() {
        val profiles = arrayOf(
            PositionFixProfileSettings(),
            PositionFixProfileSettings(positionFixNoiseInflation = 8.0)
        )
        val plain = processor(*profiles)
        val inflated = processor(*profiles)

        run(plain, 60, mapOf(51 to Fix(1.0, profile = 1)))
        run(inflated, 60, mapOf(51 to Fix(1.0, profile = 2)))

        assertTrue(north(inflated) > 0.0)
        assertTrue(north(inflated) < 0.7 * north(plain))
    }

    @Test
    fun gateConfidence_isThatOfTheProfileOfTheFix_for2DAnd3DFixes() {
        for (height in listOf(Double.NaN, 0.0)) {
            val processor = processor(
                PositionFixProfileSettings(positionFixGateConfidence = 1.0 - 1e-15)
            )

            run(
                processor, 110,
                mapOf(
                    51 to Fix(8.0, height = height),
                    101 to Fix(8.0, profile = 1, source = 2, height = height)
                )
            )

            assertCounts(processor, 0, rejected = 1)
            assertCounts(processor, 1, applied = 1)
        }
    }

    @Test
    fun reinitialisationCount_isThatOfTheProfileOfTheFix() {
        val profiles = arrayOf(
            PositionFixProfileSettings(positionFixReinitialisationCount = 0),
            PositionFixProfileSettings(positionFixReinitialisationCount = 1)
        )
        val never = processor(*profiles)
        val atOnce = processor(*profiles)

        run(never, 400, (1..6).associate { 50 * it + 1 to Fix(FAR, profile = 1) })
        run(atOnce, 60, mapOf(51 to Fix(FAR, profile = 2)))

        assertCounts(never, 1, rejected = 6)
        assertCounts(atOnce, 2, reinitialisations = 1)
        assertEquals(FAR, north(atOnce), 1e-6)
    }

    @Test
    fun fixWithoutProfile_behavesAsWithoutProfiles() {
        val fixes = mapOf(
            51 to Fix(0.5), 61 to Fix(0.5), 101 to Fix(OUTLIER), 151 to Fix(OUTLIER),
            201 to Fix(OUTLIER)
        )
        val without = processor()
        val with = processor(
            PositionFixProfileSettings(
                positionFixGateAction = PositionFixGateAction.INFLATE,
                positionFixNoiseInflation = 8.0,
                minPositionFixIntervalSeconds = 30.0,
                positionFixReinitialisationCount = 1
            )
        )

        run(without, 250, fixes)
        run(with, 250, fixes)

        val expected = DoubleArray(3)
        val actual = DoubleArray(3)
        without.getNedDisplacement(expected)
        with.getNedDisplacement(actual)
        assertArrayEquals(expected, actual, 0.0)
        assertEquals(without.appliedFixCount, with.appliedFixCount)
        assertEquals(without.rejectedFixCount, with.rejectedFixCount)
        assertEquals(without.reinitialisationCount, with.reinitialisationCount)
        assertCounts(with, 1)
    }

    @Test
    fun getPositionFixCounts_ofAProfileWithoutCounters_returnsFalseAndKeepsTheResult() {
        val withoutFilter = LocalPoseProcessor()
        val processor = processor(PositionFixProfileSettings())
        val result = PositionFixCounts()
        result.applied = 7

        assertFalse(processor.getPositionFixCounts(-1, result))
        assertFalse(processor.getPositionFixCounts(2, result))
        assertFalse(withoutFilter.getPositionFixCounts(1, result))
        assertEquals(7, result.applied)
        assertTrue(withoutFilter.getPositionFixCounts(0, result))
        assertEquals(0, result.applied)
    }

    @Test
    fun reset_clearsTheCountsOfEveryProfile() {
        val processor = processor(PositionFixProfileSettings(minPositionFixIntervalSeconds = 5.0))
        run(
            processor, 160,
            mapOf(51 to Fix(0.1, profile = 1), 61 to Fix(0.1, profile = 1), 151 to Fix(FAR))
        )
        assertCounts(processor, 0, rejected = 1)
        assertCounts(processor, 1, applied = 1, skipped = 1)

        processor.reset()

        assertEquals(0, processor.appliedFixCount)
        assertCounts(processor, 0)
        assertCounts(processor, 1)
    }

    @Test
    fun getPositionFixCounts_readManyTimes_doesNotAllocate() {
        Assume.assumeTrue(
            "coverage agent present",
            System.getProperty("jacoco-agent.destfile") == null &&
                    ManagementFactory.getRuntimeMXBean().inputArguments
                        .none { it.contains("jacoco") }
        )
        val processor = processor(PositionFixProfileSettings())
        run(processor, 60, mapOf(51 to Fix(0.1, profile = 1)))
        val result = PositionFixCounts()
        var read = 0

        fun query() {
            for (i in 0 until QUERIES) {
                if (processor.getPositionFixCounts(i % 2, result)) {
                    read += result.applied + processor.appliedFixCount
                }
            }
        }

        query()

        assertEquals(0L, minAllocatedBytes { query() })
        assertTrue(read > 0)
    }

    private fun assertCounts(
        processor: LocalPoseProcessor,
        profile: Int,
        applied: Int = 0,
        skipped: Int = 0,
        rejected: Int = 0,
        inflated: Int = 0,
        reinitialisations: Int = 0
    ) {
        val counts = PositionFixCounts()
        assertTrue(processor.getPositionFixCounts(profile, counts))
        assertEquals("profile", profile, counts.profile)
        assertEquals("applied of $profile", applied, counts.applied)
        assertEquals("skipped of $profile", skipped, counts.skipped)
        assertEquals("rejected of $profile", rejected, counts.rejected)
        assertEquals("inflated of $profile", inflated, counts.inflated)
        assertEquals("reinitialisations of $profile", reinitialisations, counts.reinitialisations)
    }

    private fun processor(vararg profiles: PositionFixProfileSettings) = LocalPoseProcessor(
        filterSettings = PoseFilterSettings(
            initialPositionStandardDeviation = 1.0,
            positionFixGateAction = PositionFixGateAction.REJECT,
            positionFixReinitialisationCount = 3,
            positionFixNoiseInflation = 1.0,
            minPositionFixIntervalSeconds = 0.0,
            positionFixProfiles = profiles.toList()
        ),
        externalSettings = ExternalMeasurementSettings(),
        headingAidingSettings = HeadingAidingSettings(alignmentKnown = true)
    )

    /**
     * Feeds the samples of a device at rest up to `to` (exclusive). The fix `fixes[i]` is
     * submitted right before sample `i` with the time of sample `i - 1`.
     */
    private fun run(processor: LocalPoseProcessor, to: Int, fixes: Map<Int, Fix>) {
        val attitude = Quaternion(1.0, 0.0, 0.0, 0.0)
        val accelerometer = AccelerometerSensorMeasurement(
            ax = 0.0f,
            ay = 0.0f,
            az = -LocalPoseProcessor.STANDARD_GRAVITY.toFloat(),
            sensorType = AccelerometerSensorType.ACCELEROMETER,
            sensorCoordinateSystem = SensorCoordinateSystem.NED
        )
        val mapFrame = MapFrame()
        val covariance = covarianceMatrix(
            FIX_VARIANCE, 0.0, 0.0,
            0.0, FIX_VARIANCE, 0.0,
            0.0, 0.0, FIX_VARIANCE
        )
        val position = DoubleArray(3)
        for (index in 0 until to) {
            val fix = fixes[index]
            if (fix != null) {
                mapFrame.localNedToMap(fix.north, 0.0, 0.0, processor.mapAlignment, position)
                val measurement = PositionFixMeasurement()
                measurement.set(
                    timestamp(index - 1), fix.source, position[0], position[1],
                    if (fix.height.isNaN()) Double.NaN else position[2], covariance
                )
                measurement.setProfile(fix.profile)
                assertTrue(processor.enqueue(measurement))
            }
            processor.process(attitude, accelerometer, timestamp(index))
        }
    }

    private fun north(processor: LocalPoseProcessor): Double {
        val displacement = DoubleArray(3)
        processor.getNedDisplacement(displacement)
        return displacement[0]
    }

    private fun timestamp(index: Int) = START + index * INTERVAL

    /**
     * A fix to submit.
     *
     * @property north offset north of the origin, in metres.
     * @property profile profile of the fix.
     * @property source identifier of its source.
     * @property height `NaN` for a 2D fix, any other value for a 3D fix at the true height.
     */
    private class Fix(
        val north: Double,
        val profile: Int = 0,
        val source: Int = 1,
        val height: Double = Double.NaN
    )

    private companion object {
        const val START = 1_000_000_000L
        const val INTERVAL = 20_000_000L
        const val FIX_VARIANCE = 0.25
        const val OUTLIER = 20.0
        const val MODERATE_OUTLIER = 8.0
        const val FAR = 100.0
        const val QUERIES = 1000
    }
}
