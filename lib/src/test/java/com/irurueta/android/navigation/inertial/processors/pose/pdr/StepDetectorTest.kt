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

package com.irurueta.android.navigation.inertial.processors.pose.pdr

import android.location.Location
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.releaseMocks
import com.irurueta.android.navigation.inertial.toNEDPosition
import com.irurueta.navigation.inertial.estimators.NEDGravityEstimator
import io.mockk.every
import io.mockk.mockk
import org.junit.AfterClass
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.sin

/**
 * Tests of [StepDetector] with a synthetic gait: the specific force norm is `g + A sin(2π fs t)`
 * with `fs` the step frequency, on the vertical axis.
 */
class StepDetectorTest {

    @Test
    fun constructor_startsEmpty() {
        val detector = StepDetector()

        assertEquals(0, detector.stepCount)
        assertEquals(0L, detector.stepTimeNs)
        assertTrue(detector.durationSeconds.isNaN())
        assertTrue(detector.forceVariance.isNaN())
        assertTrue(detector.peakHeight.isNaN())
        assertEquals(9.80665, detector.expectedGravityNorm, 0.0)
    }

    @Test
    fun expectedGravityNorm_followsSettings() {
        val measured = StepDetector(StepDetectorSettings(gravityNorm = 9.79))
        assertEquals(9.79, measured.expectedGravityNorm, 0.0)

        val location = mockk<Location>()
        every { location.latitude } returns 40.4
        every { location.longitude } returns -3.7
        every { location.altitude } returns 650.0
        val modelled = NEDGravityEstimator.estimateGravityAndReturnNew(location.toNEDPosition()).norm
        val detector = StepDetector()
        detector.settings = StepDetectorSettings(location = location)
        assertEquals(modelled, detector.expectedGravityNorm, 0.0)
        assertEquals(location, detector.settings.location)
    }

    @Test
    fun process_whenSinusoidalGait_detectsEveryStepWithRightDuration() {
        for (rate in intArrayOf(50, 200, 500)) {
            val detector = StepDetector()
            val stepFrequency = 2.0
            var detected = 0
            val dtNs = 1_000_000_000L / rate
            for (k in 0 until rate * 20) {
                val t = k * dtNs
                if (detector.process(0.0, 0.0, force(t, stepFrequency, 3.0), t)) {
                    detected++
                    assertEquals(detected, detector.stepCount)
                    if (detected > 1) {
                        assertEquals(0.5, detector.durationSeconds, 1.5 / rate)
                        assertTrue(detector.forceVariance > 0.0)
                        assertEquals(
                            4.5, detector.forceVariance, 0.5
                        )
                    }
                }
            }

            assertTrue("rate $rate steps $detected", abs(detected - 40) <= 1)
            assertTrue(detector.peakHeight > 1.0)
            assertTrue(detector.stepTimeNs > 0L)
        }
    }

    @Test
    fun process_whenMeasurement_subtractsBiasAndDetects() {
        val detector = StepDetector()
        val measurement = AccelerometerSensorMeasurement()
        measurement.bz = 0.5f
        var detected = 0
        for (k in 0 until 1000) {
            val t = k * 10_000_000L
            measurement.az = (force(t, 2.0, 3.0) + 0.5).toFloat()
            if (detector.process(measurement, t)) {
                detected++
            }
        }

        assertTrue(abs(detected - 20) <= 1)
    }

    @Test
    fun process_whenBelowAmplitudeThreshold_detectsNothing() {
        val detector = StepDetector()

        for (k in 0 until 1000) {
            val t = k * 10_000_000L
            assertFalse(detector.process(0.0, 0.0, force(t, 2.0, 0.5), t))
        }

        assertEquals(0, detector.stepCount)
    }

    @Test
    fun process_whenFasterThanMinimumInterval_ignoresExtraPeaks() {
        // 6 Hz would be a step every 0.167 s, shorter than the minimum interval of 0.25 s
        val detector = StepDetector(StepDetectorSettings(adaptiveThresholdFraction = 0.0))
        var previous = Long.MIN_VALUE
        for (k in 0 until 1000) {
            val t = k * 10_000_000L
            if (detector.process(0.0, 0.0, force(t, 6.0, 3.0), t)) {
                if (previous != Long.MIN_VALUE) {
                    assertTrue((detector.stepTimeNs - previous) >= 250_000_000L)
                }
                previous = detector.stepTimeNs
            }
        }

        assertTrue(detector.stepCount > 0)
        assertTrue(detector.stepCount <= 40)
    }

    @Test
    fun process_whenGaitInterruptedLongerThanMaximum_durationIsNaNForNextStep() {
        val detector = StepDetector()
        var t = 0L
        val dtNs = 10_000_000L
        for (k in 0 until 300) {
            detector.process(0.0, 0.0, force(t, 2.0, 3.0), t)
            t += dtNs
        }
        assertTrue(detector.stepCount > 2)
        // stand still for 4 s
        for (k in 0 until 400) {
            detector.process(0.0, 0.0, 9.80665, t)
            t += dtNs
        }
        val before = detector.stepCount
        var first = true
        for (k in 0 until 300) {
            if (detector.process(0.0, 0.0, force(t, 2.0, 3.0), t) && first) {
                first = false
                assertEquals(before + 1, detector.stepCount)
                assertTrue(detector.durationSeconds.isNaN())
                assertTrue(detector.forceVariance.isNaN())
            }
            t += dtNs
        }
        assertFalse(first)
    }

    @Test
    fun process_whenJolt_keepsDetectingSteps() {
        for (rate in intArrayOf(50, 200, 500)) {
            for (jolt in doubleArrayOf(20.0, 60.0)) {
                val detector = StepDetector()
                val dtNs = 1_000_000_000L / rate
                var stepsAfterJolt = 0
                var firstAfterJolt = Double.NaN
                for (k in 0 until rate * 60) {
                    val t = k * dtNs
                    val seconds = t * 1e-9
                    val extra = if (seconds >= 20.0 && seconds < 20.1) jolt else 0.0
                    if (detector.process(0.0, 0.0, force(t, 1.9, 3.0) + extra, t) && seconds > 20.5) {
                        stepsAfterJolt++
                        if (firstAfterJolt.isNaN()) {
                            firstAfterJolt = seconds
                        }
                    }
                }

                // 39.5 s at 1.9 steps per second; a large jolt can hide the steps of the maximum
                // step interval (2 s)
                assertTrue("$rate Hz $jolt m/s² steps $stepsAfterJolt", stepsAfterJolt in 70..76)
                assertTrue("$rate Hz $jolt m/s² first $firstAfterJolt", firstAfterJolt < 22.6)
            }
        }
    }

    @Test
    fun process_whenFirstPeakIsAJolt_recoversAfterTheMaximumInterval() {
        val detector = StepDetector()
        for (k in 0 until 1000) {
            val t = k * 10_000_000L
            val extra = if (k in 10..20) 60.0 else 0.0
            detector.process(0.0, 0.0, force(t, 2.0, 3.0) + extra, t)
        }

        assertTrue("steps ${detector.stepCount}", detector.stepCount >= 14)
    }

    @Test
    fun process_whenRepeatedTimestamp_isIgnored() {
        val detector = StepDetector()
        assertFalse(detector.process(0.0, 0.0, 9.8, 10L))
        assertFalse(detector.process(0.0, 0.0, 100.0, 10L))
        assertEquals(0, detector.stepCount)
    }

    @Test
    fun process_whenBadInputOrBackwardsTime_resets() {
        val detector = StepDetector()
        feedGait(detector, 300)
        assertTrue(detector.stepCount > 0)

        assertFalse(detector.process(Double.NaN, 0.0, 9.8, 5_000_000_000L))
        assertEquals(0, detector.stepCount)

        feedGait(detector, 300)
        assertTrue(detector.stepCount > 0)
        assertFalse(detector.process(0.0, 0.0, 9.8, 0L))
        assertEquals(0, detector.stepCount)
    }

    @Test
    fun reset_clearsStateAndKeepsSettings() {
        val settings = StepDetectorSettings(peakAmplitudeThreshold = 2.0)
        val detector = StepDetector(settings)
        feedGait(detector, 300)
        assertTrue(detector.stepCount > 0)

        detector.reset()

        assertEquals(0, detector.stepCount)
        assertEquals(0L, detector.stepTimeNs)
        assertTrue(detector.durationSeconds.isNaN())
        assertTrue(detector.forceVariance.isNaN())
        assertTrue(detector.peakHeight.isNaN())
        assertEquals(settings, detector.settings)
        feedGait(detector, 300)
        assertTrue(detector.stepCount > 0)
    }

    private fun feedGait(detector: StepDetector, samples: Int) {
        for (k in 0 until samples) {
            val t = k * 10_000_000L
            detector.process(0.0, 0.0, force(t, 2.0, 3.0), t)
        }
    }

    private fun force(timestampNs: Long, stepFrequency: Double, amplitude: Double): Double =
        9.80665 + amplitude * sin(2.0 * PI * stepFrequency * timestampNs * 1e-9)

    private companion object {
        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
