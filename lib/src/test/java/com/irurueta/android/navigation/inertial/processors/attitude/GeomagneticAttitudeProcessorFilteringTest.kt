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

package com.irurueta.android.navigation.inertial.processors.attitude

import android.location.Location
import com.irurueta.android.navigation.inertial.collectors.measurements.GravityAndMagnetometerSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GravitySensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.releaseMocks
import com.irurueta.android.navigation.inertial.toNEDPosition
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.inertial.wmm.WMMEarthMagneticFluxDensityEstimator
import io.mockk.every
import io.mockk.impl.annotations.MockK
import io.mockk.junit4.MockKRule
import org.junit.AfterClass
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import java.util.Date
import kotlin.math.exp

/**
 * Tests the declination cache, the magnetometer filter and gate, and the degenerate-geometry
 * guard of [BaseGeomagneticAttitudeProcessor] (issue #14, items 5-6).
 */
class GeomagneticAttitudeProcessorFilteringTest {

    @get:Rule
    val mockkRule = MockKRule(this)

    @MockK
    private lateinit var location: Location

    @Test
    fun magnetometerSettings_haveExpectedDefaultsAndValidation() {
        val processor = GeomagneticAttitudeProcessor()

        assertEquals(0.2, processor.magnetometerTimeConstant, 0.0)
        assertEquals(0.3, processor.magnetometerNormTolerance, 0.0)
        assertEquals(24L * 60L * 60L * 1000L, processor.declinationUpdateIntervalMillis)

        processor.magnetometerTimeConstant = 1.0
        processor.magnetometerNormTolerance = 0.5
        processor.declinationUpdateIntervalMillis = 1000L
        assertEquals(1.0, processor.magnetometerTimeConstant, 0.0)
        assertEquals(0.5, processor.magnetometerNormTolerance, 0.0)
        assertEquals(1000L, processor.declinationUpdateIntervalMillis)

        assertThrows(IllegalArgumentException::class.java) {
            processor.magnetometerTimeConstant = 0.0
        }
        assertThrows(IllegalArgumentException::class.java) {
            processor.magnetometerTimeConstant = Double.NaN
        }
        assertThrows(IllegalArgumentException::class.java) {
            processor.magnetometerNormTolerance = 0.0
        }
        assertThrows(IllegalArgumentException::class.java) {
            processor.magnetometerNormTolerance = Double.POSITIVE_INFINITY
        }
        assertThrows(IllegalArgumentException::class.java) {
            processor.declinationUpdateIntervalMillis = 0L
        }
    }

    @Test
    fun process_whenFixedLocationAndDate_evaluatesWorldMagneticModelOnce() {
        val processor = GeomagneticAttitudeProcessor()
        processor.location = getLocation()
        processor.useWorldMagneticModel = true
        // field of the model at a random location is not the simulated one
        processor.magnetometerNormTolerance = 1e9
        val date = Date(1_800_000_000_000L)
        processor.currentDate = date
        assertEquals(0, processor.worldMagneticModelEvaluationCount)

        for (i in 0 until 1000) {
            assertTrue(processor.process(syncedSample(i, FIELD_X, FIELD_Y, FIELD_Z)))
        }
        assertEquals(1, processor.worldMagneticModelEvaluationCount)

        // date moving less than the interval does not evaluate again
        processor.declinationUpdateIntervalMillis = 1000L
        processor.currentDate = Date(date.time + 500L)
        assertTrue(processor.process(syncedSample(1000, FIELD_X, FIELD_Y, FIELD_Z)))
        assertEquals(2, processor.worldMagneticModelEvaluationCount)
        assertTrue(processor.process(syncedSample(1001, FIELD_X, FIELD_Y, FIELD_Z)))
        assertEquals(2, processor.worldMagneticModelEvaluationCount)

        // date moving more than the interval evaluates again
        processor.currentDate = Date(date.time + 5000L)
        assertTrue(processor.process(syncedSample(1002, FIELD_X, FIELD_Y, FIELD_Z)))
        assertEquals(3, processor.worldMagneticModelEvaluationCount)

        // changing location invalidates cache
        processor.location = getLocation()
        assertTrue(processor.process(syncedSample(1003, FIELD_X, FIELD_Y, FIELD_Z)))
        assertEquals(4, processor.worldMagneticModelEvaluationCount)

        // changing model flag invalidates cache
        processor.useWorldMagneticModel = false
        processor.useWorldMagneticModel = true
        assertTrue(processor.process(syncedSample(1004, FIELD_X, FIELD_Y, FIELD_Z)))
        assertEquals(5, processor.worldMagneticModelEvaluationCount)
    }

    @Test
    fun process_whenNoWorldMagneticModel_doesNotEvaluateIt() {
        val processor = GeomagneticAttitudeProcessor()
        processor.location = getLocation()

        assertTrue(processor.process(syncedSample(0, FIELD_X, FIELD_Y, FIELD_Z)))
        assertEquals(0, processor.worldMagneticModelEvaluationCount)
    }

    @Test
    fun process_whenModelNormGate_rejectsSpikeAndAcceptsExpectedField() {
        val processor = GeomagneticAttitudeProcessor()
        processor.location = getLocation()
        processor.useWorldMagneticModel = true
        processor.currentDate = Date(1_800_000_000_000L)

        // field much larger than any field on Earth is rejected, and nothing was accepted yet
        assertFalse(processor.process(syncedSample(0, 0.0, 500.0, -500.0)))

        // expected norm at location, in micro teslas, is accepted
        val expected = expectedNormMicroTesla(processor)
        assertTrue(
            processor.process(syncedSample(1, 0.0, expected * 0.8, -expected * 0.6))
        )
    }

    @Test
    fun process_whenMagnetometerSpike_doesNotMoveOutput() {
        val processor = GeomagneticAttitudeProcessor()
        for (i in 0 until 100) {
            assertTrue(processor.process(syncedSample(i, FIELD_X, FIELD_Y, FIELD_Z)))
        }
        val before = Quaternion(processor.fusedAttitude)

        // spike: norm is 5 times larger and heading is completely different
        assertTrue(processor.process(syncedSample(100, 200.0, -100.0, -150.0)))

        assertEquals(before, processor.fusedAttitude)

        // a sample with the expected norm keeps being accepted afterwards
        assertTrue(processor.process(syncedSample(101, FIELD_X, FIELD_Y, FIELD_Z)))
        assertEquals(before.toEulerAngles()[2], processor.fusedAttitude.toEulerAngles()[2], 1e-9)
    }

    @Test
    fun process_whenInvalidMagnetometerNorm_isIgnored() {
        val processor = GeomagneticAttitudeProcessor()

        // zero field and no previous valid sample
        assertFalse(processor.process(syncedSample(0, 0.0, 0.0, 0.0)))
        assertTrue(processor.process(syncedSample(1, FIELD_X, FIELD_Y, FIELD_Z)))
        val before = Quaternion(processor.fusedAttitude)

        // zero field after a valid one keeps the output
        assertTrue(processor.process(syncedSample(2, 0.0, 0.0, 0.0)))
        assertEquals(before, processor.fusedAttitude)
    }

    @Test
    fun process_whenRejectedForLongTimeAndNoModel_restartsFromCurrentSample() {
        val processor = GeomagneticAttitudeProcessor()
        for (i in 0 until 10) {
            assertTrue(processor.process(syncedSample(i, FIELD_X, FIELD_Y, FIELD_Z)))
        }

        // field changes permanently to a stronger one with a different heading
        val newX = 30.0
        val newY = 40.0
        val newZ = -70.0
        var t = 10L * 20_000_000L
        val end = t + 3_000_000_000L
        while (t < end) {
            assertTrue(processor.process(syncedSampleAt(t, newX, newY, newZ)))
            t += 100_000_000L
        }

        val reference = GeomagneticAttitudeProcessor()
        assertTrue(reference.process(syncedSampleAt(0L, newX, newY, newZ)))
        assertEquals(
            reference.fusedAttitude.toEulerAngles()[2],
            processor.fusedAttitude.toEulerAngles()[2],
            1e-6
        )
    }

    @Test
    fun process_lowPassIsIndependentFromSamplingRate() {
        val alpha = 1.0 - exp(-1.0)

        // single sample after one time constant
        val single = GeomagneticAttitudeProcessor()
        assertTrue(single.process(syncedSampleAt(0L, FIELD_X, FIELD_Y, FIELD_Z)))
        assertTrue(single.process(syncedSampleAt(200_000_000L, STEP_X, STEP_Y, FIELD_Z)))

        // ten samples to cover the same time
        val many = GeomagneticAttitudeProcessor()
        assertTrue(many.process(syncedSampleAt(0L, FIELD_X, FIELD_Y, FIELD_Z)))
        for (i in 1..10) {
            assertTrue(many.process(syncedSampleAt(i * 20_000_000L, STEP_X, STEP_Y, FIELD_Z)))
        }

        val expectedFilter = GeomagneticAttitudeProcessor()
        assertTrue(
            expectedFilter.process(
                syncedSampleAt(
                    0L,
                    FIELD_X + alpha * (STEP_X - FIELD_X),
                    FIELD_Y + alpha * (STEP_Y - FIELD_Y),
                    FIELD_Z
                )
            )
        )
        val expectedYaw = expectedFilter.fusedAttitude.toEulerAngles()[2]
        assertEquals(expectedYaw, single.fusedAttitude.toEulerAngles()[2], 1e-4)
        assertEquals(expectedYaw, many.fusedAttitude.toEulerAngles()[2], 1e-4)
    }

    @Test
    fun process_whenFieldParallelToGravity_keepsPreviousYawWithoutNaN() {
        // vertical field from the start: heading is undefined, yaw stays at zero
        val vertical = GeomagneticAttitudeProcessor()
        assertTrue(vertical.process(syncedSample(0, 0.0, 0.0, -45.0)))
        val q = vertical.fusedAttitude
        assertFalse(q.a.isNaN() || q.b.isNaN() || q.c.isNaN() || q.d.isNaN())
        assertEquals(0.0, q.toEulerAngles()[2], 0.0)

        // keeps previous yaw when the field becomes parallel to gravity
        val processor = GeomagneticAttitudeProcessor()
        processor.magnetometerTimeConstant = 1e-6
        assertTrue(processor.process(syncedSampleAt(0L, 10.0, 20.0, -20.0)))
        val before = processor.fusedAttitude.toEulerAngles()[2]
        assertTrue(processor.process(syncedSampleAt(1_000_000_000L, 0.0, 0.0, -30.0)))
        assertEquals(before, processor.fusedAttitude.toEulerAngles()[2], 1e-9)
    }

    @Test
    fun reset_clearsMagnetometerFilter() {
        val processor = GeomagneticAttitudeProcessor()
        for (i in 0 until 10) {
            assertTrue(processor.process(syncedSample(i, FIELD_X, FIELD_Y, FIELD_Z)))
        }
        processor.reset()

        // after reset a field with a different norm is accepted as the first sample
        assertTrue(processor.process(syncedSample(10, 60.0, 80.0, -100.0)))
        val reference = GeomagneticAttitudeProcessor()
        assertTrue(reference.process(syncedSample(0, 60.0, 80.0, -100.0)))
        assertEquals(
            reference.fusedAttitude.toEulerAngles()[2],
            processor.fusedAttitude.toEulerAngles()[2],
            1e-9
        )
    }

    private fun syncedSample(index: Int, bx: Double, by: Double, bz: Double) =
        syncedSampleAt(index * 20_000_000L, bx, by, bz)

    private fun syncedSampleAt(timestamp: Long, bx: Double, by: Double, bz: Double) =
        GravityAndMagnetometerSyncedSensorMeasurement(
            GravitySensorMeasurement(0.0f, 0.0f, 9.80665f, timestamp, SensorAccuracy.HIGH),
            MagnetometerSensorMeasurement(
                bx.toFloat(),
                by.toFloat(),
                bz.toFloat(),
                timestamp = timestamp,
                accuracy = SensorAccuracy.HIGH
            ),
            timestamp
        )

    private fun expectedNormMicroTesla(processor: GeomagneticAttitudeProcessor): Double {
        val loc = requireNotNull(processor.location)
        val position = loc.toNEDPosition()
        return WMMEarthMagneticFluxDensityEstimator().getIntensity(
            position.latitude,
            position.longitude,
            position.height,
            processor.currentDate
        ) * 1e6
    }

    private fun getLocation(): Location {
        every { location.latitude }.returns(40.0)
        every { location.longitude }.returns(-3.0)
        every { location.altitude }.returns(650.0)
        return location
    }

    private companion object {
        const val FIELD_X = 0.0
        const val FIELD_Y = 24.5
        const val FIELD_Z = -36.0
        const val STEP_X = 10.0
        const val STEP_Y = 22.0

        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
