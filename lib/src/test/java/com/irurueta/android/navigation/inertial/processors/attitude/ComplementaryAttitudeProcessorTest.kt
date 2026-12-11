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
import com.irurueta.android.navigation.inertial.ENUtoNEDConverter
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerAndGyroscopeSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerGyroscopeAndMagnetometerSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GravityAndGyroscopeSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GravityGyroscopeAndMagnetometerSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.simulation.Metrics
import com.irurueta.android.navigation.inertial.simulation.SensorFrame
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.Trajectories
import com.irurueta.android.navigation.inertial.simulation.toFrame
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.inertial.wmm.WMMEarthMagneticFluxDensityEstimator
import java.util.Date
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Assert.fail
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner

@RunWith(RobolectricTestRunner::class)
class ComplementaryAttitudeProcessorTest {

    private val field = doubleArrayOf(0.0, 24.5, -36.0)
    private val flatAccel = doubleArrayOf(0.0, 0.0, G)
    private val zero = doubleArrayOf(0.0, 0.0, 0.0)

    private fun frame(
        timestampNs: Long,
        accelerometer: DoubleArray = flatAccel,
        gyroscope: DoubleArray = zero,
        magnetometer: DoubleArray = field
    ) = SensorFrame(timestampNs, accelerometer, gyroscope, magnetometer, accelerometer)

    private fun ts(k: Int, rateHz: Int = 100) = START_NS + k * (1_000_000_000L / rateHz)

    /**
     * Angle in degrees between the attitude of the processor and a device-to-ENU truth.
     */
    private fun errorDeg(processor: ComplementaryAttitudeProcessor, truth: Quaternion): Double {
        val enu = Quaternion()
        ENUtoNEDConverter.convert(processor.fusedAttitude, enu)
        return Math.toDegrees(Metrics.attitudeErrorRad(enu, truth))
    }

    private fun identity() = Quaternion(1.0, 0.0, 0.0, 0.0)

    @Test
    fun constructor_hasExpectedDefaults() {
        val processor = ComplementaryAttitudeProcessor()

        assertEquals(ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING, processor.mode)
        assertEquals(1.0, processor.tiltTimeConstant, 0.0)
        assertEquals(4.0, processor.headingTimeConstant, 0.0)
        assertEquals(
            ComplementaryAttitudeProcessor.StepType.RUNGE_KUTTA, processor.stepType
        )
        assertEquals(0.980665, processor.accelerationGate, 1e-9)
        assertEquals(0.3, processor.magnetometerNormTolerance, 0.0)
        assertNull(processor.location)
        assertFalse(processor.useWorldMagneticModel)
        assertNull(processor.worldMagneticModel)
        assertNull(processor.currentDate)
        assertNull(processor.processorListener)
        assertFalse(processor.isInitialized)
        assertEquals(1.0, processor.fusedAttitude.a, 0.0)
    }

    @Test
    fun setters_storeValidValues() {
        val processor = ComplementaryAttitudeProcessor(ComplementaryAttitudeProcessor.Mode.TILT_ONLY)
        assertEquals(ComplementaryAttitudeProcessor.Mode.TILT_ONLY, processor.mode)

        processor.tiltTimeConstant = 2.0
        processor.headingTimeConstant = 8.0
        processor.accelerationGate = 0.5
        processor.magnetometerNormTolerance = 0.1
        processor.stepType = ComplementaryAttitudeProcessor.StepType.EULER
        processor.mode = ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING
        val date = Date()
        processor.currentDate = date
        val listener = ComplementaryAttitudeProcessor.OnProcessedListener { _, _, _, _ -> }
        processor.processorListener = listener

        assertEquals(2.0, processor.tiltTimeConstant, 0.0)
        assertEquals(8.0, processor.headingTimeConstant, 0.0)
        assertEquals(0.5, processor.accelerationGate, 0.0)
        assertEquals(0.1, processor.magnetometerNormTolerance, 0.0)
        assertEquals(ComplementaryAttitudeProcessor.StepType.EULER, processor.stepType)
        assertEquals(ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING, processor.mode)
        assertSame(date, processor.currentDate)
        assertSame(listener, processor.processorListener)
    }

    @Test
    fun setters_rejectInvalidValues() {
        val processor = ComplementaryAttitudeProcessor()
        val invalid = doubleArrayOf(
            0.0, -1.0, Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY
        )
        for (value in invalid) {
            assertRejected { processor.tiltTimeConstant = value }
            assertRejected { processor.headingTimeConstant = value }
            assertRejected { processor.accelerationGate = value }
            assertRejected { processor.magnetometerNormTolerance = value }
        }
        assertEquals(1.0, processor.tiltTimeConstant, 0.0)
        assertEquals(4.0, processor.headingTimeConstant, 0.0)
    }

    private fun assertRejected(block: () -> Unit) {
        try {
            block()
            fail("IllegalArgumentException expected")
        } catch (ignore: IllegalArgumentException) {
            // expected
        }
    }

    @Test
    fun process_flatStatic_matchesTruthAndNotifiesListener() {
        var count = 0
        var lastAccuracy: SensorAccuracy? = null
        var lastMagnetometerAccuracy: SensorAccuracy? = null
        val processor = ComplementaryAttitudeProcessor()
        processor.processorListener =
            ComplementaryAttitudeProcessor.OnProcessedListener { p, attitude, accuracy, magAccuracy ->
                assertSame(processor, p)
                assertSame(processor.fusedAttitude, attitude)
                count++
                lastAccuracy = accuracy
                lastMagnetometerAccuracy = magAccuracy
            }

        for (k in 0 until 50) {
            assertTrue(processor.process(frame(ts(k)).toGravityGyroscopeMagnetometer()))
        }

        assertEquals(50, count)
        assertEquals(SensorAccuracy.HIGH, lastAccuracy)
        assertEquals(SensorAccuracy.HIGH, lastMagnetometerAccuracy)
        assertTrue(processor.isInitialized)
        assertTrue(processor.isTiltReliable)
        assertEquals(0.0, errorDeg(processor, identity()), 1e-6)
    }

    @Test
    fun process_allSynchronizedMeasurementTypes_areSupported() {
        val processors = List(4) { ComplementaryAttitudeProcessor() }
        val tiltOnly = ComplementaryAttitudeProcessor(ComplementaryAttitudeProcessor.Mode.TILT_ONLY)
        for (k in 0 until 10) {
            val f = frame(ts(k))
            assertTrue(processors[0].process(f.toGravityGyroscope()))
            assertTrue(processors[1].process(f.toAccelerometerGyroscope()))
            assertTrue(processors[2].process(f.toAccelerometerGyroscopeMagnetometer()))
            assertTrue(processors[3].process(f.toGravityGyroscopeMagnetometer()))
            assertTrue(tiltOnly.process(f.toGravityGyroscopeMagnetometer()))
        }
        for (p in processors) {
            // tilt is flat for all of them; heading is only absolute with a magnetometer
            assertTrue(p.isInitialized)
        }
        assertEquals(0.0, errorDeg(processors[2], identity()), 1e-6)
        assertEquals(0.0, errorDeg(processors[3], identity()), 1e-6)
        // tilt-only ignores the magnetometer, so heading is the arbitrary reference one
        assertEquals(0.0, errorDeg(tiltOnly, identity()), 1e-6)
    }

    @Test
    fun process_missingMeasurements_returnsFalse() {
        val processor = ComplementaryAttitudeProcessor()

        assertFalse(processor.process(AccelerometerAndGyroscopeSyncedSensorMeasurement()))
        assertFalse(processor.process(GravityAndGyroscopeSyncedSensorMeasurement()))
        assertFalse(
            processor.process(AccelerometerGyroscopeAndMagnetometerSyncedSensorMeasurement())
        )
        assertFalse(processor.process(GravityGyroscopeAndMagnetometerSyncedSensorMeasurement()))
        assertFalse(processor.isInitialized)
    }

    @Test
    fun process_degenerateInputs_neverProduceNaN() {
        val processor = ComplementaryAttitudeProcessor()
        assertTrue(processor.process(frame(ts(0)).toGravityGyroscopeMagnetometer()))

        // free fall (zero specific force), NaN and infinite values
        assertFalse(
            processor.process(
                frame(ts(1), accelerometer = zero).toGravityGyroscopeMagnetometer()
            )
        )
        assertFalse(
            processor.process(
                frame(ts(2), accelerometer = doubleArrayOf(Double.NaN, 0.0, G))
                    .toGravityGyroscopeMagnetometer()
            )
        )
        assertFalse(
            processor.process(
                frame(ts(3), gyroscope = doubleArrayOf(0.0, Double.NaN, 0.0))
                    .toGravityGyroscopeMagnetometer()
            )
        )
        assertFalse(
            processor.process(
                frame(ts(4), gyroscope = doubleArrayOf(Double.POSITIVE_INFINITY, 0.0, 0.0))
                    .toGravityGyroscopeMagnetometer()
            )
        )
        // zero and NaN magnetometer in heading mode are ignored
        assertTrue(
            processor.process(frame(ts(5), magnetometer = zero).toGravityGyroscopeMagnetometer())
        )
        assertTrue(
            processor.process(
                frame(ts(6), magnetometer = doubleArrayOf(Double.NaN, 1.0, 1.0))
                    .toGravityGyroscopeMagnetometer()
            )
        )

        val q = processor.fusedAttitude
        assertTrue(q.a.isFinite() && q.b.isFinite() && q.c.isFinite() && q.d.isFinite())
        assertEquals(0.0, errorDeg(processor, identity()), 1e-6)
    }

    @Test
    fun process_repeatedOrDecreasingTimestamp_isIgnored() {
        val processor = ComplementaryAttitudeProcessor()
        assertTrue(processor.process(frame(ts(1)).toGravityGyroscope()))

        assertFalse(processor.process(frame(ts(1)).toGravityGyroscope()))
        assertFalse(processor.process(frame(ts(0)).toGravityGyroscope()))
        assertTrue(processor.process(frame(ts(2)).toGravityGyroscope()))
    }

    @Test
    fun process_accelerationOutsideGate_skipsTiltCorrection() {
        val processor = ComplementaryAttitudeProcessor()
        for (k in 0 until 10) {
            processor.process(frame(ts(k)).toGravityGyroscopeMagnetometer())
        }
        assertTrue(processor.isTiltReliable)

        // 50 % more specific force: gate rejects it, gyroscope is zero so attitude is held even
        // though the direction of the (rejected) sample is 40 degrees off
        val tilted = doubleArrayOf(0.0, 1.5 * G * Math.sin(Math.toRadians(40.0)),
            1.5 * G * Math.cos(Math.toRadians(40.0)))
        for (k in 10 until 60) {
            assertTrue(
                processor.process(
                    frame(ts(k), accelerometer = tilted).toGravityGyroscope()
                )
            )
            assertFalse(processor.isTiltReliable)
        }
        assertEquals(0.0, errorDeg(processor, identity()), 1e-6)

        // the same direction with a valid norm is corrected
        val valid = doubleArrayOf(0.0, G * Math.sin(Math.toRadians(40.0)),
            G * Math.cos(Math.toRadians(40.0)))
        for (k in 60 until 700) {
            processor.process(frame(ts(k), accelerometer = valid).toGravityGyroscope())
        }
        assertTrue(processor.isTiltReliable)
        assertTrue(errorDeg(processor, identity()) > 39.0)
    }

    @Test
    fun process_gyroscopeOnlyRotation_isIntegratedOnTheRight() {
        // rotation of 90 degrees about the body z axis (device frame) at 90 deg/s with accelerometer
        // gate closed, so only the gyroscope drives the attitude
        for (stepType in ComplementaryAttitudeProcessor.StepType.values()) {
            val processor = ComplementaryAttitudeProcessor(
                ComplementaryAttitudeProcessor.Mode.TILT_ONLY
            )
            processor.stepType = stepType
            val rate = doubleArrayOf(0.0, 0.0, Math.toRadians(90.0))
            assertTrue(processor.process(frame(ts(0, 200), gyroscope = rate).toGravityGyroscope()))
            for (k in 1..200) {
                val f = frame(
                    ts(k, 200),
                    accelerometer = doubleArrayOf(0.0, 0.0, 3.0 * G),
                    gyroscope = rate
                )
                assertTrue(processor.process(f.toGravityGyroscope()))
                assertFalse(processor.isTiltReliable)
            }

            // device z axis (up) rotated by 90 degrees: heading changes by 90 degrees
            val enu = Quaternion()
            ENUtoNEDConverter.convert(processor.fusedAttitude, enu)
            val expected = Quaternion(Math.cos(Math.PI / 4.0), 0.0, 0.0, Math.sin(Math.PI / 4.0))
            // the initial attitude of a flat device has the arbitrary reference heading, compare
            // the relative rotation with the initial one
            val initial = Quaternion()
            ENUtoNEDConverter.convert(
                ComplementaryAttitudeProcessor(ComplementaryAttitudeProcessor.Mode.TILT_ONLY)
                    .also { it.process(frame(ts(0)).toGravityGyroscope()) }.fusedAttitude,
                initial
            )
            val relative = Quaternion()
            Quaternion.product(initial.inverseAndReturnNew(), enu, relative)
            assertEquals(0.0, Math.toDegrees(Metrics.attitudeErrorRad(relative, expected)), 1e-3)
        }
    }

    @Test
    fun process_tiltOnly_ignoresMagnetometer() {
        val processor = ComplementaryAttitudeProcessor(ComplementaryAttitudeProcessor.Mode.TILT_ONLY)
        val spike = doubleArrayOf(500.0, -300.0, 100.0)

        for (k in 0 until 50) {
            processor.process(frame(ts(k), magnetometer = spike).toGravityGyroscopeMagnetometer())
        }

        val q = processor.fusedAttitude
        val reference = ComplementaryAttitudeProcessor(ComplementaryAttitudeProcessor.Mode.TILT_ONLY)
        reference.process(frame(ts(0)).toGravityGyroscopeMagnetometer())
        assertEquals(reference.fusedAttitude.a, q.a, 1e-12)
        assertEquals(reference.fusedAttitude.d, q.d, 1e-12)
        assertFalse(processor.isHeadingCorrected)
    }

    @Test
    fun process_magnetometerSpike_isRejected() {
        val processor = ComplementaryAttitudeProcessor()
        for (k in 0 until 100) {
            processor.process(frame(ts(k)).toGravityGyroscopeMagnetometer())
        }
        assertTrue(processor.isHeadingCorrected)

        // sample with a norm 5 times larger than expected and a different direction
        val spike = doubleArrayOf(150.0, 100.0, -200.0)
        for (k in 100 until 150) {
            assertTrue(
                processor.process(frame(ts(k), magnetometer = spike).toGravityGyroscopeMagnetometer())
            )
            assertFalse(processor.isHeadingCorrected)
        }

        assertEquals(0.0, errorDeg(processor, identity()), 1e-6)
    }

    @Test
    fun process_sustainedMagnetometerChange_withoutModel_restartsExpectedNorm() {
        val processor = ComplementaryAttitudeProcessor()
        for (k in 0 until 50) {
            processor.process(frame(ts(k)).toGravityGyroscopeMagnetometer())
        }

        // field twice as strong with the same direction: rejected for 2 s, then accepted
        val strong = DoubleArray(3) { 2.0 * field[it] }
        var corrected = false
        for (k in 50 until 450) {
            processor.process(frame(ts(k), magnetometer = strong).toGravityGyroscopeMagnetometer())
            if (processor.isHeadingCorrected && k < 100) {
                fail("sample should have been rejected at $k")
            }
            corrected = corrected || processor.isHeadingCorrected
        }

        assertTrue(corrected)
        assertEquals(0.0, errorDeg(processor, identity()), 1e-6)
    }

    @Test
    fun process_fieldParallelToGravity_doesNotCorrectHeading() {
        val processor = ComplementaryAttitudeProcessor()
        // vertical field: horizontal component is zero, heading is undefined
        val vertical = doubleArrayOf(0.0, 0.0, -40.0)

        for (k in 0 until 20) {
            assertTrue(
                processor.process(
                    frame(ts(k), magnetometer = vertical).toGravityGyroscopeMagnetometer()
                )
            )
            assertFalse(processor.isHeadingCorrected)
        }

        val q = processor.fusedAttitude
        assertTrue(q.a.isFinite() && q.b.isFinite() && q.c.isFinite() && q.d.isFinite())
    }

    @Test
    fun process_headingInitialisedLateWhenFirstMagnetometerIsMissing() {
        val processor = ComplementaryAttitudeProcessor()
        // first sample without magnetometer measurement (flat, field points north)
        val first = frame(ts(0), magnetometer = zero)
        assertTrue(processor.process(first.toGravityGyroscopeMagnetometer()))
        assertFalse(processor.isHeadingCorrected)

        // the first valid magnetometer sample snaps the heading in a single step
        assertTrue(processor.process(frame(ts(1)).toGravityGyroscopeMagnetometer()))

        assertTrue(processor.isHeadingCorrected)
        assertEquals(0.0, errorDeg(processor, identity()), 1e-6)
    }

    @Test
    fun process_gapLongerThanLimit_reinitialises() {
        val processor = ComplementaryAttitudeProcessor()
        for (k in 0 until 10) {
            processor.process(frame(ts(k)).toGravityGyroscopeMagnetometer())
        }

        // after a long gap the device is upside down: a smooth filter would need seconds, a
        // restart gives the answer immediately
        val gap = ts(10) + 2_000_000_000L
        val upsideDown = doubleArrayOf(0.0, 0.0, -G)
        val upsideDownField = doubleArrayOf(0.0, -24.5, 36.0)
        assertTrue(
            processor.process(
                SensorFrame(gap, upsideDown, zero, upsideDownField, upsideDown)
                    .toGravityGyroscopeMagnetometer()
            )
        )

        // device flipped about x axis: device-to-ENU rotation of 180 degrees about x
        val expected = Quaternion(0.0, 1.0, 0.0, 0.0)
        assertEquals(0.0, errorDeg(processor, expected), 1e-6)
    }

    @Test
    fun process_modeChange_restartsFilter() {
        val processor = ComplementaryAttitudeProcessor()
        for (k in 0 until 10) {
            processor.process(frame(ts(k)).toGravityGyroscopeMagnetometer())
        }
        processor.mode = ComplementaryAttitudeProcessor.Mode.TILT_ONLY

        val tilt = doubleArrayOf(0.0, G * Math.sin(Math.toRadians(30.0)), G * Math.cos(Math.toRadians(30.0)))
        assertTrue(processor.process(frame(ts(10), accelerometer = tilt).toGravityGyroscope()))

        // restart gives the measured tilt immediately: x axis of the device stays horizontal
        val enuAngle = Quaternion()
        ENUtoNEDConverter.convert(processor.fusedAttitude, enuAngle)
        val up = rotate(enuAngle, doubleArrayOf(0.0, 0.0, 1.0))
        // device z axis expressed in ENU has an up component cos(30 degrees)
        assertEquals(Math.cos(Math.toRadians(30.0)), up[2], 1e-6)
    }

    private fun rotate(q: Quaternion, v: DoubleArray): DoubleArray {
        val a = q.a
        val b = q.b
        val c = q.c
        val d = q.d
        return doubleArrayOf(
            (1.0 - 2.0 * (c * c + d * d)) * v[0] + 2.0 * (b * c - a * d) * v[1] +
                    2.0 * (b * d + a * c) * v[2],
            2.0 * (b * c + a * d) * v[0] + (1.0 - 2.0 * (b * b + d * d)) * v[1] +
                    2.0 * (c * d - a * b) * v[2],
            2.0 * (b * d - a * c) * v[0] + 2.0 * (c * d + a * b) * v[1] +
                    (1.0 - 2.0 * (b * b + c * c)) * v[2]
        )
    }

    @Test
    fun reset_restoresInitialState() {
        val processor = ComplementaryAttitudeProcessor()
        for (k in 0 until 10) {
            processor.process(frame(ts(k)).toGravityGyroscopeMagnetometer())
        }
        assertTrue(processor.isInitialized)

        processor.reset()

        assertFalse(processor.isInitialized)
        assertFalse(processor.isTiltReliable)
        assertFalse(processor.isHeadingCorrected)
        assertEquals(1.0, processor.fusedAttitude.a, 0.0)
        assertEquals(0.0, processor.fusedAttitude.b, 0.0)
        // an older timestamp is accepted again after a reset
        assertTrue(processor.process(frame(ts(0)).toGravityGyroscopeMagnetometer()))
        assertTrue(processor.isInitialized)
    }

    @Test
    fun process_worldMagneticModel_appliesDeclination() {
        val location = Location("test").apply {
            latitude = 45.0
            longitude = 10.0
            altitude = 100.0
        }
        val date = Date(1_700_000_000_000L)
        val withModel = ComplementaryAttitudeProcessor()
        withModel.location = location
        withModel.currentDate = date
        withModel.useWorldMagneticModel = true
        val withoutModel = ComplementaryAttitudeProcessor()

        for (k in 0 until 10) {
            withModel.process(frame(ts(k)).toGravityGyroscopeMagnetometer())
            withoutModel.process(frame(ts(k)).toGravityGyroscopeMagnetometer())
        }

        val estimator = WMMEarthMagneticFluxDensityEstimator()
        val declination = estimator.getDeclination(
            Math.toRadians(45.0), Math.toRadians(10.0), 100.0, date
        )
        assertTrue(Math.abs(declination) > Math.toRadians(0.5))
        val difference = Metrics.attitudeErrorRad(
            withModel.fusedAttitude, withoutModel.fusedAttitude
        )
        assertEquals(Math.abs(declination), difference, 1e-6)
        assertNotNull(withModel.location)
    }

    @Test
    fun process_worldMagneticModelWithoutLocation_behavesAsWithoutModel() {
        val processor = ComplementaryAttitudeProcessor()
        processor.useWorldMagneticModel = true
        processor.worldMagneticModel = null

        for (k in 0 until 10) {
            processor.process(frame(ts(k)).toGravityGyroscopeMagnetometer())
        }

        assertEquals(0.0, errorDeg(processor, identity()), 1e-6)
    }

    @Test
    fun process_worldMagneticModelNorm_rejectsDisturbedField() {
        val location = Location("test").apply {
            latitude = 45.0
            longitude = 10.0
            altitude = 100.0
        }
        val processor = ComplementaryAttitudeProcessor()
        processor.location = location
        processor.currentDate = Date(1_700_000_000_000L)
        processor.useWorldMagneticModel = true
        // model is used with an explicit model instance too
        processor.worldMagneticModel =
            com.irurueta.navigation.inertial.wmm.WorldMagneticModel()

        // first sample accepted (norm 43.5 uT is close to the model one), then a spike rejected
        assertTrue(processor.process(frame(ts(0)).toGravityGyroscopeMagnetometer()))
        val spike = doubleArrayOf(0.0, 245.0, -360.0)
        for (k in 1 until 20) {
            processor.process(frame(ts(k), magnetometer = spike).toGravityGyroscopeMagnetometer())
            assertFalse(processor.isHeadingCorrected)
        }
    }

    @Test
    fun process_initialisationMatchesTruthForAnyAttitude() {
        // 180 degree rotations and diagonal ones exercise every branch of the matrix to quaternion
        // conversion
        val axes = listOf(
            doubleArrayOf(1.0, 0.0, 0.0), doubleArrayOf(0.0, 1.0, 0.0),
            doubleArrayOf(0.0, 0.0, 1.0), doubleArrayOf(1.0, 1.0, 0.0),
            doubleArrayOf(0.0, 1.0, 1.0), doubleArrayOf(1.0, 0.0, 1.0)
        )
        for (axis in axes) {
            val norm = Math.sqrt(axis.sumOf { it * it })
            for (angleDeg in listOf(30.0, 100.0, 150.0, 179.0)) {
                val half = Math.toRadians(angleDeg) / 2.0
                val s = Math.sin(half) / norm
                val truth = Quaternion(Math.cos(half), axis[0] * s, axis[1] * s, axis[2] * s)
                for (mode in ComplementaryAttitudeProcessor.Mode.values()) {
                    val processor = ComplementaryAttitudeProcessor(mode)
                    val samples = SensorStreamSimulator.simulate(
                        Trajectories.staticAt(truth, 0.1), 50
                    )
                    assertTrue(processor.process(samples[0].toFrame().toGravityGyroscopeMagnetometer()))
                    if (mode == ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING) {
                        assertEquals(0.0, errorDeg(processor, truth), 1e-4)
                    }
                    val q = processor.fusedAttitude
                    assertEquals(1.0, q.a * q.a + q.b * q.b + q.c * q.c + q.d * q.d, 1e-9)
                }
            }
        }
    }

    private companion object {
        const val G = 9.80665
        const val START_NS = 1_000_000_000L
    }
}
