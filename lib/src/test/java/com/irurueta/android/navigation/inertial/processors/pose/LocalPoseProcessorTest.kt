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

import android.location.Location
import com.irurueta.android.navigation.inertial.ENUtoNEDConverter
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorCoordinateSystem
import com.irurueta.geometry.EuclideanTransformation3D
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.ECEFFrame
import com.irurueta.navigation.frames.ECEFPosition
import com.irurueta.navigation.frames.ECEFVelocity
import com.irurueta.navigation.frames.NEDFrame
import com.irurueta.navigation.frames.NEDVelocity
import com.irurueta.navigation.frames.converters.NEDtoECEFPositionVelocityConverter
import com.irurueta.navigation.inertial.estimators.NEDGravityEstimator
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNotSame
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

@RunWith(RobolectricTestRunner::class)
class LocalPoseProcessorTest {

    @Test
    fun constructor_whenNoParameters_returnsDefaultValues() {
        val processor = LocalPoseProcessor()

        assertNull(processor.initialLocation)
        assertEquals(NEDVelocity(), processor.initialVelocity)
        assertNull(processor.processorListener)
        assertEquals(STANDARD_GRAVITY, processor.gravityNorm, 0.0)
        assertEquals(LocalPoseProcessor.STANDARD_GRAVITY, processor.gravityNorm, 0.0)
        assertEquals(0.0, processor.timeIntervalSeconds, 0.0)
        assertPose(processor.poseTransformation, Quaternion(), 0.0, 0.0, 0.0, 0.0)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), velocity(processor), 0.0)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), displacement(processor), 0.0)
    }

    @Test
    fun constructor_whenAllParameters_returnsExpectedValues() {
        val location = createLocation()
        val initialVelocity = NEDVelocity(1.0, 2.0, 3.0)
        val listener = LocalPoseProcessor.OnProcessedListener { _, _, _ -> }
        val processor = LocalPoseProcessor(location, initialVelocity, listener)

        val copy = processor.initialLocation
        assertNotNull(copy)
        assertNotSame(location, copy)
        assertEquals(LATITUDE_DEGREES, copy?.latitude ?: Double.NaN, 0.0)
        assertEquals(LONGITUDE_DEGREES, copy?.longitude ?: Double.NaN, 0.0)
        assertEquals(HEIGHT, copy?.altitude ?: Double.NaN, 0.0)
        assertNotSame(initialVelocity, processor.initialVelocity)
        assertEquals(initialVelocity, processor.initialVelocity)
        assertSame(listener, processor.processorListener)
        assertEquals(0.0, processor.timeIntervalSeconds, 0.0)

        // velocity in the start frame (ENU-style axes, heading zero): east, north, up
        assertArrayEquals(doubleArrayOf(2.0, 1.0, -3.0), velocity(processor), 0.0)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), displacement(processor), 0.0)
    }

    @Test
    fun processorListener_whenSet_returnsExpectedValue() {
        val processor = LocalPoseProcessor()
        val listener = LocalPoseProcessor.OnProcessedListener { _, _, _ -> }

        processor.processorListener = listener

        assertSame(listener, processor.processorListener)
    }

    @Test
    fun gravityNorm_whenLocation_usesWgs84Model() {
        val processor = LocalPoseProcessor(createLocation())

        val expected = NEDGravityEstimator.estimateGravityAndReturnNew(
            Math.toRadians(LATITUDE_DEGREES),
            HEIGHT
        ).norm
        assertEquals(expected, processor.gravityNorm, 0.0)
        assertTrue(processor.gravityNorm > 9.78 && processor.gravityNorm < 9.84)
        assertTrue(abs(processor.gravityNorm - STANDARD_GRAVITY) > 1e-4)
    }

    @Test
    fun gravityNorm_whenNoLocation_isStandardGravity() {
        val processor = LocalPoseProcessor()

        assertEquals(STANDARD_GRAVITY, processor.gravityNorm, 0.0)
    }

    @Test
    fun getVelocity_whenWrongLength_throwsIllegalArgumentException() {
        val processor = LocalPoseProcessor()

        assertThrowsIllegalArgument { processor.getVelocity(DoubleArray(2)) }
        assertThrowsIllegalArgument { processor.getVelocity(DoubleArray(4)) }
    }

    @Test
    fun getNedDisplacement_whenWrongLength_throwsIllegalArgumentException() {
        val processor = LocalPoseProcessor()

        assertThrowsIllegalArgument { processor.getNedDisplacement(DoubleArray(2)) }
        assertThrowsIllegalArgument { processor.getNedDisplacement(DoubleArray(4)) }
    }

    @Test
    fun getNedFrame_whenNoLocation_returnsFalse() {
        val processor = LocalPoseProcessor()
        run(processor, Quaternion(), doubleArrayOf(1.0, 0.0, 0.0), STEPS)

        val frame = NEDFrame(1.0, 2.0, 3.0)
        assertFalse(processor.getNedFrame(frame))

        // result is untouched
        assertEquals(1.0, frame.latitude, 0.0)
        assertEquals(2.0, frame.longitude, 0.0)
        assertEquals(3.0, frame.height, 0.0)
    }

    @Test
    fun getEcefFrame_whenNoLocation_returnsFalse() {
        val processor = LocalPoseProcessor()
        run(processor, Quaternion(), doubleArrayOf(1.0, 0.0, 0.0), STEPS)

        val frame = ECEFFrame(1.0, 2.0, 3.0)
        assertFalse(processor.getEcefFrame(frame))

        // result is untouched
        assertEquals(1.0, frame.x, 0.0)
        assertEquals(2.0, frame.y, 0.0)
        assertEquals(3.0, frame.z, 0.0)
    }

    @Test
    fun getEcefFrame_whenLocationAndNotProcessed_returnsInitialLocation() {
        val processor = LocalPoseProcessor(createLocation(), NEDVelocity(1.0, 0.0, 0.0))

        val frame = ECEFFrame()
        assertTrue(processor.getEcefFrame(frame))

        val start = startEcefPosition()
        val north = northInEcef()
        assertEquals(start.x, frame.x, ECEF_ERROR)
        assertEquals(start.y, frame.y, ECEF_ERROR)
        assertEquals(start.z, frame.z, ECEF_ERROR)
        assertEquals(north[0], frame.vx, ABSOLUTE_ERROR)
        assertEquals(north[1], frame.vy, ABSOLUTE_ERROR)
        assertEquals(north[2], frame.vz, ABSOLUTE_ERROR)
    }

    @Test
    fun getEcefFrame_whenLocationAndDisplaced_matchesHandComputedDisplacement() {
        val processor = LocalPoseProcessor(createLocation())
        val g = processor.gravityNorm
        run(processor, Quaternion(), doubleArrayOf(ACCELERATION, 0.0, 0.0), STEPS, gravity = g)

        val frame = ECEFFrame()
        assertTrue(processor.getEcefFrame(frame))

        // p_ecef = p0_ecef + C_n^e [d, 0, 0], where the first column of C_n^e is the north axis
        val start = startEcefPosition()
        val north = northInEcef()
        val down = downInEcef()
        val d = 0.5 * ACCELERATION * DURATION * DURATION
        val v = ACCELERATION * DURATION
        assertEquals(start.x + north[0] * d, frame.x, FLOAT_ERROR)
        assertEquals(start.y + north[1] * d, frame.y, FLOAT_ERROR)
        assertEquals(start.z + north[2] * d, frame.z, FLOAT_ERROR)
        assertEquals(north[0] * v, frame.vx, FLOAT_ERROR)
        assertEquals(north[1] * v, frame.vy, FLOAT_ERROR)
        assertEquals(north[2] * v, frame.vz, FLOAT_ERROR)

        // identity body-to-NED attitude: C_b^e = C_n^e
        val matrix = frame.coordinateTransformation.matrix
        for (i in 0 until 3) {
            assertEquals(north[i], matrix.getElementAt(i, 0), ABSOLUTE_ERROR)
            assertEquals(down[i], matrix.getElementAt(i, 2), ABSOLUTE_ERROR)
        }
    }

    @Test
    fun getNedFrame_whenLocationAndDisplaced_matchesHandComputedDisplacement() {
        val processor = LocalPoseProcessor(createLocation())
        val g = processor.gravityNorm
        run(processor, Quaternion(), doubleArrayOf(ACCELERATION, 0.0, 0.0), STEPS, gravity = g)

        val frame = NEDFrame()
        assertTrue(processor.getNedFrame(frame))

        // moving d meters north increases latitude by d / (R_N + h), with the meridian radius of
        // curvature R_N between 6.33e6 and 6.40e6 m, and leaves longitude and height unchanged
        val d = 0.5 * ACCELERATION * DURATION * DURATION
        val latitudeIncrement = frame.latitude - Math.toRadians(LATITUDE_DEGREES)
        assertTrue(latitudeIncrement > d / 6.41e6)
        assertTrue(latitudeIncrement < d / 6.33e6)
        assertEquals(Math.toRadians(LONGITUDE_DEGREES), frame.longitude, 1e-12)
        assertEquals(HEIGHT, frame.height, FLOAT_ERROR)

        assertEquals(ACCELERATION * DURATION, frame.vn, FLOAT_ERROR)
        assertEquals(0.0, frame.ve, FLOAT_ERROR)
        assertEquals(0.0, frame.vd, FLOAT_ERROR)

        // identity body-to-NED attitude
        val matrix = frame.coordinateTransformation.matrix
        for (i in 0 until 3) {
            assertEquals(1.0, matrix.getElementAt(i, i), 1e-6)
        }
    }

    @Test
    fun process_whenFirstSample_returnsFalse() {
        var notifications = 0
        val processor = LocalPoseProcessor(processorListener = { _, _, _ -> notifications++ })

        assertFalse(
            processor.process(Quaternion(), measurement(Quaternion(), ZERO), START_TIMESTAMP)
        )

        assertEquals(0, notifications)
        assertEquals(0.0, processor.timeIntervalSeconds, 0.0)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), displacement(processor), 0.0)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), velocity(processor), 0.0)
    }

    @Test
    fun process_whenTimestampDoesNotAdvance_isSkipped() {
        var notifications = 0
        val processor = LocalPoseProcessor(processorListener = { _, _, _ -> notifications++ })
        val acceleration = doubleArrayOf(ACCELERATION, 0.0, 0.0)
        val last = run(processor, Quaternion(), acceleration, STEPS)

        val expectedDisplacement = displacement(processor)
        val expectedVelocity = velocity(processor)
        val expectedRotation = Quaternion(processor.poseTransformation.rotation as Quaternion)
        val expectedNotifications = notifications
        val expectedInterval = processor.timeIntervalSeconds

        // same and older timestamps, with a different attitude and measurement
        val other = Quaternion(COS_45, 0.0, SIN_45, 0.0)
        assertFalse(processor.process(other, measurement(other, acceleration), last))
        assertFalse(processor.process(other, measurement(other, acceleration), last - 1L))

        assertEquals(expectedNotifications, notifications)
        assertEquals(expectedInterval, processor.timeIntervalSeconds, 0.0)
        assertArrayEquals(expectedDisplacement, displacement(processor), 0.0)
        assertArrayEquals(expectedVelocity, velocity(processor), 0.0)
        assertRotationEquals(expectedRotation, processor.poseTransformation.rotation as Quaternion)

        // the state is still usable: the next valid sample is processed
        assertTrue(
            processor.process(
                Quaternion(),
                measurement(Quaternion(), acceleration),
                last + INTERVAL_NANOS
            )
        )
        assertEquals(expectedNotifications + 1, notifications)
    }

    @Test
    fun process_whenAtRestWithIdentityAttitude_keepsZeroDisplacement() {
        val processor = LocalPoseProcessor()

        run(processor, Quaternion(), ZERO, STEPS)

        assertEquals(INTERVAL_SECONDS, processor.timeIntervalSeconds, ABSOLUTE_ERROR)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), displacement(processor), FLOAT_ERROR)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), velocity(processor), FLOAT_ERROR)
        assertPose(processor.poseTransformation, Quaternion(), 0.0, 0.0, 0.0, FLOAT_ERROR)
    }

    @Test
    fun process_whenAtRestWithUprightAttitude_keepsZeroDisplacement() {
        val processor = LocalPoseProcessor()
        val upright = Quaternion(COS_45, 0.0, SIN_45, 0.0)

        // upright: the device y axis reads the reaction to gravity
        val measurement = measurement(upright, ZERO)
        assertEquals(0.0f, measurement.ax, 1e-6f)
        assertEquals(STANDARD_GRAVITY.toFloat(), measurement.ay, 1e-6f)
        assertEquals(0.0f, measurement.az, 1e-6f)

        run(processor, upright, ZERO, STEPS)

        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), displacement(processor), FLOAT_ERROR)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), velocity(processor), FLOAT_ERROR)
        assertPose(
            processor.poseTransformation,
            ENUtoNEDConverter.convertAndReturnNew(upright),
            0.0,
            0.0,
            0.0,
            FLOAT_ERROR
        )
    }

    @Test
    fun process_whenConstantAcceleration_integratesHalfATSquared() {
        val processor = LocalPoseProcessor()

        run(processor, Quaternion(), doubleArrayOf(ACCELERATION, 0.0, 0.0), STEPS)

        // the trapezoidal rule is exact for a constant acceleration
        val d = 0.5 * ACCELERATION * DURATION * DURATION
        val v = ACCELERATION * DURATION
        val displacement = displacement(processor)
        assertEquals(d, displacement[0], ABSOLUTE_ERROR)
        assertEquals(0.0, displacement[1], ABSOLUTE_ERROR)
        assertEquals(0.0, displacement[2], FLOAT_ERROR)

        // start frame with ENU-style axes and zero heading: x east, y north, z up
        val velocity = velocity(processor)
        assertEquals(0.0, velocity[0], ABSOLUTE_ERROR)
        assertEquals(v, velocity[1], ABSOLUTE_ERROR)
        assertEquals(0.0, velocity[2], FLOAT_ERROR)

        assertPose(processor.poseTransformation, Quaternion(), 0.0, d, 0.0, FLOAT_ERROR)
        assertEquals(INTERVAL_SECONDS, processor.timeIntervalSeconds, ABSOLUTE_ERROR)
    }

    @Test
    fun process_whenConstantAccelerationOnEveryAxis_integratesHalfATSquared() {
        val processor = LocalPoseProcessor()
        val attitude = Quaternion(COS_45, 0.0, SIN_45, 0.0)

        run(processor, attitude, doubleArrayOf(0.5, -0.25, 0.125), STEPS)

        val factor = 0.5 * DURATION * DURATION
        val displacement = displacement(processor)
        assertEquals(0.5 * factor, displacement[0], FLOAT_ERROR)
        assertEquals(-0.25 * factor, displacement[1], FLOAT_ERROR)
        assertEquals(0.125 * factor, displacement[2], FLOAT_ERROR)
    }

    @Test
    fun process_whenInitialVelocity_integratesConstantVelocity() {
        val processor = LocalPoseProcessor(initialVelocity = NEDVelocity(1.0, -2.0, 0.5))

        run(processor, Quaternion(), ZERO, STEPS)

        val displacement = displacement(processor)
        assertEquals(1.0 * DURATION, displacement[0], FLOAT_ERROR)
        assertEquals(-2.0 * DURATION, displacement[1], FLOAT_ERROR)
        assertEquals(0.5 * DURATION, displacement[2], FLOAT_ERROR)
        assertArrayEquals(doubleArrayOf(-2.0, 1.0, -0.5), velocity(processor), FLOAT_ERROR)
    }

    @Test
    fun process_whenMeasurementHasBiasOrIsNed_compensatesAndConverts() {
        val acceleration = doubleArrayOf(ACCELERATION, 0.0, 0.0)
        val reference = LocalPoseProcessor()
        run(reference, Quaternion(), acceleration, STEPS)
        val expected = displacement(reference)

        // uncalibrated measurement: uncalibrated = calibrated + bias
        val biased = measurement(Quaternion(), acceleration).apply {
            ax += 0.5f
            ay -= 0.25f
            az += 0.125f
            bx = 0.5f
            by = -0.25f
            bz = 0.125f
            sensorType = AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED
        }
        val biasedProcessor = LocalPoseProcessor()
        feed(biasedProcessor, Quaternion(), biased, STEPS)
        assertArrayEquals(expected, displacement(biasedProcessor), FLOAT_ERROR)

        // measurement already expressed in NED
        val ned = measurement(Quaternion(), acceleration).toNed()
        assertEquals(SensorCoordinateSystem.NED, ned.sensorCoordinateSystem)
        val nedProcessor = LocalPoseProcessor()
        feed(nedProcessor, Quaternion(), ned, STEPS)
        assertArrayEquals(expected, displacement(nedProcessor), FLOAT_ERROR)
    }

    @Test
    fun process_whenAttitudeIsNotNormalized_normalizesIt() {
        val processor = LocalPoseProcessor()
        val upright = Quaternion(COS_45, 0.0, SIN_45, 0.0)
        val scaled = Quaternion(2.0 * COS_45, 0.0, 2.0 * SIN_45, 0.0)
        val measurement = measurement(upright, ZERO)

        feed(processor, scaled, measurement, STEPS)

        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), displacement(processor), FLOAT_ERROR)

        // provided attitude is not modified
        assertEquals(2.0 * COS_45, scaled.a, 0.0)
        assertEquals(2.0 * SIN_45, scaled.c, 0.0)
    }

    @Test
    fun process_whenUprightAndYaw90_startRotationIsTiltOnly() {
        val processor = LocalPoseProcessor()
        val upright = Quaternion(COS_45, 0.0, SIN_45, 0.0)
        val yaw = Quaternion(COS_45, 0.0, 0.0, SIN_45)
        val attitude = yaw.multiplyAndReturnNew(upright)

        assertFalse(processor.process(attitude, measurement(attitude, ZERO), START_TIMESTAMP))

        // the heading has been removed: only the tilt of the upright device remains
        val expected = ENUtoNEDConverter.convertAndReturnNew(upright)
        assertPose(processor.poseTransformation, expected, 0.0, 0.0, 0.0, 0.0)
        assertEquals(0.0, (processor.poseTransformation.rotation as Quaternion).d, ABSOLUTE_ERROR)

        // accelerate north: the start frame heads east, so north is to its left (-x in
        // ENU-style axes, where x points to the right of the heading). The processor is restarted
        // so that the acceleration is constant from the first sample: a step from the sample at
        // rest above would be integrated as a ramp by the trapezoidal rule.
        processor.reset()
        run(processor, attitude, doubleArrayOf(ACCELERATION, 0.0, 0.0), STEPS)

        val d = 0.5 * ACCELERATION * DURATION * DURATION
        assertPose(processor.poseTransformation, expected, -d, 0.0, 0.0, FLOAT_ERROR)
        val displacement = displacement(processor)
        assertEquals(d, displacement[0], FLOAT_ERROR)
        assertEquals(0.0, displacement[1], FLOAT_ERROR)
        assertEquals(0.0, displacement[2], FLOAT_ERROR)
        val velocity = velocity(processor)
        assertEquals(-ACCELERATION * DURATION, velocity[0], FLOAT_ERROR)
        assertEquals(0.0, velocity[1], FLOAT_ERROR)
        assertEquals(0.0, velocity[2], FLOAT_ERROR)
    }

    @Test
    fun process_whenFlatAndYaw90_startRotationIsIdentity() {
        val processor = LocalPoseProcessor()
        val yaw = Quaternion(COS_45, 0.0, 0.0, SIN_45)

        // accelerate east, which is the heading of the device: +y in the start frame
        run(processor, yaw, doubleArrayOf(0.0, ACCELERATION, 0.0), STEPS)

        val d = 0.5 * ACCELERATION * DURATION * DURATION
        assertPose(processor.poseTransformation, Quaternion(), 0.0, d, 0.0, FLOAT_ERROR)
    }

    @Test
    fun process_whenFaceDown_headingFallsBackToZero() {
        val processor = LocalPoseProcessor()

        // rotation of 180 degrees about the north axis: a² + d² = 0
        val faceDown = Quaternion(0.0, 1.0, 0.0, 0.0)

        run(processor, faceDown, doubleArrayOf(ACCELERATION, 0.0, 0.0), STEPS)

        // heading zero: start frame aligned with north, so north is +y
        val d = 0.5 * ACCELERATION * DURATION * DURATION
        assertPose(
            processor.poseTransformation,
            ENUtoNEDConverter.convertAndReturnNew(faceDown),
            0.0,
            d,
            0.0,
            FLOAT_ERROR
        )
        val displacement = displacement(processor)
        assertEquals(d, displacement[0], FLOAT_ERROR)
        assertEquals(0.0, displacement[1], FLOAT_ERROR)
        assertEquals(0.0, displacement[2], FLOAT_ERROR)
    }

    @Test
    fun process_whenZuptScoreIsOne_zeroesVelocity() {
        val processor = LocalPoseProcessor()
        val acceleration = doubleArrayOf(ACCELERATION, 0.0, 0.0)
        val last = run(processor, Quaternion(), acceleration, STEPS)
        val before = displacement(processor)
        val velocityBefore = ACCELERATION * DURATION

        assertTrue(
            processor.process(
                Quaternion(),
                measurement(Quaternion(), acceleration),
                last + INTERVAL_NANOS,
                1.0
            )
        )

        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), velocity(processor), 0.0)

        // displacement integrates the average of the previous velocity and zero
        val after = displacement(processor)
        assertEquals(before[0] + 0.5 * velocityBefore * INTERVAL_SECONDS, after[0], ABSOLUTE_ERROR)
    }

    @Test
    fun process_whenZuptScoreIsZero_keepsVelocity() {
        val processor = LocalPoseProcessor()

        run(processor, Quaternion(), doubleArrayOf(ACCELERATION, 0.0, 0.0), STEPS, 0.0)

        assertEquals(ACCELERATION * DURATION, velocity(processor)[1], ABSOLUTE_ERROR)
    }

    @Test
    fun process_whenListener_notifies() {
        val timestamps = mutableListOf<Long>()
        var notifiedProcessor: LocalPoseProcessor? = null
        var notifiedPose: EuclideanTransformation3D? = null
        val processor = LocalPoseProcessor(
            processorListener = { p, timestamp, pose ->
                notifiedProcessor = p
                notifiedPose = pose
                timestamps.add(timestamp)
            }
        )

        val measurement = measurement(Quaternion(), ZERO)
        assertFalse(processor.process(Quaternion(), measurement, START_TIMESTAMP))
        assertTrue(timestamps.isEmpty())

        assertTrue(processor.process(Quaternion(), measurement, START_TIMESTAMP + INTERVAL_NANOS))

        assertEquals(listOf(START_TIMESTAMP + INTERVAL_NANOS), timestamps)
        assertSame(processor, notifiedProcessor)
        assertSame(processor.poseTransformation, notifiedPose)
    }

    @Test
    fun process_whenLocation_neverModifiesProvidedLocation() {
        val location = createLocation()
        val processor = LocalPoseProcessor(location)
        val g = processor.gravityNorm

        run(processor, Quaternion(), doubleArrayOf(ACCELERATION, ACCELERATION, 0.0), STEPS, gravity = g)

        // the caller's instance and the private copy keep the initial values
        assertEquals(LATITUDE_DEGREES, location.latitude, 0.0)
        assertEquals(LONGITUDE_DEGREES, location.longitude, 0.0)
        assertEquals(HEIGHT, location.altitude, 0.0)
        assertEquals(LATITUDE_DEGREES, processor.initialLocation?.latitude ?: Double.NaN, 0.0)
        assertEquals(LONGITUDE_DEGREES, processor.initialLocation?.longitude ?: Double.NaN, 0.0)
        assertEquals(HEIGHT, processor.initialLocation?.altitude ?: Double.NaN, 0.0)
    }

    @Test
    fun process_whenProvidedLocationChangesLater_isNotAffected() {
        val location = createLocation()
        val processor = LocalPoseProcessor(location)
        val gravityNorm = processor.gravityNorm

        location.latitude = 10.0
        location.longitude = 20.0
        location.altitude = 30.0

        assertEquals(LATITUDE_DEGREES, processor.initialLocation?.latitude ?: Double.NaN, 0.0)
        assertEquals(LONGITUDE_DEGREES, processor.initialLocation?.longitude ?: Double.NaN, 0.0)
        assertEquals(HEIGHT, processor.initialLocation?.altitude ?: Double.NaN, 0.0)
        assertEquals(gravityNorm, processor.gravityNorm, 0.0)

        processor.reset()
        val frame = NEDFrame()
        assertTrue(processor.getNedFrame(frame))
        assertEquals(Math.toRadians(LATITUDE_DEGREES), frame.latitude, ANGLE_ERROR)
        assertEquals(Math.toRadians(LONGITUDE_DEGREES), frame.longitude, ANGLE_ERROR)
        assertEquals(HEIGHT, frame.height, FLOAT_ERROR)
    }

    @Test
    fun reset_whenDisplaced_restartsFromInitialLocation() {
        val initialVelocity = NEDVelocity(0.0, 0.0, 0.0)
        val processor = LocalPoseProcessor(createLocation(), initialVelocity)
        val g = processor.gravityNorm
        val yaw = Quaternion(COS_45, 0.0, 0.0, SIN_45)
        val last = run(processor, yaw, doubleArrayOf(ACCELERATION, 0.0, 0.0), STEPS, gravity = g)
        assertTrue(displacement(processor)[0] > 0.1)

        processor.reset()

        assertEquals(0.0, processor.timeIntervalSeconds, 0.0)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), displacement(processor), 0.0)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), velocity(processor), 0.0)
        assertPose(processor.poseTransformation, Quaternion(), 0.0, 0.0, 0.0, 0.0)

        val frame = NEDFrame()
        assertTrue(processor.getNedFrame(frame))
        assertEquals(Math.toRadians(LATITUDE_DEGREES), frame.latitude, ANGLE_ERROR)
        assertEquals(Math.toRadians(LONGITUDE_DEGREES), frame.longitude, ANGLE_ERROR)
        assertEquals(HEIGHT, frame.height, FLOAT_ERROR)
        assertEquals(0.0, frame.vn, ABSOLUTE_ERROR)
        assertEquals(0.0, frame.ve, ABSOLUTE_ERROR)
        assertEquals(0.0, frame.vd, ABSOLUTE_ERROR)

        // the next sample is a first sample again, and the heading is taken from it
        val upright = Quaternion(COS_45, 0.0, SIN_45, 0.0)
        assertFalse(
            processor.process(upright, measurement(upright, ZERO, g), last + INTERVAL_NANOS)
        )
        assertPose(
            processor.poseTransformation,
            ENUtoNEDConverter.convertAndReturnNew(upright),
            0.0,
            0.0,
            0.0,
            0.0
        )

        run(processor, upright, ZERO, STEPS, startTimestamp = last + 2 * INTERVAL_NANOS, gravity = g)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), displacement(processor), FLOAT_ERROR)
        assertTrue(processor.getNedFrame(frame))
        assertEquals(Math.toRadians(LATITUDE_DEGREES), frame.latitude, ANGLE_ERROR)
        assertEquals(Math.toRadians(LONGITUDE_DEGREES), frame.longitude, ANGLE_ERROR)
        assertEquals(HEIGHT, frame.height, FLOAT_ERROR)
    }

    @Test
    fun reset_whenCallerChangesInitialVelocity_keepsConfiguredInitialVelocity() {
        val initialVelocity = NEDVelocity()
        val processor = LocalPoseProcessor(initialVelocity = initialVelocity)
        run(processor, Quaternion(), ZERO, STEPS)

        // neither the instance given at construction nor the exposed copy change a restart
        initialVelocity.setCoordinates(1.0, 0.0, 0.0)
        processor.initialVelocity.setCoordinates(1.0, 0.0, 0.0)
        processor.reset()

        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), velocity(processor), 0.0)

        run(processor, Quaternion(), ZERO, STEPS)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), displacement(processor), FLOAT_ERROR)
    }

    @Test
    fun process_whenZuptScoreIsOutOfRange_clampsIt() {
        val acceleration = doubleArrayOf(ACCELERATION, 0.0, 0.0)

        // above one behaves as one: velocity is zeroed, not reversed
        val above = LocalPoseProcessor()
        val last = run(above, Quaternion(), acceleration, STEPS)
        above.process(
            Quaternion(), measurement(Quaternion(), acceleration), last + INTERVAL_NANOS, 1.5
        )
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), velocity(above), 0.0)

        // negative and NaN behave as zero
        val reference = LocalPoseProcessor()
        run(reference, Quaternion(), acceleration, STEPS)
        for (score in doubleArrayOf(-0.5, Double.NaN)) {
            val processor = LocalPoseProcessor()
            run(processor, Quaternion(), acceleration, STEPS, score)
            assertArrayEquals(velocity(reference), velocity(processor), 0.0)
            assertArrayEquals(displacement(reference), displacement(processor), 0.0)
        }
    }

    @Test
    fun process_whenAttitudeIsNotValid_ignoresSampleAndKeepsState() {
        val acceleration = doubleArrayOf(ACCELERATION, 0.0, 0.0)
        val measurement = measurement(Quaternion(), acceleration)
        val invalid = listOf(
            Quaternion(0.0, 0.0, 0.0, 0.0),
            Quaternion(Double.NaN, 0.0, 0.0, 0.0),
            Quaternion(1.0, Double.POSITIVE_INFINITY, 0.0, 0.0)
        )
        for (attitude in invalid) {
            val processor = LocalPoseProcessor()
            val last = run(processor, Quaternion(), acceleration, STEPS)
            val velocityBefore = velocity(processor)
            val displacementBefore = displacement(processor)

            assertFalse(processor.process(attitude, measurement, last + INTERVAL_NANOS))

            assertArrayEquals(velocityBefore, velocity(processor), 0.0)
            assertArrayEquals(displacementBefore, displacement(processor), 0.0)

            // the next valid sample is integrated over the whole gap
            assertTrue(processor.process(Quaternion(), measurement, last + 2 * INTERVAL_NANOS))
            assertTrue(velocity(processor).all { it.isFinite() })
            assertTrue(displacement(processor).all { it.isFinite() })
        }
    }

    @Test
    fun process_whenSpecificForceIsNotFinite_ignoresSampleAndKeepsState() {
        val acceleration = doubleArrayOf(ACCELERATION, 0.0, 0.0)
        val processor = LocalPoseProcessor()
        val last = run(processor, Quaternion(), acceleration, STEPS)
        val velocityBefore = velocity(processor)
        val notFinite = measurement(Quaternion(), acceleration)
        notFinite.ax = Float.NaN

        assertFalse(processor.process(Quaternion(), notFinite, last + INTERVAL_NANOS))

        assertArrayEquals(velocityBefore, velocity(processor), 0.0)
    }

    @Test
    fun process_whenFirstSampleIsNotValid_startsWithNextValidSample() {
        val processor = LocalPoseProcessor()
        val measurement = measurement(Quaternion(), ZERO)

        assertFalse(
            processor.process(Quaternion(0.0, 0.0, 0.0, 0.0), measurement, START_TIMESTAMP)
        )
        // this one initialises, the following one produces a pose
        assertFalse(
            processor.process(Quaternion(), measurement, START_TIMESTAMP + INTERVAL_NANOS)
        )
        assertTrue(
            processor.process(Quaternion(), measurement, START_TIMESTAMP + 2 * INTERVAL_NANOS)
        )
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), displacement(processor), FLOAT_ERROR)
    }

    /**
     * Feeds a first sample followed by [steps] samples of a constant true acceleration and
     * attitude.
     *
     * @return timestamp of the last processed sample.
     */
    private fun run(
        processor: LocalPoseProcessor,
        attitude: Quaternion,
        accelerationNed: DoubleArray,
        steps: Int,
        zuptScore: Double = 0.0,
        startTimestamp: Long = START_TIMESTAMP,
        gravity: Double = STANDARD_GRAVITY
    ): Long {
        val measurement = measurement(attitude, accelerationNed, gravity)
        return feed(processor, attitude, measurement, steps, zuptScore, startTimestamp)
    }

    /**
     * Feeds [steps] + 1 samples with the same attitude and measurement.
     *
     * @return timestamp of the last processed sample.
     */
    private fun feed(
        processor: LocalPoseProcessor,
        attitude: Quaternion,
        measurement: AccelerometerSensorMeasurement,
        steps: Int,
        zuptScore: Double = 0.0,
        startTimestamp: Long = START_TIMESTAMP
    ): Long {
        var timestamp = startTimestamp
        for (i in 0..steps) {
            timestamp = startTimestamp + i * INTERVAL_NANOS
            processor.process(attitude, measurement, timestamp, zuptScore)
        }
        return timestamp
    }

    /**
     * Builds the ideal accelerometer measurement (device frame, ENU, as Android reports it) of a
     * device with the provided body-to-NED attitude and true acceleration in NED.
     */
    private fun measurement(
        attitude: Quaternion,
        accelerationNed: DoubleArray,
        gravity: Double = STANDARD_GRAVITY
    ): AccelerometerSensorMeasurement {
        // specific force in NED: f_n = a_n - [0, 0, g]
        val fn = doubleArrayOf(accelerationNed[0], accelerationNed[1], accelerationNed[2] - gravity)

        // f_b = (C_b^n)ᵀ f_n
        val rotation = attitude.asInhomogeneousMatrix()
        val fb = DoubleArray(3)
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                fb[i] += rotation.getElementAt(j, i) * fn[j]
            }
        }

        // NED-style body axes to the Android device frame: swap x and y, negate z
        return AccelerometerSensorMeasurement(
            ax = fb[1].toFloat(),
            ay = fb[0].toFloat(),
            az = (-fb[2]).toFloat(),
            sensorType = AccelerometerSensorType.ACCELEROMETER,
            sensorCoordinateSystem = SensorCoordinateSystem.ENU
        )
    }

    private fun velocity(processor: LocalPoseProcessor): DoubleArray {
        val result = DoubleArray(3)
        processor.getVelocity(result)
        return result
    }

    private fun displacement(processor: LocalPoseProcessor): DoubleArray {
        val result = DoubleArray(3)
        processor.getNedDisplacement(result)
        return result
    }

    private fun createLocation(): Location {
        return Location("test").apply {
            latitude = LATITUDE_DEGREES
            longitude = LONGITUDE_DEGREES
            altitude = HEIGHT
        }
    }

    private fun startEcefPosition(): ECEFPosition {
        val result = ECEFPosition()
        NEDtoECEFPositionVelocityConverter.convertNEDtoECEF(
            Math.toRadians(LATITUDE_DEGREES),
            Math.toRadians(LONGITUDE_DEGREES),
            HEIGHT,
            0.0,
            0.0,
            0.0,
            result,
            ECEFVelocity()
        )
        return result
    }

    /**
     * North axis of the local navigation frame resolved in ECEF: first column of `C_n^e`
     * (Groves eq. 2.150).
     */
    private fun northInEcef(): DoubleArray {
        val latitude = Math.toRadians(LATITUDE_DEGREES)
        val longitude = Math.toRadians(LONGITUDE_DEGREES)
        return doubleArrayOf(
            -sin(latitude) * cos(longitude),
            -sin(latitude) * sin(longitude),
            cos(latitude)
        )
    }

    /**
     * Down axis of the local navigation frame resolved in ECEF: third column of `C_n^e`
     * (Groves eq. 2.150).
     */
    private fun downInEcef(): DoubleArray {
        val latitude = Math.toRadians(LATITUDE_DEGREES)
        val longitude = Math.toRadians(LONGITUDE_DEGREES)
        return doubleArrayOf(
            -cos(latitude) * cos(longitude),
            -cos(latitude) * sin(longitude),
            -sin(latitude)
        )
    }

    private fun assertPose(
        pose: EuclideanTransformation3D,
        expectedRotation: Quaternion,
        x: Double,
        y: Double,
        z: Double,
        delta: Double
    ) {
        assertRotationEquals(expectedRotation, pose.rotation as Quaternion)
        assertEquals(x, pose.translationX, delta)
        assertEquals(y, pose.translationY, delta)
        assertEquals(z, pose.translationZ, delta)
    }

    /**
     * Asserts that two quaternions represent the same rotation (`q` and `-q` are equivalent).
     */
    private fun assertRotationEquals(expected: Quaternion, actual: Quaternion) {
        val expectedNorm = sqrt(
            expected.a * expected.a + expected.b * expected.b +
                    expected.c * expected.c + expected.d * expected.d
        )
        val actualNorm = sqrt(
            actual.a * actual.a + actual.b * actual.b + actual.c * actual.c + actual.d * actual.d
        )
        val dot = expected.a * actual.a + expected.b * actual.b +
                expected.c * actual.c + expected.d * actual.d
        assertEquals(1.0, abs(dot) / (expectedNorm * actualNorm), ABSOLUTE_ERROR)
    }

    private fun assertArrayEquals(expected: DoubleArray, actual: DoubleArray, delta: Double) {
        org.junit.Assert.assertArrayEquals(expected, actual, delta)
    }

    private fun assertThrowsIllegalArgument(block: () -> Unit) {
        try {
            block()
        } catch (_: IllegalArgumentException) {
            return
        }
        throw AssertionError("expected IllegalArgumentException")
    }

    private companion object {
        const val STANDARD_GRAVITY = 9.80665

        const val LATITUDE_DEGREES = 40.4

        const val LONGITUDE_DEGREES = -3.7

        const val HEIGHT = 650.0

        const val START_TIMESTAMP = 1_000_000_000L

        const val INTERVAL_NANOS = 10_000_000L

        const val INTERVAL_SECONDS = 0.01

        const val STEPS = 100

        const val DURATION = STEPS * INTERVAL_SECONDS

        const val ACCELERATION = 1.0

        const val ABSOLUTE_ERROR = 1e-9

        // measurements are single precision: about 5e-7 m/s² of error on gravity
        const val FLOAT_ERROR = 1e-5

        const val ECEF_ERROR = 1e-8

        const val ANGLE_ERROR = 1e-11

        val COS_45 = cos(Math.PI / 4.0)

        val SIN_45 = sin(Math.PI / 4.0)

        val ZERO = doubleArrayOf(0.0, 0.0, 0.0)
    }
}
