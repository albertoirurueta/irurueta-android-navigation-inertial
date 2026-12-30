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
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorCoordinateSystem
import com.irurueta.android.navigation.inertial.processors.pose.zupt.StationarityDetectorSettings
import com.irurueta.android.navigation.inertial.processors.uncertainty.AttitudeCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.AttitudeErrorFrame
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionFrame
import com.irurueta.geometry.EuclideanTransformation3D
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.ECEFFrame
import com.irurueta.navigation.frames.ECEFPosition
import com.irurueta.navigation.frames.ECEFVelocity
import com.irurueta.navigation.frames.NEDFrame
import com.irurueta.navigation.frames.NEDPosition
import com.irurueta.navigation.frames.NEDVelocity
import com.irurueta.navigation.frames.converters.ECEFtoNEDPositionVelocityConverter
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
import java.util.Random
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.max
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

        // no filter by default: pure mechanisation
        assertNull(processor.filterSettings)
        assertFalse(processor.isFilterEnabled)
        assertFalse(processor.isStationary)
        assertEquals(0.0, processor.stationarityConfidence, 0.0)
        assertTrue(processor.positionStandardDeviation.isNaN())
        assertTrue(processor.velocityStandardDeviation.isNaN())
        val untouched = doubleArrayOf(1.0, 2.0, 3.0)
        assertFalse(processor.getPositionStandardDeviations(untouched))
        assertFalse(processor.getVelocityStandardDeviations(untouched))
        assertArrayEquals(doubleArrayOf(1.0, 2.0, 3.0), untouched, 0.0)
        assertArrayEquals(ZERO, accelerometerBias(processor), 0.0)
        assertArrayEquals(ZERO, gyroscopeBias(processor), 0.0)
        assertEquals(
            StationarityDetectorSettings(gravityNorm = STANDARD_GRAVITY),
            processor.stationarityDetectorSettings
        )
    }

    @Test
    fun constructor_whenAllParameters_returnsExpectedValues() {
        val location = createLocation()
        val initialVelocity = NEDVelocity(1.0, 2.0, 3.0)
        val listener = LocalPoseProcessor.OnProcessedListener { _, _, _ -> }
        val filterSettings = PoseFilterSettings(
            initialVelocityStandardDeviation = 0.2,
            initialPositionStandardDeviation = 0.03
        )
        val detectorSettings = StationarityDetectorSettings(gravityNorm = 9.8)
        val processor = LocalPoseProcessor(
            location, initialVelocity, listener, filterSettings, detectorSettings
        )

        assertSame(filterSettings, processor.filterSettings)
        assertTrue(processor.isFilterEnabled)
        assertSame(detectorSettings, processor.stationarityDetectorSettings)
        assertFalse(processor.isStationary)
        assertEquals(0.0, processor.stationarityConfidence, 0.0)

        // initial covariance of the filter: the standard deviations of the settings
        assertEquals(sqrt(3.0) * 0.03, processor.positionStandardDeviation, ABSOLUTE_ERROR)
        assertEquals(sqrt(3.0) * 0.2, processor.velocityStandardDeviation, ABSOLUTE_ERROR)
        val deviations = DoubleArray(3)
        assertTrue(processor.getPositionStandardDeviations(deviations))
        assertArrayEquals(doubleArrayOf(0.03, 0.03, 0.03), deviations, ABSOLUTE_ERROR)
        assertTrue(processor.getVelocityStandardDeviations(deviations))
        assertArrayEquals(doubleArrayOf(0.2, 0.2, 0.2), deviations, ABSOLUTE_ERROR)
        assertArrayEquals(ZERO, accelerometerBias(processor), 0.0)
        assertArrayEquals(ZERO, gyroscopeBias(processor), 0.0)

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
    fun stationarityDetectorSettings_whenNoGravityNorLocation_usesGravityOfProcessor() {
        val processor = LocalPoseProcessor(createLocation(), filterSettings = PoseFilterSettings())

        // WGS84 gravity at the initial location, not the standard gravity of the detector
        assertTrue(abs(processor.gravityNorm - STANDARD_GRAVITY) > 1e-3)
        assertEquals(
            StationarityDetectorSettings(gravityNorm = processor.gravityNorm),
            processor.stationarityDetectorSettings
        )
    }

    @Test
    fun stationarityDetectorSettings_whenGravityOrLocationGiven_areKept() {
        val withGravity = StationarityDetectorSettings(gravityNorm = 9.79)
        val withLocation = StationarityDetectorSettings(location = createLocation())

        for (settings in listOf(withGravity, withLocation)) {
            val processor = LocalPoseProcessor(
                createLocation(),
                filterSettings = PoseFilterSettings(),
                stationarityDetectorSettings = settings
            )
            assertSame(settings, processor.stationarityDetectorSettings)
        }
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
    fun getPositionCovariance_whenNoFilter_returnsFalseAndLeavesResultUntouched() {
        val processor = LocalPoseProcessor(createLocation())
        val result = PositionCovariance()
        result.covariance.fill(5.0)

        for (frame in PositionFrame.values()) {
            assertFalse(processor.getPositionCovariance(result, frame))
        }
        assertEquals(5.0, result.covariance[4], 0.0)
    }

    @Test
    fun getPositionCovariance_whenNoLocation_onlyLocalFramesAreAvailable() {
        val processor = LocalPoseProcessor(filterSettings = PoseFilterSettings())
        val result = PositionCovariance()
        run(processor, filterAttitude(), doubleArrayOf(1.0, 0.0, 0.0), STEPS)

        assertTrue(processor.getPositionCovariance(result, PositionFrame.LOCAL_NED))
        assertTrue(processor.getPositionCovariance(result, PositionFrame.POSE))
        assertFalse(processor.getPositionCovariance(result, PositionFrame.ECEF))
        assertFalse(processor.getPositionCovariance(result, PositionFrame.GEODETIC))
    }

    @Test
    fun getPositionCovariance_whenLocalNed_matchesStandardDeviations() {
        val processor = filteredProcessor()
        run(processor, filterAttitude(), doubleArrayOf(1.0, 0.5, 0.0), STEPS)
        val result = PositionCovariance()

        assertTrue(processor.getPositionCovariance(result, PositionFrame.LOCAL_NED))

        assertEquals(PositionFrame.LOCAL_NED, result.frame)
        val deviations = DoubleArray(3)
        assertTrue(processor.getPositionStandardDeviations(deviations))
        for (i in 0 until 3) {
            assertEquals(deviations[i] * deviations[i], result.covariance[i * 3 + i], ABSOLUTE_ERROR)
        }
        // symmetric
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                assertEquals(result.covariance[i * 3 + j], result.covariance[j * 3 + i], ABSOLUTE_ERROR)
            }
        }
        assertEquals(
            processor.positionStandardDeviation * processor.positionStandardDeviation,
            trace(result.covariance),
            ABSOLUTE_ERROR
        )
    }

    @Test
    fun getPositionCovariance_whenPose_isRotatedByStartHeading() {
        val processor = filteredProcessor()
        run(processor, filterAttitude(), doubleArrayOf(1.0, 0.5, 0.0), STEPS)
        val local = PositionCovariance()
        val pose = PositionCovariance()
        assertTrue(processor.getPositionCovariance(local, PositionFrame.LOCAL_NED))

        assertTrue(processor.getPositionCovariance(pose, PositionFrame.POSE))

        assertEquals(PositionFrame.POSE, pose.frame)
        assertEquals(trace(local.covariance), trace(pose.covariance), ABSOLUTE_ERROR)

        // published translation of the pose for a displacement along each NED axis
        val jacobian = poseJacobian(filterAttitude())
        val expected = propagate(jacobian, local.covariance)
        for (i in 0 until 9) {
            assertEquals(expected[i], pose.covariance[i], ABSOLUTE_ERROR)
        }
    }

    @Test
    fun getPositionCovariance_whenEcef_hasTheEigenvaluesOfTheLocalOne() {
        val processor = filteredProcessor()
        run(processor, filterAttitude(), doubleArrayOf(1.0, 0.5, 0.0), STEPS)
        val local = PositionCovariance()
        val ecef = PositionCovariance()
        assertTrue(processor.getPositionCovariance(local, PositionFrame.LOCAL_NED))

        assertTrue(processor.getPositionCovariance(ecef, PositionFrame.ECEF))

        assertEquals(PositionFrame.ECEF, ecef.frame)
        // C_n^e is a rotation: trace, Frobenius norm and determinant are invariants of the
        // eigenvalues
        assertEquals(trace(local.covariance), trace(ecef.covariance), ABSOLUTE_ERROR)
        assertEquals(frobenius(local.covariance), frobenius(ecef.covariance), ABSOLUTE_ERROR)
        assertEquals(
            determinant(local.covariance),
            determinant(ecef.covariance),
            1e-6 * abs(determinant(local.covariance)) + 1e-18
        )

        // explicit product with the north, east and down axes resolved in ECEF
        val north = northInEcef()
        val down = downInEcef()
        val east = doubleArrayOf(
            down[1] * north[2] - down[2] * north[1],
            down[2] * north[0] - down[0] * north[2],
            down[0] * north[1] - down[1] * north[0]
        )
        val jacobian = DoubleArray(9)
        for (row in 0 until 3) {
            jacobian[row * 3] = north[row]
            jacobian[row * 3 + 1] = east[row]
            jacobian[row * 3 + 2] = down[row]
        }
        val expected = propagate(jacobian, local.covariance)
        for (i in 0 until 9) {
            assertEquals(expected[i], ecef.covariance[i], ABSOLUTE_ERROR)
        }
    }

    @Test
    fun getPositionCovariance_whenGeodetic_agreesWithFiniteDifferencesOfTheNedFrame() {
        val processor = filteredProcessor()
        run(processor, filterAttitude(), doubleArrayOf(1.0, 0.5, 0.0), STEPS)
        val local = PositionCovariance()
        val geodetic = PositionCovariance()
        assertTrue(processor.getPositionCovariance(local, PositionFrame.LOCAL_NED))

        assertTrue(processor.getPositionCovariance(geodetic, PositionFrame.GEODETIC))

        assertEquals(PositionFrame.GEODETIC, geodetic.frame)

        // geodetic position of the start point displaced 1 m along each local axis
        val latitude = Math.toRadians(LATITUDE_DEGREES)
        val longitude = Math.toRadians(LONGITUDE_DEGREES)
        val start = startEcefPosition()
        val c = com.irurueta.navigation.frames.CoordinateTransformation
            .nedToEcefMatrix(latitude, longitude)
        val jacobian = DoubleArray(9)
        for (axis in 0 until 3) {
            val position = NEDPosition()
            ECEFtoNEDPositionVelocityConverter.convertECEFtoNED(
                start.x + c.getElementAt(0, axis),
                start.y + c.getElementAt(1, axis),
                start.z + c.getElementAt(2, axis),
                0.0, 0.0, 0.0, position, NEDVelocity()
            )
            jacobian[axis] = position.latitude - latitude
            jacobian[3 + axis] = position.longitude - longitude
            jacobian[6 + axis] = position.height - HEIGHT
        }
        val expected = propagate(jacobian, local.covariance)
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                val e = expected[i * 3 + j]
                assertEquals(e, geodetic.covariance[i * 3 + j], 1e-2 * abs(e) + 1e-24)
            }
        }
        // height variance is the down variance
        assertEquals(local.covariance[8], geodetic.covariance[8], ABSOLUTE_ERROR)
    }

    @Test
    fun getPositionCovariance_whenCalledTwice_reusesTheResultStorage() {
        val processor = filteredProcessor()
        run(processor, filterAttitude(), doubleArrayOf(1.0, 0.5, 0.0), STEPS)
        val result = PositionCovariance()
        val storage = result.covariance

        for (frame in PositionFrame.values()) {
            assertTrue(processor.getPositionCovariance(result, frame))
            assertSame(storage, result.covariance)
            assertEquals(frame, result.frame)
        }
    }

    @Test
    fun getFilterAttitudeCovariance_whenNoFilter_returnsFalse() {
        val processor = LocalPoseProcessor(createLocation())
        val result = AttitudeCovariance()
        result.covariance.fill(3.0)

        assertFalse(processor.getFilterAttitudeCovariance(result))
        assertEquals(3.0, result.covariance[0], 0.0)
    }

    @Test
    fun getFilterAttitudeCovariance_returnsAttitudeBlockInNedFrame() {
        val settings = PoseFilterSettings(initialAttitudeStandardDeviation = 0.02)
        val processor = LocalPoseProcessor(createLocation(), filterSettings = settings)
        val attitude = filterAttitude()
        val result = AttitudeCovariance()

        // before any sample: the initial block and the identity attitude
        assertTrue(processor.getFilterAttitudeCovariance(result))
        assertEquals(AttitudeErrorFrame.NED, result.frame)
        for (i in 0 until 3) {
            assertEquals(0.02 * 0.02, result.covariance[i * 3 + i], ABSOLUTE_ERROR)
        }

        run(processor, attitude, ZERO, STEPS)

        assertTrue(processor.getFilterAttitudeCovariance(result))
        assertEquals(AttitudeErrorFrame.NED, result.frame)
        assertEquals(0.0, abs(result.attitude.a * attitude.a + result.attitude.b * attitude.b +
                result.attitude.c * attitude.c + result.attitude.d * attitude.d) - 1.0, 1e-6)
        val filterP = DoubleArray(225)
        val driftFilter = readField(processor, "driftFilter")
        val filter = readField(driftFilter, "filter") as PoseErrorStateKalmanFilter
        filter.getCovariance(filterP)
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                assertEquals(filterP[i * 15 + j], result.covariance[i * 3 + j], 0.0)
            }
        }
        assertTrue(result.covariance[0] > 0.0)
    }

    @Test
    fun getStandardDeviationsAndBiases_whenWrongLength_throwIllegalArgumentException() {
        for (settings in listOf(null, PoseFilterSettings())) {
            val processor = LocalPoseProcessor(filterSettings = settings)

            assertThrowsIllegalArgument { processor.getPositionStandardDeviations(DoubleArray(2)) }
            assertThrowsIllegalArgument { processor.getVelocityStandardDeviations(DoubleArray(4)) }
            assertThrowsIllegalArgument { processor.getAccelerometerBias(DoubleArray(2)) }
            assertThrowsIllegalArgument { processor.getGyroscopeBias(DoubleArray(4)) }
        }
    }

    @Test
    fun getNedFrame_whenNoLocation_returnsFalse() {
        val processor = LocalPoseProcessor()
        run(processor, Quaternion(), doubleArrayOf(1.0, 0.0, 0.0), STEPS)

        val frame = NEDFrame.builder().position(1.0, 2.0, 3.0).build()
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

        val frame = ECEFFrame.builder().position(ECEFPosition(1.0, 2.0, 3.0)).build()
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
    fun process_whenFilterDisabled_matchesReferenceMechanisation() {
        // the pure mechanisation of #16, written independently: nothing else may touch the state
        val processor = LocalPoseProcessor()
        val v = DoubleArray(3)
        val d = DoubleArray(3)
        var previous = DoubleArray(3)
        for (k in 0..4 * STEPS) {
            val t = k * INTERVAL_SECONDS
            val attitude = movingAttitude(t)
            val measurement = measurement(attitude, movingAcceleration(t))
            processor.process(attitude, measurement, START_TIMESTAMP + k * INTERVAL_NANOS)

            val a = navigationAcceleration(attitude, measurement)
            if (k > 0) {
                for (i in 0 until 3) {
                    val vNew = v[i] + 0.5 * INTERVAL_SECONDS * (previous[i] + a[i])
                    d[i] += 0.5 * INTERVAL_SECONDS * (v[i] + vNew)
                    v[i] = vNew
                }
            }
            previous = a

            assertArrayEquals(d, displacement(processor), REFERENCE_ERROR)
            // start frame with ENU-style axes and zero initial heading: east, north, up
            val expectedVelocity = doubleArrayOf(v[1], v[0], -v[2])
            assertArrayEquals(expectedVelocity, velocity(processor), REFERENCE_ERROR)
        }

        // the motion was not negligible: the comparison is not vacuous
        assertTrue(sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]) > 0.1)
    }

    @Test
    fun process_whenFilterDisabledAndGyroscope_isIdenticalAndNeverStationary() {
        val withoutGyroscope = LocalPoseProcessor()
        val withGyroscope = LocalPoseProcessor()
        for (k in 0..4 * STEPS) {
            val t = k * INTERVAL_SECONDS
            val attitude = movingAttitude(t)
            val measurement = measurement(attitude, movingAcceleration(t))
            val timestamp = START_TIMESTAMP + k * INTERVAL_NANOS
            val expected = withoutGyroscope.process(attitude, measurement, timestamp)
            assertEquals(
                expected,
                withGyroscope.process(attitude, measurement, gyroscope(), timestamp)
            )
        }

        assertArrayEquals(displacement(withoutGyroscope), displacement(withGyroscope), 0.0)
        assertArrayEquals(velocity(withoutGyroscope), velocity(withGyroscope), 0.0)

        // a perfect rest is not detected either: there is no detector without the filter
        val atRest = LocalPoseProcessor()
        rest(atRest, seconds = 2.0, rate = 100)
        assertFalse(atRest.isStationary)
        assertEquals(0.0, atRest.stationarityConfidence, 0.0)
    }

    @Test
    fun process_whenFilterDisabledAndLooksStationary_doesNotScaleVelocity() {
        // constant velocity with rest-like measurements: the old ZUPT multiplied the velocity
        // by (1 - score) on every sample; nothing scales it any more
        val processor = LocalPoseProcessor(initialVelocity = NEDVelocity(1.0, -2.0, 0.5))
        val measurement = measurement(Quaternion(), ZERO)
        for (k in 0..10 * STEPS) {
            processor.process(
                Quaternion(), measurement, gyroscope(), START_TIMESTAMP + k * INTERVAL_NANOS
            )
            assertArrayEquals(doubleArrayOf(-2.0, 1.0, -0.5), velocity(processor), FLOAT_ERROR)
        }
        assertEquals(10.0 * DURATION, displacement(processor)[0], 10.0 * FLOAT_ERROR)
    }

    @Test
    fun process_whenFilterEnabledAndMoving_integratesAsPureMechanisation() {
        val pure = LocalPoseProcessor()
        val filtered = LocalPoseProcessor(filterSettings = PoseFilterSettings())
        val initialPositionDeviation = filtered.positionStandardDeviation
        val initialVelocityDeviation = filtered.velocityStandardDeviation
        // the device turns at 0.3 rad/s: far above the gyroscope threshold of the detector
        val rate = doubleArrayOf(0.3 * AXIS[0], 0.3 * AXIS[1], 0.3 * AXIS[2])
        for (k in 0..4 * STEPS) {
            val t = k * INTERVAL_SECONDS
            val attitude = movingAttitude(t)
            val measurement = measurement(attitude, movingAcceleration(t))
            val timestamp = START_TIMESTAMP + k * INTERVAL_NANOS
            pure.process(attitude, measurement, timestamp)
            filtered.process(attitude, measurement, gyroscope(rate), timestamp)

            assertFalse(filtered.isStationary)
            assertEquals(0.0, filtered.stationarityConfidence, 0.0)
        }

        // no update, so no correction: same trajectory, zero biases, growing uncertainty
        assertArrayEquals(displacement(pure), displacement(filtered), REFERENCE_ERROR)
        assertArrayEquals(velocity(pure), velocity(filtered), REFERENCE_ERROR)
        assertArrayEquals(ZERO, accelerometerBias(filtered), 0.0)
        assertArrayEquals(ZERO, gyroscopeBias(filtered), 0.0)
        assertTrue(filtered.positionStandardDeviation > 10.0 * initialPositionDeviation)
        assertTrue(filtered.velocityStandardDeviation > initialVelocityDeviation)
    }

    @Test
    fun process_whenFilterEnabledWithoutGyroscope_isNeverStationary() {
        val pure = LocalPoseProcessor()
        val filtered = LocalPoseProcessor(filterSettings = PoseFilterSettings())
        val measurement = measurement(Quaternion(), ZERO, biasBody = doubleArrayOf(0.05, 0.0, 0.0))
        for (k in 0..5 * STEPS) {
            val timestamp = START_TIMESTAMP + k * INTERVAL_NANOS
            pure.process(Quaternion(), measurement, timestamp)
            filtered.process(Quaternion(), measurement, timestamp)
            assertFalse(filtered.isStationary)
        }

        // a perfect rest, but the detector cannot run: the bias is integrated uncorrected
        assertArrayEquals(displacement(pure), displacement(filtered), REFERENCE_ERROR)
        assertTrue(displacement(filtered)[0] > 0.5)
        assertArrayEquals(ZERO, accelerometerBias(filtered), 0.0)

    }

    @Test
    fun process_whenSampleWithoutGyroscopeDuringRest_keepsVerdictWhileDetectorIsRecent() {
        val resting = LocalPoseProcessor(filterSettings = PoseFilterSettings())
        val last = rest(resting, seconds = 2.0, rate = 100)
        assertTrue(resting.isStationary)
        val confidence = resting.stationarityConfidence
        val still = measurement(Quaternion(), ZERO)

        // one sample the collector delivers without gyroscope does not cost the rest
        assertTrue(resting.process(Quaternion(), still, last + INTERVAL_NANOS))
        assertTrue(resting.isStationary)
        assertEquals(confidence, resting.stationarityConfidence, 0.0)

        // nor do the following ones, while the detector saw a sample within its 0.5 s window
        assertTrue(resting.process(Quaternion(), still, last + 500_000_000L))
        assertTrue(resting.isStationary)

        // after that nothing supports the verdict: the detector is restarted
        assertTrue(resting.process(Quaternion(), still, last + 500_000_001L))
        assertFalse(resting.isStationary)
        assertEquals(0.0, resting.stationarityConfidence, 0.0)

        // and it needs its window and dwell again
        rest(resting, seconds = 0.2, rate = 100, startTimestamp = last + 510_000_000L)
        assertFalse(resting.isStationary)
    }

    @Test
    fun process_whenAtRest_becomesStationaryAfterWindowAndDwell() {
        val processor = LocalPoseProcessor(filterSettings = PoseFilterSettings())

        // the detector needs 80 % of its 0.5 s window and then a dwell of 0.25 s
        rest(processor, seconds = 0.5, rate = 100)
        assertFalse(processor.isStationary)
        assertEquals(0.0, processor.stationarityConfidence, 0.0)

        rest(processor, seconds = 0.5, rate = 100, startTimestamp = START_TIMESTAMP + 510_000_000L)
        assertTrue(processor.isStationary)
        assertEquals(1.0, processor.stationarityConfidence, 1e-3)
    }

    @Test
    fun process_whenAtRestWithAccelerometerBias_boundsDriftAndEstimatesVerticalBias() {
        for (rate in RATES) {
            // without the filter the bias is integrated twice: 0.5 b t²
            val pure = LocalPoseProcessor()
            rest(pure, REST_SECONDS, rate, accelerometerBias = ACCELEROMETER_BIAS)
            assertTrue(norm(displacement(pure)) > 100.0)

            val filtered = LocalPoseProcessor(filterSettings = PoseFilterSettings())
            var maxDrift = 0.0
            rest(filtered, REST_SECONDS, rate, accelerometerBias = ACCELEROMETER_BIAS) {
                maxDrift = max(maxDrift, norm(displacement(filtered)))
            }

            assertTrue(filtered.isStationary)
            // the largest drift happens before the first update, about 0.7 s after the start
            assertTrue("max drift $maxDrift at $rate Hz", maxDrift < 0.02)
            assertTrue(norm(displacement(filtered)) < 1e-3)
            assertTrue(norm(velocity(filtered)) < 1e-3)
            assertTrue(filtered.positionStandardDeviation < 0.05)

            // the vertical bias is observable with a level device; the horizontal one is not
            // separable from a tilt error of the injected attitude and is not asserted
            assertEquals(ACCELEROMETER_BIAS[2], accelerometerBias(filtered)[2], 5e-4)
        }
    }

    @Test
    fun process_whenAtRestAndAttitudeIsKnown_accelerometerBiasConvergesOnEveryAxis() {
        // with no attitude uncertainty the horizontal specific force error can only be bias
        val settings = PoseFilterSettings(
            gyroscopeNoisePsd = 0.0,
            gyroscopeBiasPsd = 0.0,
            initialAttitudeStandardDeviation = 0.0,
            initialGyroscopeBiasStandardDeviation = 0.0
        )
        for (rate in RATES) {
            val processor = LocalPoseProcessor(filterSettings = settings)

            rest(processor, 10.0, rate, accelerometerBias = ACCELEROMETER_BIAS)

            assertArrayEquals(ACCELEROMETER_BIAS, accelerometerBias(processor), 1e-4)
            assertArrayEquals(ZERO, gyroscopeBias(processor), 0.0)
            assertTrue(norm(displacement(processor)) < 1e-3)
        }
    }

    @Test
    fun process_whenAtRestWithBiasAndNoise_driftsLessThanFiveCentimetres() {
        for (rate in RATES) {
            val processor = LocalPoseProcessor(filterSettings = PoseFilterSettings())
            var maxDrift = 0.0
            rest(
                processor,
                REST_SECONDS,
                rate,
                accelerometerBias = ACCELEROMETER_BIAS,
                noise = Random(rate.toLong())
            ) {
                maxDrift = max(maxDrift, norm(displacement(processor)))
            }

            assertTrue(processor.isStationary)
            assertTrue("max drift $maxDrift at $rate Hz", maxDrift < 0.05)
            assertTrue(norm(displacement(processor)) < 0.01)
            assertEquals(ACCELEROMETER_BIAS[2], accelerometerBias(processor)[2], 5e-3)
        }
    }

    @Test
    fun process_whenInjectedAttitudeDrifts_estimatesGyroscopeBiasAndKeepsTilt() {
        for (rate in RATES) {
            // an attitude integrated from a biased gyroscope tilts by 30° in 60 s
            val pure = LocalPoseProcessor()
            rest(pure, REST_SECONDS, rate, gyroscopeBias = GYROSCOPE_BIAS)
            assertTrue(norm(displacement(pure)) > 1000.0)

            val filtered = LocalPoseProcessor(filterSettings = PoseFilterSettings())
            var maxDrift = 0.0
            rest(filtered, REST_SECONDS, rate, gyroscopeBias = GYROSCOPE_BIAS) {
                maxDrift = max(maxDrift, norm(displacement(filtered)))
            }

            assertTrue(filtered.isStationary)
            assertTrue("max drift $maxDrift at $rate Hz", maxDrift < 0.02)
            assertTrue(norm(displacement(filtered)) < 1e-3)

            // tilt drift is observable: both horizontal components converge, with their sign.
            // The bias about the vertical is not observable from zero-velocity updates
            // (Groves §15.3.2) and is not asserted
            val bias = gyroscopeBias(filtered)
            assertEquals(GYROSCOPE_BIAS[0], bias[0], 2e-5)
            assertEquals(GYROSCOPE_BIAS[1], bias[1], 2e-5)

            // the accumulated correction keeps the published attitude level
            val rotation = filtered.poseTransformation.rotation as Quaternion
            assertEquals(0.0, rotation.b, 1e-3)
            assertEquals(0.0, rotation.c, 1e-3)
        }
    }

    @Test
    fun process_whenMovedAndStopped_keepsDisplacementAndSettles() {
        for (holdPosition in booleanArrayOf(false, true)) {
            val settings =
                PoseFilterSettings(zeroPositionDisplacementUpdateEnabled = holdPosition)
            val processor = LocalPoseProcessor(filterSettings = settings)

            // rest, 1 m to the north in 1 s, rest again
            var last = rest(processor, 3.0, 100)
            assertTrue(processor.isStationary)
            for (k in 1..100) {
                val t = k * 0.01
                last += INTERVAL_NANOS
                val acceleration = doubleArrayOf(2.0 * PI * sin(2.0 * PI * t), 0.0, 0.0)
                processor.process(
                    Quaternion(), measurement(Quaternion(), acceleration), gyroscope(), last
                )
            }
            assertFalse(processor.isStationary)
            assertEquals(1.0, displacement(processor)[0], 0.01)

            rest(processor, 1.0, 100, startTimestamp = last, firstSample = 1)
            val settled = displacement(processor)
            rest(processor, 9.0, 100, startTimestamp = last + 1_000_000_000L, firstSample = 1)

            // the position held during the first rest was released: the device stays where it
            // stopped instead of being pulled back to the start
            assertTrue(processor.isStationary)
            val final = displacement(processor)
            assertEquals(1.0, final[0], 0.02)
            assertEquals(0.0, final[1], 0.02)
            assertEquals(0.0, final[2], 0.02)
            assertTrue(norm(velocity(processor)) < 1e-3)
            // and it does not move during the second rest
            assertArrayEquals(settled, final, 2e-3)
        }
    }

    @Test
    fun process_whenZeroPositionDisplacementUpdateEnabled_holdsPositionOfTheRest() {
        val without = LocalPoseProcessor(filterSettings = PoseFilterSettings())
        val with = LocalPoseProcessor(
            filterSettings = PoseFilterSettings(zeroPositionDisplacementUpdateEnabled = true)
        )
        for (processor in listOf(without, with)) {
            rest(
                processor, REST_SECONDS, 200, accelerometerBias = ACCELEROMETER_BIAS,
                noise = Random(7L)
            )
        }

        // the position measurement bounds the position uncertainty, which zero-velocity
        // updates alone leave growing slowly
        assertTrue(with.positionStandardDeviation < 0.5 * without.positionStandardDeviation)
        assertTrue(with.positionStandardDeviation < 0.01)
        assertTrue(norm(displacement(with)) < 0.02)
    }

    @Test
    fun process_whenGyroscopeIsNotFinite_integratesAndRestartsDetector() {
        val processor = LocalPoseProcessor(filterSettings = PoseFilterSettings())
        val last = rest(processor, 2.0, 100)
        assertTrue(processor.isStationary)

        val notFinite = gyroscope().apply { wx = Float.NaN }
        assertTrue(
            processor.process(
                Quaternion(), measurement(Quaternion(), ZERO), notFinite, last + INTERVAL_NANOS
            )
        )

        assertFalse(processor.isStationary)
        assertEquals(0.0, processor.stationarityConfidence, 0.0)
        assertEquals(INTERVAL_SECONDS, processor.timeIntervalSeconds, ABSOLUTE_ERROR)
        assertTrue(displacement(processor).all { it.isFinite() })
        assertTrue(processor.positionStandardDeviation.isFinite())
    }

    @Test
    fun process_whenLongGap_propagatesCovarianceInSteps() {
        val measurement = measurement(Quaternion(), ZERO)

        // one second in samples of 10 ms, without gyroscope so that nothing is updated
        val fine = LocalPoseProcessor(filterSettings = PoseFilterSettings())
        feed(fine, Quaternion(), measurement, STEPS)

        // the same second in a single gap, five times the limit of the linear model
        val coarse = LocalPoseProcessor(filterSettings = PoseFilterSettings())
        coarse.process(Quaternion(), measurement, START_TIMESTAMP)
        assertTrue(coarse.process(Quaternion(), measurement, START_TIMESTAMP + 1_000_000_000L))

        // the gap is propagated in 5 steps of 0.2 s. With Φ = I + F τ a tilt error reaches the
        // position as g δψ τ² n (n − 1) / 2 after n steps instead of g δψ t² / 2, that is 20 %
        // less for n = 5: the two results agree within that, and a single step would not
        assertEquals(
            fine.positionStandardDeviation,
            coarse.positionStandardDeviation,
            0.2 * fine.positionStandardDeviation
        )
        assertEquals(
            fine.velocityStandardDeviation,
            coarse.velocityStandardDeviation,
            0.05 * fine.velocityStandardDeviation
        )

        // a gap beyond the largest number of steps still leaves a finite covariance
        assertTrue(coarse.process(Quaternion(), measurement, START_TIMESTAMP + 101_000_000_000L))
        assertTrue(coarse.positionStandardDeviation.isFinite())
        assertTrue(coarse.positionStandardDeviation > fine.positionStandardDeviation)
    }

    @Test
    fun reset_whenFilterEnabled_discardsBiasesCovarianceAndStationarity() {
        val settings = PoseFilterSettings(zeroPositionDisplacementUpdateEnabled = true)
        val processor = LocalPoseProcessor(filterSettings = settings)
        val initialPositionDeviation = processor.positionStandardDeviation
        val initialVelocityDeviation = processor.velocityStandardDeviation
        rest(
            processor, 10.0, 100, accelerometerBias = ACCELEROMETER_BIAS,
            gyroscopeBias = GYROSCOPE_BIAS
        )
        assertTrue(processor.isStationary)
        assertTrue(norm(accelerometerBias(processor)) > 0.01)
        assertTrue(norm(gyroscopeBias(processor)) > 0.005)

        processor.reset()

        assertFalse(processor.isStationary)
        assertEquals(0.0, processor.stationarityConfidence, 0.0)
        assertArrayEquals(ZERO, accelerometerBias(processor), 0.0)
        assertArrayEquals(ZERO, gyroscopeBias(processor), 0.0)
        assertEquals(initialPositionDeviation, processor.positionStandardDeviation, 0.0)
        assertEquals(initialVelocityDeviation, processor.velocityStandardDeviation, 0.0)
        assertArrayEquals(ZERO, displacement(processor), 0.0)
        assertPose(processor.poseTransformation, Quaternion(), 0.0, 0.0, 0.0, 0.0)

        // and it behaves as a new processor: same result as one that never ran
        val fresh = LocalPoseProcessor(filterSettings = settings)
        for (current in listOf(processor, fresh)) {
            rest(current, 5.0, 100, accelerometerBias = ACCELEROMETER_BIAS)
        }
        assertArrayEquals(displacement(fresh), displacement(processor), 0.0)
        assertArrayEquals(accelerometerBias(fresh), accelerometerBias(processor), 0.0)
        assertEquals(fresh.positionStandardDeviation, processor.positionStandardDeviation, 0.0)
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

    @Test
    fun process_whenZeroUpdateFails_restartsCovarianceAndDoesNotThrow() {
        // a covariance of exactly zero and a measurement noise whose square underflows to zero:
        // the innovation covariance is singular and the filter refuses the update
        val settings = PoseFilterSettings(
            gyroscopeNoisePsd = 0.0,
            accelerometerNoisePsd = 0.0,
            accelerometerBiasPsd = 0.0,
            gyroscopeBiasPsd = 0.0,
            initialAttitudeStandardDeviation = 0.0,
            initialVelocityStandardDeviation = 0.0,
            initialPositionStandardDeviation = 0.0,
            initialAccelerometerBiasStandardDeviation = 0.0,
            initialGyroscopeBiasStandardDeviation = 0.0,
            minZeroVelocityNoiseStandardDeviation = 1e-170,
            maxZeroVelocityNoiseStandardDeviation = 1e-170
        )
        val processor = LocalPoseProcessor(filterSettings = settings)
        assertEquals(0, processor.filterFaultCount)

        // must not throw: this runs on the thread that delivers the sensor samples
        rest(processor, 3.0, 200)

        assertTrue(processor.isStationary)
        assertTrue(processor.filterFaultCount > 0)
        // the nominal state was kept
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), displacement(processor), FLOAT_ERROR)

        processor.reset()
        assertEquals(0, processor.filterFaultCount)
    }

    private fun readField(target: Any, name: String): Any {
        val field = target.javaClass.getDeclaredField(name)
        field.isAccessible = true
        return field.get(target)!!
    }

    private fun filteredProcessor() = LocalPoseProcessor(
        createLocation(),
        filterSettings = PoseFilterSettings()
    )

    /**
     * Attitude with a heading and a tilt, so that the start heading is not zero.
     */
    private fun filterAttitude(): Quaternion {
        val result = Quaternion()
        result.setFromEulerAngles(0.1, -0.05, Math.toRadians(40.0))
        return result
    }

    private fun poseJacobian(attitude: Quaternion): DoubleArray {
        // the start heading is the twist of the attitude about the down axis:
        // x = -s dn + c de, y = c dn + s de, z = -dd
        val norm = sqrt(attitude.a * attitude.a + attitude.d * attitude.d)
        val a = attitude.a / norm
        val d = attitude.d / norm
        val c = a * a - d * d
        val s = 2.0 * a * d
        return doubleArrayOf(-s, c, 0.0, c, s, 0.0, 0.0, 0.0, -1.0)
    }

    private fun propagate(jacobian: DoubleArray, covariance: DoubleArray): DoubleArray {
        val result = DoubleArray(9)
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                var sum = 0.0
                for (k in 0 until 3) {
                    for (l in 0 until 3) {
                        sum += jacobian[i * 3 + k] * covariance[k * 3 + l] * jacobian[j * 3 + l]
                    }
                }
                result[i * 3 + j] = sum
            }
        }
        return result
    }

    private fun trace(m: DoubleArray) = m[0] + m[4] + m[8]

    private fun frobenius(m: DoubleArray) = sqrt(m.sumOf { it * it })

    private fun determinant(m: DoubleArray) =
        m[0] * (m[4] * m[8] - m[5] * m[7]) - m[1] * (m[3] * m[8] - m[5] * m[6]) +
                m[2] * (m[3] * m[7] - m[4] * m[6])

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
        startTimestamp: Long = START_TIMESTAMP,
        gravity: Double = STANDARD_GRAVITY
    ): Long {
        val measurement = measurement(attitude, accelerationNed, gravity)
        return feed(processor, attitude, measurement, steps, startTimestamp)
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
        startTimestamp: Long = START_TIMESTAMP
    ): Long {
        var timestamp = startTimestamp
        for (i in 0..steps) {
            timestamp = startTimestamp + i * INTERVAL_NANOS
            processor.process(attitude, measurement, timestamp)
        }
        return timestamp
    }

    /**
     * Feeds samples of a device lying level and at rest, with constant sensor biases and
     * optional white noise, to a processor that is given the gyroscope.
     *
     * When [gyroscopeBias] is not zero the injected attitude is the one a plain integration of
     * that biased gyroscope produces, `q = exp(b_g t)`, with `t` counted from [startTimestamp];
     * the true attitude stays the identity.
     *
     * @param accelerometerBias accelerometer bias in the body frame (NED-style axes), m/s².
     * @param gyroscopeBias gyroscope bias in the body frame (NED-style axes), rad/s.
     * @param noise source of white noise of 0.015 m/s² and 0.001 rad/s per axis, or null.
     * @param firstSample 0 to feed a sample at [startTimestamp], 1 to start one interval later.
     * @param onSample called after every processed sample.
     * @return timestamp of the last processed sample.
     */
    private fun rest(
        processor: LocalPoseProcessor,
        seconds: Double,
        rate: Int,
        accelerometerBias: DoubleArray = ZERO,
        gyroscopeBias: DoubleArray = ZERO,
        noise: Random? = null,
        startTimestamp: Long = START_TIMESTAMP,
        firstSample: Int = 0,
        onSample: () -> Unit = {}
    ): Long {
        val interval = 1_000_000_000L / rate
        val biasNorm = norm(gyroscopeBias)
        val force = DoubleArray(3)
        val angularRate = DoubleArray(3)
        var timestamp = startTimestamp
        for (k in firstSample..(seconds * rate).toInt()) {
            timestamp = startTimestamp + k * interval
            val attitude = if (biasNorm > 0.0) {
                val half = 0.5 * biasNorm * (timestamp - startTimestamp) * 1e-9
                Quaternion(
                    cos(half),
                    sin(half) * gyroscopeBias[0] / biasNorm,
                    sin(half) * gyroscopeBias[1] / biasNorm,
                    sin(half) * gyroscopeBias[2] / biasNorm
                )
            } else {
                Quaternion()
            }
            for (i in 0 until 3) {
                force[i] = accelerometerBias[i] +
                        (noise?.let { ACCELEROMETER_NOISE * it.nextGaussian() } ?: 0.0)
                angularRate[i] = gyroscopeBias[i] +
                        (noise?.let { GYROSCOPE_NOISE * it.nextGaussian() } ?: 0.0)
            }
            processor.process(
                attitude,
                measurement(Quaternion(), ZERO, biasBody = force),
                gyroscope(angularRate),
                timestamp
            )
            onSample()
        }
        return timestamp
    }

    /**
     * Attitude of the moving test trajectory: a rotation of 0.3 rad/s about [AXIS].
     */
    private fun movingAttitude(t: Double): Quaternion {
        val half = 0.5 * 0.3 * t
        return Quaternion(cos(half), sin(half) * AXIS[0], sin(half) * AXIS[1], sin(half) * AXIS[2])
    }

    /**
     * True acceleration in NED of the moving test trajectory, m/s².
     */
    private fun movingAcceleration(t: Double) =
        doubleArrayOf(sin(2.0 * t), 0.5 * cos(3.0 * t), 0.2 * sin(t))

    /**
     * Reference `a_n = C_b^n f_b + [0, 0, g]` computed from the measurement as the processor
     * receives it (single precision, device axes), with the rotation matrix of the library.
     */
    private fun navigationAcceleration(
        attitude: Quaternion,
        measurement: AccelerometerSensorMeasurement
    ): DoubleArray {
        // Android device frame to NED-style body axes: swap x and y, negate z
        val fb = doubleArrayOf(
            measurement.ay.toDouble(), measurement.ax.toDouble(), -measurement.az.toDouble()
        )
        val rotation = attitude.asInhomogeneousMatrix()
        val result = doubleArrayOf(0.0, 0.0, STANDARD_GRAVITY)
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                result[i] += rotation.getElementAt(i, j) * fb[j]
            }
        }
        return result
    }

    /**
     * Builds a gyroscope measurement (device frame, ENU, as Android reports it) from an angular
     * rate in the body frame with NED-style axes.
     */
    private fun gyroscope(rateBody: DoubleArray = ZERO) = GyroscopeSensorMeasurement(
        wx = rateBody[1].toFloat(),
        wy = rateBody[0].toFloat(),
        wz = (-rateBody[2]).toFloat(),
        sensorType = GyroscopeSensorType.GYROSCOPE,
        sensorCoordinateSystem = SensorCoordinateSystem.ENU
    )

    /**
     * Builds the accelerometer measurement (device frame, ENU, as Android reports it) of a
     * device with the provided body-to-NED attitude and true acceleration in NED, plus an
     * optional error [biasBody] added to the specific force in the body frame (NED-style axes).
     */
    private fun measurement(
        attitude: Quaternion,
        accelerationNed: DoubleArray,
        gravity: Double = STANDARD_GRAVITY,
        biasBody: DoubleArray = ZERO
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
            fb[i] += biasBody[i]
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

    private fun accelerometerBias(processor: LocalPoseProcessor): DoubleArray {
        val result = DoubleArray(3)
        processor.getAccelerometerBias(result)
        return result
    }

    private fun gyroscopeBias(processor: LocalPoseProcessor): DoubleArray {
        val result = DoubleArray(3)
        processor.getGyroscopeBias(result)
        return result
    }

    private fun norm(vector: DoubleArray) =
        sqrt(vector[0] * vector[0] + vector[1] * vector[1] + vector[2] * vector[2])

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

        // two implementations of the same double precision arithmetic
        const val REFERENCE_ERROR = 1e-10

        const val REST_SECONDS = 60.0

        // per axis and per sample, the defaults assumed by the stationarity detector
        const val ACCELEROMETER_NOISE = 0.015

        const val GYROSCOPE_NOISE = 0.001

        val RATES = intArrayOf(50, 200, 500)

        // body frame, NED-style axes: 0.05 m/s² is the consumer-grade figure of the issue
        val ACCELEROMETER_BIAS = doubleArrayOf(0.05, -0.03, 0.04)

        // body frame, NED-style axes: 0.5 °/s is the consumer-grade figure of the issue
        val GYROSCOPE_BIAS = doubleArrayOf(
            Math.toRadians(0.5), Math.toRadians(-0.3), Math.toRadians(0.4)
        )

        // unit rotation axis of the moving test trajectory
        val AXIS = doubleArrayOf(2.0 / 3.0, -1.0 / 3.0, 2.0 / 3.0)

        val COS_45 = cos(Math.PI / 4.0)

        val SIN_45 = sin(Math.PI / 4.0)

        val ZERO = doubleArrayOf(0.0, 0.0, 0.0)
    }
}
