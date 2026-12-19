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

package com.irurueta.android.navigation.inertial.estimators.pose

import android.content.Context
import android.location.Location
import com.irurueta.algebra.Matrix
import com.irurueta.android.navigation.inertial.calibration.CalibrationResult
import com.irurueta.android.navigation.inertial.collectors.AttitudeAccelerometerAndGyroscopeSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingState
import com.irurueta.android.navigation.inertial.processors.external.MapAlignment
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
import com.irurueta.android.navigation.inertial.processors.external.MapGeoReference
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.releaseMocks
import com.irurueta.android.testutils.getPrivateProperty
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.ECEFFrame
import com.irurueta.navigation.frames.NEDFrame
import com.irurueta.navigation.frames.NEDVelocity
import io.mockk.impl.annotations.MockK
import io.mockk.junit4.MockKRule
import org.junit.AfterClass
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin

/**
 * Heading aiding of [LocalPoseEstimator]: delegation to the pose processor and the absolute
 * frames obtained from a geo-referenced map.
 *
 * The samples are those of a level device that does not accelerate, given without a gyroscope
 * measurement so that no zero update runs. With an initial velocity the device therefore walks
 * north in the local frame at a constant speed, at 50 Hz, and a noise-free position fix made
 * with the true alignment is submitted every second, 0.1 s after its time.
 */
@RunWith(RobolectricTestRunner::class)
class LocalPoseEstimatorHeadingAidingTest {

    /** Rule that creates the mocks annotated in this class before each test. */
    @get:Rule
    val mockkRule = MockKRule(this)

    /** Mocked Android context given to the estimators. */
    @MockK
    private lateinit var context: Context

    @Test
    fun headingAiding_byDefault_isOff() {
        val estimator = LocalPoseEstimator(context)

        assertNull(estimator.headingAidingSettings)
        assertNull(estimator.poseProcessor().headingAidingSettings)
        assertEquals(HeadingAidingState.UNALIGNED, estimator.headingAidingState)
        assertTrue(estimator.getMapYawStandardDeviation().isNaN())
        assertEquals(0.0, estimator.getHeadingCorrection(), 0.0)
    }

    @Test
    fun headingAidingSettings_whenProvided_reachEveryProcessorTheEstimatorBuilds() {
        val settings = HeadingAidingSettings()
        val estimator = aidedEstimator(settings)

        assertSame(settings, estimator.headingAidingSettings)
        val first = estimator.poseProcessor()
        assertSame(settings, first.headingAidingSettings)

        estimator.applyCalibration(null)

        val second = estimator.poseProcessor()
        assertNotEquals(first, second)
        assertSame(settings, second.headingAidingSettings)
    }

    @Test
    fun constructor_withHeadingAidingButMissingRequiredSettings_throws() {
        assertThrows(IllegalArgumentException::class.java) {
            LocalPoseEstimator(context, headingAidingSettings = HeadingAidingSettings())
        }
        assertThrows(IllegalArgumentException::class.java) {
            LocalPoseEstimator(
                context,
                poseFilterSettings = null,
                externalSettings = ExternalMeasurementSettings(),
                headingAidingSettings = HeadingAidingSettings()
            )
        }
    }

    @Test
    fun constructor_withComplementaryAttitudeAndHeadingAiding_throwsNamingBoth() {
        val exception = assertThrows(IllegalArgumentException::class.java) {
            LocalPoseEstimator(
                context,
                attitudeSource = LocalPoseEstimator.AttitudeSource.COMPLEMENTARY,
                externalSettings = ExternalMeasurementSettings(),
                headingAidingSettings = HeadingAidingSettings()
            )
        }

        val message = checkNotNull(exception.message)
        assertTrue(message.contains("headingAidingSettings"))
        assertTrue(message.contains("COMPLEMENTARY"))
        assertTrue(message.contains("tilt"))
    }

    @Test
    fun constructor_withComplementaryAttitudeAndHeadingAidingWithoutMagnetometer_throws() {
        assertThrows(IllegalArgumentException::class.java) {
            LocalPoseEstimator(
                context,
                attitudeSource = LocalPoseEstimator.AttitudeSource.COMPLEMENTARY,
                useMagnetometer = false,
                externalSettings = ExternalMeasurementSettings(),
                headingAidingSettings = HeadingAidingSettings()
            )
        }
    }

    @Test
    fun constructor_withComplementaryAttitudeAndKnownAlignment_isAllowed() {
        val settings = HeadingAidingSettings(alignmentKnown = true)
        val estimator = LocalPoseEstimator(
            context,
            attitudeSource = LocalPoseEstimator.AttitudeSource.COMPLEMENTARY,
            externalSettings = ExternalMeasurementSettings(),
            headingAidingSettings = settings
        )

        assertSame(settings, estimator.headingAidingSettings)
        assertEquals(HeadingAidingState.ALIGNED, estimator.headingAidingState)
    }

    @Test
    fun constructor_withHeadingAidingAndTheOtherAttitudeSources_isAllowed() {
        for (source in HEADING_AIDING_SOURCES) {
            val settings = HeadingAidingSettings()
            val estimator = LocalPoseEstimator(
                context,
                attitudeSource = source,
                externalSettings = ExternalMeasurementSettings(),
                headingAidingSettings = settings
            )

            assertSame(settings, estimator.headingAidingSettings)
        }
    }

    @Test
    fun constructor_withComplementaryAttitudeAndNoHeadingAiding_isAllowed() {
        val estimator = LocalPoseEstimator(
            context,
            attitudeSource = LocalPoseEstimator.AttitudeSource.COMPLEMENTARY,
            externalSettings = ExternalMeasurementSettings()
        )

        assertNull(estimator.headingAidingSettings)
    }

    @Test
    fun getters_delegateToTheProcessor() {
        val estimator = aidedEstimator(HeadingAidingSettings(alignmentKnown = true))
        val processor = estimator.poseProcessor()

        feed(estimator, 0, 10)

        assertEquals(HeadingAidingState.ALIGNED, estimator.headingAidingState)
        assertEquals(processor.headingAidingState, estimator.headingAidingState)
        assertTrue(estimator.getMapYawStandardDeviation() > 0.0)
        assertEquals(
            processor.mapYawStandardDeviation, estimator.getMapYawStandardDeviation(), 0.0
        )
        assertEquals(processor.headingCorrectionRad, estimator.getHeadingCorrection(), 0.0)
    }

    @Test
    fun getters_whileAnotherThreadHoldsTheLock_waitForIt() {
        val estimator = aidedEstimator(HeadingAidingSettings(alignmentKnown = true))
        feed(estimator, 0, 10)
        val getters = listOf<() -> Unit>(
            { estimator.headingAidingState },
            { estimator.getMapYawStandardDeviation() },
            { estimator.getHeadingCorrection() },
            { estimator.mapAlignment },
            { estimator.mapAlignment = MapAlignment() },
            { estimator.getNedFrame(NEDFrame()) },
            { estimator.getEcefFrame(ECEFFrame()) }
        )
        val lock: Any = requireNotNull(estimator.getPrivateProperty("lock"))

        for (getter in getters) {
            val held = CountDownLatch(1)
            val release = CountDownLatch(1)
            val done = CountDownLatch(1)
            val holder = Thread {
                synchronized(lock) {
                    held.countDown()
                    release.await(10, TimeUnit.SECONDS)
                }
            }
            holder.start()
            assertTrue(held.await(5, TimeUnit.SECONDS))
            val reader = Thread {
                getter()
                done.countDown()
            }
            reader.start()

            assertFalse(done.await(100, TimeUnit.MILLISECONDS))
            release.countDown()
            assertTrue(done.await(5, TimeUnit.SECONDS))
            holder.join()
            reader.join()
        }
    }

    @Test
    fun mapAlignment_afterTheWalk_isTheEstimatedOneAndTheStartRestoresTheOneOfTheCaller() {
        val truth = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, Math.toRadians(-135.0))
        val estimator = aidedEstimator()
        estimator.mapAlignment = MapAlignment().set(1.0, 2.0, 0.5, 0.1)

        walk(estimator, MapFrame(), truth, 0, WALK_SAMPLES)

        assertEquals(HeadingAidingState.ALIGNED, estimator.headingAidingState)
        val estimated = estimator.mapAlignment
        assertEquals(truth.x, estimated.x, ALIGNMENT_TOLERANCE)
        assertEquals(truth.y, estimated.y, ALIGNMENT_TOLERANCE)
        assertEquals(0.0, wrap(estimated.yawRad - truth.yawRad), YAW_TOLERANCE)
        assertFalse(estimator.getMapYawStandardDeviation().isNaN())
        // reading gives a copy
        estimated.x = 99.0
        assertEquals(truth.x, estimator.mapAlignment.x, ALIGNMENT_TOLERANCE)

        // what start() does before the first sample
        estimator.reset()

        assertEquals(HeadingAidingState.UNALIGNED, estimator.headingAidingState)
        assertCallerAlignment(estimator.mapAlignment)
        assertTrue(estimator.getMapYawStandardDeviation().isNaN())
    }

    @Test
    fun rebuiltProcessor_afterAnEstimatedAlignment_startsFromTheAlignmentOfTheCaller() {
        val truth = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, Math.toRadians(90.0))
        val estimator = aidedEstimator()
        estimator.mapAlignment = MapAlignment().set(1.0, 2.0, 0.5, 0.1)
        walk(estimator, MapFrame(), truth, 0, WALK_SAMPLES)
        assertEquals(HeadingAidingState.ALIGNED, estimator.headingAidingState)
        assertEquals(truth.x, estimator.mapAlignment.x, ALIGNMENT_TOLERANCE)

        estimator.applyCalibration(null)

        assertEquals(HeadingAidingState.UNALIGNED, estimator.headingAidingState)
        assertCallerAlignment(estimator.mapAlignment)
        assertCallerAlignment(estimator.poseProcessor().mapAlignment)
        // and a reset of the new processor keeps it
        estimator.reset()
        assertCallerAlignment(estimator.mapAlignment)
    }

    @Test
    fun mapAlignment_setWhileUnaligned_restartsTheInitialisation() {
        val truth = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, Math.toRadians(40.0))
        val untouched = aidedEstimator()
        val restarted = aidedEstimator()

        walk(untouched, MapFrame(), truth, 0, BEFORE_ALIGNMENT)
        walk(restarted, MapFrame(), truth, 0, BEFORE_ALIGNMENT)
        assertEquals(HeadingAidingState.UNALIGNED, untouched.headingAidingState)
        assertEquals(HeadingAidingState.UNALIGNED, restarted.headingAidingState)

        restarted.mapAlignment = MapAlignment().set(1.0, 2.0, 0.5, 0.1)

        // the processor holds the shared instance with the new values
        assertCallerAlignment(restarted.poseProcessor().mapAlignment)
        walk(untouched, MapFrame(), truth, BEFORE_ALIGNMENT, AFTER_ALIGNMENT)
        walk(restarted, MapFrame(), truth, BEFORE_ALIGNMENT, AFTER_ALIGNMENT)
        // the fixes stored before the change were discarded: the walked distance starts again
        assertEquals(HeadingAidingState.ALIGNED, untouched.headingAidingState)
        assertEquals(HeadingAidingState.UNALIGNED, restarted.headingAidingState)
        assertCallerAlignment(restarted.mapAlignment)

        walk(restarted, MapFrame(), truth, AFTER_ALIGNMENT, WALK_SAMPLES)
        assertEquals(HeadingAidingState.ALIGNED, restarted.headingAidingState)
        assertEquals(truth.x, restarted.mapAlignment.x, ALIGNMENT_TOLERANCE)
    }

    @Test
    fun mapAlignment_setOnceAligned_replacesTheEstimatedOneAndIsKeptByAReset() {
        val truth = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, Math.toRadians(40.0))
        val estimator = aidedEstimator()
        walk(estimator, MapFrame(), truth, 0, AFTER_ALIGNMENT)
        assertEquals(HeadingAidingState.ALIGNED, estimator.headingAidingState)

        estimator.mapAlignment = MapAlignment().set(1.0, 2.0, 0.5, 0.1)

        assertEquals(HeadingAidingState.ALIGNED, estimator.headingAidingState)
        assertCallerAlignment(estimator.mapAlignment)
        estimator.reset()
        assertCallerAlignment(estimator.mapAlignment)
    }

    @Test
    fun getFrames_withoutMagnetometer_areFalseBeforeTheAlignmentAndValidAfterIt() {
        val geoReference = MapGeoReference.fromDegrees(41.4, 2.2, 30.0, NORTH_ANGLE_DEGREES)
        val mapFrame = MapFrame(geoReference = geoReference)
        val truth = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, Math.toRadians(-135.0))
        val estimator = aidedEstimator(useMagnetometer = false)
        estimator.mapFrame = mapFrame
        val ned = NEDFrame()
        val ecef = ECEFFrame()

        walk(estimator, mapFrame, truth, 0, BEFORE_ALIGNMENT)

        assertEquals(HeadingAidingState.UNALIGNED, estimator.headingAidingState)
        assertFalse(estimator.getNedFrame(ned))
        assertFalse(estimator.getEcefFrame(ecef))
        assertEquals(NEDFrame(), ned)
        assertEquals(ECEFFrame(), ecef)

        walk(estimator, mapFrame, truth, BEFORE_ALIGNMENT, WALK_SAMPLES)

        assertEquals(HeadingAidingState.ALIGNED, estimator.headingAidingState)
        assertTrue(estimator.getNedFrame(ned))
        assertTrue(estimator.getEcefFrame(ecef))
        assertNotEquals(ECEFFrame(), ecef)
        // the device is some meters away from the map origin
        assertEquals(geoReference.latitudeRadians, ned.latitude, NEAR_ANGLE)
        assertEquals(geoReference.longitudeRadians, ned.longitude, NEAR_ANGLE)
        assertEquals(geoReference.heightMeters, ned.height, 1e-2)
        // it walks along its heading, the local north, which the estimated alignment refers to
        // true north: heading = local heading − (alignment yaw − true-north yaw)
        val expected = wrap(geoReference.trueNorthYawRad - truth.yawRad)
        assertEquals(0.0, wrap(heading(ned) - expected), YAW_TOLERANCE)
        assertEquals(SPEED * cos(expected), ned.vn, VELOCITY_TOLERANCE)
        assertEquals(SPEED * sin(expected), ned.ve, VELOCITY_TOLERANCE)
        // the heading in the map says the same
        assertEquals(
            0.0,
            wrap(heading(ned) - (geoReference.trueNorthYawRad - estimator.getMapHeading())),
            1e-4
        )

        // a map without geo-reference has no absolute frame without magnetometer
        estimator.mapFrame = MapFrame()
        val untouched = NEDFrame()
        assertFalse(estimator.getNedFrame(untouched))
        assertFalse(estimator.getEcefFrame(ECEFFrame()))
        assertEquals(NEDFrame(), untouched)
    }

    @Test
    fun getNedFrame_withoutMagnetometerAndAKnownAlignment_hasTheTrueNorthHeading() {
        // the bearing of the map x axis is zero, so x is true north whatever the convention
        val geoReference = MapGeoReference.fromDegrees(41.4, 2.2, 30.0)
        for (source in HEADING_AIDING_SOURCES) {
            val estimator = LocalPoseEstimator(
                context,
                attitudeSource = source,
                useMagnetometer = false,
                externalSettings = ExternalMeasurementSettings(),
                headingAidingSettings = HeadingAidingSettings(alignmentKnown = true)
            )
            estimator.mapFrame = MapFrame(geoReference = geoReference)
            // the local north of the estimator is 50 degrees counter-clockwise from true north
            val yaw = Math.toRadians(50.0)
            estimator.mapAlignment = MapAlignment().set(0.0, 0.0, 0.0, yaw)
            val ned = NEDFrame()

            // valid from the start, also with a location: the map takes precedence
            assertTrue(estimator.getNedFrame(ned))
            assertTrue(estimator.getEcefFrame(ECEFFrame()))
            assertEquals(geoReference.latitudeRadians, ned.latitude, 1e-9)
            assertEquals(geoReference.longitudeRadians, ned.longitude, 1e-9)
            assertEquals(-yaw, heading(ned), 1e-9)
        }
    }

    @Test
    fun getNedFrame_withoutMagnetometer_turnsWithTheDeviceFromTheKnownTrueNorthHeading() {
        val geoReference = MapGeoReference.fromDegrees(41.4, 2.2, 30.0)
        val estimator = LocalPoseEstimator(
            context,
            useMagnetometer = false,
            externalSettings = ExternalMeasurementSettings(),
            headingAidingSettings = HeadingAidingSettings(alignmentKnown = true)
        )
        estimator.mapFrame = MapFrame(geoReference = geoReference)
        val yaw = Math.toRadians(50.0)
        estimator.mapAlignment = MapAlignment().set(0.0, 0.0, 0.0, yaw)
        val level = NEDFrame()
        val turned = NEDFrame()

        feed(estimator, 0, 5)
        assertTrue(estimator.getNedFrame(level))
        // a turn of 20 degrees counter-clockwise seen from above (about the ENU up axis)
        val turn = Math.toRadians(20.0)
        feed(estimator, 5, 10, Quaternion(cos(turn / 2.0), 0.0, 0.0, sin(turn / 2.0)))
        assertTrue(estimator.getNedFrame(turned))

        assertEquals(-turn, wrap(heading(turned) - heading(level)), 1e-6)
        // and the heading in the map, measured from the x axis (true north here) towards y
        // (west), is the opposite of the true-north heading
        assertEquals(0.0, wrap(heading(turned) + estimator.getMapHeading()), 1e-6)
    }

    @Test
    fun getFrames_withMagnetometerAndNoGeoReference_areThoseOfAnEstimatorWithoutHeadingAiding() {
        val plain = LocalPoseEstimator(context, createLocation())
        val aided = LocalPoseEstimator(
            context,
            createLocation(),
            externalSettings = ExternalMeasurementSettings(),
            headingAidingSettings = HeadingAidingSettings()
        )
        // an alignment given by the caller does not change the frames of the location
        aided.mapAlignment = MapAlignment().set(TRUE_X, TRUE_Y, 0.0, 1.0)

        for (samples in intArrayOf(0, 60)) {
            feed(plain, 0, samples)
            feed(aided, 0, samples)
            val expectedNed = NEDFrame()
            val expectedEcef = ECEFFrame()
            val ned = NEDFrame()
            val ecef = ECEFFrame()

            assertTrue(plain.getNedFrame(expectedNed))
            assertTrue(plain.getEcefFrame(expectedEcef))
            assertTrue(aided.getNedFrame(ned))
            assertTrue(aided.getEcefFrame(ecef))

            assertEquals(expectedNed, ned)
            assertEquals(expectedEcef, ecef)
            assertEquals(Math.toRadians(LATITUDE_DEGREES), ned.latitude, 1e-6)
        }

        // and without a location there is still no frame
        val noLocation = aidedEstimator()
        assertFalse(noLocation.getNedFrame(NEDFrame()))
        assertFalse(noLocation.getEcefFrame(ECEFFrame()))
    }

    @Test
    fun getFrames_withMagnetometerALocationAndAGeoReferencedAlignment_comeFromTheMap() {
        val geoReference = MapGeoReference.fromDegrees(41.4, 2.2, 30.0)
        val estimator = LocalPoseEstimator(
            context,
            createLocation(),
            externalSettings = ExternalMeasurementSettings(),
            headingAidingSettings = HeadingAidingSettings(alignmentKnown = true)
        )
        val ned = NEDFrame()

        assertTrue(estimator.getNedFrame(ned))
        assertEquals(Math.toRadians(LATITUDE_DEGREES), ned.latitude, 1e-9)

        estimator.mapFrame = MapFrame(geoReference = geoReference)

        assertTrue(estimator.getNedFrame(ned))
        assertEquals(geoReference.latitudeRadians, ned.latitude, 1e-9)
        assertEquals(geoReference.longitudeRadians, ned.longitude, 1e-9)
    }

    /**
     * Estimator with external measurements and the given heading aiding settings, which starts
     * moving north at [SPEED]. `useMagnetometer` is passed to the estimator as it is.
     */
    private fun aidedEstimator(
        settings: HeadingAidingSettings = HeadingAidingSettings(),
        useMagnetometer: Boolean = true
    ) = LocalPoseEstimator(
        context,
        initialVelocity = NEDVelocity(SPEED, 0.0, 0.0),
        useMagnetometer = useMagnetometer,
        externalSettings = ExternalMeasurementSettings(),
        headingAidingSettings = settings
    )

    /**
     * Feeds the samples `from` (inclusive) to `to` (exclusive) of the walk, submitting each fix
     * right before the sample of its delivery.
     */
    private fun walk(
        estimator: LocalPoseEstimator,
        mapFrame: MapFrame,
        truth: MapAlignment,
        from: Int,
        to: Int
    ) {
        val position = DoubleArray(3)
        for (index in from until to) {
            val taken = index - FIX_LATENCY
            if (taken > 0 && taken % FIX_PERIOD == 0) {
                val north = SPEED * taken * INTERVAL_SECONDS
                mapFrame.localNedToMap(north, 0.0, 0.0, truth, position)
                assertTrue(
                    estimator.submitPositionFix(
                        timestamp(taken), position[0], position[1], COVARIANCE
                    )
                )
            }
            feed(estimator, index, index + 1)
        }
    }

    /**
     * Delivers the samples `from` (inclusive) to `to` (exclusive) to the estimator through the
     * listener of its attitude collector, with the given ENU attitude (the identity by default).
     */
    private fun feed(
        estimator: LocalPoseEstimator,
        from: Int,
        to: Int,
        enuAttitude: Quaternion = Quaternion(1.0, 0.0, 0.0, 0.0)
    ) {
        val collector: AttitudeAccelerometerAndGyroscopeSyncedSensorCollector =
            requireNotNull(estimator.getPrivateProperty("rotationVectorCollector"))
        val listener = requireNotNull(collector.measurementListener)
        for (i in from until to) {
            listener.onMeasurement(collector, measurement(timestamp(i), enuAttitude))
        }
    }

    /** A level device that does not accelerate, without gyroscope: no zero update runs. */
    private fun measurement(timestamp: Long, enuAttitude: Quaternion) =
        AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement(
            AttitudeSensorMeasurement(enuAttitude, null, timestamp, SensorAccuracy.HIGH),
            AccelerometerSensorMeasurement(
                0.0f, 0.0f, G,
                null, null, null,
                timestamp, SensorAccuracy.HIGH, AccelerometerSensorType.ACCELEROMETER
            ),
            null,
            timestamp
        )

    /**
     * Asserts that an alignment holds the values the tests assign as the caller: 1 m, 2 m, a height
     * of 0.5 m and a yaw of 0.1 rad.
     */
    private fun assertCallerAlignment(alignment: MapAlignment) {
        assertEquals(1.0, alignment.x, 0.0)
        assertEquals(2.0, alignment.y, 0.0)
        assertEquals(0.5, alignment.height, 0.0)
        assertEquals(0.1, alignment.yawRad, 0.0)
    }

    /** Heading of a geodetic NED frame: clockwise from north, from its body-to-NED matrix. */
    private fun heading(frame: NEDFrame): Double {
        val matrix = frame.coordinateTransformation.matrix
        return atan2(matrix.getElementAt(1, 0), matrix.getElementAt(0, 0))
    }

    /** Location at [LATITUDE_DEGREES], [LONGITUDE_DEGREES] and [HEIGHT]. */
    private fun createLocation() = Location("test").apply {
        latitude = LATITUDE_DEGREES
        longitude = LONGITUDE_DEGREES
        altitude = HEIGHT
    }

    /** Timestamp of the sample with the given index, in nanoseconds. */
    private fun timestamp(index: Int) = START_TIMESTAMP + index * INTERVAL_NANOS

    /** Wraps an angle to [-π, π], in radians. */
    private fun wrap(angle: Double) = atan2(sin(angle), cos(angle))

    /** Pose processor the estimator currently holds, read from its private property. */
    private fun LocalPoseEstimator.poseProcessor(): LocalPoseProcessor =
        requireNotNull(getPrivateProperty("poseProcessor"))

    /** Rebuilds the pose processor as a change of calibration does. */
    private fun LocalPoseEstimator.applyCalibration(calibration: CalibrationResult?) {
        val method = LocalPoseEstimator::class.java.getDeclaredMethod(
            "applyCalibration", CalibrationResult::class.java
        )
        method.isAccessible = true
        method.invoke(this, calibration)
    }

    /** The reset `start()` does before the collectors deliver the first sample. */
    private fun LocalPoseEstimator.reset() {
        val method = LocalPoseEstimator::class.java.getDeclaredMethod("reset")
        method.isAccessible = true
        method.invoke(this)
    }

    private companion object {
        /** Attitude sources allowed with heading aiding (the complementary one is rejected). */
        val HEADING_AIDING_SOURCES = listOf(
            LocalPoseEstimator.AttitudeSource.ROTATION_VECTOR,
            LocalPoseEstimator.AttitudeSource.KALMAN
        )

        /** Accelerometer reading on the z axis of the level device, in m/s²: standard gravity. */
        const val G = 9.80665f

        /** Timestamp of the first sample, in nanoseconds. */
        const val START_TIMESTAMP = 1_000_000_000L

        /** Sampling interval of the walk: 50 Hz. */
        const val INTERVAL_NANOS = 20_000_000L

        /** Sampling interval of the walk ([INTERVAL_NANOS]), in seconds. */
        const val INTERVAL_SECONDS = 0.02

        /** Speed of the walk, m/s. */
        const val SPEED = 1.5

        /** Samples between the times of two position fixes: one per second. */
        const val FIX_PERIOD = 50

        /** Samples between the time of a fix and its delivery: 0.1 s. */
        const val FIX_LATENCY = 5

        /**
         * Sample after which six fixes have been delivered: 7.5 m between the first and the
         * last, less than the 8 m of the default settings.
         */
        const val BEFORE_ALIGNMENT = 6 * FIX_PERIOD + FIX_LATENCY + 1

        /** Sample after which the seventh fix (9 m) has been delivered. */
        const val AFTER_ALIGNMENT = 7 * FIX_PERIOD + FIX_LATENCY + 1

        /** Samples of the whole walk: 20 s. */
        const val WALK_SAMPLES = 1000

        /** Map x coordinate of the start position in the true alignment, in meters. */
        const val TRUE_X = 12.0

        /** Map y coordinate of the start position in the true alignment, in meters. */
        const val TRUE_Y = -7.0

        /** Bearing of the map x axis of the rotated geo-referenced map, in degrees. */
        const val NORTH_ANGLE_DEGREES = 40.0

        /** Latitude of the location of [createLocation], in degrees. */
        const val LATITUDE_DEGREES = 37.0

        /** Longitude of the location of [createLocation], in degrees. */
        const val LONGITUDE_DEGREES = -122.0

        /** Altitude of the location of [createLocation], in meters. */
        const val HEIGHT = 50.0

        /** Tolerance of the estimated translation with noise-free fixes, meters. */
        const val ALIGNMENT_TOLERANCE = 0.05

        /** Tolerance of the estimated yaw with noise-free fixes, radians. */
        const val YAW_TOLERANCE = 5e-3

        /** Tolerance of a velocity that depends on the estimated yaw, m/s. */
        const val VELOCITY_TOLERANCE = 2e-2

        /** Angle of latitude or longitude that some tens of meters cover, radians. */
        const val NEAR_ANGLE = 2e-5

        /** Covariance given with every position fix: 0.25 m² per axis (0.5 m), uncorrelated. */
        val COVARIANCE: Matrix = Matrix.identity(3, 3).apply { multiplyByScalar(0.25) }

        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
