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
import com.irurueta.algebra.Matrix
import com.irurueta.android.navigation.inertial.collectors.AttitudeAccelerometerAndGyroscopeSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.GeodeticMapConverter
import com.irurueta.android.navigation.inertial.processors.external.GlobalPosition
import com.irurueta.android.navigation.inertial.processors.external.GlobalPositionStatus
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.MapAlignment
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
import com.irurueta.android.navigation.inertial.processors.external.MapPlaneStatus
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.OnReanchoringListener
import com.irurueta.android.navigation.inertial.releaseMocks
import com.irurueta.android.testutils.getPrivateProperty
import com.irurueta.android.testutils.setPrivateProperty
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.NEDPosition
import com.irurueta.navigation.frames.NEDVelocity
import io.mockk.every
import io.mockk.impl.annotations.MockK
import io.mockk.junit4.MockKRule
import io.mockk.spyk
import org.junit.AfterClass
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotSame
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner

/**
 * Re-anchoring of the map of [LocalPoseEstimator], for a device that moves north east and whose
 * acceleration alternates, so that it is never taken to be at rest.
 */
@RunWith(RobolectricTestRunner::class)
class LocalPoseEstimatorReanchoringTest {

    @get:Rule
    val mockkRule = MockKRule(this)

    @MockK
    private lateinit var context: Context

    @Test
    fun reanchoringListener_isToldOfEveryMoveWithTheMapAlreadyUpdated() {
        val estimator = estimator()
        val maps = ArrayList<MapFrame>()
        var latitude = 0.0
        estimator.reanchoringListener = listener {
            val frame = estimator.mapFrame
            maps.add(frame)
            latitude = it
            assertEquals(it, requireNotNull(frame.geoReference).latitudeRadians, 0.0)
            assertEquals(maps.size, estimator.reanchoringCount)
            val position = DoubleArray(3)
            estimator.getMapPosition(position)
            assertEquals(0.0, Math.hypot(position[0], position[1]), 1e-3)
            // the alignment read is that of the new map, without translation
            assertEquals(0.0, estimator.mapAlignment.x, 0.0)
            assertEquals(0.0, estimator.mapAlignment.y, 0.0)
        }

        feed(estimator, 0, 100)

        assertTrue(maps.size >= 2)
        assertNotSame(maps[0], maps[1])
        assertSame(maps.last(), estimator.mapFrame)
        assertEquals(latitude, requireNotNull(estimator.mapFrame.geoReference).latitudeRadians, 0.0)
        assertTrue(latitude > LATITUDE)
        assertEquals(MapPlaneStatus.WITHIN_RANGE, estimator.mapPlaneStatus)
    }

    @Test
    fun reanchoring_withoutAListener_updatesTheMap() {
        val estimator = estimator()

        feed(estimator, 0, 100)

        assertTrue(estimator.reanchoringCount >= 2)
        assertTrue(requireNotNull(estimator.mapFrame.geoReference).latitudeRadians > LATITUDE)
    }

    @Test
    fun mapPlaneStatus_beforeAnySample_isNotAvailable() {
        val estimator = estimator()

        assertEquals(MapPlaneStatus.NOT_AVAILABLE, estimator.mapPlaneStatus)
        assertEquals(0, estimator.reanchoringCount)
    }

    @Test
    fun start_afterAMove_keepsTheMovedMapAndMovesItAgain() {
        val estimator = estimator()
        spyCollector(estimator)
        assertTrue(estimator.start(START_TIMESTAMP))
        feed(estimator, 0, 100)
        val map = estimator.mapFrame
        val latitude = requireNotNull(map.geoReference).latitudeRadians
        estimator.stop()

        assertTrue(estimator.start(START_TIMESTAMP))

        assertSame(map, estimator.mapFrame)
        assertEquals(0, estimator.reanchoringCount)
        assertEquals(latitude, requireNotNull(map.geoReference).latitudeRadians, 0.0)

        feed(estimator, 0, 100, latitude)

        assertTrue(estimator.reanchoringCount >= 2)
        assertTrue(requireNotNull(estimator.mapFrame.geoReference).latitudeRadians > latitude)
    }

    @Test
    fun calibration_afterAMove_keepsTheMovedMapAndMovesItAgain() {
        val estimator = estimator()
        feed(estimator, 0, 100)
        val latitude = requireNotNull(estimator.mapFrame.geoReference).latitudeRadians
        val before = GlobalPosition()
        assertEquals(GlobalPositionStatus.AVAILABLE, estimator.getGlobalPosition(before))

        estimator.calibration = null

        assertEquals(0, estimator.reanchoringCount)
        assertEquals(latitude, requireNotNull(estimator.mapFrame.geoReference).latitudeRadians, 0.0)

        feed(estimator, 100, 200, latitude)

        assertTrue(estimator.reanchoringCount >= 2)
        assertTrue(requireNotNull(estimator.mapFrame.geoReference).latitudeRadians > latitude)
    }

    @Test
    fun startAndCalibration_afterAMoveWithAKnownAlignment_returnToThePlaceOfTheAlignment() {
        val source = estimator()
        feed(source, 0, 5)
        val estimator = estimator(HeadingAidingSettings(alignmentKnown = true))
        estimator.mapFrame = source.mapFrame
        estimator.mapAlignment = MapAlignment().set(3.0, 4.0, 1.0, 0.5)
        val expected = geodetic(estimator)
        spyCollector(estimator)
        assertTrue(estimator.start(START_TIMESTAMP))
        feed(estimator, 0, 100)
        assertTrue(estimator.reanchoringCount >= 2)
        estimator.stop()

        assertTrue(estimator.start(START_TIMESTAMP))
        assertSamePlace(expected, geodetic(estimator))

        feed(estimator, 0, 100)
        assertTrue(estimator.reanchoringCount >= 2)

        // builds a new pose processor
        estimator.stop()
        estimator.calibration = null
        assertSamePlace(expected, geodetic(estimator))
    }

    /** Geodetic position of the alignment of [estimator] in its map. */
    private fun geodetic(estimator: LocalPoseEstimator): NEDPosition {
        val alignment = estimator.mapAlignment
        val result = NEDPosition()
        GeodeticMapConverter(estimator.mapFrame).mapToGeodetic(
            alignment.x, alignment.y, alignment.height, result
        )
        return result
    }

    /** Asserts that two geodetic positions have the same latitude and longitude. */
    private fun assertSamePlace(expected: NEDPosition, actual: NEDPosition) {
        assertEquals(expected.latitude, actual.latitude, 1e-9)
        assertEquals(expected.longitude, actual.longitude, 1e-9)
    }

    /**
     * Estimator with re-anchoring every [THRESHOLD] meters, moving at [VELOCITY] north and east.
     */
    private fun estimator(
        settings: HeadingAidingSettings = HeadingAidingSettings(useMagneticHeading = true)
    ) = LocalPoseEstimator(
        context,
        initialVelocity = NEDVelocity(VELOCITY, VELOCITY, 0.0),
        externalSettings = ExternalMeasurementSettings(
            createGeoReferenceFromFirstFix = true,
            reanchoringDistanceMeters = THRESHOLD
        ),
        headingAidingSettings = settings
    )

    /** Makes the collector of [estimator] start and stop without sensors. */
    private fun spyCollector(estimator: LocalPoseEstimator) {
        val collector: AttitudeAccelerometerAndGyroscopeSyncedSensorCollector =
            requireNotNull(estimator.getPrivateProperty("rotationVectorCollector"))
        val spy = spyk(collector)
        every { spy.start(any()) }.returns(true)
        every { spy.stop() }.returns(Unit)
        estimator.setPrivateProperty("rotationVectorCollector", spy)
    }

    /**
     * Feeds samples and, after the second one of a run, a global fix that creates or uses the map
     * and aligns it.
     */
    private fun feed(
        estimator: LocalPoseEstimator,
        from: Int,
        to: Int,
        latitude: Double = LATITUDE
    ) {
        val collector: AttitudeAccelerometerAndGyroscopeSyncedSensorCollector =
            requireNotNull(estimator.getPrivateProperty("rotationVectorCollector"))
        val listener = requireNotNull(collector.measurementListener)
        for (i in from until to) {
            if (i == from + 2) {
                assertTrue(
                    estimator.submitGeodeticPositionFix(
                        timestamp(i), latitude, LONGITUDE, COVARIANCE, HEIGHT
                    )
                )
            }
            listener.onMeasurement(collector, measurement(timestamp(i), i))
        }
    }

    /** Listener of re-anchorings that passes [block] the latitude of the new origin. */
    private fun listener(block: (Double) -> Unit) = object : OnReanchoringListener {
        override fun onReanchored(
            processor: LocalPoseProcessor,
            timestampNs: Long,
            latitudeRadians: Double,
            longitudeRadians: Double,
            heightMeters: Double,
            previousLatitudeRadians: Double,
            previousLongitudeRadians: Double,
            previousHeightMeters: Double
        ) {
            block(latitudeRadians)
        }
    }

    /** Synced sample of a level device whose north acceleration alternates by [SHAKE]. */
    private fun measurement(timestamp: Long, index: Int) =
        AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement(
            AttitudeSensorMeasurement(
                Quaternion(1.0, 0.0, 0.0, 0.0),
                null,
                timestamp,
                SensorAccuracy.HIGH
            ),
            AccelerometerSensorMeasurement(
                if (index % 2 == 0) SHAKE else -SHAKE, 0.0f, G,
                null, null, null,
                timestamp, SensorAccuracy.HIGH, AccelerometerSensorType.ACCELEROMETER
            ),
            GyroscopeSensorMeasurement(
                0.0f, 0.0f, 0.0f,
                null, null, null,
                timestamp, SensorAccuracy.HIGH, GyroscopeSensorType.GYROSCOPE
            ),
            timestamp
        )

    /** Timestamp of sample [index], in nanoseconds. */
    private fun timestamp(index: Int) = START_TIMESTAMP + index * INTERVAL_NANOS

    /** Constants of the tests. */
    private companion object {
        /** Gravity, in m/s². */
        const val G = 9.80665f

        /** Amplitude of the alternating acceleration, in m/s². */
        const val SHAKE = 3.0f

        /** North and east velocity of the device, in m/s. */
        const val VELOCITY = 20.0

        /** Threshold of the re-anchoring, in meters. */
        const val THRESHOLD = 10.0

        /** Timestamp of the first sample, in nanoseconds. */
        const val START_TIMESTAMP = 1_000_000_000L
        /** Sample period (50 Hz), in nanoseconds. */
        const val INTERVAL_NANOS = 20_000_000L

        /** Latitude of the first fix, in radians. */
        val LATITUDE = Math.toRadians(45.0)
        /** Longitude of the first fix, in radians. */
        val LONGITUDE = Math.toRadians(2.0)
        /** Height of the first fix above the ellipsoid, in meters. */
        const val HEIGHT = 500.0

        /** Covariance of the fix, in m². */
        val COVARIANCE: Matrix = Matrix.identity(3, 3).apply { multiplyByScalar(4.0) }

        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
