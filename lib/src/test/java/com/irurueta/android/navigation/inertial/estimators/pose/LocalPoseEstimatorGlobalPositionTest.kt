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
import com.irurueta.android.navigation.inertial.collectors.converters.LocationFixStatus
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementResult
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.GeodeticMapConverter
import com.irurueta.android.navigation.inertial.processors.external.GlobalCovarianceAxes
import com.irurueta.android.navigation.inertial.processors.external.GlobalPosition
import com.irurueta.android.navigation.inertial.processors.external.GlobalPositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.GlobalPositionStatus
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingState
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
import com.irurueta.android.navigation.inertial.processors.external.MeasurementStatus
import com.irurueta.android.navigation.inertial.processors.external.OnExternalMeasurementProcessedListener
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.releaseMocks
import com.irurueta.android.testutils.getPrivateProperty
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.ECEFPosition
import com.irurueta.navigation.frames.NEDPosition
import com.irurueta.navigation.frames.converters.NEDtoECEFPositionConverter
import io.mockk.impl.annotations.MockK
import io.mockk.junit4.MockKRule
import org.junit.AfterClass
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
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
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicReference

/**
 * Position fixes and position queries in global coordinates of [LocalPoseEstimator].
 */
@RunWith(RobolectricTestRunner::class)
class LocalPoseEstimatorGlobalPositionTest {

    @get:Rule
    val mockkRule = MockKRule(this)

    @MockK
    private lateinit var context: Context

    @Test
    fun submit_withoutExternalSettings_returnsFalse() {
        val estimator = LocalPoseEstimator(context)
        feed(estimator, 0, 10)

        assertFalse(
            estimator.submitGeodeticPositionFix(timestamp(5), LATITUDE, LONGITUDE, COVARIANCE)
        )
        assertFalse(estimator.submitEcefPositionFix(timestamp(5), 1.0, 2.0, 3.0, COVARIANCE))
        assertFalse(estimator.submitPositionFix(geodeticFix(timestamp(5))))
    }

    @Test
    fun submitGeodeticPositionFix_forwardsItsValues() {
        val estimator = creating()
        val results = collect(estimator)
        feed(estimator, 0, 10)

        assertTrue(
            estimator.submitGeodeticPositionFix(
                timestamp(5), LATITUDE, LONGITUDE, COVARIANCE, HEIGHT, 3
            )
        )
        feed(estimator, 10, 11)

        assertEquals(1, results.size)
        assertEquals(MeasurementStatus.ACCEPTED, results[0].status)
        assertEquals(3, results[0].sourceId)
        assertOrigin(estimator, HEIGHT)
    }

    @Test
    fun submitGeodeticPositionFix_withoutHeight_isHorizontalOnly() {
        val estimator = creating()
        feed(estimator, 0, 10)

        assertTrue(
            estimator.submitGeodeticPositionFix(timestamp(5), LATITUDE, LONGITUDE, HORIZONTAL)
        )
        feed(estimator, 10, 11)

        assertOrigin(estimator, 0.0)
    }

    @Test
    fun submitGeodeticPositionFix_forwardsTheCovarianceAxes() {
        val estimator = creating()
        feed(estimator, 0, 10)

        // a zero covariance is only accepted along ECEF axes
        assertFalse(
            estimator.submitGeodeticPositionFix(
                timestamp(5), LATITUDE, LONGITUDE, Matrix(3, 3), HEIGHT
            )
        )
        assertTrue(
            estimator.submitGeodeticPositionFix(
                timestamp(5), LATITUDE, LONGITUDE, Matrix(3, 3), HEIGHT, 0,
                GlobalCovarianceAxes.ECEF
            )
        )
        assertThrows(IllegalArgumentException::class.java) {
            estimator.submitGeodeticPositionFix(
                timestamp(5), LATITUDE, LONGITUDE, HORIZONTAL, HEIGHT
            )
        }
    }

    @Test
    fun submitEcefPositionFix_forwardsItsValues() {
        val ecef = ecef()
        for (horizontalOnly in listOf(false, true)) {
            val estimator = creating()
            val results = collect(estimator)
            feed(estimator, 0, 10)

            assertTrue(
                estimator.submitEcefPositionFix(
                    timestamp(5), ecef.x, ecef.y, ecef.z, COVARIANCE, 4, horizontalOnly
                )
            )
            feed(estimator, 10, 11)

            assertEquals(MeasurementStatus.ACCEPTED, results.single().status)
            assertEquals(4, results.single().sourceId)
            assertOrigin(estimator, if (horizontalOnly) 0.0 else HEIGHT)
        }
    }

    @Test
    fun submitEcefPositionFix_forwardsTheCovarianceAxes() {
        val ecef = ecef()
        val estimator = creating()
        feed(estimator, 0, 10)

        assertTrue(
            estimator.submitEcefPositionFix(timestamp(5), ecef.x, ecef.y, ecef.z, Matrix(3, 3))
        )
        assertFalse(
            estimator.submitEcefPositionFix(
                timestamp(5), ecef.x, ecef.y, ecef.z, Matrix(3, 3), 0, false,
                GlobalCovarianceAxes.NED
            )
        )
    }

    @Test
    fun submitPositionFix_withAGlobalObject_isForwarded() {
        val estimator = creating()
        val results = collect(estimator)
        feed(estimator, 0, 10)

        assertTrue(estimator.submitPositionFix(geodeticFix(timestamp(5))))
        feed(estimator, 10, 11)

        assertEquals(MeasurementStatus.ACCEPTED, results.single().status)
        assertOrigin(estimator, HEIGHT)
    }

    @Test
    fun submitGlobalPositionFixes_forwardTheirProfile() {
        val estimator = creating()
        val results = collect(estimator)
        feed(estimator, 0, 10)
        val ecef = ecef()

        assertTrue(
            estimator.submitGeodeticPositionFix(
                timestamp(5), LATITUDE, LONGITUDE, COVARIANCE, HEIGHT, 0,
                GlobalCovarianceAxes.NED, 2
            )
        )
        assertTrue(
            estimator.submitEcefPositionFix(
                timestamp(6), ecef.x, ecef.y, ecef.z, COVARIANCE, 0, false,
                GlobalCovarianceAxes.ECEF, 3
            )
        )
        val fix = geodeticFix(timestamp(7))
        fix.setProfile(4)
        assertTrue(estimator.submitPositionFix(fix))
        assertTrue(
            estimator.submitGeodeticPositionFix(timestamp(8), LATITUDE, LONGITUDE, HORIZONTAL)
        )
        feed(estimator, 10, 11)

        assertEquals(listOf(2, 3, 4, 0), results.map { it.profile })
    }

    @Test
    fun submitGlobalPositionFixes_withANegativeProfile_throw() {
        val estimator = creating()
        feed(estimator, 0, 10)
        val ecef = ecef()

        assertThrows(IllegalArgumentException::class.java) {
            estimator.submitGeodeticPositionFix(
                timestamp(5), LATITUDE, LONGITUDE, COVARIANCE, profile = -1
            )
        }
        assertThrows(IllegalArgumentException::class.java) {
            estimator.submitEcefPositionFix(
                timestamp(5), ecef.x, ecef.y, ecef.z, COVARIANCE, profile = -1
            )
        }
    }

    @Test
    fun submitLocationFix_isQueuedAndProcessedWithItsSourceAndProfile() {
        val estimator = creating()
        val results = collect(estimator)
        feed(estimator, 0, 10)

        assertEquals(LocationFixStatus.USABLE, estimator.submitLocationFix(location(5), 3, 2))
        feed(estimator, 10, 11)
        assertEquals(LocationFixStatus.USABLE, estimator.submitLocationFix(location(11)))
        feed(estimator, 11, 12)

        assertEquals(MeasurementStatus.ACCEPTED, results[0].status)
        assertEquals(listOf(3, 0), results.map { it.sourceId })
        assertEquals(listOf(2, 0), results.map { it.profile })
        assertOrigin(estimator, HEIGHT)
    }

    @Test
    fun submitLocationFix_withoutVerticalAccuracy_isHorizontalOnly() {
        val estimator = creating()
        val results = collect(estimator)
        feed(estimator, 0, 10)
        val location = location(5)
        location.removeVerticalAccuracy()

        assertEquals(LocationFixStatus.USABLE, estimator.submitLocationFix(location))
        feed(estimator, 10, 11)

        assertEquals(MeasurementStatus.ACCEPTED, results.single().status)
        assertOrigin(estimator, 0.0)
    }

    @Test
    fun submitLocationFix_notUsable_queuesNothing() {
        val estimator = creating()
        val results = collect(estimator)
        feed(estimator, 0, 10)
        val location = location(5)
        location.removeAccuracy()

        assertEquals(
            LocationFixStatus.NO_HORIZONTAL_ACCURACY,
            estimator.submitLocationFix(location)
        )
        feed(estimator, 10, 11)

        assertTrue(results.isEmpty())
        assertNull(estimator.mapFrame.geoReference)
    }

    @Test
    fun submitLocationFix_withoutExternalSettings_reportsWhyItIsNotUsed() {
        val estimator = LocalPoseEstimator(context)
        feed(estimator, 0, 10)
        val unusable = location(5)
        unusable.removeAccuracy()

        assertEquals(LocationFixStatus.NOT_QUEUED, estimator.submitLocationFix(location(5)))
        assertEquals(
            LocationFixStatus.NO_HORIZONTAL_ACCURACY,
            estimator.submitLocationFix(unusable)
        )
    }

    @Test
    fun submitLocationFix_notAcceptedByTheQueue_returnsNotQueued() {
        val estimator = creating()
        val results = collect(estimator)

        // no sample has been processed yet
        assertEquals(LocationFixStatus.NOT_QUEUED, estimator.submitLocationFix(location(0)))
        feed(estimator, 0, 10)
        // too far in the future
        assertEquals(
            LocationFixStatus.NOT_QUEUED,
            estimator.submitLocationFix(location(1_000_000))
        )
        feed(estimator, 10, 11)

        assertTrue(results.isEmpty())
    }

    @Test
    fun submitLocationFix_withANegativeProfile_throws() {
        val estimator = creating()
        feed(estimator, 0, 10)

        assertThrows(IllegalArgumentException::class.java) {
            estimator.submitLocationFix(location(5), profile = -1)
        }
    }

    @Test
    fun submitLocationFix_fromAnotherThread_isProcessed() {
        val estimator = creating()
        val results = collect(estimator)
        feed(estimator, 0, 10)
        val status = AtomicReference<LocationFixStatus>()

        val submitter = Thread {
            status.set(estimator.submitLocationFix(location(5), 4))
        }
        submitter.start()
        submitter.join(5000)
        feed(estimator, 10, 11)

        assertEquals(LocationFixStatus.USABLE, status.get())
        assertEquals(4, results.single().sourceId)
        assertOrigin(estimator, HEIGHT)
    }

    @Test
    fun submit_fromAnotherThreadWhileTheLockIsHeld_doesNotBlock() {
        val ecef = ecef()
        val estimator = creating()
        feed(estimator, 0, 10)
        val lock: Any = requireNotNull(estimator.getPrivateProperty("lock"))
        val held = CountDownLatch(1)
        val release = CountDownLatch(1)
        val holder = Thread {
            synchronized(lock) {
                held.countDown()
                release.await(10, TimeUnit.SECONDS)
            }
        }
        holder.start()
        assertTrue(held.await(5, TimeUnit.SECONDS))

        val accepted = AtomicBoolean(false)
        val submitter = Thread {
            accepted.set(
                estimator.submitGeodeticPositionFix(
                    timestamp(5), LATITUDE, LONGITUDE, COVARIANCE
                ) &&
                        estimator.submitEcefPositionFix(
                            timestamp(5), ecef.x, ecef.y, ecef.z, COVARIANCE
                        ) &&
                        estimator.submitPositionFix(geodeticFix(timestamp(5))) &&
                        estimator.submitLocationFix(location(5)) == LocationFixStatus.USABLE
            )
        }
        submitter.start()
        submitter.join(5000)
        val finished = !submitter.isAlive
        release.countDown()
        holder.join(5000)

        assertTrue(finished)
        assertTrue(accepted.get())
    }

    @Test
    fun getGlobalPosition_followsTheStateOfTheProcessor() {
        val estimator = creating()
        val result = GlobalPosition()
        assertEquals(GlobalPositionStatus.NOT_AVAILABLE, estimator.getGlobalPosition(result))
        assertEquals(
            GlobalPositionStatus.NOT_AVAILABLE,
            estimator.getGlobalPositionAt(timestamp(0), result)
        )
        feed(estimator, 0, 10)
        assertEquals(GlobalPositionStatus.NO_GEO_REFERENCE, estimator.getGlobalPosition(result))

        assertTrue(estimator.submitPositionFix(geodeticFix(timestamp(5))))
        feed(estimator, 10, 20)

        assertEquals(GlobalPositionStatus.AVAILABLE, estimator.getGlobalPosition(result))
        assertEquals(timestamp(19), result.timestampNs)
        assertTrue(result.hasCovariance)
        val expected = DoubleArray(3)
        estimator.getMapPosition(expected)
        val actual = DoubleArray(3)
        GeodeticMapConverter(estimator.mapFrame).ecefToMap(result.x, result.y, result.z, actual)
        assertArrayEquals(expected, actual, TOLERANCE)

        assertEquals(
            GlobalPositionStatus.AVAILABLE,
            estimator.getGlobalPositionAt(timestamp(15), result)
        )
        assertEquals(timestamp(15), result.timestampNs)
        assertEquals(
            GlobalPositionStatus.IN_FUTURE,
            estimator.getGlobalPositionAt(timestamp(100), result)
        )
    }

    @Test
    fun mapFrame_createdFromTheFirstFix_isReadBackAndKept() {
        val estimator = creating()
        val initial = estimator.mapFrame
        val framesInListener = ArrayList<MapFrame>()
        estimator.externalMeasurementListener = OnExternalMeasurementProcessedListener {
            framesInListener.add(estimator.mapFrame)
        }
        feed(estimator, 0, 10)
        assertSame(initial, estimator.mapFrame)

        assertTrue(estimator.submitPositionFix(geodeticFix(timestamp(5))))
        feed(estimator, 10, 11)

        val created = estimator.mapFrame
        assertNotNull(created.geoReference)
        assertSame(created, framesInListener.single())
        assertSame(created, processor(estimator).mapFrame)

        val before = processor(estimator)
        val method = LocalPoseEstimator::class.java.getDeclaredMethod(
            "applyCalibration",
            CalibrationResult::class.java
        )
        method.isAccessible = true
        method.invoke(estimator, null)

        assertFalse(before === processor(estimator))
        assertSame(created, estimator.mapFrame)
        assertSame(created, processor(estimator).mapFrame)

        val reset = LocalPoseEstimator::class.java.getDeclaredMethod("reset")
        reset.isAccessible = true
        reset.invoke(estimator)

        assertSame(created, estimator.mapFrame)
        assertSame(created, processor(estimator).mapFrame)
    }

    @Test
    fun mapFrame_setAgainWithoutGeoReference_isCreatedAgainOnceUnaligned() {
        val estimator = creating()
        val results = collect(estimator)
        feed(estimator, 0, 10)
        assertTrue(estimator.submitPositionFix(geodeticFix(timestamp(5))))
        feed(estimator, 10, 11)
        val frame = MapFrame()

        estimator.mapFrame = frame

        // still aligned with the replaced map: the fix must not create another one
        assertEquals(HeadingAidingState.ALIGNED, estimator.headingAidingState)
        assertTrue(estimator.submitPositionFix(geodeticFix(timestamp(11))))
        feed(estimator, 11, 12)
        assertSame(frame, estimator.mapFrame)
        assertNull(estimator.mapFrame.geoReference)
        assertEquals(MeasurementStatus.REJECTED_NO_GEO_REFERENCE, results.last().status)

        val reset = LocalPoseEstimator::class.java.getDeclaredMethod("reset")
        reset.isAccessible = true
        reset.invoke(estimator)

        assertEquals(HeadingAidingState.UNALIGNED, estimator.headingAidingState)
        feed(estimator, 12, 22)
        assertTrue(estimator.submitPositionFix(geodeticFix(timestamp(17))))
        feed(estimator, 22, 23)
        assertOrigin(estimator, HEIGHT)
    }

    private fun creating() = LocalPoseEstimator(
        context,
        externalSettings = ExternalMeasurementSettings(createGeoReferenceFromFirstFix = true),
        headingAidingSettings = HeadingAidingSettings(useMagneticHeading = true)
    )

    private fun processor(estimator: LocalPoseEstimator): LocalPoseProcessor =
        requireNotNull(estimator.getPrivateProperty("poseProcessor"))

    private fun collect(estimator: LocalPoseEstimator): ArrayList<ExternalMeasurementResult> {
        val results = ArrayList<ExternalMeasurementResult>()
        estimator.externalMeasurementListener = OnExternalMeasurementProcessedListener {
            val copy = ExternalMeasurementResult()
            copy.copyFrom(it)
            results.add(copy)
        }
        return results
    }

    private fun assertOrigin(estimator: LocalPoseEstimator, height: Double) {
        val geoReference = checkNotNull(estimator.mapFrame.geoReference)
        assertEquals(LATITUDE, geoReference.latitudeRadians, 1e-9)
        assertEquals(LONGITUDE, geoReference.longitudeRadians, 1e-9)
        assertEquals(height, geoReference.heightMeters, TOLERANCE)
    }

    private fun geodeticFix(timestampNs: Long): GlobalPositionFixMeasurement {
        val fix = GlobalPositionFixMeasurement()
        fix.setGeodetic(timestampNs, 1, LATITUDE, LONGITUDE, COVARIANCE, HEIGHT)
        return fix
    }

    private fun location(index: Int): Location {
        val location = Location("test")
        location.latitude = Math.toDegrees(LATITUDE)
        location.longitude = Math.toDegrees(LONGITUDE)
        location.altitude = HEIGHT
        location.accuracy = 3.0f
        location.verticalAccuracyMeters = 2.0f
        location.elapsedRealtimeNanos = timestamp(index)
        return location
    }

    private fun ecef(): ECEFPosition {
        val result = ECEFPosition()
        NEDtoECEFPositionConverter.convertNEDtoECEF(
            NEDPosition(LATITUDE, LONGITUDE, HEIGHT), result
        )
        return result
    }

    private fun feed(estimator: LocalPoseEstimator, from: Int, to: Int) {
        val collector: AttitudeAccelerometerAndGyroscopeSyncedSensorCollector =
            requireNotNull(estimator.getPrivateProperty("rotationVectorCollector"))
        val listener = requireNotNull(collector.measurementListener)
        for (i in from until to) {
            listener.onMeasurement(collector, measurement(timestamp(i)))
        }
    }

    private fun measurement(timestamp: Long) =
        AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement(
            AttitudeSensorMeasurement(
                Quaternion(1.0, 0.0, 0.0, 0.0),
                null,
                timestamp,
                SensorAccuracy.HIGH
            ),
            AccelerometerSensorMeasurement(
                0.0f, 0.0f, G,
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

    private fun timestamp(index: Int) = START_TIMESTAMP + index * INTERVAL_NANOS

    private companion object {
        const val G = 9.80665f

        const val START_TIMESTAMP = 1_000_000_000L

        const val INTERVAL_NANOS = 20_000_000L

        val LATITUDE = Math.toRadians(45.0)

        val LONGITUDE = Math.toRadians(2.0)

        const val HEIGHT = 500.0

        const val TOLERANCE = 1e-3

        val COVARIANCE: Matrix = Matrix.identity(3, 3).apply { multiplyByScalar(4.0) }

        val HORIZONTAL: Matrix = Matrix.identity(2, 2).apply { multiplyByScalar(4.0) }

        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
