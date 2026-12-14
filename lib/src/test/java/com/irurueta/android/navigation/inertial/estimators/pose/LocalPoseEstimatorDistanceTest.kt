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
import com.irurueta.android.navigation.inertial.collectors.AttitudeAccelerometerAndGyroscopeSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.processors.distance.DistanceEstimate
import com.irurueta.android.navigation.inertial.processors.distance.DistanceSettings
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.releaseMocks
import com.irurueta.android.testutils.getPrivateProperty
import com.irurueta.geometry.Quaternion
import io.mockk.impl.annotations.MockK
import io.mockk.junit4.MockKRule
import org.junit.AfterClass
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import java.util.concurrent.CountDownLatch
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicInteger

@RunWith(RobolectricTestRunner::class)
class LocalPoseEstimatorDistanceTest {

    @get:Rule
    val mockkRule = MockKRule(this)

    @MockK
    private lateinit var context: Context

    @Test
    fun distance_byDefault_isOff() {
        val estimator = LocalPoseEstimator(context)
        var notifications = 0
        estimator.distanceListener = LocalPoseEstimator.OnDistanceAvailableListener { _, _, _ ->
            notifications++
        }
        feed(estimator, 0, 20)

        assertNull(estimator.distanceSettings)
        assertFalse(estimator.markDistanceStart())
        assertFalse(estimator.markDistanceEnd())
        val result = DistanceEstimate()
        assertFalse(estimator.getDistance(result))
        estimator.clearDistance()
        assertEquals(0, notifications)
    }

    @Test
    fun distanceSettings_whenProvided_isExposedAndGivenToProcessor() {
        val settings = DistanceSettings()
        val estimator = LocalPoseEstimator(context, distanceSettings = settings)

        assertSame(settings, estimator.distanceSettings)
        val processor: LocalPoseProcessor = requireNotNull(estimator.getPrivateProperty("poseProcessor"))
        assertSame(settings, processor.distanceSettings)
        assertNull(estimator.distanceListener)
    }

    @Test
    fun marks_whenBeforeFirstSample_returnFalse() {
        val estimator = LocalPoseEstimator(context, distanceSettings = DistanceSettings())

        assertFalse(estimator.markDistanceStart())
        assertFalse(estimator.markDistanceEnd())
        assertFalse(estimator.getDistance(DistanceEstimate()))
    }

    @Test
    fun marksAndGetter_whenSegmentAtRest_reportSegmentAndClear() {
        val estimator = LocalPoseEstimator(context, distanceSettings = DistanceSettings())
        feed(estimator, 0, 10)

        assertTrue(estimator.markDistanceStart())
        // the end cannot be marked twice and the start can be restarted
        assertTrue(estimator.markDistanceEnd())
        assertFalse(estimator.markDistanceEnd())
        val result = DistanceEstimate()
        assertTrue(estimator.getDistance(result))
        assertTrue(result.isEndMarked)
        assertEquals(0.0, result.distance3d, 1e-6)

        estimator.clearDistance()
        assertFalse(estimator.getDistance(DistanceEstimate()))
        assertFalse(estimator.markDistanceEnd())
    }

    @Test
    fun getDistance_whenEndNotMarked_followsCurrentSample() {
        val estimator = LocalPoseEstimator(context, distanceSettings = DistanceSettings())
        feed(estimator, 0, 10)
        assertTrue(estimator.markDistanceStart())
        feed(estimator, 10, 20)

        val result = DistanceEstimate()
        assertTrue(estimator.getDistance(result))
        assertFalse(result.isEndMarked)
        assertEquals(timestamp(9), result.startTimestamp)
        assertEquals(timestamp(19), result.endTimestamp)
    }

    @Test
    fun distanceListener_whenSegmentStarted_isNotifiedAtMostEveryUpdateInterval() {
        // samples every 20 ms, update interval 100 ms: every fifth sample
        val settings = DistanceSettings(updateInterval = 0.1)
        val estimator = LocalPoseEstimator(context, distanceSettings = settings)
        val timestamps = ArrayList<Long>()
        val instances = ArrayList<DistanceEstimate>()
        estimator.distanceListener = LocalPoseEstimator.OnDistanceAvailableListener { e, t, d ->
            assertSame(estimator, e)
            timestamps.add(t)
            instances.add(d)
        }
        feed(estimator, 0, 5)
        // no segment: no notification
        assertTrue(timestamps.isEmpty())

        assertTrue(estimator.markDistanceStart())
        feed(estimator, 5, 55)

        assertEquals(10, timestamps.size)
        for (i in 1 until timestamps.size) {
            assertEquals(100_000_000L, timestamps[i] - timestamps[i - 1])
        }
        assertTrue(instances.all { it === instances[0] })

        // after clearing nothing more is notified
        estimator.clearDistance()
        val count = timestamps.size
        feed(estimator, 55, 80)
        assertEquals(count, timestamps.size)
    }

    @Test
    fun distanceListener_isNotifiedAfterPoseAndUncertaintyListeners() {
        val order = ArrayList<String>()
        val estimator = LocalPoseEstimator(
            context,
            distanceSettings = DistanceSettings(updateInterval = 0.0),
            poseAvailableListener = { _, _, _ -> order.add("pose") }
        )
        estimator.uncertaintyListener =
            LocalPoseEstimator.OnUncertaintyAvailableListener { _, _, _, _ -> order.add("unc") }
        estimator.distanceListener =
            LocalPoseEstimator.OnDistanceAvailableListener { _, _, _ -> order.add("dist") }
        feed(estimator, 0, 3)
        assertTrue(estimator.markDistanceStart())
        order.clear()

        feed(estimator, 3, 4)

        assertEquals(listOf("pose", "unc", "dist"), order)
    }

    @Test
    fun restart_clearsSegment() {
        val estimator = LocalPoseEstimator(context, distanceSettings = DistanceSettings())
        feed(estimator, 0, 10)
        assertTrue(estimator.markDistanceStart())
        assertTrue(estimator.getDistance(DistanceEstimate()))

        estimator.getPrivateMethodReset()

        assertFalse(estimator.getDistance(DistanceEstimate()))
        assertFalse(estimator.markDistanceStart())
    }

    @Test
    fun getters_whenCalledFromAnotherThread_neverSeeIncompleteSample() {
        val estimator = LocalPoseEstimator(
            context,
            distanceSettings = DistanceSettings(updateInterval = 0.0)
        )
        feed(estimator, 0, 5)
        assertTrue(estimator.markDistanceStart())
        val failed = AtomicBoolean(false)
        val reads = AtomicInteger()
        val done = AtomicBoolean(false)
        val started = CountDownLatch(1)
        val reader = Thread {
            val result = DistanceEstimate()
            started.countDown()
            while (!done.get()) {
                if (!estimator.getDistance(result) ||
                    result.startTimestamp > result.endTimestamp ||
                    result.distance3d.isNaN()
                ) {
                    failed.set(true)
                }
                reads.incrementAndGet()
            }
        }
        reader.start()
        assertTrue(started.await(5, TimeUnit.SECONDS))

        feed(estimator, 5, 2000)
        done.set(true)
        reader.join(5000)

        assertFalse(failed.get())
        assertTrue(reads.get() > 0)
        assertFalse(reader.isAlive)
    }

    private fun LocalPoseEstimator.getPrivateMethodReset() {
        val method = LocalPoseEstimator::class.java.getDeclaredMethod("reset")
        method.isAccessible = true
        method.invoke(this)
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

        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
