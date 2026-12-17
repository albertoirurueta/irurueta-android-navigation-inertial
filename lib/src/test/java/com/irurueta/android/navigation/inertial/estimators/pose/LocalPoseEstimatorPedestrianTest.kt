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
import com.irurueta.android.navigation.inertial.calibration.CalibrationResult
import com.irurueta.android.navigation.inertial.collectors.AttitudeAccelerometerAndGyroscopeSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.processors.pose.pdr.ActivityState
import com.irurueta.android.navigation.inertial.processors.pose.pdr.BoresightSettings
import com.irurueta.android.navigation.inertial.processors.pose.pdr.PedestrianSettings
import com.irurueta.android.navigation.inertial.processors.pose.pdr.StepLengthSettings
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.releaseMocks
import com.irurueta.android.testutils.getPrivateProperty
import com.irurueta.geometry.Quaternion
import io.mockk.impl.annotations.MockK
import io.mockk.junit4.MockKRule
import org.junit.AfterClass
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicReference
import kotlin.concurrent.thread
import kotlin.math.PI
import kotlin.math.sin

/**
 * Forwarding of the pedestrian dead reckoning of [LocalPoseEstimator] to its pose processor, with
 * the specific force of a gait (the gyroscope reads zero and the attitude is the identity).
 */
@RunWith(RobolectricTestRunner::class)
class LocalPoseEstimatorPedestrianTest {

    @get:Rule
    val mockkRule = MockKRule(this)

    @MockK
    private lateinit var context: Context

    @Test
    fun pedestrian_byDefault_isOff() {
        val estimator = LocalPoseEstimator(context)
        assertNull(estimator.pedestrianSettings)

        feed(estimator, 0, GAIT_SAMPLES)

        assertEquals(0, estimator.stepCount)
        assertEquals(ActivityState.UNKNOWN, estimator.activityState)
        assertEquals(0, estimator.pedestrianUpdateCount)
        assertEquals(0, estimator.rejectedPedestrianUpdateCount)
        assertTrue(estimator.stepLengthOffset.isNaN())
        assertTrue(estimator.stepLengthOffsetVariance.isNaN())
        assertTrue(estimator.boresightAngle.isNaN())
        assertTrue(estimator.boresightStandardDeviation.isNaN())
    }

    @Test
    fun pedestrian_storedCalibration_isReadBack() {
        val settings = PedestrianSettings(
            stepLength = StepLengthSettings(c0 = 0.66, c0Variance = 0.002),
            boresight = BoresightSettings(initialAngle = 0.3, initialStandardDeviation = 0.1)
        )
        val estimator = LocalPoseEstimator(context, pedestrianSettings = settings)

        assertEquals(0.66, estimator.stepLengthOffset, 0.0)
        assertEquals(0.002, estimator.stepLengthOffsetVariance, 0.0)
        assertEquals(0.3, estimator.boresightAngle, 1e-15)
        assertEquals(0.1, estimator.boresightStandardDeviation, 1e-15)
    }

    @Test
    fun pedestrian_withSettings_countsStepsOfAGait() {
        val settings = PedestrianSettings()
        val estimator = LocalPoseEstimator(context, pedestrianSettings = settings)
        assertEquals(settings, estimator.pedestrianSettings)

        feed(estimator, 0, GAIT_SAMPLES)

        assertTrue("steps ${estimator.stepCount}", estimator.stepCount > 0)
        assertEquals(ActivityState.WALKING, estimator.activityState)
        assertTrue(estimator.pedestrianUpdateCount + estimator.rejectedPedestrianUpdateCount > 0)
    }

    @Test
    fun pedestrian_atRest_countsNoSteps() {
        val estimator = LocalPoseEstimator(context, pedestrianSettings = PedestrianSettings())

        feed(estimator, 0, GAIT_SAMPLES, amplitude = 0.0f)

        assertEquals(0, estimator.stepCount)
        assertEquals(0, estimator.pedestrianUpdateCount)
        assertNotEquals(ActivityState.WALKING, estimator.activityState)
    }

    @Test(expected = IllegalArgumentException::class)
    fun pedestrian_withoutFilterSettings_throws() {
        LocalPoseEstimator(
            context,
            poseFilterSettings = null,
            pedestrianSettings = PedestrianSettings()
        )
    }

    @Test
    fun pedestrian_isKeptWhenTheProcessorIsRebuiltByACalibration() {
        val estimator = LocalPoseEstimator(context, pedestrianSettings = PedestrianSettings())
        feed(estimator, 0, GAIT_SAMPLES)
        assertTrue(estimator.stepCount > 0)

        estimator.calibration = CalibrationResult()
        feed(estimator, GAIT_SAMPLES, 2 * GAIT_SAMPLES)

        assertTrue(estimator.stepCount > 0)
    }

    @Test
    fun counters_canBeReadFromAnotherThreadWhileSamplesAreProcessed() {
        val estimator = LocalPoseEstimator(context, pedestrianSettings = PedestrianSettings())
        val failure = AtomicReference<Throwable?>()
        val running = AtomicBoolean(true)
        val reader = thread {
            try {
                var last = 0
                while (running.get()) {
                    val steps = estimator.stepCount
                    // consistent, monotonic values: the reader never sees a half processed sample
                    check(steps >= last)
                    last = steps
                    check(estimator.pedestrianUpdateCount >= 0)
                    check(estimator.rejectedPedestrianUpdateCount >= 0)
                    check(estimator.activityState != null)
                }
            } catch (t: Throwable) {
                failure.set(t)
            }
        }

        feed(estimator, 0, GAIT_SAMPLES)
        running.set(false)
        reader.join(5000)

        assertNull(failure.get())
        assertTrue(estimator.stepCount > 0)
    }

    private fun feed(
        estimator: LocalPoseEstimator,
        from: Int,
        to: Int,
        amplitude: Float = GAIT_AMPLITUDE
    ) {
        val collector: AttitudeAccelerometerAndGyroscopeSyncedSensorCollector =
            requireNotNull(estimator.getPrivateProperty("rotationVectorCollector"))
        val listener = requireNotNull(collector.measurementListener)
        for (i in from until to) {
            listener.onMeasurement(collector, measurement(timestamp(i), amplitude))
        }
    }

    private fun measurement(timestamp: Long, amplitude: Float): AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement {
        val t = (timestamp - START_TIMESTAMP) * 1e-9
        val force = G + amplitude * sin(2.0 * PI * STEP_FREQUENCY * t).toFloat()
        return AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement(
            AttitudeSensorMeasurement(
                Quaternion(1.0, 0.0, 0.0, 0.0),
                null,
                timestamp,
                SensorAccuracy.HIGH
            ),
            AccelerometerSensorMeasurement(
                0.0f, 0.0f, force,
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
    }

    private fun timestamp(index: Int) = START_TIMESTAMP + index * INTERVAL_NANOS

    private companion object {
        const val G = 9.80665f

        const val GAIT_AMPLITUDE = 3.0f

        const val STEP_FREQUENCY = 1.9

        const val GAIT_SAMPLES = 750

        const val START_TIMESTAMP = 1_000_000_000L

        const val INTERVAL_NANOS = 20_000_000L

        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
