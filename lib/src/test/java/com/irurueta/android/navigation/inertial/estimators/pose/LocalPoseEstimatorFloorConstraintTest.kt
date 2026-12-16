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
import com.irurueta.android.navigation.inertial.processors.pose.FloorConstraintState
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.releaseMocks
import com.irurueta.android.testutils.getPrivateProperty
import com.irurueta.geometry.Quaternion
import io.mockk.impl.annotations.MockK
import io.mockk.junit4.MockKRule
import org.junit.AfterClass
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner

/**
 * Forwarding of the floor (constant height) constraint of [LocalPoseEstimator] to its pose
 * processor, with a device at rest (the gyroscope reads zero).
 */
@RunWith(RobolectricTestRunner::class)
class LocalPoseEstimatorFloorConstraintTest {

    @get:Rule
    val mockkRule = MockKRule(this)

    @MockK
    private lateinit var context: Context

    @Test
    fun floorConstraint_byDefault_isInactive() {
        val estimator = LocalPoseEstimator(context)
        feed(estimator, 0, 20)

        assertEquals(FloorConstraintState.INACTIVE, estimator.floorConstraintState)
        assertEquals(0, estimator.floorUpdateCount)
        assertEquals(0, estimator.rejectedFloorUpdateCount)
        assertEquals(0.0, estimator.suspendedSeconds, 0.0)
        assertTrue(estimator.getFloorReferenceHeight().isNaN())
    }

    @Test
    fun floorConstraint_whenEnabled_exposesStateReferenceAndNotifiesChange() {
        val estimator = LocalPoseEstimator(
            context,
            poseFilterSettings = PoseFilterSettings(floorConstraintEnabled = true)
        )
        assertTrue(estimator.setFloorReferenceHeight(0.0))
        feed(estimator, 0, 20)

        assertEquals(FloorConstraintState.ACTIVE, estimator.floorConstraintState)
        assertEquals(0.0, estimator.getFloorReferenceHeight(), 1e-12)

        assertTrue(estimator.notifyFloorChange(2.0))
        feed(estimator, 20, 25)

        assertEquals(FloorConstraintState.SUSPENDED, estimator.floorConstraintState)
        assertEquals(2.0, estimator.getFloorReferenceHeight(), 1e-12)
        assertTrue(estimator.suspendedSeconds >= 0.0)
        assertEquals(0, estimator.rejectedFloorUpdateCount)
        assertTrue(estimator.floorUpdateCount >= 0)
    }

    @Test
    fun nonFiniteValues_areRejected() {
        val estimator = LocalPoseEstimator(context)

        assertFalse(estimator.setFloorReferenceHeight(Double.NaN))
        assertFalse(estimator.notifyFloorChange(Double.NaN))
        assertTrue(estimator.notifyFloorChange())
    }

    @Test
    fun explicitReference_isKeptWhenTheProcessorIsRebuiltByACalibration() {
        val estimator = LocalPoseEstimator(
            context,
            poseFilterSettings = PoseFilterSettings(floorConstraintEnabled = true)
        )
        assertTrue(estimator.setFloorReferenceHeight(0.7))
        val before: Any = requireNotNull(estimator.getPrivateProperty("poseProcessor"))

        estimator.calibration = CalibrationResult()
        feed(estimator, 0, 5)

        val after: Any = requireNotNull(estimator.getPrivateProperty("poseProcessor"))
        assertFalse(before === after)
        assertEquals(0.7, estimator.getFloorReferenceHeight(), 1e-12)
    }

    @Test
    fun reportedFloorChange_isKeptWhenTheProcessorIsRebuiltByACalibration() {
        val estimator = LocalPoseEstimator(
            context,
            poseFilterSettings = PoseFilterSettings(floorConstraintEnabled = true)
        )
        assertTrue(estimator.setFloorReferenceHeight(0.7))
        feed(estimator, 0, 5)
        assertTrue(estimator.notifyFloorChange(3.7))

        estimator.calibration = CalibrationResult()
        feed(estimator, 5, 10)

        assertEquals(3.7, estimator.getFloorReferenceHeight(), 1e-12)
    }

    @Test
    fun reset_clearsTheConstraintState() {
        val estimator = LocalPoseEstimator(
            context,
            poseFilterSettings = PoseFilterSettings(floorConstraintEnabled = true)
        )
        feed(estimator, 0, 20)
        assertEquals(FloorConstraintState.ACTIVE, estimator.floorConstraintState)

        val reset = LocalPoseEstimator::class.java.getDeclaredMethod("reset")
        reset.isAccessible = true
        reset.invoke(estimator)

        assertEquals(FloorConstraintState.INACTIVE, estimator.floorConstraintState)
        assertTrue(estimator.getFloorReferenceHeight().isNaN())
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
