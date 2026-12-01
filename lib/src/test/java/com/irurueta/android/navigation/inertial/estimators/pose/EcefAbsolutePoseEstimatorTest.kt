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
import android.hardware.Sensor
import android.hardware.SensorManager
import android.location.Location
import android.os.SystemClock
import com.irurueta.android.navigation.inertial.collectors.AccelerometerGravityGyroscopeAndMagnetometerSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.AttitudeAccelerometerAndGyroscopeSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.SensorDelay
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerGravityGyroscopeAndMagnetometerSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerGyroscopeAndMagnetometerSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorType
import com.irurueta.android.navigation.inertial.processors.filters.LowPassAveragingFilter
import com.irurueta.android.navigation.inertial.processors.filters.MedianAveragingFilter
import com.irurueta.android.navigation.inertial.processors.attitude.ComplementaryAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.pose.AttitudeECEFAbsolutePoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.FusedECEFAbsolutePoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.zupt.ZuptSettings
import com.irurueta.android.testutils.getPrivateProperty
import com.irurueta.android.testutils.setPrivateProperty
import com.irurueta.geometry.EuclideanTransformation3D
import com.irurueta.navigation.frames.ECEFFrame
import com.irurueta.navigation.frames.NEDVelocity
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import com.irurueta.navigation.inertial.wmm.WorldMagneticModel
import com.irurueta.statistics.UniformRandomizer
import com.irurueta.units.Acceleration
import com.irurueta.units.AccelerationUnit
import io.mockk.Called
import io.mockk.every
import io.mockk.impl.annotations.MockK
import io.mockk.junit4.MockKRule
import io.mockk.justRun
import io.mockk.mockkStatic
import io.mockk.spyk
import io.mockk.verify
import org.junit.Assert.*
import org.junit.Rule
import org.junit.Test
import java.util.Date

class EcefAbsolutePoseEstimatorTest {

    @get:Rule
    val mockkRule = MockKRule(this)

    @MockK(relaxUnitFun = true)
    private lateinit var poseAvailableListener: EcefAbsolutePoseEstimator.OnPoseAvailableListener

    @MockK(relaxUnitFun = true)
    private lateinit var accuracyChangedListener:
            EcefAbsolutePoseEstimator.OnAccuracyChangedListener

    @MockK
    private lateinit var location: Location

    @MockK
    private lateinit var context: Context

    @MockK
    private lateinit var sensorManager: SensorManager

    @MockK
    private lateinit var accelerometerSensor: Sensor

    @MockK
    private lateinit var gravitySensor: Sensor

    @MockK
    private lateinit var gyroscopeSensor: Sensor

    @MockK
    private lateinit var magnetometerSensor: Sensor

    @MockK
    private lateinit var attitudeSensor: Sensor

    @Test
    fun constructor_whenRequiredProperties_setsDefaultValues() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(context, initialLocation)

        // check
        assertSame(context, estimator.context)
        assertSame(initialLocation, estimator.initialLocation)
        assertEquals(NEDVelocity(), estimator.initialVelocity)
        assertEquals(SensorDelay.FASTEST, estimator.sensorDelay)
        assertTrue(estimator.useAttitudeSensor)
        assertFalse(estimator.useAccelerometerForAttitudeEstimation)
        assertEquals(
            AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED,
            estimator.accelerometerSensorType
        )
        assertEquals(
            MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED,
            estimator.magnetometerSensorType
        )
        assertNotNull(estimator.accelerometerAveragingFilter)
        assertTrue(estimator.accelerometerAveragingFilter is LowPassAveragingFilter)
        assertEquals(GyroscopeSensorType.GYROSCOPE_UNCALIBRATED, estimator.gyroscopeSensorType)
        assertNull(estimator.worldMagneticModel)
        assertNull(estimator.timestamp)
        assertFalse(estimator.useWorldMagneticModel)
        assertFalse(estimator.estimatePoseTransformation)
        assertNull(estimator.poseAvailableListener)
        assertNull(estimator.accuracyChangedListener)
        assertEquals(
            ComplementaryAttitudeProcessor.DEFAULT_TILT_TIME_CONSTANT,
            estimator.tiltTimeConstant,
            0.0
        )
        assertEquals(
            ComplementaryAttitudeProcessor.DEFAULT_HEADING_TIME_CONSTANT,
            estimator.headingTimeConstant,
            0.0
        )
        assertEquals(ComplementaryAttitudeProcessor.StepType.RUNGE_KUTTA, estimator.stepType)
        assertEquals(
            ComplementaryAttitudeProcessor.DEFAULT_ACCELERATION_GATE,
            estimator.accelerationGate,
            0.0
        )
        assertEquals(
            ComplementaryAttitudeProcessor.DEFAULT_MAGNETOMETER_NORM_TOLERANCE,
            estimator.magnetometerNormTolerance,
            0.0
        )
        assertNotNull(estimator.zuptSettings)
    }

    @Test
    fun constructor_whenAllProperties_setsExpectedValues() {
        val initialLocation = getLocation()
        val initialVelocity = NEDVelocity()
        val accelerometerAveragingFilter =
            MedianAveragingFilter<AccelerationUnit, Acceleration, AccelerationTriad>()
        val worldMagneticModel = WorldMagneticModel()
        val timestamp = Date()
        val zuptSettings = ZuptSettings()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            initialVelocity,
            SensorDelay.NORMAL,
            useAttitudeSensor = false,
            useAccelerometerForAttitudeEstimation = true,
            AccelerometerSensorType.ACCELEROMETER,
            MagnetometerSensorType.MAGNETOMETER,
            accelerometerAveragingFilter,
            GyroscopeSensorType.GYROSCOPE,
            worldMagneticModel,
            timestamp,
            useWorldMagneticModel = true,
            tiltTimeConstant = 2.5,
            headingTimeConstant = 6.0,
            stepType = ComplementaryAttitudeProcessor.StepType.EULER,
            accelerationGate = 0.5,
            magnetometerNormTolerance = 0.2,
            estimatePoseTransformation = true,
            poseAvailableListener,
            accuracyChangedListener,
            zuptSettings = zuptSettings
        )

        // check
        assertSame(context, estimator.context)
        assertSame(initialLocation, estimator.initialLocation)
        assertSame(initialVelocity, estimator.initialVelocity)
        assertEquals(SensorDelay.NORMAL, estimator.sensorDelay)
        assertFalse(estimator.useAttitudeSensor)
        assertTrue(estimator.useAccelerometerForAttitudeEstimation)
        assertEquals(
            AccelerometerSensorType.ACCELEROMETER,
            estimator.accelerometerSensorType
        )
        assertEquals(
            MagnetometerSensorType.MAGNETOMETER,
            estimator.magnetometerSensorType
        )
        assertSame(accelerometerAveragingFilter, estimator.accelerometerAveragingFilter)
        assertEquals(GyroscopeSensorType.GYROSCOPE, estimator.gyroscopeSensorType)
        assertSame(worldMagneticModel, estimator.worldMagneticModel)
        assertEquals(timestamp, estimator.timestamp)
        assertTrue(estimator.useWorldMagneticModel)
        assertTrue(estimator.estimatePoseTransformation)
        assertSame(poseAvailableListener, estimator.poseAvailableListener)
        assertSame(accuracyChangedListener, estimator.accuracyChangedListener)
        assertEquals(2.5, estimator.tiltTimeConstant, 0.0)
        assertEquals(6.0, estimator.headingTimeConstant, 0.0)
        assertEquals(ComplementaryAttitudeProcessor.StepType.EULER, estimator.stepType)
        assertEquals(0.5, estimator.accelerationGate, 0.0)
        assertEquals(0.2, estimator.magnetometerNormTolerance, 0.0)
        assertSame(zuptSettings, estimator.zuptSettings)

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        assertSame(zuptSettings, fusedProcessor.zuptSettings)

        assertSame(zuptSettings, fusedProcessor.zuptSettings)

        val attitudeProcessor: AttitudeECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("attitudeProcessor")
        requireNotNull(attitudeProcessor)
        assertSame(zuptSettings, attitudeProcessor.zuptSettings)
    }

    @Test
    fun initialLocation_whenUseAttitudeSensor_returnsExpectedValue() {
        val initialLocation = getLocation()
        val estimator =
            EcefAbsolutePoseEstimator(context, initialLocation, useAttitudeSensor = true)

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        val fusedProcessorSpy = spyk(fusedProcessor)
        estimator.setPrivateProperty("fusedProcessor", fusedProcessorSpy)

        val attitudeProcessor: AttitudeECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("attitudeProcessor")
        requireNotNull(attitudeProcessor)
        val attitudeProcessorSpy = spyk(attitudeProcessor)
        estimator.setPrivateProperty("attitudeProcessor", attitudeProcessorSpy)

        assertSame(initialLocation, estimator.initialLocation)

        verify(exactly = 1) { attitudeProcessorSpy.initialLocation }
        verify { fusedProcessorSpy wasNot Called }
        verify { fusedProcessorSpy wasNot Called }

        assertSame(initialLocation, attitudeProcessor.initialLocation)
        assertSame(initialLocation, fusedProcessor.initialLocation)
        assertSame(initialLocation, fusedProcessor.initialLocation)
    }

    @Test
    fun initialLocation_whenNotUseAttitudeSensorAndUseAccelerometerForAttitudeEstimation_returnsExpectedValue() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            useAttitudeSensor = false,
            useAccelerometerForAttitudeEstimation = true
        )

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        val fusedProcessorSpy = spyk(fusedProcessor)
        estimator.setPrivateProperty("fusedProcessor", fusedProcessorSpy)

        val attitudeProcessor: AttitudeECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("attitudeProcessor")
        requireNotNull(attitudeProcessor)
        val attitudeProcessorSpy = spyk(attitudeProcessor)
        estimator.setPrivateProperty("attitudeProcessor", attitudeProcessorSpy)

        assertSame(initialLocation, estimator.initialLocation)

        verify(exactly = 1) { fusedProcessorSpy.initialLocation }
        verify { attitudeProcessorSpy wasNot Called }

        assertSame(initialLocation, attitudeProcessor.initialLocation)
        assertSame(initialLocation, fusedProcessor.initialLocation)
        assertSame(initialLocation, fusedProcessor.initialLocation)
    }

    @Test
    fun initialLocation_whenNotUseAttitudeSensorAndNotUseAccelerometerForAttitudeEstimation_returnsExpectedValue() {
        val initialLocation = getLocation()
        val estimator =
            EcefAbsolutePoseEstimator(
                context,
                initialLocation,
                useAttitudeSensor = false,
                useAccelerometerForAttitudeEstimation = false
            )

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        val fusedProcessorSpy = spyk(fusedProcessor)
        estimator.setPrivateProperty("fusedProcessor", fusedProcessorSpy)

        val attitudeProcessor: AttitudeECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("attitudeProcessor")
        requireNotNull(attitudeProcessor)
        val attitudeProcessorSpy = spyk(attitudeProcessor)
        estimator.setPrivateProperty("attitudeProcessor", attitudeProcessorSpy)

        assertSame(initialLocation, estimator.initialLocation)

        verify(exactly = 1) { fusedProcessorSpy.initialLocation }
        verify { attitudeProcessorSpy wasNot Called }

        assertSame(initialLocation, attitudeProcessor.initialLocation)
        assertSame(initialLocation, fusedProcessor.initialLocation)
        assertSame(initialLocation, fusedProcessor.initialLocation)
    }

    @Test
    fun initialVelocity_whenUseAttitudeSensor_returnsExpectedValue() {
        val initialLocation = getLocation()
        val initialVelocity = NEDVelocity()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            initialVelocity,
            useAttitudeSensor = true
        )

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        val fusedProcessorSpy = spyk(fusedProcessor)
        estimator.setPrivateProperty("fusedProcessor", fusedProcessorSpy)

        val attitudeProcessor: AttitudeECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("attitudeProcessor")
        requireNotNull(attitudeProcessor)
        val attitudeProcessorSpy = spyk(attitudeProcessor)
        estimator.setPrivateProperty("attitudeProcessor", attitudeProcessorSpy)

        assertSame(initialVelocity, estimator.initialVelocity)

        verify(exactly = 1) { attitudeProcessorSpy.initialVelocity }
        verify { fusedProcessorSpy wasNot Called }
        verify { fusedProcessorSpy wasNot Called }

        assertSame(initialVelocity, attitudeProcessor.initialVelocity)
        assertSame(initialVelocity, fusedProcessor.initialVelocity)
        assertSame(initialVelocity, fusedProcessor.initialVelocity)
    }

    @Test
    fun initialVelocity_whenNotUseAttitudeSensorAndUseAccelerometerForAttitudeEstimation_returnsExpectedValue() {
        val initialLocation = getLocation()
        val initialVelocity = NEDVelocity()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            initialVelocity,
            useAttitudeSensor = false,
            useAccelerometerForAttitudeEstimation = true
        )

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        val fusedProcessorSpy = spyk(fusedProcessor)
        estimator.setPrivateProperty("fusedProcessor", fusedProcessorSpy)

        val attitudeProcessor: AttitudeECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("attitudeProcessor")
        requireNotNull(attitudeProcessor)
        val attitudeProcessorSpy = spyk(attitudeProcessor)
        estimator.setPrivateProperty("attitudeProcessor", attitudeProcessorSpy)

        assertSame(initialVelocity, estimator.initialVelocity)

        verify(exactly = 1) { fusedProcessorSpy.initialVelocity }
        verify { attitudeProcessorSpy wasNot Called }

        assertSame(initialVelocity, attitudeProcessor.initialVelocity)
        assertSame(initialVelocity, fusedProcessor.initialVelocity)
        assertSame(initialVelocity, fusedProcessor.initialVelocity)
    }

    @Test
    fun initialVelocity_whenNotUseAttitudeSensorAndNotUseAccelerometerForAttitudeEstimation_returnsExpectedValue() {
        val initialLocation = getLocation()
        val initialVelocity = NEDVelocity()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            initialVelocity,
            useAttitudeSensor = false,
            useAccelerometerForAttitudeEstimation = false
        )

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        val fusedProcessorSpy = spyk(fusedProcessor)
        estimator.setPrivateProperty("fusedProcessor", fusedProcessorSpy)

        val attitudeProcessor: AttitudeECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("attitudeProcessor")
        requireNotNull(attitudeProcessor)
        val attitudeProcessorSpy = spyk(attitudeProcessor)
        estimator.setPrivateProperty("attitudeProcessor", attitudeProcessorSpy)

        assertSame(initialVelocity, estimator.initialVelocity)

        verify(exactly = 1) { fusedProcessorSpy.initialVelocity }
        verify { attitudeProcessorSpy wasNot Called }

        assertSame(initialVelocity, attitudeProcessor.initialVelocity)
        assertSame(initialVelocity, fusedProcessor.initialVelocity)
        assertSame(initialVelocity, fusedProcessor.initialVelocity)
    }

    @Test
    fun estimatePoseTransformation_whenUseAttitudeSensor_returnsExpectedValue() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            useAttitudeSensor = true
        )

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        val fusedProcessorSpy = spyk(fusedProcessor)
        estimator.setPrivateProperty("fusedProcessor", fusedProcessorSpy)

        val attitudeProcessor: AttitudeECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("attitudeProcessor")
        requireNotNull(attitudeProcessor)
        val attitudeProcessorSpy = spyk(attitudeProcessor)
        estimator.setPrivateProperty("attitudeProcessor", attitudeProcessorSpy)

        assertFalse(estimator.estimatePoseTransformation)

        verify(exactly = 1) { attitudeProcessorSpy.estimatePoseTransformation }
        verify { fusedProcessorSpy wasNot Called }
        verify { fusedProcessorSpy wasNot Called }

        assertFalse(attitudeProcessor.estimatePoseTransformation)
        assertFalse(fusedProcessor.estimatePoseTransformation)
        assertFalse(fusedProcessor.estimatePoseTransformation)
    }

    @Test
    fun estimatePoseTransformation_whenNotUseAttitudeSensorAndUseAccelerometerForAttitudeEstimation_returnsExpectedValue() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            useAttitudeSensor = false,
            useAccelerometerForAttitudeEstimation = true
        )

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        val fusedProcessorSpy = spyk(fusedProcessor)
        estimator.setPrivateProperty("fusedProcessor", fusedProcessorSpy)

        val attitudeProcessor: AttitudeECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("attitudeProcessor")
        requireNotNull(attitudeProcessor)
        val attitudeProcessorSpy = spyk(attitudeProcessor)
        estimator.setPrivateProperty("attitudeProcessor", attitudeProcessorSpy)

        assertFalse(estimator.estimatePoseTransformation)

        verify(exactly = 1) { fusedProcessorSpy.estimatePoseTransformation }
        verify { attitudeProcessorSpy wasNot Called }

        assertFalse(attitudeProcessor.estimatePoseTransformation)
        assertFalse(fusedProcessor.estimatePoseTransformation)
        assertFalse(fusedProcessor.estimatePoseTransformation)
    }

    @Test
    fun estimatePoseTransformation_whenNotUseAttitudeSensorAndNotUseAccelerometerForAttitudeEstimation_returnsExpectedValue() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            useAttitudeSensor = false,
            useAccelerometerForAttitudeEstimation = false
        )

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        val fusedProcessorSpy = spyk(fusedProcessor)
        estimator.setPrivateProperty("fusedProcessor", fusedProcessorSpy)

        val attitudeProcessor: AttitudeECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("attitudeProcessor")
        requireNotNull(attitudeProcessor)
        val attitudeProcessorSpy = spyk(attitudeProcessor)
        estimator.setPrivateProperty("attitudeProcessor", attitudeProcessorSpy)

        assertFalse(estimator.estimatePoseTransformation)

        verify(exactly = 1) { fusedProcessorSpy.estimatePoseTransformation }
        verify { attitudeProcessorSpy wasNot Called }

        assertFalse(attitudeProcessor.estimatePoseTransformation)
        assertFalse(fusedProcessor.estimatePoseTransformation)
        assertFalse(fusedProcessor.estimatePoseTransformation)
    }

    @Test
    fun worldMagneticModel_returnsExpectedValue() {
        val initialLocation = getLocation()
        val worldMagneticModel = WorldMagneticModel()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            worldMagneticModel = worldMagneticModel
        )

        // check default value
        assertSame(worldMagneticModel, estimator.worldMagneticModel)

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        assertSame(worldMagneticModel, fusedProcessor.worldMagneticModel)

        assertSame(worldMagneticModel, fusedProcessor.worldMagneticModel)

    }

    @Test
    fun useWorldMagneticModel_returnsExpectedValue() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            useWorldMagneticModel = true
        )

        // check default value
        assertTrue(estimator.useWorldMagneticModel)

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        assertTrue(fusedProcessor.useWorldMagneticModel)

        assertTrue(fusedProcessor.useWorldMagneticModel)

    }

    @Test
    fun timestamp_setsExpectedValue() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation
        )

        // check default value
        assertNull(estimator.timestamp)

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        val fusedProcessorSpy = spyk(fusedProcessor)
        estimator.setPrivateProperty("fusedProcessor", fusedProcessorSpy)

        assertNull(fusedProcessor.currentDate)
        assertNull(fusedProcessor.currentDate)

        // set new value
        val timestamp = Date()
        estimator.timestamp = timestamp

        // check
        assertSame(timestamp, estimator.timestamp)
        verify(exactly = 1) { fusedProcessorSpy.currentDate = timestamp }
        verify(exactly = 1) { fusedProcessorSpy.currentDate = timestamp }
    }

    @Test
    fun timeIntervalSeconds_whenUseAttitudeSensor_returnsNull() {
        val initialLocation = getLocation()
        val estimator =
            EcefAbsolutePoseEstimator(context, initialLocation, useAttitudeSensor = true)

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        val fusedProcessorSpy = spyk(fusedProcessor)
        estimator.setPrivateProperty("fusedProcessor", fusedProcessorSpy)

        val attitudeProcessor: AttitudeECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("attitudeProcessor")
        requireNotNull(attitudeProcessor)
        val attitudeProcessorSpy = spyk(attitudeProcessor)
        estimator.setPrivateProperty("attitudeProcessor", attitudeProcessorSpy)

        assertNull(estimator.timeIntervalSeconds)

        verify { fusedProcessorSpy wasNot Called }
        verify { fusedProcessorSpy wasNot Called }
    }

    @Test
    fun timeIntervalSeconds_whenNotUseAttitudeSensorAndUseAccelerometerForAttitudeEstimation_returnsExpectedValue() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            useAttitudeSensor = false,
            useAccelerometerForAttitudeEstimation = true
        )

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        val fusedProcessorSpy = spyk(fusedProcessor)
        estimator.setPrivateProperty("fusedProcessor", fusedProcessorSpy)

        every { fusedProcessorSpy.timeIntervalSeconds }.returns(
            TIME_INTERVAL
        )
        estimator.setPrivateProperty("fusedProcessor", fusedProcessorSpy)

        val attitudeProcessor: AttitudeECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("attitudeProcessor")
        requireNotNull(attitudeProcessor)
        val attitudeProcessorSpy = spyk(attitudeProcessor)
        estimator.setPrivateProperty("attitudeProcessor", attitudeProcessorSpy)

        val timeIntervalSeconds = estimator.timeIntervalSeconds
        requireNotNull(timeIntervalSeconds)
        assertEquals(
            TIME_INTERVAL,
            timeIntervalSeconds,
            0.0
        )

        verify(exactly = 1) { fusedProcessorSpy.timeIntervalSeconds }
    }

    @Test
    fun timeIntervalSeconds_whenNotUseAttitudeSensorAndNotUseAccelerometerForAttitudeEstimation_returnsExpectedValue() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            useAttitudeSensor = false,
            useAccelerometerForAttitudeEstimation = false
        )

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        val fusedProcessorSpy = spyk(fusedProcessor)
        every { fusedProcessorSpy.timeIntervalSeconds }.returns(
            TIME_INTERVAL
        )
        estimator.setPrivateProperty("fusedProcessor", fusedProcessorSpy)

        val attitudeProcessor: AttitudeECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("attitudeProcessor")
        requireNotNull(attitudeProcessor)
        val attitudeProcessorSpy = spyk(attitudeProcessor)
        estimator.setPrivateProperty("attitudeProcessor", attitudeProcessorSpy)

        val timeIntervalSeconds = estimator.timeIntervalSeconds
        requireNotNull(timeIntervalSeconds)
        assertEquals(
            TIME_INTERVAL,
            timeIntervalSeconds,
            0.0
        )

        verify(exactly = 1) { fusedProcessorSpy.timeIntervalSeconds }
    }

    @Test
    fun useLeveledRelativeAttitudeRespectStart_setsExpectedValue() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation
        )

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        val fusedProcessorSpy = spyk(fusedProcessor)
        estimator.setPrivateProperty("fusedProcessor", fusedProcessorSpy)

        val attitudeProcessor: AttitudeECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("attitudeProcessor")
        requireNotNull(attitudeProcessor)
        val attitudeProcessorSpy = spyk(attitudeProcessor)
        estimator.setPrivateProperty("attitudeProcessor", attitudeProcessorSpy)

        // check default value
        assertTrue(estimator.useLeveledRelativeAttitudeRespectStart)

        assertTrue(fusedProcessor.useLeveledRelativeAttitudeRespectStart)
        assertTrue(fusedProcessor.useLeveledRelativeAttitudeRespectStart)
        assertTrue(attitudeProcessor.useLeveledRelativeAttitudeRespectStart)

        // set new value
        estimator.useLeveledRelativeAttitudeRespectStart = false

        // check
        assertFalse(estimator.useLeveledRelativeAttitudeRespectStart)

        verify(exactly = 1) { fusedProcessorSpy.useLeveledRelativeAttitudeRespectStart = false }
        verify(exactly = 1) {
            fusedProcessorSpy.useLeveledRelativeAttitudeRespectStart = false
        }
        verify(exactly = 1) { attitudeProcessorSpy.useLeveledRelativeAttitudeRespectStart = false }
    }

    @Test
    fun fusedSettings_setExpectedValuesOnProcessors() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(context, initialLocation)

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        estimator.tiltTimeConstant = 2.0
        estimator.headingTimeConstant = 3.0
        estimator.stepType = ComplementaryAttitudeProcessor.StepType.EULER
        estimator.accelerationGate = 0.4
        estimator.magnetometerNormTolerance = 0.1

        assertEquals(2.0, estimator.tiltTimeConstant, 0.0)
        assertEquals(3.0, estimator.headingTimeConstant, 0.0)
        assertEquals(ComplementaryAttitudeProcessor.StepType.EULER, estimator.stepType)
        assertEquals(0.4, estimator.accelerationGate, 0.0)
        assertEquals(0.1, estimator.magnetometerNormTolerance, 0.0)

        for (processor in listOf(fusedProcessor, fusedProcessor)) {
            assertEquals(2.0, processor.tiltTimeConstant, 0.0)
            assertEquals(3.0, processor.headingTimeConstant, 0.0)
            assertEquals(ComplementaryAttitudeProcessor.StepType.EULER, processor.stepType)
            assertEquals(0.4, processor.accelerationGate, 0.0)
            assertEquals(0.1, processor.magnetometerNormTolerance, 0.0)
        }

        assertThrows(IllegalArgumentException::class.java) { estimator.tiltTimeConstant = 0.0 }
        assertThrows(IllegalArgumentException::class.java) { estimator.headingTimeConstant = 0.0 }
        assertThrows(IllegalArgumentException::class.java) { estimator.accelerationGate = 0.0 }
        assertThrows(IllegalArgumentException::class.java) {
            estimator.magnetometerNormTolerance = 0.0
        }
    }

    @Test
    fun constructor_whenFusedSettings_forwardsThemToProcessors() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            tiltTimeConstant = 2.5,
            headingTimeConstant = 6.0,
            stepType = ComplementaryAttitudeProcessor.StepType.EULER,
            accelerationGate = 0.5,
            magnetometerNormTolerance = 0.2
        )

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        for (processor in listOf(fusedProcessor, fusedProcessor)) {
            assertEquals(2.5, processor.tiltTimeConstant, 0.0)
            assertEquals(6.0, processor.headingTimeConstant, 0.0)
            assertEquals(ComplementaryAttitudeProcessor.StepType.EULER, processor.stepType)
            assertEquals(0.5, processor.accelerationGate, 0.0)
            assertEquals(0.2, processor.magnetometerNormTolerance, 0.0)
        }
    }

    @Test
    fun start_whenRunning_throwsIllegalStateException() {
        mockkStatic(SystemClock::class) {
            val startTimestamp = System.nanoTime()
            every { SystemClock.elapsedRealtimeNanos() }.returns(startTimestamp)

            val initialLocation = getLocation()
            val estimator = EcefAbsolutePoseEstimator(
                context,
                initialLocation
            )

            assertFalse(estimator.running)

            // set as running
            estimator.setPrivateProperty("running", true)

            assertTrue(estimator.running)

            assertThrows(IllegalStateException::class.java) {
                estimator.start()
            }
        }
    }

    @Test
    fun start_whenUseAttitudeSensor_resetsProcessorAndStartsSyncer() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            useAttitudeSensor = true
        )

        val startTimestamp = System.nanoTime()

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        val fusedProcessorSpy = spyk(fusedProcessor)
        estimator.setPrivateProperty("fusedProcessor", fusedProcessorSpy)

        val attitudeProcessor: AttitudeECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("attitudeProcessor")
        requireNotNull(attitudeProcessor)
        val attitudeProcessorSpy = spyk(attitudeProcessor)
        estimator.setPrivateProperty("attitudeProcessor", attitudeProcessorSpy)

        val fusedCollector: AccelerometerGravityGyroscopeAndMagnetometerSyncedSensorCollector? =
            estimator.getPrivateProperty("fusedCollector")
        requireNotNull(fusedCollector)
        val fusedCollectorSpy = spyk(fusedCollector)
        estimator.setPrivateProperty("fusedCollector", fusedCollectorSpy)

        val accelerometerFusedCollector: AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector? =
            estimator.getPrivateProperty("accelerometerFusedCollector")
        requireNotNull(accelerometerFusedCollector)
        val accelerometerFusedCollectorSpy = spyk(accelerometerFusedCollector)
        estimator.setPrivateProperty("accelerometerFusedCollector", accelerometerFusedCollectorSpy)

        val attitudeCollector: AttitudeAccelerometerAndGyroscopeSyncedSensorCollector? =
            estimator.getPrivateProperty("attitudeCollector")
        requireNotNull(attitudeCollector)
        val attitudeCollectorSpy = spyk(attitudeCollector)
        every { attitudeCollectorSpy.start(startTimestamp) }.returns(true)
        estimator.setPrivateProperty("attitudeCollector", attitudeCollectorSpy)

        assertTrue(estimator.start(startTimestamp))

        verify { attitudeProcessorSpy.reset() }
        verify(exactly = 1) { attitudeCollectorSpy.start(startTimestamp) }
        verify { fusedProcessorSpy wasNot Called }
        verify { accelerometerFusedCollectorSpy wasNot Called }
        verify { fusedProcessorSpy wasNot Called }
        verify { fusedCollectorSpy wasNot Called }
    }

    @Test
    fun start_whenNotUseAttitudeSensorUseAccelerometerForAttitudeEstimationAnd_resetsProcessorAndStartsSyncer() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            useAttitudeSensor = false,
            useAccelerometerForAttitudeEstimation = true,
        )

        val startTimestamp = System.nanoTime()

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        val fusedProcessorSpy = spyk(fusedProcessor)
        estimator.setPrivateProperty("fusedProcessor", fusedProcessorSpy)

        val attitudeProcessor: AttitudeECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("attitudeProcessor")
        requireNotNull(attitudeProcessor)
        val attitudeProcessorSpy = spyk(attitudeProcessor)
        estimator.setPrivateProperty("attitudeProcessor", attitudeProcessorSpy)

        val fusedCollector: AccelerometerGravityGyroscopeAndMagnetometerSyncedSensorCollector? =
            estimator.getPrivateProperty("fusedCollector")
        requireNotNull(fusedCollector)
        val fusedCollectorSpy = spyk(fusedCollector)
        estimator.setPrivateProperty("fusedCollector", fusedCollectorSpy)

        val accelerometerFusedCollector: AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector? =
            estimator.getPrivateProperty("accelerometerFusedCollector")
        requireNotNull(accelerometerFusedCollector)
        val accelerometerFusedCollectorSpy = spyk(accelerometerFusedCollector)
        every { accelerometerFusedCollectorSpy.start(startTimestamp) }.returns(true)
        estimator.setPrivateProperty("accelerometerFusedCollector", accelerometerFusedCollectorSpy)

        val attitudeCollector: AttitudeAccelerometerAndGyroscopeSyncedSensorCollector? =
            estimator.getPrivateProperty("attitudeCollector")
        requireNotNull(attitudeCollector)
        val attitudeCollectorSpy = spyk(attitudeCollector)
        estimator.setPrivateProperty("attitudeCollector", attitudeCollectorSpy)

        assertTrue(estimator.start(startTimestamp))

        verify { fusedProcessorSpy.reset() }
        verify(exactly = 1) { accelerometerFusedCollectorSpy.start(startTimestamp) }
        verify { attitudeProcessorSpy wasNot Called }
        verify { attitudeCollectorSpy wasNot Called }
        verify { fusedCollectorSpy wasNot Called }
    }

    @Test
    fun start_whenNotUseAttitudeSensorNotUseAccelerometerForAttitudeEstimationAnd_resetsProcessorAndStartsSyncer() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            useAttitudeSensor = false,
            useAccelerometerForAttitudeEstimation = false,
        )

        val startTimestamp = System.nanoTime()

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        val fusedProcessorSpy = spyk(fusedProcessor)
        estimator.setPrivateProperty("fusedProcessor", fusedProcessorSpy)

        val attitudeProcessor: AttitudeECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("attitudeProcessor")
        requireNotNull(attitudeProcessor)
        val attitudeProcessorSpy = spyk(attitudeProcessor)
        estimator.setPrivateProperty("attitudeProcessor", attitudeProcessorSpy)

        val fusedCollector: AccelerometerGravityGyroscopeAndMagnetometerSyncedSensorCollector? =
            estimator.getPrivateProperty("fusedCollector")
        requireNotNull(fusedCollector)
        val fusedCollectorSpy = spyk(fusedCollector)
        every { fusedCollectorSpy.start(startTimestamp) }.returns(true)
        estimator.setPrivateProperty("fusedCollector", fusedCollectorSpy)

        val accelerometerFusedCollector: AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector? =
            estimator.getPrivateProperty("accelerometerFusedCollector")
        requireNotNull(accelerometerFusedCollector)
        val accelerometerFusedCollectorSpy = spyk(accelerometerFusedCollector)
        estimator.setPrivateProperty("accelerometerFusedCollector", accelerometerFusedCollectorSpy)

        val attitudeCollector: AttitudeAccelerometerAndGyroscopeSyncedSensorCollector? =
            estimator.getPrivateProperty("attitudeCollector")
        requireNotNull(attitudeCollector)
        val attitudeCollectorSpy = spyk(attitudeCollector)
        estimator.setPrivateProperty("attitudeCollector", attitudeCollectorSpy)

        assertTrue(estimator.start(startTimestamp))

        verify { fusedProcessorSpy.reset() }
        verify(exactly = 1) { fusedCollectorSpy.start(startTimestamp) }
        verify { attitudeProcessorSpy wasNot Called }
        verify { attitudeCollectorSpy wasNot Called }
        verify { accelerometerFusedCollectorSpy wasNot Called }
    }

    @Test
    fun stop_stopsAllSyncers() {
        every { context.getSystemService(Context.SENSOR_SERVICE) }.returns(sensorManager)
        every { sensorManager.getDefaultSensor(AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED.value) }
            .returns(accelerometerSensor)
        every { sensorManager.getDefaultSensor(Sensor.TYPE_GRAVITY) }
            .returns(gravitySensor)
        every { sensorManager.getDefaultSensor(GyroscopeSensorType.GYROSCOPE_UNCALIBRATED.value) }
            .returns(gyroscopeSensor)
        every { sensorManager.getDefaultSensor(MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED.value) }
            .returns(magnetometerSensor)
        every { sensorManager.getDefaultSensor(AttitudeSensorType.ABSOLUTE_ATTITUDE.value) }
            .returns(attitudeSensor)
        justRun { sensorManager.unregisterListener(any(), any<Sensor>()) }

        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(context, initialLocation)

        val startTimestamp = System.nanoTime()

        val fusedCollector: AccelerometerGravityGyroscopeAndMagnetometerSyncedSensorCollector? =
            estimator.getPrivateProperty("fusedCollector")
        requireNotNull(fusedCollector)
        val fusedCollectorSpy = spyk(fusedCollector)
        every { fusedCollectorSpy.start(startTimestamp) }.returns(true)
        estimator.setPrivateProperty("fusedCollector", fusedCollectorSpy)

        val accelerometerFusedCollector: AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector? =
            estimator.getPrivateProperty("accelerometerFusedCollector")
        requireNotNull(accelerometerFusedCollector)
        val accelerometerFusedCollectorSpy = spyk(accelerometerFusedCollector)
        estimator.setPrivateProperty("accelerometerFusedCollector", accelerometerFusedCollectorSpy)

        val attitudeCollector: AttitudeAccelerometerAndGyroscopeSyncedSensorCollector? =
            estimator.getPrivateProperty("attitudeCollector")
        requireNotNull(attitudeCollector)
        val attitudeCollectorSpy = spyk(attitudeCollector)
        estimator.setPrivateProperty("attitudeCollector", attitudeCollectorSpy)

        // stop
        estimator.setPrivateProperty("running", true)
        estimator.stop()
        assertFalse(estimator.running)

        verify(exactly = 1) { fusedCollectorSpy.stop() }
        verify(exactly = 1) { accelerometerFusedCollectorSpy.stop() }
        verify(exactly = 1) { attitudeCollectorSpy.stop() }
    }

    @Test
    fun fusedCollector_whenAccuracyChangedAndNoListener_makesNoAction() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(context, initialLocation)

        val fusedCollector: AccelerometerGravityGyroscopeAndMagnetometerSyncedSensorCollector? =
            estimator.getPrivateProperty("fusedCollector")
        requireNotNull(fusedCollector)
        val listener = fusedCollector.accuracyChangedListener
        requireNotNull(listener)

        // notify
        listener.onAccuracyChanged(
            fusedCollector,
            SensorType.ABSOLUTE_ATTITUDE,
            SensorAccuracy.HIGH
        )
    }

    @Test
    fun fusedCollector_whenAccuracyChangedAndListener_notifies() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            accuracyChangedListener = accuracyChangedListener
        )

        val fusedCollector: AccelerometerGravityGyroscopeAndMagnetometerSyncedSensorCollector? =
            estimator.getPrivateProperty("fusedCollector")
        requireNotNull(fusedCollector)
        val listener = fusedCollector.accuracyChangedListener
        requireNotNull(listener)

        // notify
        listener.onAccuracyChanged(
            fusedCollector,
            SensorType.ABSOLUTE_ATTITUDE,
            SensorAccuracy.HIGH
        )

        // check
        verify(exactly = 1) {
            accuracyChangedListener.onAccuracyChanged(
                estimator,
                SensorType.ABSOLUTE_ATTITUDE,
                SensorAccuracy.HIGH
            )
        }
    }

    @Test
    fun fusedCollector_whenSyncedMeasurementAndNotProcessed_makesNoAction() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            poseAvailableListener = poseAvailableListener
        )

        val fusedCollector: AccelerometerGravityGyroscopeAndMagnetometerSyncedSensorCollector? =
            estimator.getPrivateProperty("fusedCollector")
        requireNotNull(fusedCollector)
        val listener = fusedCollector.measurementListener
        requireNotNull(listener)

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        val fusedProcessorSpy = spyk(fusedProcessor)
        every { fusedProcessorSpy.process(any<AccelerometerGravityGyroscopeAndMagnetometerSyncedSensorMeasurement>()) }.returns(false)
        estimator.setPrivateProperty("fusedProcessor", fusedProcessorSpy)

        // notify measurement
        val measurement = AccelerometerGravityGyroscopeAndMagnetometerSyncedSensorMeasurement()
        listener.onMeasurement(fusedCollector, measurement)

        // check
        verify(exactly = 1) { fusedProcessorSpy.process(measurement) }
        verify { poseAvailableListener wasNot Called }
    }

    @Test
    fun fusedCollector_whenSyncedMeasurementProcessedNotEstimatePoseTransformationAndNoListener_makesExpectedCalls() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            estimatePoseTransformation = false
        )

        val fusedCollector: AccelerometerGravityGyroscopeAndMagnetometerSyncedSensorCollector? =
            estimator.getPrivateProperty("fusedCollector")
        requireNotNull(fusedCollector)
        val listener = fusedCollector.measurementListener
        requireNotNull(listener)

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        val fusedProcessorSpy = spyk(fusedProcessor)
        every { fusedProcessorSpy.process(any<AccelerometerGravityGyroscopeAndMagnetometerSyncedSensorMeasurement>()) }.returns(true)
        estimator.setPrivateProperty("fusedProcessor", fusedProcessorSpy)

        // notify measurement
        val measurement = AccelerometerGravityGyroscopeAndMagnetometerSyncedSensorMeasurement()
        listener.onMeasurement(fusedCollector, measurement)

        // check
        verify(exactly = 1) { fusedProcessorSpy.process(measurement) }
        verify(inverse = true) { fusedProcessorSpy.poseTransformation }
        verify(exactly = 1) { fusedProcessorSpy.currentEcefFrame }
        verify(exactly = 1) { fusedProcessorSpy.previousEcefFrame }
        verify(exactly = 1) { fusedProcessorSpy.initialEcefFrame }
    }

    @Test
    fun fusedCollector_whenSyncedMeasurementProcessedEstimatePoseTransformationAndNoListener_makesExpectedCalls() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            estimatePoseTransformation = true
        )

        val fusedCollector: AccelerometerGravityGyroscopeAndMagnetometerSyncedSensorCollector? =
            estimator.getPrivateProperty("fusedCollector")
        requireNotNull(fusedCollector)
        val listener = fusedCollector.measurementListener
        requireNotNull(listener)

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        val fusedProcessorSpy = spyk(fusedProcessor)
        every { fusedProcessorSpy.process(any<AccelerometerGravityGyroscopeAndMagnetometerSyncedSensorMeasurement>()) }.returns(true)
        estimator.setPrivateProperty("fusedProcessor", fusedProcessorSpy)

        // notify measurement
        val measurement = AccelerometerGravityGyroscopeAndMagnetometerSyncedSensorMeasurement()
        listener.onMeasurement(fusedCollector, measurement)

        // check
        verify(exactly = 1) { fusedProcessorSpy.process(measurement) }
        verify(exactly = 1) { fusedProcessorSpy.poseTransformation }
        verify(exactly = 1) { fusedProcessorSpy.currentEcefFrame }
        verify(exactly = 1) { fusedProcessorSpy.previousEcefFrame }
        verify(exactly = 1) { fusedProcessorSpy.initialEcefFrame }
    }

    @Test
    fun fusedCollector_whenSyncedMeasurementProcessedNotEstimatePoseTransformationAndListener_makesExpectedCalls() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            estimatePoseTransformation = false,
            poseAvailableListener = poseAvailableListener
        )

        val fusedCollector: AccelerometerGravityGyroscopeAndMagnetometerSyncedSensorCollector? =
            estimator.getPrivateProperty("fusedCollector")
        requireNotNull(fusedCollector)
        val listener = fusedCollector.measurementListener
        requireNotNull(listener)

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        val fusedProcessorSpy = spyk(fusedProcessor)
        every { fusedProcessorSpy.process(any<AccelerometerGravityGyroscopeAndMagnetometerSyncedSensorMeasurement>()) }.returns(true)
        val currentEcefFrame = ECEFFrame()
        every { fusedProcessorSpy.currentEcefFrame }.returns(currentEcefFrame)
        val previousEcefFrame = ECEFFrame()
        every { fusedProcessorSpy.previousEcefFrame }.returns(previousEcefFrame)
        val initialEcefFrame = ECEFFrame()
        every { fusedProcessorSpy.initialEcefFrame }.returns(initialEcefFrame)
        estimator.setPrivateProperty("fusedProcessor", fusedProcessorSpy)

        // notify measurement
        val timestamp = System.nanoTime()
        val measurement =
            AccelerometerGravityGyroscopeAndMagnetometerSyncedSensorMeasurement(timestamp = timestamp)
        listener.onMeasurement(fusedCollector, measurement)

        // check
        verify(exactly = 1) { fusedProcessorSpy.process(measurement) }
        verify(inverse = true) { fusedProcessorSpy.poseTransformation }
        verify(exactly = 1) { fusedProcessorSpy.currentEcefFrame }
        verify(exactly = 1) { fusedProcessorSpy.previousEcefFrame }
        verify(exactly = 1) { fusedProcessorSpy.initialEcefFrame }
        verify(exactly = 1) {
            poseAvailableListener.onPoseAvailable(
                estimator,
                currentEcefFrame,
                previousEcefFrame,
                initialEcefFrame,
                timestamp,
                null
            )
        }
    }

    @Test
    fun fusedCollector_whenSyncedMeasurementProcessedEstimatePoseTransformationAndListener_makesExpectedCalls() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            estimatePoseTransformation = true,
            poseAvailableListener = poseAvailableListener
        )

        val fusedCollector: AccelerometerGravityGyroscopeAndMagnetometerSyncedSensorCollector? =
            estimator.getPrivateProperty("fusedCollector")
        requireNotNull(fusedCollector)
        val listener = fusedCollector.measurementListener
        requireNotNull(listener)

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        val fusedProcessorSpy = spyk(fusedProcessor)
        every { fusedProcessorSpy.process(any<AccelerometerGravityGyroscopeAndMagnetometerSyncedSensorMeasurement>()) }.returns(true)
        val poseTransformation = EuclideanTransformation3D()
        every { fusedProcessorSpy.poseTransformation }.returns(poseTransformation)
        val currentEcefFrame = ECEFFrame()
        every { fusedProcessorSpy.currentEcefFrame }.returns(currentEcefFrame)
        val previousEcefFrame = ECEFFrame()
        every { fusedProcessorSpy.previousEcefFrame }.returns(previousEcefFrame)
        val initialEcefFrame = ECEFFrame()
        every { fusedProcessorSpy.initialEcefFrame }.returns(initialEcefFrame)
        estimator.setPrivateProperty("fusedProcessor", fusedProcessorSpy)

        // notify measurement
        val timestamp = System.nanoTime()
        val measurement =
            AccelerometerGravityGyroscopeAndMagnetometerSyncedSensorMeasurement(timestamp = timestamp)
        listener.onMeasurement(fusedCollector, measurement)

        // check
        verify(exactly = 1) { fusedProcessorSpy.process(measurement) }
        verify(exactly = 1) { fusedProcessorSpy.poseTransformation }
        verify(exactly = 1) { fusedProcessorSpy.currentEcefFrame }
        verify(exactly = 1) { fusedProcessorSpy.previousEcefFrame }
        verify(exactly = 1) { fusedProcessorSpy.initialEcefFrame }
        verify(exactly = 1) {
            poseAvailableListener.onPoseAvailable(
                estimator,
                currentEcefFrame,
                previousEcefFrame,
                initialEcefFrame,
                timestamp,
                poseTransformation
            )
        }
    }

    @Test
    fun accelerometerFusedCollector_whenAccuracyChangedAndNoListener_makesNoAction() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(context, initialLocation)

        val accelerometerFusedCollector: AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector? =
            estimator.getPrivateProperty("accelerometerFusedCollector")
        requireNotNull(accelerometerFusedCollector)
        val listener = accelerometerFusedCollector.accuracyChangedListener
        requireNotNull(listener)

        // notify
        listener.onAccuracyChanged(
            accelerometerFusedCollector,
            SensorType.ABSOLUTE_ATTITUDE,
            SensorAccuracy.HIGH
        )
    }

    @Test
    fun accelerometerFusedCollector_whenAccuracyChangedAndListener_notifies() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            accuracyChangedListener = accuracyChangedListener
        )

        val accelerometerFusedCollector: AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector? =
            estimator.getPrivateProperty("accelerometerFusedCollector")
        requireNotNull(accelerometerFusedCollector)
        val listener = accelerometerFusedCollector.accuracyChangedListener
        requireNotNull(listener)

        // notify
        listener.onAccuracyChanged(
            accelerometerFusedCollector,
            SensorType.ABSOLUTE_ATTITUDE,
            SensorAccuracy.HIGH
        )

        // check
        verify(exactly = 1) {
            accuracyChangedListener.onAccuracyChanged(
                estimator,
                SensorType.ABSOLUTE_ATTITUDE,
                SensorAccuracy.HIGH
            )
        }
    }

    @Test
    fun accelerometerFusedCollector_whenSyncedMeasurementAndNotProcessed_makesNoAction() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            poseAvailableListener = poseAvailableListener
        )

        val accelerometerFusedCollector: AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector? =
            estimator.getPrivateProperty("accelerometerFusedCollector")
        requireNotNull(accelerometerFusedCollector)
        val listener = accelerometerFusedCollector.measurementListener
        requireNotNull(listener)

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        val fusedProcessorSpy = spyk(fusedProcessor)
        every { fusedProcessorSpy.process(any<AccelerometerGyroscopeAndMagnetometerSyncedSensorMeasurement>()) }.returns(false)
        estimator.setPrivateProperty(
            "fusedProcessor",
            fusedProcessorSpy
        )

        // notify measurement
        val measurement = AccelerometerGyroscopeAndMagnetometerSyncedSensorMeasurement()
        listener.onMeasurement(accelerometerFusedCollector, measurement)

        // check
        verify(exactly = 1) { fusedProcessorSpy.process(measurement) }
        verify { poseAvailableListener wasNot Called }
    }

    @Test
    fun accelerometerFusedCollector_whenSyncedMeasurementProcessedNotEstimatePoseTransformationAndNoListener_makesExpectedCalls() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            estimatePoseTransformation = false
        )

        val accelerometerFusedCollector: AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector? =
            estimator.getPrivateProperty("accelerometerFusedCollector")
        requireNotNull(accelerometerFusedCollector)
        val listener = accelerometerFusedCollector.measurementListener
        requireNotNull(listener)

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        val fusedProcessorSpy = spyk(fusedProcessor)
        every { fusedProcessorSpy.process(any<AccelerometerGyroscopeAndMagnetometerSyncedSensorMeasurement>()) }.returns(true)
        estimator.setPrivateProperty(
            "fusedProcessor",
            fusedProcessorSpy
        )

        // notify measurement
        val measurement = AccelerometerGyroscopeAndMagnetometerSyncedSensorMeasurement()
        listener.onMeasurement(accelerometerFusedCollector, measurement)

        // check
        verify(exactly = 1) { fusedProcessorSpy.process(measurement) }
        verify(inverse = true) { fusedProcessorSpy.poseTransformation }
        verify(exactly = 1) { fusedProcessorSpy.currentEcefFrame }
        verify(exactly = 1) { fusedProcessorSpy.previousEcefFrame }
        verify(exactly = 1) { fusedProcessorSpy.initialEcefFrame }
    }

    @Test
    fun accelerometerFusedCollector_whenSyncedMeasurementProcessedEstimatePoseTransformationAndNoListener_makesExpectedCalls() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            estimatePoseTransformation = true
        )

        val accelerometerFusedCollector: AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector? =
            estimator.getPrivateProperty("accelerometerFusedCollector")
        requireNotNull(accelerometerFusedCollector)
        val listener = accelerometerFusedCollector.measurementListener
        requireNotNull(listener)

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        val fusedProcessorSpy = spyk(fusedProcessor)
        every { fusedProcessorSpy.process(any<AccelerometerGyroscopeAndMagnetometerSyncedSensorMeasurement>()) }.returns(true)
        estimator.setPrivateProperty("fusedProcessor", fusedProcessorSpy)

        // notify measurement
        val measurement = AccelerometerGyroscopeAndMagnetometerSyncedSensorMeasurement()
        listener.onMeasurement(accelerometerFusedCollector, measurement)

        // check
        verify(exactly = 1) { fusedProcessorSpy.process(measurement) }
        verify(exactly = 1) { fusedProcessorSpy.poseTransformation }
        verify(exactly = 1) { fusedProcessorSpy.currentEcefFrame }
        verify(exactly = 1) { fusedProcessorSpy.previousEcefFrame }
        verify(exactly = 1) { fusedProcessorSpy.initialEcefFrame }
    }

    @Test
    fun accelerometerFusedCollector_whenSyncedMeasurementProcessedNotEstimatePoseTransformationAndListener_makesExpectedCalls() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            estimatePoseTransformation = false,
            poseAvailableListener = poseAvailableListener
        )

        val accelerometerFusedCollector: AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector? =
            estimator.getPrivateProperty("accelerometerFusedCollector")
        requireNotNull(accelerometerFusedCollector)
        val listener = accelerometerFusedCollector.measurementListener
        requireNotNull(listener)

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        val fusedProcessorSpy = spyk(fusedProcessor)
        every { fusedProcessorSpy.process(any<AccelerometerGyroscopeAndMagnetometerSyncedSensorMeasurement>()) }.returns(true)
        val currentEcefFrame = ECEFFrame()
        every { fusedProcessorSpy.currentEcefFrame }.returns(currentEcefFrame)
        val previousEcefFrame = ECEFFrame()
        every { fusedProcessorSpy.previousEcefFrame }.returns(previousEcefFrame)
        val initialEcefFrame = ECEFFrame()
        every { fusedProcessorSpy.initialEcefFrame }.returns(initialEcefFrame)
        estimator.setPrivateProperty("fusedProcessor", fusedProcessorSpy)

        // notify measurement
        val timestamp = System.nanoTime()
        val measurement =
            AccelerometerGyroscopeAndMagnetometerSyncedSensorMeasurement(timestamp = timestamp)
        listener.onMeasurement(accelerometerFusedCollector, measurement)

        // check
        verify(exactly = 1) { fusedProcessorSpy.process(measurement) }
        verify(inverse = true) { fusedProcessorSpy.poseTransformation }
        verify(exactly = 1) { fusedProcessorSpy.currentEcefFrame }
        verify(exactly = 1) { fusedProcessorSpy.previousEcefFrame }
        verify(exactly = 1) { fusedProcessorSpy.initialEcefFrame }
        verify(exactly = 1) {
            poseAvailableListener.onPoseAvailable(
                estimator,
                currentEcefFrame,
                previousEcefFrame,
                initialEcefFrame,
                timestamp,
                null
            )
        }
    }

    @Test
    fun accelerometerFusedCollector_whenSyncedMeasurementProcessedEstimatePoseTransformationAndListener_makesExpectedCalls() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            estimatePoseTransformation = true,
            poseAvailableListener = poseAvailableListener
        )

        val accelerometerFusedCollector: AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector? =
            estimator.getPrivateProperty("accelerometerFusedCollector")
        requireNotNull(accelerometerFusedCollector)
        val listener = accelerometerFusedCollector.measurementListener
        requireNotNull(listener)

        val fusedProcessor: FusedECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("fusedProcessor")
        requireNotNull(fusedProcessor)
        val fusedProcessorSpy = spyk(fusedProcessor)
        every { fusedProcessorSpy.process(any<AccelerometerGyroscopeAndMagnetometerSyncedSensorMeasurement>()) }.returns(true)
        val poseTransformation = EuclideanTransformation3D()
        every { fusedProcessorSpy.poseTransformation }.returns(poseTransformation)
        val currentEcefFrame = ECEFFrame()
        every { fusedProcessorSpy.currentEcefFrame }.returns(currentEcefFrame)
        val previousEcefFrame = ECEFFrame()
        every { fusedProcessorSpy.previousEcefFrame }.returns(previousEcefFrame)
        val initialEcefFrame = ECEFFrame()
        every { fusedProcessorSpy.initialEcefFrame }.returns(initialEcefFrame)
        estimator.setPrivateProperty("fusedProcessor", fusedProcessorSpy)

        // notify measurement
        val timestamp = System.nanoTime()
        val measurement =
            AccelerometerGyroscopeAndMagnetometerSyncedSensorMeasurement(timestamp = timestamp)
        listener.onMeasurement(accelerometerFusedCollector, measurement)

        // check
        verify(exactly = 1) { fusedProcessorSpy.process(measurement) }
        verify(exactly = 1) { fusedProcessorSpy.poseTransformation }
        verify(exactly = 1) { fusedProcessorSpy.currentEcefFrame }
        verify(exactly = 1) { fusedProcessorSpy.previousEcefFrame }
        verify(exactly = 1) { fusedProcessorSpy.initialEcefFrame }
        verify(exactly = 1) {
            poseAvailableListener.onPoseAvailable(
                estimator,
                currentEcefFrame,
                previousEcefFrame,
                initialEcefFrame,
                timestamp,
                poseTransformation
            )
        }
    }

    @Test
    fun attitudeCollector_whenAccuracyChangedAndNoListener_makesNoAction() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(context, initialLocation)

        val attitudeCollector: AttitudeAccelerometerAndGyroscopeSyncedSensorCollector? =
            estimator.getPrivateProperty("attitudeCollector")
        requireNotNull(attitudeCollector)
        val listener = attitudeCollector.accuracyChangedListener
        requireNotNull(listener)

        // notify
        listener.onAccuracyChanged(
            attitudeCollector,
            SensorType.ABSOLUTE_ATTITUDE,
            SensorAccuracy.HIGH
        )
    }

    @Test
    fun attitudeCollector_whenAccuracyChangedAndListener_notifies() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            accuracyChangedListener = accuracyChangedListener
        )

        val attitudeCollector: AttitudeAccelerometerAndGyroscopeSyncedSensorCollector? =
            estimator.getPrivateProperty("attitudeCollector")
        requireNotNull(attitudeCollector)
        val listener = attitudeCollector.accuracyChangedListener
        requireNotNull(listener)

        // notify
        listener.onAccuracyChanged(
            attitudeCollector,
            SensorType.ABSOLUTE_ATTITUDE,
            SensorAccuracy.HIGH
        )

        // check
        verify(exactly = 1) {
            accuracyChangedListener.onAccuracyChanged(
                estimator,
                SensorType.ABSOLUTE_ATTITUDE,
                SensorAccuracy.HIGH
            )
        }
    }

    @Test
    fun attitudeCollector_whenSyncedMeasurementAndNotProcessed_makesNoAction() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            poseAvailableListener = poseAvailableListener
        )

        val attitudeCollector: AttitudeAccelerometerAndGyroscopeSyncedSensorCollector? =
            estimator.getPrivateProperty("attitudeCollector")
        requireNotNull(attitudeCollector)
        val listener = attitudeCollector.measurementListener
        requireNotNull(listener)

        val attitudeProcessor: AttitudeECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("attitudeProcessor")
        requireNotNull(attitudeProcessor)
        val attitudeProcessorSpy = spyk(attitudeProcessor)
        every { attitudeProcessorSpy.process(any()) }.returns(false)
        estimator.setPrivateProperty("attitudeProcessor", attitudeProcessorSpy)

        // notify measurement
        val measurement = AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement()
        listener.onMeasurement(attitudeCollector, measurement)

        // check
        verify(exactly = 1) { attitudeProcessorSpy.process(measurement) }
        verify { poseAvailableListener wasNot Called }
    }

    @Test
    fun attitudeCollector_whenSyncedMeasurementProcessedNotEstimatePoseTransformationAndNoListener_makesExpectedCalls() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            estimatePoseTransformation = false
        )

        val attitudeCollector: AttitudeAccelerometerAndGyroscopeSyncedSensorCollector? =
            estimator.getPrivateProperty("attitudeCollector")
        requireNotNull(attitudeCollector)
        val listener = attitudeCollector.measurementListener
        requireNotNull(listener)

        val attitudeProcessor: AttitudeECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("attitudeProcessor")
        requireNotNull(attitudeProcessor)
        val attitudeProcessorSpy = spyk(attitudeProcessor)
        every { attitudeProcessorSpy.process(any()) }.returns(true)
        estimator.setPrivateProperty("attitudeProcessor", attitudeProcessorSpy)

        // notify measurement
        val measurement = AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement()
        listener.onMeasurement(attitudeCollector, measurement)

        // check
        verify(exactly = 1) { attitudeProcessorSpy.process(measurement) }
        verify(inverse = true) { attitudeProcessorSpy.poseTransformation }
        verify(exactly = 1) { attitudeProcessorSpy.currentEcefFrame }
        verify(exactly = 1) { attitudeProcessorSpy.previousEcefFrame }
        verify(exactly = 1) { attitudeProcessorSpy.initialEcefFrame }
    }

    @Test
    fun attitudeCollector_whenSyncedMeasurementAttitudeProcessedEstimatePoseTransformationAndNoListener_makesExpectedCalls() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            estimatePoseTransformation = true
        )

        val attitudeCollector: AttitudeAccelerometerAndGyroscopeSyncedSensorCollector? =
            estimator.getPrivateProperty("attitudeCollector")
        requireNotNull(attitudeCollector)
        val listener = attitudeCollector.measurementListener
        requireNotNull(listener)

        val attitudeProcessor: AttitudeECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("attitudeProcessor")
        requireNotNull(attitudeProcessor)
        val attitudeProcessorSpy = spyk(attitudeProcessor)
        every { attitudeProcessorSpy.process(any()) }.returns(true)
        estimator.setPrivateProperty("attitudeProcessor", attitudeProcessorSpy)

        // notify measurement
        val measurement = AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement()
        listener.onMeasurement(attitudeCollector, measurement)

        // check
        verify(exactly = 1) { attitudeProcessorSpy.process(measurement) }
        verify(exactly = 1) { attitudeProcessorSpy.poseTransformation }
        verify(exactly = 1) { attitudeProcessorSpy.currentEcefFrame }
        verify(exactly = 1) { attitudeProcessorSpy.previousEcefFrame }
        verify(exactly = 1) { attitudeProcessorSpy.initialEcefFrame }
    }

    @Test
    fun attitudeCollector_whenSyncedMeasurementAttitudeProcessedNotEstimatePoseTransformationAndListener_makesExpectedCalls() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            estimatePoseTransformation = false,
            poseAvailableListener = poseAvailableListener
        )

        val attitudeCollector: AttitudeAccelerometerAndGyroscopeSyncedSensorCollector? =
            estimator.getPrivateProperty("attitudeCollector")
        requireNotNull(attitudeCollector)
        val listener = attitudeCollector.measurementListener
        requireNotNull(listener)

        val attitudeProcessor: AttitudeECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("attitudeProcessor")
        requireNotNull(attitudeProcessor)
        val attitudeProcessorSpy = spyk(attitudeProcessor)
        every { attitudeProcessorSpy.process(any()) }.returns(true)
        val currentEcefFrame = ECEFFrame()
        every { attitudeProcessorSpy.currentEcefFrame }.returns(currentEcefFrame)
        val previousEcefFrame = ECEFFrame()
        every { attitudeProcessorSpy.previousEcefFrame }.returns(previousEcefFrame)
        val initialEcefFrame = ECEFFrame()
        every { attitudeProcessorSpy.initialEcefFrame }.returns(initialEcefFrame)
        estimator.setPrivateProperty("attitudeProcessor", attitudeProcessorSpy)

        // notify measurement
        val timestamp = System.nanoTime()
        val measurement =
            AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement(timestamp = timestamp)
        listener.onMeasurement(attitudeCollector, measurement)

        // check
        verify(exactly = 1) { attitudeProcessorSpy.process(measurement) }
        verify(inverse = true) { attitudeProcessorSpy.poseTransformation }
        verify(exactly = 1) { attitudeProcessorSpy.currentEcefFrame }
        verify(exactly = 1) { attitudeProcessorSpy.previousEcefFrame }
        verify(exactly = 1) { attitudeProcessorSpy.initialEcefFrame }
        verify(exactly = 1) {
            poseAvailableListener.onPoseAvailable(
                estimator,
                currentEcefFrame,
                previousEcefFrame,
                initialEcefFrame,
                timestamp,
                null
            )
        }
    }

    @Test
    fun attitudeCollector_whenSyncedMeasurementProcessedEstimatePoseTransformationAndListener_makesExpectedCalls() {
        val initialLocation = getLocation()
        val estimator = EcefAbsolutePoseEstimator(
            context,
            initialLocation,
            estimatePoseTransformation = true,
            poseAvailableListener = poseAvailableListener
        )

        val attitudeCollector: AttitudeAccelerometerAndGyroscopeSyncedSensorCollector? =
            estimator.getPrivateProperty("attitudeCollector")
        requireNotNull(attitudeCollector)
        val listener = attitudeCollector.measurementListener
        requireNotNull(listener)

        val attitudeProcessor: AttitudeECEFAbsolutePoseProcessor? =
            estimator.getPrivateProperty("attitudeProcessor")
        requireNotNull(attitudeProcessor)
        val attitudeProcessorSpy = spyk(attitudeProcessor)
        every { attitudeProcessorSpy.process(any()) }.returns(true)
        val poseTransformation = EuclideanTransformation3D()
        every { attitudeProcessorSpy.poseTransformation }.returns(poseTransformation)
        val currentEcefFrame = ECEFFrame()
        every { attitudeProcessorSpy.currentEcefFrame }.returns(currentEcefFrame)
        val previousEcefFrame = ECEFFrame()
        every { attitudeProcessorSpy.previousEcefFrame }.returns(previousEcefFrame)
        val initialEcefFrame = ECEFFrame()
        every { attitudeProcessorSpy.initialEcefFrame }.returns(initialEcefFrame)
        estimator.setPrivateProperty("attitudeProcessor", attitudeProcessorSpy)

        // notify measurement
        val timestamp = System.nanoTime()
        val measurement =
            AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement(timestamp = timestamp)
        listener.onMeasurement(attitudeCollector, measurement)

        // check
        verify(exactly = 1) { attitudeProcessorSpy.process(measurement) }
        verify(exactly = 1) { attitudeProcessorSpy.poseTransformation }
        verify(exactly = 1) { attitudeProcessorSpy.currentEcefFrame }
        verify(exactly = 1) { attitudeProcessorSpy.previousEcefFrame }
        verify(exactly = 1) { attitudeProcessorSpy.initialEcefFrame }
        verify(exactly = 1) {
            poseAvailableListener.onPoseAvailable(
                estimator,
                currentEcefFrame,
                previousEcefFrame,
                initialEcefFrame,
                timestamp,
                poseTransformation
            )
        }
    }

    private fun getLocation(): Location {
        val randomizer = UniformRandomizer()
        val latitudeDegrees = randomizer.nextDouble(
            MIN_LATITUDE_DEGREES,
            MAX_LATITUDE_DEGREES
        )
        val longitudeDegrees = randomizer.nextDouble(
            MIN_LONGITUDE_DEGREES,
            MAX_LONGITUDE_DEGREES
        )
        val height = randomizer.nextDouble(
            MIN_HEIGHT,
            MAX_HEIGHT
        )

        every { location.latitude }.returns(latitudeDegrees)
        every { location.longitude }.returns(longitudeDegrees)
        every { location.altitude }.returns(height)

        return location
    }

    private companion object {
        const val MIN_LATITUDE_DEGREES = -90.0
        const val MAX_LATITUDE_DEGREES = 90.0

        const val MIN_LONGITUDE_DEGREES = -180.0
        const val MAX_LONGITUDE_DEGREES = 180.0

        const val MIN_HEIGHT = -100.0
        const val MAX_HEIGHT = 4000.0

        const val TIME_INTERVAL = 0.02
    }
}