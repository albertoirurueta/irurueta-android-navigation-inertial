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
import android.hardware.Sensor
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.os.Handler
import android.os.SystemClock
import com.irurueta.android.navigation.inertial.calibration.AccelerometerCalibration
import com.irurueta.android.navigation.inertial.calibration.CalibrationResult
import com.irurueta.android.navigation.inertial.calibration.MagnetometerCalibration
import com.irurueta.android.navigation.inertial.calibration.noise.SensorNoiseProfile
import com.irurueta.android.navigation.inertial.collectors.AccelerometerAndGyroscopeSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.AttitudeAccelerometerAndGyroscopeSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.SensorDelay
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerAndGyroscopeSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerGyroscopeAndMagnetometerSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorType
import com.irurueta.android.navigation.inertial.estimators.pose.LocalPoseEstimator.AttitudeSource
import com.irurueta.android.navigation.inertial.processors.attitude.AttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.attitude.ComplementaryAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.attitude.KalmanAbsoluteAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.HistoricMapPosition
import com.irurueta.android.navigation.inertial.processors.external.HistoricPositionStatus
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.processors.pose.zupt.StationarityDetectorSettings
import com.irurueta.android.navigation.inertial.processors.uncertainty.AttitudeCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.AttitudeErrorFrame
import com.irurueta.android.navigation.inertial.processors.uncertainty.ConfidenceFactor
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionFrame
import com.irurueta.android.navigation.inertial.releaseMocks
import com.irurueta.android.navigation.inertial.simulation.SensorFrame
import com.irurueta.android.testutils.getPrivateProperty
import com.irurueta.android.testutils.setPrivateProperty
import com.irurueta.android.navigation.inertial.toNEDPosition
import com.irurueta.geometry.EuclideanTransformation3D
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.ECEFFrame
import com.irurueta.navigation.frames.NEDFrame
import com.irurueta.navigation.frames.NEDVelocity
import com.irurueta.navigation.inertial.wmm.WMMEarthMagneticFluxDensityEstimator
import com.irurueta.navigation.inertial.wmm.WorldMagneticModel
import io.mockk.every
import io.mockk.impl.annotations.MockK
import io.mockk.junit4.MockKRule
import io.mockk.mockk
import io.mockk.mockkStatic
import io.mockk.spyk
import io.mockk.verify
import org.junit.AfterClass
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNotSame
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Ignore
import org.junit.Rule
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import java.util.Date
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

@RunWith(RobolectricTestRunner::class)
class LocalPoseEstimatorTest {

    @get:Rule
    val mockkRule = MockKRule(this)

    @MockK
    private lateinit var context: Context

    @Test
    fun constructor_whenRequiredProperties_setsDefaultValues() {
        val estimator = LocalPoseEstimator(context)

        assertSame(context, estimator.context)
        assertNull(estimator.initialLocation)
        assertEquals(NEDVelocity(), estimator.initialVelocity)
        assertEquals(SensorDelay.FASTEST, estimator.sensorDelay)
        assertEquals(AttitudeSource.ROTATION_VECTOR, estimator.attitudeSource)
        assertEquals(
            AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED,
            estimator.accelerometerSensorType
        )
        assertEquals(GyroscopeSensorType.GYROSCOPE_UNCALIBRATED, estimator.gyroscopeSensorType)
        assertEquals(
            MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED,
            estimator.magnetometerSensorType
        )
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
        assertTrue(estimator.useWorldMagneticModel)
        assertEquals(0.0, estimator.rotationVectorDeclination, 0.0)
        assertNull(estimator.worldMagneticModel)
        assertNull(estimator.timestamp)
        assertEquals(PoseFilterSettings(), estimator.poseFilterSettings)
        // without a location the detector expects the gravity the mechanisation removes
        assertEquals(
            StationarityDetectorSettings(gravityNorm = LocalPoseProcessor.STANDARD_GRAVITY),
            estimator.stationarityDetectorSettings
        )
        assertTrue(estimator.isFilterEnabled)
        assertFalse(estimator.isStationary)
        assertEquals(0.0, estimator.stationarityConfidence, 0.0)
        assertEquals(
            sqrt(3.0) * PoseFilterSettings.DEFAULT_INITIAL_POSITION_STANDARD_DEVIATION,
            estimator.positionStandardDeviation,
            ABSOLUTE_ERROR
        )
        assertEquals(
            sqrt(3.0) * PoseFilterSettings.DEFAULT_INITIAL_VELOCITY_STANDARD_DEVIATION,
            estimator.velocityStandardDeviation,
            ABSOLUTE_ERROR
        )
        assertNull(estimator.poseAvailableListener)
        assertNull(estimator.accuracyChangedListener)
        assertEquals(0.0, estimator.timeIntervalSeconds, 0.0)
        assertFalse(estimator.running)

        val velocity = DoubleArray(3)
        estimator.getVelocity(velocity)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), velocity, 0.0)

        val deviations = DoubleArray(3)
        assertTrue(estimator.getPositionStandardDeviations(deviations))
        assertArrayEquals(
            DoubleArray(3) { PoseFilterSettings.DEFAULT_INITIAL_POSITION_STANDARD_DEVIATION },
            deviations,
            ABSOLUTE_ERROR
        )
        assertTrue(estimator.getVelocityStandardDeviations(deviations))
        assertArrayEquals(
            DoubleArray(3) { PoseFilterSettings.DEFAULT_INITIAL_VELOCITY_STANDARD_DEVIATION },
            deviations,
            ABSOLUTE_ERROR
        )
        val bias = doubleArrayOf(1.0, 1.0, 1.0)
        estimator.getAccelerometerBias(bias)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), bias, 0.0)
        bias.fill(1.0)
        estimator.getGyroscopeBias(bias)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), bias, 0.0)
    }

    @Test
    fun constructor_whenRotationVector_buildsOnlyRotationVectorPipeline() {
        val location = createLocation()
        val initialVelocity = NEDVelocity(1.0, 2.0, 3.0)
        val estimator = LocalPoseEstimator(
            context,
            location,
            initialVelocity,
            SensorDelay.GAME,
            AttitudeSource.ROTATION_VECTOR,
            AccelerometerSensorType.ACCELEROMETER,
            GyroscopeSensorType.GYROSCOPE
        )

        assertEquals(initialVelocity, estimator.initialVelocity)
        assertEquals(SensorDelay.GAME, estimator.sensorDelay)

        val collector = requireNotNull(estimator.rotationVectorCollector())
        assertEquals(AttitudeSensorType.ABSOLUTE_ATTITUDE, collector.attitudeSensorType)
        assertEquals(AccelerometerSensorType.ACCELEROMETER, collector.accelerometerSensorType)
        assertEquals(GyroscopeSensorType.GYROSCOPE, collector.gyroscopeSensorType)
        assertEquals(SensorDelay.GAME, collector.attitudeSensorDelay)
        assertEquals(SensorDelay.GAME, collector.accelerometerSensorDelay)
        assertEquals(SensorDelay.GAME, collector.gyroscopeSensorDelay)
        assertNotNull(collector.measurementListener)
        assertNotNull(collector.accuracyChangedListener)

        assertNull(estimator.fusedCollector())
        assertNotNull(estimator.rotationVectorProcessor())
        assertNull(estimator.complementaryProcessor())
        assertNull(estimator.kalmanProcessor())
    }

    @Test
    fun constructor_whenComplementary_buildsOnlyFusedPipelineWithComplementaryProcessor() {
        val location = createLocation()
        val worldMagneticModel = WorldMagneticModel()
        val timestamp = Date()
        val estimator = LocalPoseEstimator(
            context,
            location,
            sensorDelay = SensorDelay.UI,
            attitudeSource = AttitudeSource.COMPLEMENTARY,
            accelerometerSensorType = AccelerometerSensorType.ACCELEROMETER,
            gyroscopeSensorType = GyroscopeSensorType.GYROSCOPE,
            magnetometerSensorType = MagnetometerSensorType.MAGNETOMETER,
            tiltTimeConstant = 2.0,
            headingTimeConstant = 8.0,
            stepType = ComplementaryAttitudeProcessor.StepType.EULER,
            accelerationGate = 0.5,
            magnetometerNormTolerance = 0.2,
            useWorldMagneticModel = true,
            worldMagneticModel = worldMagneticModel,
            timestamp = timestamp
        )

        assertEquals(2.0, estimator.tiltTimeConstant, 0.0)
        assertEquals(8.0, estimator.headingTimeConstant, 0.0)
        assertEquals(ComplementaryAttitudeProcessor.StepType.EULER, estimator.stepType)
        assertEquals(0.5, estimator.accelerationGate, 0.0)
        assertEquals(0.2, estimator.magnetometerNormTolerance, 0.0)
        assertTrue(estimator.useWorldMagneticModel)
        assertSame(worldMagneticModel, estimator.worldMagneticModel)
        assertSame(timestamp, estimator.timestamp)

        val collector = requireNotNull(estimator.fusedCollector())
        assertEquals(AccelerometerSensorType.ACCELEROMETER, collector.accelerometerSensorType)
        assertEquals(GyroscopeSensorType.GYROSCOPE, collector.gyroscopeSensorType)
        assertEquals(MagnetometerSensorType.MAGNETOMETER, collector.magnetometerSensorType)
        assertEquals(SensorDelay.UI, collector.accelerometerSensorDelay)
        assertEquals(SensorDelay.UI, collector.gyroscopeSensorDelay)
        assertEquals(SensorDelay.UI, collector.magnetometerSensorDelay)
        assertNotNull(collector.measurementListener)
        assertNotNull(collector.accuracyChangedListener)

        val processor = requireNotNull(estimator.complementaryProcessor())
        assertEquals(ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING, processor.mode)
        assertEquals(2.0, processor.tiltTimeConstant, 0.0)
        assertEquals(8.0, processor.headingTimeConstant, 0.0)
        assertEquals(ComplementaryAttitudeProcessor.StepType.EULER, processor.stepType)
        assertEquals(0.5, processor.accelerationGate, 0.0)
        assertEquals(0.2, processor.magnetometerNormTolerance, 0.0)
        assertTrue(processor.useWorldMagneticModel)
        assertSame(worldMagneticModel, processor.worldMagneticModel)
        assertSame(timestamp, processor.currentDate)

        assertNull(estimator.rotationVectorCollector())
        assertNull(estimator.rotationVectorProcessor())
        assertNull(estimator.kalmanProcessor())
    }

    @Test
    fun constructor_whenKalman_buildsOnlyFusedPipelineWithKalmanProcessor() {
        val location = createLocation()
        val worldMagneticModel = WorldMagneticModel()
        val timestamp = Date()
        val estimator = LocalPoseEstimator(
            context,
            location,
            attitudeSource = AttitudeSource.KALMAN,
            useWorldMagneticModel = true,
            worldMagneticModel = worldMagneticModel,
            timestamp = timestamp
        )

        assertNotNull(estimator.fusedCollector())

        val processor = requireNotNull(estimator.kalmanProcessor())
        assertTrue(processor.useMagnetometer)
        assertFalse(processor.computeExternalAcceleration)
        assertFalse(processor.computeEulerAngles)
        assertFalse(processor.computeCovariances)
        assertFalse(processor.computeEulerAnglesCovariance)
        assertTrue(processor.useWorldMagneticModel)
        assertSame(worldMagneticModel, processor.worldMagneticModel)
        assertSame(timestamp, processor.currentDate)

        assertNull(estimator.rotationVectorCollector())
        assertNull(estimator.rotationVectorProcessor())
        assertNull(estimator.complementaryProcessor())
    }

    @Test
    fun constructor_whenKalmanAndDefaultMagneticModel_doesNotUseWorldMagneticModel() {
        val estimator = LocalPoseEstimator(context, attitudeSource = AttitudeSource.KALMAN)

        val processor = requireNotNull(estimator.kalmanProcessor())
        assertFalse(processor.useWorldMagneticModel)
        assertNull(processor.worldMagneticModel)
        assertNull(processor.location)
    }

    @Test
    fun constructor_whenFilterAndDetectorSettings_configuresPoseProcessor() {
        val filterSettings = PoseFilterSettings(
            accelerometerNoisePsd = 2e-5,
            zeroPositionDisplacementUpdateEnabled = true
        )
        val detectorSettings = StationarityDetectorSettings(
            gravityNorm = 9.81,
            windowNanoseconds = 400_000_000L
        )

        for (source in AttitudeSource.entries) {
            val estimator = LocalPoseEstimator(
                context,
                createLocation(),
                attitudeSource = source,
                poseFilterSettings = filterSettings,
                stationarityDetectorSettings = detectorSettings
            )

            assertSame(filterSettings, estimator.poseFilterSettings)
            assertTrue(estimator.isFilterEnabled)
            val processor = estimator.poseProcessor()
            assertSame(filterSettings, processor.filterSettings)
            assertTrue(processor.isFilterEnabled)
            // settings that bring their own gravity are used as given, location or not
            assertSame(detectorSettings, processor.stationarityDetectorSettings)
            assertSame(detectorSettings, estimator.stationarityDetectorSettings)
        }
    }

    @Test
    fun constructor_whenLocationAndDetectorSettingsWithoutGravity_givesDetectorCopyOfLocation() {
        val location = createLocation()
        val detectorSettings = StationarityDetectorSettings(hysteresisRatio = 3.0)

        for (source in AttitudeSource.entries) {
            val estimator = LocalPoseEstimator(
                context,
                location,
                attitudeSource = source,
                stationarityDetectorSettings = detectorSettings
            )

            val effective = estimator.stationarityDetectorSettings
            assertSame(effective, estimator.poseProcessor().stationarityDetectorSettings)
            assertNull(effective.gravityNorm)
            val detectorLocation = requireNotNull(effective.location)
            assertNotSame(location, detectorLocation)
            assertNotSame(estimator.poseProcessor().initialLocation, detectorLocation)
            assertLocation(detectorLocation)
            // nothing else changes, and the settings of the caller are left untouched
            assertEquals(detectorSettings, effective.copy(location = null))
            assertNull(detectorSettings.location)
        }
    }

    @Test
    fun constructor_whenDetectorSettingsWithLocation_keepsTheirLocation() {
        val detectorLocation = Location("detector").apply {
            latitude = 10.0
            longitude = 20.0
            altitude = 30.0
        }
        val detectorSettings = StationarityDetectorSettings(location = detectorLocation)

        val estimator = LocalPoseEstimator(
            context,
            createLocation(),
            stationarityDetectorSettings = detectorSettings
        )

        assertSame(detectorSettings, estimator.stationarityDetectorSettings)
        assertSame(detectorLocation, estimator.stationarityDetectorSettings.location)
    }

    @Test
    fun constructor_whenNoFilterSettings_runsPlainMechanisation() {
        for (source in AttitudeSource.entries) {
            val estimator = LocalPoseEstimator(
                context,
                initialVelocity = NEDVelocity(REST_VELOCITY, 0.0, 0.0),
                attitudeSource = source,
                poseFilterSettings = null
            )

            assertNull(estimator.poseFilterSettings)
            assertFalse(estimator.isFilterEnabled)
            assertFalse(estimator.poseProcessor().isFilterEnabled)

            feed(estimator, 0.0)

            // at rest nothing is detected and nothing corrects the wrong initial velocity
            assertFalse(estimator.isStationary)
            assertEquals(0.0, estimator.stationarityConfidence, 0.0)
            assertTrue(estimator.positionStandardDeviation.isNaN())
            assertTrue(estimator.velocityStandardDeviation.isNaN())
            val values = doubleArrayOf(1.0, 2.0, 3.0)
            assertFalse(estimator.getPositionStandardDeviations(values))
            assertFalse(estimator.getVelocityStandardDeviations(values))
            assertArrayEquals(doubleArrayOf(1.0, 2.0, 3.0), values, 0.0)
            estimator.getAccelerometerBias(values)
            assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), values, 0.0)
            values.fill(1.0)
            estimator.getGyroscopeBias(values)
            assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), values, 0.0)
            val velocity = DoubleArray(3)
            estimator.getVelocity(velocity)
            assertEquals(REST_VELOCITY, norm(velocity), SMALL_ERROR)
        }
    }

    @Test
    fun constructor_whenComplementaryAndInvalidTuning_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException::class.java) {
            LocalPoseEstimator(
                context,
                attitudeSource = AttitudeSource.COMPLEMENTARY,
                tiltTimeConstant = 0.0
            )
        }
        assertThrows(IllegalArgumentException::class.java) {
            LocalPoseEstimator(
                context,
                attitudeSource = AttitudeSource.COMPLEMENTARY,
                headingTimeConstant = -1.0
            )
        }
        assertThrows(IllegalArgumentException::class.java) {
            LocalPoseEstimator(
                context,
                attitudeSource = AttitudeSource.COMPLEMENTARY,
                accelerationGate = 0.0
            )
        }
        assertThrows(IllegalArgumentException::class.java) {
            LocalPoseEstimator(
                context,
                attitudeSource = AttitudeSource.COMPLEMENTARY,
                magnetometerNormTolerance = 0.0
            )
        }
    }

    @Test
    fun constructor_whenLocation_givesEveryProcessorItsOwnCopy() {
        for (source in AttitudeSource.entries) {
            val location = createLocation()
            val estimator = LocalPoseEstimator(context, location, attitudeSource = source)

            val poseLocation = requireNotNull(estimator.poseProcessor().initialLocation)
            assertNotSame(location, poseLocation)
            assertLocation(poseLocation)

            val exposed = requireNotNull(estimator.initialLocation)
            assertNotSame(location, exposed)
            assertNotSame(poseLocation, exposed)
            assertLocation(exposed)

            val attitudeLocation = when (source) {
                AttitudeSource.ROTATION_VECTOR -> null
                AttitudeSource.COMPLEMENTARY -> estimator.complementaryProcessor()?.location
                AttitudeSource.KALMAN -> estimator.kalmanProcessor()?.location
            }
            if (source != AttitudeSource.ROTATION_VECTOR) {
                assertNotSame(location, attitudeLocation)
                assertNotSame(poseLocation, attitudeLocation)
                assertLocation(requireNotNull(attitudeLocation))
            }
        }
    }

    @Test
    fun initialLocation_whenReturnedCopyIsModified_doesNotAffectEstimator() {
        val estimator = LocalPoseEstimator(context, createLocation())

        requireNotNull(estimator.initialLocation).latitude = 10.0

        assertLocation(requireNotNull(estimator.initialLocation))
    }

    @Test
    fun getNedFrame_whenNoLocation_returnsFalse() {
        val estimator = LocalPoseEstimator(context)
        val frame = NEDFrame()

        assertFalse(estimator.getNedFrame(frame))

        assertEquals(NEDFrame(), frame)
    }

    @Test
    fun getEcefFrame_whenNoLocation_returnsFalse() {
        val estimator = LocalPoseEstimator(context)

        assertFalse(estimator.getEcefFrame(ECEFFrame()))
    }

    @Test
    fun getNedFrame_whenLocation_returnsInitialLocation() {
        val estimator = LocalPoseEstimator(context, createLocation())
        val frame = NEDFrame()

        assertTrue(estimator.getNedFrame(frame))
        assertTrue(estimator.getEcefFrame(ECEFFrame()))

        assertEquals(Math.toRadians(LATITUDE_DEGREES), frame.latitude, ANGLE_ERROR)
        assertEquals(Math.toRadians(LONGITUDE_DEGREES), frame.longitude, ANGLE_ERROR)
        assertEquals(HEIGHT, frame.height, HEIGHT_ERROR)
    }

    @Test
    fun getters_whenWrongLength_throwIllegalArgumentException() {
        val estimator = LocalPoseEstimator(context)

        assertThrows(IllegalArgumentException::class.java) {
            estimator.getPositionStandardDeviations(DoubleArray(2))
        }
        assertThrows(IllegalArgumentException::class.java) {
            estimator.getVelocityStandardDeviations(DoubleArray(4))
        }
        assertThrows(IllegalArgumentException::class.java) {
            estimator.getAccelerometerBias(DoubleArray(2))
        }
        assertThrows(IllegalArgumentException::class.java) {
            estimator.getGyroscopeBias(DoubleArray(4))
        }
    }

    @Test
    fun getVelocity_whenWrongLength_throwsIllegalArgumentException() {
        val estimator = LocalPoseEstimator(context)

        assertThrows(IllegalArgumentException::class.java) {
            estimator.getVelocity(DoubleArray(2))
        }
    }

    @Test
    fun start_whenRunning_throwsIllegalStateException() {
        for (source in AttitudeSource.entries) {
            val estimator = LocalPoseEstimator(context, attitudeSource = source)
            spyCollector(estimator, true)
            assertTrue(estimator.start(START_TIMESTAMP))

            assertThrows(IllegalStateException::class.java) { estimator.start(START_TIMESTAMP) }
        }
    }

    @Test
    fun start_whenDefaultTimestamp_usesElapsedRealtime() {
        mockkStatic(SystemClock::class) {
            every { SystemClock.elapsedRealtimeNanos() }.returns(START_TIMESTAMP)

            val estimator = LocalPoseEstimator(context)
            val collector = spyCollector(estimator, true)

            assertTrue(estimator.start())

            verify(exactly = 1) { collector.start(START_TIMESTAMP) }
        }
    }

    @Test
    fun start_whenCollectorStartResult_setsRunningAccordingly() {
        for (source in AttitudeSource.entries) {
            for (succeeds in listOf(true, false)) {
                val estimator = LocalPoseEstimator(context, attitudeSource = source)
                val collector = spyCollector(estimator, succeeds)

                assertEquals(succeeds, estimator.start(START_TIMESTAMP))

                assertEquals(succeeds, estimator.running)
                verify(exactly = 1) { collector.start(START_TIMESTAMP) }
            }
        }
    }

    @Test
    fun start_resetsPoseAndAttitudeProcessors() {
        for (source in AttitudeSource.entries) {
            val estimator = LocalPoseEstimator(context, attitudeSource = source)
            spyCollector(estimator, true)
            val poseProcessor = spyk(estimator.poseProcessor())
            estimator.setPrivateProperty("poseProcessor", poseProcessor)
            val complementary = estimator.complementaryProcessor()?.let { spyk(it) }
            if (complementary != null) {
                estimator.setPrivateProperty("complementaryProcessor", complementary)
            }
            val kalman = estimator.kalmanProcessor()?.let { spyk(it) }
            if (kalman != null) {
                estimator.setPrivateProperty("kalmanProcessor", kalman)
            }

            assertTrue(estimator.start(START_TIMESTAMP))

            verify(exactly = 1) { poseProcessor.reset() }
            if (complementary != null) {
                verify(exactly = 1) { complementary.reset() }
            }
            if (kalman != null) {
                verify(exactly = 1) { kalman.reset() }
            }
        }
    }

    @Test
    fun start_whenStationary_resetsDriftFilterAndDetector() {
        for (source in AttitudeSource.entries) {
            val estimator = LocalPoseEstimator(context, attitudeSource = source)
            spyCollector(estimator, true)
            val initialDeviation = estimator.positionStandardDeviation

            assertTrue(estimator.start(START_TIMESTAMP))
            feed(estimator, 0.0)
            assertTrue(estimator.isStationary)
            assertTrue(estimator.stationarityConfidence > 0.0)
            assertTrue(abs(estimator.positionStandardDeviation - initialDeviation) > SMALL_ERROR)
            estimator.stop()

            assertTrue(estimator.start(RESTART_TIMESTAMP))

            assertFalse(estimator.isStationary)
            assertEquals(0.0, estimator.stationarityConfidence, 0.0)
            assertEquals(initialDeviation, estimator.positionStandardDeviation, ABSOLUTE_ERROR)
            val bias = DoubleArray(3)
            estimator.getAccelerometerBias(bias)
            assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), bias, 0.0)
            estimator.getGyroscopeBias(bias)
            assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), bias, 0.0)
        }
    }

    @Test
    fun stop_stopsCollectorAndClearsRunning() {
        for (source in AttitudeSource.entries) {
            val estimator = LocalPoseEstimator(context, attitudeSource = source)
            val collector = spyCollector(estimator, true)
            assertTrue(estimator.start(START_TIMESTAMP))

            estimator.stop()

            assertFalse(estimator.running)
            verify(exactly = 1) { collector.stop() }
        }
    }

    @Test
    fun accuracyChanged_whenNoListener_makesNoAction() {
        for (source in AttitudeSource.entries) {
            val estimator = LocalPoseEstimator(context, attitudeSource = source)

            estimator.notifyAccuracy(SensorType.GYROSCOPE_UNCALIBRATED, SensorAccuracy.LOW)
        }
    }

    @Test
    fun accuracyChanged_whenListener_forwardsSensorTypeAndAccuracy() {
        for (source in AttitudeSource.entries) {
            val received = ArrayList<Pair<SensorType, SensorAccuracy?>>()
            var notifier: LocalPoseEstimator? = null
            val estimator = LocalPoseEstimator(
                context,
                attitudeSource = source,
                accuracyChangedListener = { e, type, accuracy ->
                    notifier = e
                    received.add(Pair(type, accuracy))
                }
            )

            estimator.notifyAccuracy(SensorType.GYROSCOPE_UNCALIBRATED, SensorAccuracy.LOW)
            estimator.notifyAccuracy(SensorType.ACCELEROMETER_UNCALIBRATED, SensorAccuracy.HIGH)

            assertSame(estimator, notifier)
            assertEquals(
                listOf(
                    Pair(SensorType.GYROSCOPE_UNCALIBRATED, SensorAccuracy.LOW),
                    Pair(SensorType.ACCELEROMETER_UNCALIBRATED, SensorAccuracy.HIGH)
                ),
                received
            )
        }
    }

    @Test
    fun constructor_whenRotationVectorAndLocation_evaluatesDeclinationOnlyIfRequested() {
        val date = Date(WMM_TIME_MILLIS)
        val position = createLocation().toNEDPosition()
        val expected = WMMEarthMagneticFluxDensityEstimator()
            .getDeclination(position.latitude, position.longitude, position.height, date)
        assertTrue(abs(expected) > 0.0)

        val estimator = LocalPoseEstimator(context, createLocation(), timestamp = date)
        assertEquals(expected, estimator.rotationVectorDeclination, 0.0)

        // disabled, or a fused source (which applies the declination itself)
        assertEquals(
            0.0,
            LocalPoseEstimator(
                context, createLocation(), useWorldMagneticModel = false, timestamp = date
            ).rotationVectorDeclination,
            0.0
        )
        assertEquals(
            0.0,
            LocalPoseEstimator(
                context,
                createLocation(),
                attitudeSource = AttitudeSource.COMPLEMENTARY,
                timestamp = date
            ).rotationVectorDeclination,
            0.0
        )
    }

    @Test
    fun constructor_whenFusedSourceAndLocation_usesWorldMagneticModelByDefault() {
        for (source in listOf(AttitudeSource.COMPLEMENTARY, AttitudeSource.KALMAN)) {
            val estimator = LocalPoseEstimator(context, createLocation(), attitudeSource = source)
            val used = estimator.complementaryProcessor()?.useWorldMagneticModel
                ?: estimator.kalmanProcessor()?.useWorldMagneticModel
            assertEquals(true, used)
        }
    }

    @Test
    fun measurement_whenRotationVectorAndLocation_refersAbsoluteFramesToTrueNorth() {
        val date = Date(WMM_TIME_MILLIS)
        val measurements = (0 until SAMPLES).map {
            rotationVectorMeasurement(timestamp(it), FLAT_ATTITUDE, flatForce(ACCELERATION))
        }
        // plain mechanisation: the noise-free constant acceleration that makes the pose drift
        // is taken as rest by the stationarity detector, see
        // measurement_whenConstantAcceleration_isNotStationary
        val trueNorth = LocalPoseEstimator(
            context, createLocation(), timestamp = date, poseFilterSettings = null
        )
        val magneticNorth = LocalPoseEstimator(
            context,
            createLocation(),
            useWorldMagneticModel = false,
            timestamp = date,
            poseFilterSettings = null
        )
        feedRotationVector(trueNorth, measurements)
        feedRotationVector(magneticNorth, measurements)

        // the pose relative to the start does not depend on the declination
        val relative = trueNorth.poseProcessor().poseTransformation.translation
        val relativeMagnetic = magneticNorth.poseProcessor().poseTransformation.translation
        for (i in relative.indices) {
            assertEquals(relativeMagnetic[i], relative[i], ABSOLUTE_ERROR)
        }

        // the displacement in local NED is rotated about the vertical by the declination
        val ned = DoubleArray(3)
        val nedMagnetic = DoubleArray(3)
        trueNorth.poseProcessor().getNedDisplacement(ned)
        magneticNorth.poseProcessor().getNedDisplacement(nedMagnetic)
        val declination = trueNorth.rotationVectorDeclination
        assertTrue(norm(nedMagnetic) > MIN_DRIFT)
        assertEquals(
            cos(declination) * nedMagnetic[0] - sin(declination) * nedMagnetic[1],
            ned[0],
            ABSOLUTE_ERROR
        )
        assertEquals(
            sin(declination) * nedMagnetic[0] + cos(declination) * nedMagnetic[1],
            ned[1],
            ABSOLUTE_ERROR
        )
        assertEquals(nedMagnetic[2], ned[2], ABSOLUTE_ERROR)
    }

    @Test
    fun measurement_whenRotationVector_integratesWithRotationVectorAttitude() {
        val poses = ArrayList<Pose>()
        var notifier: LocalPoseEstimator? = null
        // plain mechanisation: the noise-free constant acceleration that makes the pose drift
        // is taken as rest by the stationarity detector, see
        // measurement_whenConstantAcceleration_isNotStationary. The drift filter of this source
        // is covered by measurement_whenAtRest_detectsStationarityAndAppliesZeroVelocityUpdates
        val estimator = LocalPoseEstimator(
            context,
            poseFilterSettings = null,
            poseAvailableListener = { e, timestamp, transformation ->
                notifier = e
                poses.add(Pose(timestamp, transformation))
            }
        )
        val measurements = (0 until SAMPLES).map {
            rotationVectorMeasurement(timestamp(it), TILTED_ATTITUDE, tiltedForce(ACCELERATION))
        }

        feedRotationVector(estimator, measurements)

        // reference: the same samples through the processors the source must use
        val attitudeProcessor = AttitudeProcessor()
        val poseProcessor = LocalPoseProcessor()
        val expected = ArrayList<Pose>()
        for (measurement in measurements) {
            val attitude =
                attitudeProcessor.process(requireNotNull(measurement.attitudeMeasurement))
            val accelerometer = requireNotNull(measurement.accelerometerMeasurement)
            if (poseProcessor.process(attitude, accelerometer, measurement.timestamp)) {
                expected.add(Pose(measurement.timestamp, poseProcessor.poseTransformation))
            }
        }

        assertSame(estimator, notifier)
        // the first sample only initialises the pose
        assertEquals(SAMPLES - 1, poses.size)
        assertPosesEqual(expected, poses)
        assertTrue(poses.last().translationNorm() > MIN_DRIFT)
        assertEquals(INTERVAL_SECONDS, estimator.timeIntervalSeconds, ABSOLUTE_ERROR)

        val velocity = DoubleArray(3)
        estimator.getVelocity(velocity)
        val expectedVelocity = DoubleArray(3)
        poseProcessor.getVelocity(expectedVelocity)
        assertArrayEquals(expectedVelocity, velocity, ABSOLUTE_ERROR)
        assertTrue(norm(velocity) > MIN_DRIFT)
    }

    @Test
    fun measurement_whenComplementary_integratesWithComplementaryAttitude() {
        val poses = ArrayList<Pose>()
        val estimator = LocalPoseEstimator(
            context,
            attitudeSource = AttitudeSource.COMPLEMENTARY,
            poseAvailableListener = { _, timestamp, transformation ->
                poses.add(Pose(timestamp, transformation))
            }
        )
        val measurements = fusedMeasurements(ACCELERATION)

        feedFused(estimator, measurements)

        val attitudeProcessor =
            ComplementaryAttitudeProcessor(ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING)
        val poseProcessor = LocalPoseProcessor(filterSettings = PoseFilterSettings())
        val expected = ArrayList<Pose>()
        for (measurement in measurements) {
            if (!attitudeProcessor.process(measurement)) {
                continue
            }
            val accelerometer = requireNotNull(measurement.accelerometerMeasurement)
            if (poseProcessor.process(
                    attitudeProcessor.fusedAttitude,
                    accelerometer,
                    requireNotNull(measurement.gyroscopeMeasurement),
                    measurement.timestamp
                )
            ) {
                expected.add(Pose(measurement.timestamp, poseProcessor.poseTransformation))
            }
        }

        assertTrue(poses.isNotEmpty())
        assertPosesEqual(expected, poses)
    }

    @Test
    fun measurement_whenKalman_integratesWithKalmanAttitude() {
        val poses = ArrayList<Pose>()
        val estimator = LocalPoseEstimator(
            context,
            attitudeSource = AttitudeSource.KALMAN,
            poseAvailableListener = { _, timestamp, transformation ->
                poses.add(Pose(timestamp, transformation))
            }
        )
        val measurements = fusedMeasurements(ACCELERATION)

        feedFused(estimator, measurements)

        val attitudeProcessor = KalmanAbsoluteAttitudeProcessor(
            computeExternalAcceleration = false,
            computeEulerAngles = false,
            computeCovariances = false,
            computeEulerAnglesCovariance = false
        )
        attitudeProcessor.useWorldMagneticModel = false
        val poseProcessor = LocalPoseProcessor(filterSettings = PoseFilterSettings())
        val expected = ArrayList<Pose>()
        for (measurement in measurements) {
            if (!attitudeProcessor.process(measurement)) {
                continue
            }
            val accelerometer = requireNotNull(measurement.accelerometerMeasurement)
            if (poseProcessor.process(
                    attitudeProcessor.bodyAttitude,
                    accelerometer,
                    requireNotNull(measurement.gyroscopeMeasurement),
                    measurement.timestamp
                )
            ) {
                expected.add(Pose(measurement.timestamp, poseProcessor.poseTransformation))
            }
        }

        assertTrue(poses.isNotEmpty())
        assertPosesEqual(expected, poses)
    }

    @Test
    fun measurement_whenNoListener_stillUpdatesPose() {
        for (source in AttitudeSource.entries) {
            val estimator = LocalPoseEstimator(context, attitudeSource = source)

            feed(estimator, ACCELERATION)

            assertEquals(INTERVAL_SECONDS, estimator.timeIntervalSeconds, ABSOLUTE_ERROR)
        }
    }

    @Test
    fun measurement_whenIncomplete_isIgnored() {
        var notifications = 0
        val rotationVectorEstimator =
            LocalPoseEstimator(context, poseAvailableListener = { _, _, _ -> notifications++ })
        val complete = rotationVectorMeasurement(START_TIMESTAMP, FLAT_ATTITUDE, flatForce(0.0))
        feedRotationVector(
            rotationVectorEstimator,
            listOf(
                AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement(
                    null,
                    complete.accelerometerMeasurement,
                    complete.gyroscopeMeasurement,
                    timestamp(0)
                ),
                AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement(
                    complete.attitudeMeasurement,
                    null,
                    complete.gyroscopeMeasurement,
                    timestamp(1)
                )
            )
        )

        val fusedEstimator = LocalPoseEstimator(
            context,
            attitudeSource = AttitudeSource.COMPLEMENTARY,
            poseAvailableListener = { _, _, _ -> notifications++ }
        )
        val fused = fusedMeasurements(0.0)
        feedFused(
            fusedEstimator,
            listOf(
                AccelerometerGyroscopeAndMagnetometerSyncedSensorMeasurement(
                    null,
                    fused[0].gyroscopeMeasurement,
                    fused[0].magnetometerMeasurement,
                    timestamp(0)
                ),
                // without gyroscope the attitude filter has no attitude
                AccelerometerGyroscopeAndMagnetometerSyncedSensorMeasurement(
                    fused[1].accelerometerMeasurement,
                    null,
                    fused[1].magnetometerMeasurement,
                    timestamp(1)
                )
            )
        )

        assertEquals(0, notifications)
        assertEquals(0.0, rotationVectorEstimator.timeIntervalSeconds, 0.0)
        assertEquals(0.0, fusedEstimator.timeIntervalSeconds, 0.0)
    }

    @Test
    fun measurement_whenAtRest_detectsStationarityAndAppliesZeroVelocityUpdates() {
        for (source in AttitudeSource.entries) {
            // the device is at rest but the estimator is told it moves: only a zero-velocity
            // update can remove that velocity
            val initialVelocity = NEDVelocity(REST_VELOCITY, 0.0, 0.0)
            var stationaryNotifications = 0
            val estimator = LocalPoseEstimator(
                context,
                initialVelocity = initialVelocity,
                attitudeSource = source,
                poseAvailableListener = { e, _, _ ->
                    // outputs read from the listener belong to the notified pose
                    if (e.isStationary) {
                        stationaryNotifications++
                    }
                }
            )
            val initialVelocityDeviation = estimator.velocityStandardDeviation

            val reference = feedAtRestWithReference(estimator, initialVelocity)

            assertTrue(estimator.isStationary)
            assertTrue(stationaryNotifications > 0)
            assertTrue(estimator.stationarityConfidence > 0.0)
            assertTrue(estimator.stationarityConfidence <= 1.0)
            val velocity = DoubleArray(3)
            estimator.getVelocity(velocity)
            assertTrue(norm(velocity) < REST_VELOCITY / 10.0)
            assertTrue(estimator.velocityStandardDeviation < initialVelocityDeviation)

            // every output is the one of a pose processor given the same attitude, accelerometer
            // and gyroscope. Without the gyroscope that processor never detects a rest
            assertTrue(reference.isStationary)
            assertEquals(
                reference.stationarityConfidence,
                estimator.stationarityConfidence,
                ABSOLUTE_ERROR
            )
            assertEquals(
                reference.positionStandardDeviation,
                estimator.positionStandardDeviation,
                ABSOLUTE_ERROR
            )
            assertEquals(
                reference.velocityStandardDeviation,
                estimator.velocityStandardDeviation,
                ABSOLUTE_ERROR
            )
            val expected = DoubleArray(3)
            val actual = DoubleArray(3)
            reference.getVelocity(expected)
            assertArrayEquals(expected, velocity, ABSOLUTE_ERROR)
            assertTrue(reference.getPositionStandardDeviations(expected))
            assertTrue(estimator.getPositionStandardDeviations(actual))
            assertArrayEquals(expected, actual, ABSOLUTE_ERROR)
            assertTrue(reference.getVelocityStandardDeviations(expected))
            assertTrue(estimator.getVelocityStandardDeviations(actual))
            assertArrayEquals(expected, actual, ABSOLUTE_ERROR)
            assertTrue(expected.all { it > 0.0 })
            reference.getAccelerometerBias(expected)
            estimator.getAccelerometerBias(actual)
            assertArrayEquals(expected, actual, ABSOLUTE_ERROR)
            reference.getGyroscopeBias(expected)
            estimator.getGyroscopeBias(actual)
            assertArrayEquals(expected, actual, ABSOLUTE_ERROR)
        }
    }

    @Test
    fun measurement_whenGyroscopeReportsRotation_isNotStationary() {
        // the accelerometer and the attitude are those of a device at rest: only the gyroscope
        // of the synced measurement can tell that it is not
        val estimator = LocalPoseEstimator(
            context,
            initialVelocity = NEDVelocity(REST_VELOCITY, 0.0, 0.0)
        )
        val measurements = (0 until SAMPLES).map {
            rotationVectorMeasurement(
                timestamp(it),
                FLAT_ATTITUDE,
                flatForce(0.0),
                doubleArrayOf(0.0, 0.0, ROTATION_RATE)
            )
        }

        feedRotationVector(estimator, measurements)

        assertEquals(INTERVAL_SECONDS, estimator.timeIntervalSeconds, ABSOLUTE_ERROR)
        assertFalse(estimator.isStationary)
        assertEquals(0.0, estimator.stationarityConfidence, 0.0)
        val velocity = DoubleArray(3)
        estimator.getVelocity(velocity)
        assertEquals(REST_VELOCITY, norm(velocity), SMALL_ERROR)
    }

    @Ignore(
        "Known limit of the stationarity detector (#17): a noise-free constant acceleration of " +
                "1 m/s² with a constant attitude and no rotation passes every test (the specific " +
                "force norm differs from gravity by 0.05 m/s², under the 0.5 m/s² tolerance, " +
                "and both variances are zero), so it is taken as rest and the zero-velocity " +
                "updates cancel the motion. The detector does not use the injected attitude, " +
                "which would show a horizontal specific force."
    )
    @Test
    fun measurement_whenConstantAcceleration_isNotStationary() {
        for (source in AttitudeSource.entries) {
            val estimator = LocalPoseEstimator(context, attitudeSource = source)

            feed(estimator, ACCELERATION)

            assertFalse(estimator.isStationary)
            val velocity = DoubleArray(3)
            estimator.getVelocity(velocity)
            assertTrue(norm(velocity) > MIN_DRIFT)
            assertTrue(estimator.poseProcessor().poseTransformation.translation.let {
                norm(it) > MIN_DRIFT
            })
        }
    }

    @Test
    fun measurement_whenNoGyroscope_integratesWithoutZeroVelocityUpdates() {
        val poses = ArrayList<Pose>()
        val estimator = LocalPoseEstimator(
            context,
            initialVelocity = NEDVelocity(REST_VELOCITY, 0.0, 0.0),
            poseAvailableListener = { _, timestamp, transformation ->
                poses.add(Pose(timestamp, transformation))
            }
        )
        val measurements = (0 until SAMPLES).map {
            val complete = rotationVectorMeasurement(timestamp(it), FLAT_ATTITUDE, flatForce(0.0))
            AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement(
                complete.attitudeMeasurement,
                complete.accelerometerMeasurement,
                null,
                complete.timestamp
            )
        }

        feedRotationVector(estimator, measurements)

        // the samples are integrated, but the detector cannot run without a gyroscope
        assertEquals(SAMPLES - 1, poses.size)
        assertFalse(estimator.isStationary)
        assertEquals(0.0, estimator.stationarityConfidence, 0.0)
        val velocity = DoubleArray(3)
        estimator.getVelocity(velocity)
        assertEquals(REST_VELOCITY, norm(velocity), SMALL_ERROR)
        assertEquals(
            REST_VELOCITY * (SAMPLES - 1) * INTERVAL_SECONDS,
            poses.last().translationNorm(),
            SMALL_ERROR
        )
    }

    @Test
    fun measurement_whenDrifted_neverModifiesProvidedLocation() {
        for (source in AttitudeSource.entries) {
            val location = createLocation()
            var last: Pose? = null
            // plain mechanisation: see measurement_whenConstantAcceleration_isNotStationary
            val estimator = LocalPoseEstimator(
                context,
                location,
                attitudeSource = source,
                poseFilterSettings = null,
                poseAvailableListener = { _, timestamp, transformation ->
                    last = Pose(timestamp, transformation)
                }
            )

            feed(estimator, ACCELERATION)

            assertTrue(requireNotNull(last).translationNorm() > MIN_DRIFT)
            assertLocation(location)
            assertLocation(requireNotNull(estimator.initialLocation))
            assertLocation(requireNotNull(estimator.poseProcessor().initialLocation))
            estimator.complementaryProcessor()?.let { assertLocation(requireNotNull(it.location)) }
            estimator.kalmanProcessor()?.let { assertLocation(requireNotNull(it.location)) }
        }
    }

    @Test
    fun start_whenDriftedAndRestarted_beginsAgainAtInitialLocation() {
        for (source in AttitudeSource.entries) {
            val poses = ArrayList<Pose>()
            // plain mechanisation: see measurement_whenConstantAcceleration_isNotStationary
            val estimator = LocalPoseEstimator(
                context,
                createLocation(),
                attitudeSource = source,
                poseFilterSettings = null,
                poseAvailableListener = { _, timestamp, transformation ->
                    poses.add(Pose(timestamp, transformation))
                }
            )
            val collector = spyCollector(estimator, true)

            // start and drift
            assertTrue(estimator.start(START_TIMESTAMP))
            feed(estimator, ACCELERATION)
            assertTrue(poses.last().translationNorm() > MIN_DRIFT)
            val drifted = NEDFrame()
            assertTrue(estimator.getNedFrame(drifted))
            val initialLatitude = Math.toRadians(LATITUDE_DEGREES)
            val initialLongitude = Math.toRadians(LONGITUDE_DEGREES)
            assertTrue(
                abs(drifted.latitude - initialLatitude) > MIN_ANGLE_DRIFT ||
                        abs(drifted.longitude - initialLongitude) > MIN_ANGLE_DRIFT
            )

            // stop
            estimator.stop()
            assertFalse(estimator.running)
            verify(exactly = 1) { collector.stop() }

            // start again: the state is back at the initial location before any sample
            assertTrue(estimator.start(RESTART_TIMESTAMP))
            assertTrue(estimator.running)
            val restarted = NEDFrame()
            assertTrue(estimator.getNedFrame(restarted))
            assertEquals(initialLatitude, restarted.latitude, ANGLE_ERROR)
            assertEquals(initialLongitude, restarted.longitude, ANGLE_ERROR)
            assertEquals(HEIGHT, restarted.height, HEIGHT_ERROR)
            val velocity = DoubleArray(3)
            estimator.getVelocity(velocity)
            assertArrayEquals(doubleArrayOf(0.0, 0.0, 0.0), velocity, 0.0)
            assertEquals(0.0, estimator.timeIntervalSeconds, 0.0)

            // and the first poses of the second run are reported next to the start again
            poses.clear()
            feed(estimator, 0.0, RESTART_TIMESTAMP)
            assertTrue(poses.isNotEmpty())
            assertTrue(poses.first().translationNorm() < MAX_RESTART_TRANSLATION)
            assertTrue(estimator.getNedFrame(restarted))
            assertEquals(initialLatitude, restarted.latitude, MIN_ANGLE_DRIFT)
            assertEquals(initialLongitude, restarted.longitude, MIN_ANGLE_DRIFT)
        }
    }

    @Test
    fun calibration_whenSolvedWithAnotherSensorType_throwsIllegalArgumentException() {
        val estimator = LocalPoseEstimator(
            context,
            accelerometerSensorType = AccelerometerSensorType.ACCELEROMETER
        )

        assertThrows(IllegalArgumentException::class.java) {
            estimator.calibration = CalibrationResult(accelerometer = AccelerometerCalibration())
        }
        assertNull(estimator.calibration)

        // the magnetometer is not used with the rotation vector, so its type is not checked
        estimator.calibration = CalibrationResult(
            magnetometer = MagnetometerCalibration(
                sensorType = MagnetometerSensorType.MAGNETOMETER
            )
        )
        assertNotNull(estimator.calibration)
    }

    @Test
    fun calibration_whenDefault_isNull() {
        val estimator = LocalPoseEstimator(context)

        assertNull(estimator.calibration)
    }

    @Test
    fun calibration_whenRunning_throwsIllegalStateException() {
        val estimator = LocalPoseEstimator(context)
        spyCollector(estimator, true)
        assertTrue(estimator.start(START_TIMESTAMP))

        assertThrows(IllegalStateException::class.java) {
            estimator.calibration = CalibrationResult()
        }
        assertNull(estimator.calibration)
    }

    @Test
    fun calibration_whenSet_correctsMeasurementsOfPoseProcessor() {
        val calibration = CalibrationResult(
            accelerometer = AccelerometerCalibration(biasX = 0.2, biasY = -0.1, biasZ = 0.05)
        )
        val poses = ArrayList<Pose>()
        val estimator = LocalPoseEstimator(
            context,
            poseAvailableListener = { _, timestamp, transformation ->
                poses.add(Pose(timestamp, transformation))
            }
        )
        estimator.calibration = calibration
        assertSame(calibration, estimator.calibration)
        assertNotNull(estimator.poseProcessor().measurementCorrector)

        val measurements = (0 until SAMPLES).map {
            rotationVectorMeasurement(timestamp(it), FLAT_ATTITUDE, flatForce(ACCELERATION))
        }
        feedRotationVector(estimator, measurements)

        val attitudeProcessor = AttitudeProcessor()
        val reference = LocalPoseProcessor(filterSettings = PoseFilterSettings())
        reference.measurementCorrector = calibration.toMeasurementCorrector()
        val expected = ArrayList<Pose>()
        for (measurement in measurements) {
            val attitude =
                attitudeProcessor.process(requireNotNull(measurement.attitudeMeasurement))
            if (reference.process(
                    attitude,
                    requireNotNull(measurement.accelerometerMeasurement),
                    requireNotNull(measurement.gyroscopeMeasurement),
                    measurement.timestamp
                )
            ) {
                expected.add(Pose(measurement.timestamp, reference.poseTransformation))
            }
        }

        assertTrue(poses.isNotEmpty())
        assertPosesEqual(expected, poses)

        // and it is not the same as without calibration
        val uncalibratedPoses = ArrayList<Pose>()
        val uncalibrated = LocalPoseEstimator(
            context,
            poseAvailableListener = { _, timestamp, transformation ->
                uncalibratedPoses.add(Pose(timestamp, transformation))
            }
        )
        feedRotationVector(uncalibrated, measurements)
        assertTrue(
            norm(
                doubleArrayOf(
                    uncalibratedPoses.last().translation[0] - poses.last().translation[0],
                    uncalibratedPoses.last().translation[1] - poses.last().translation[1],
                    uncalibratedPoses.last().translation[2] - poses.last().translation[2]
                )
            ) > MIN_CALIBRATION_EFFECT
        )
    }

    @Test
    fun calibration_whenSet_setsCorrectorOfFusedAttitudeProcessors() {
        val calibration = CalibrationResult(accelerometer = AccelerometerCalibration(biasX = 0.1))
        val complementary = LocalPoseEstimator(context, attitudeSource = AttitudeSource.COMPLEMENTARY)
        val kalman = LocalPoseEstimator(context, attitudeSource = AttitudeSource.KALMAN)

        complementary.calibration = calibration
        kalman.calibration = calibration

        assertNotNull(requireNotNull(complementary.complementaryProcessor()).measurementCorrector)
        assertNotNull(requireNotNull(kalman.kalmanProcessor()).measurementCorrector)

        complementary.calibration = null
        kalman.calibration = null

        assertNull(requireNotNull(complementary.complementaryProcessor()).measurementCorrector)
        assertNull(requireNotNull(kalman.kalmanProcessor()).measurementCorrector)
    }

    @Test
    fun calibration_whenNoiseProfile_givesItsNoiseToKalmanProcessor() {
        val estimator = LocalPoseEstimator(context, attitudeSource = AttitudeSource.KALMAN)

        estimator.calibration = CalibrationResult(noise = NOISE)

        val parameters = NOISE.toKalmanNoiseParameters()
        val processor = requireNotNull(estimator.kalmanProcessor())
        assertEquals(parameters.gyroscopeNoisePsd, processor.gyroscopeNoisePsd, 0.0)
        assertEquals(
            parameters.accelerometerNoiseStandardDeviation,
            processor.accelerometerNoiseStandardDeviation,
            0.0
        )
        assertEquals(
            parameters.magnetometerNoiseStandardDeviation,
            processor.magnetometerNoiseStandardDeviation,
            0.0
        )
        assertTrue(processor.isAccelerometerNoiseMeasured)
        // the profile has no magnetometer PSD
        assertFalse(processor.isMagnetometerNoiseMeasured)
    }

    @Test
    fun calibration_whenMagnetometerPsd_marksMagnetometerNoiseAsMeasured() {
        val estimator = LocalPoseEstimator(context, attitudeSource = AttitudeSource.KALMAN)
        val noise = SensorNoiseProfile(magnetometerPsd = 1e-14)

        estimator.calibration = CalibrationResult(noise = noise)

        val processor = requireNotNull(estimator.kalmanProcessor())
        assertEquals(
            noise.toKalmanNoiseParameters().magnetometerNoiseStandardDeviation,
            processor.magnetometerNoiseStandardDeviation,
            0.0
        )
        assertTrue(processor.isMagnetometerNoiseMeasured)
        assertFalse(processor.isAccelerometerNoiseMeasured)
    }

    @Test
    fun calibration_whenNoNoiseProfile_keepsDefaultKalmanNoise() {
        val estimator = LocalPoseEstimator(context, attitudeSource = AttitudeSource.KALMAN)
        assertDefaultKalmanNoise(estimator)

        estimator.calibration = CalibrationResult(accelerometer = AccelerometerCalibration())

        assertDefaultKalmanNoise(estimator)
    }

    @Test
    fun calibration_whenNullAfterNoiseProfile_restoresDefaultKalmanNoise() {
        val estimator = LocalPoseEstimator(context, attitudeSource = AttitudeSource.KALMAN)
        estimator.calibration = CalibrationResult(noise = NOISE)

        estimator.calibration = null

        assertDefaultKalmanNoise(estimator)
    }

    @Test
    fun calibration_whenKalmanRebuilt_keepsLocationDateAndMagneticModelSettings() {
        val location = createLocation()
        val worldMagneticModel = WorldMagneticModel()
        val timestamp = Date(WMM_TIME_MILLIS)
        val estimator = LocalPoseEstimator(
            context,
            location,
            attitudeSource = AttitudeSource.KALMAN,
            useWorldMagneticModel = true,
            worldMagneticModel = worldMagneticModel,
            timestamp = timestamp
        )
        val previous = requireNotNull(estimator.kalmanProcessor())

        estimator.calibration = CalibrationResult(noise = NOISE)

        val processor = requireNotNull(estimator.kalmanProcessor())
        assertNotSame(previous, processor)
        assertTrue(processor.useMagnetometer)
        assertFalse(processor.computeExternalAcceleration)
        assertFalse(processor.computeEulerAngles)
        assertFalse(processor.computeCovariances)
        assertFalse(processor.computeEulerAnglesCovariance)
        assertTrue(processor.useWorldMagneticModel)
        assertSame(worldMagneticModel, processor.worldMagneticModel)
        assertSame(timestamp, processor.currentDate)
        assertAbout(location, processor.location)

        val disabled = LocalPoseEstimator(
            context,
            location,
            attitudeSource = AttitudeSource.KALMAN,
            useMagnetometer = false,
            timestamp = timestamp
        )
        disabled.calibration = CalibrationResult(noise = NOISE)

        val relative = requireNotNull(disabled.kalmanProcessor())
        assertFalse(relative.useMagnetometer)
        assertFalse(relative.useWorldMagneticModel)
        assertNull(relative.currentDate)
    }

    @Test
    fun calibration_whenNoiseProfileAndOtherSources_createsNoKalmanProcessor() {
        val rotationVector = LocalPoseEstimator(context)
        val complementary =
            LocalPoseEstimator(context, attitudeSource = AttitudeSource.COMPLEMENTARY)
        val complementaryProcessor = complementary.complementaryProcessor()

        rotationVector.calibration = CalibrationResult(noise = NOISE)
        complementary.calibration = CalibrationResult(noise = NOISE)

        assertNull(rotationVector.kalmanProcessor())
        assertNull(complementary.kalmanProcessor())
        assertSame(complementaryProcessor, complementary.complementaryProcessor())
    }

    @Test
    fun calibration_whenNull_restoresUncorrectedProcessorAndGivenSettings() {
        val location = createLocation()
        val estimator = LocalPoseEstimator(context, location)
        val settings = estimator.stationarityDetectorSettings
        estimator.calibration = CalibrationResult(noise = NOISE)
        assertNotNull(estimator.poseProcessor().measurementCorrector)

        estimator.calibration = null

        assertNull(estimator.poseProcessor().measurementCorrector)
        assertEquals(PoseFilterSettings(), estimator.poseFilterSettings)
        assertEquals(settings, estimator.stationarityDetectorSettings)
        assertAbout(location, estimator.initialLocation)
    }

    @Test
    fun calibration_whenNoiseProfileAndDefaultSettings_derivesSettingsFromIt() {
        val estimator = LocalPoseEstimator(context)

        estimator.calibration = CalibrationResult(noise = NOISE)

        assertEquals(NOISE.toPoseFilterSettings(), estimator.poseFilterSettings)
        assertEquals(
            NOISE.toStationarityDetectorSettings()
                .copy(gravityNorm = estimator.poseProcessor().gravityNorm),
            estimator.stationarityDetectorSettings
        )
        assertTrue(estimator.isFilterEnabled)
    }

    @Test
    fun calibration_whenNoiseProfileAndExplicitDefaultValuedSettings_keepsThem() {
        // settings the caller passes are kept even when they equal the defaults
        val estimator = LocalPoseEstimator(
            context,
            poseFilterSettings = PoseFilterSettings(),
            stationarityDetectorSettings = StationarityDetectorSettings()
        )

        estimator.calibration = CalibrationResult(noise = NOISE)

        assertEquals(PoseFilterSettings(), estimator.poseFilterSettings)
        assertEquals(
            StationarityDetectorSettings()
                .copy(gravityNorm = estimator.poseProcessor().gravityNorm),
            estimator.stationarityDetectorSettings
        )
    }

    @Test
    fun calibration_whenNoiseProfileAndLocation_keepsDetectorLocation() {
        val estimator = LocalPoseEstimator(context, createLocation())

        estimator.calibration = CalibrationResult(noise = NOISE)

        assertEquals(NOISE.toPoseFilterSettings(), estimator.poseFilterSettings)
        val detector = estimator.stationarityDetectorSettings
        assertEquals(NOISE.toStationarityDetectorSettings().copy(location = detector.location), detector)
        assertAbout(createLocation(), requireNotNull(detector.location))
        assertAbout(createLocation(), estimator.initialLocation)
    }

    @Test
    fun calibration_whenNoiseProfileAndExplicitSettings_keepsExplicitSettings() {
        val filterSettings = PoseFilterSettings(accelerometerNoisePsd = 2e-5)
        val detectorSettings = StationarityDetectorSettings(
            gravityNorm = 9.81,
            windowNanoseconds = 400_000_000L
        )
        val estimator = LocalPoseEstimator(
            context,
            poseFilterSettings = filterSettings,
            stationarityDetectorSettings = detectorSettings
        )

        estimator.calibration = CalibrationResult(noise = NOISE)

        assertEquals(filterSettings, estimator.poseFilterSettings)
        assertEquals(detectorSettings, estimator.stationarityDetectorSettings)
        assertNotNull(estimator.poseProcessor().measurementCorrector)
    }

    @Test
    fun calibration_whenNoNoiseProfile_keepsDefaultSettings() {
        val estimator = LocalPoseEstimator(context)
        val detectorSettings = estimator.stationarityDetectorSettings

        estimator.calibration = CalibrationResult(accelerometer = AccelerometerCalibration())

        assertEquals(PoseFilterSettings(), estimator.poseFilterSettings)
        assertEquals(detectorSettings, estimator.stationarityDetectorSettings)
    }

    @Test
    fun calibration_whenFilterDisabled_keepsPlainMechanisation() {
        val estimator = LocalPoseEstimator(context, poseFilterSettings = null)

        estimator.calibration = CalibrationResult(noise = NOISE)

        assertFalse(estimator.isFilterEnabled)
        assertNull(estimator.poseFilterSettings)
        assertNotNull(estimator.poseProcessor().measurementCorrector)
    }

    @Test
    fun constructor_whenEveryAttitudeSourceAndMagnetometerSetting_createsExpectedCollector() {
        for (source in AttitudeSource.entries) {
            val on = LocalPoseEstimator(context, attitudeSource = source)
            assertTrue(on.useMagnetometer)
            val off = LocalPoseEstimator(context, attitudeSource = source, useMagnetometer = false)
            assertFalse(off.useMagnetometer)

            assertNull(on.fusedWithoutMagnetometerCollector())
            assertNull(off.fusedCollector())
            if (source == AttitudeSource.ROTATION_VECTOR) {
                assertEquals(
                    AttitudeSensorType.ABSOLUTE_ATTITUDE,
                    requireNotNull(on.rotationVectorCollector()).attitudeSensorType
                )
                assertEquals(
                    AttitudeSensorType.RELATIVE_ATTITUDE,
                    requireNotNull(off.rotationVectorCollector()).attitudeSensorType
                )
                assertNull(on.fusedCollector())
                assertNull(off.fusedWithoutMagnetometerCollector())
            } else {
                assertNull(on.rotationVectorCollector())
                assertNull(off.rotationVectorCollector())
                assertNotNull(on.fusedCollector())
                val collector = requireNotNull(off.fusedWithoutMagnetometerCollector())
                assertEquals(
                    AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED,
                    collector.accelerometerSensorType
                )
                assertEquals(
                    GyroscopeSensorType.GYROSCOPE_UNCALIBRATED,
                    collector.gyroscopeSensorType
                )
                assertEquals(SensorDelay.FASTEST, collector.accelerometerSensorDelay)
                assertEquals(SensorDelay.FASTEST, collector.gyroscopeSensorDelay)
                assertNotNull(collector.measurementListener)
                assertNotNull(collector.accuracyChangedListener)
            }
        }
    }

    @Test
    fun constructor_whenMagnetometerDisabled_configuresAttitudeProcessorsWithoutMagnetometer() {
        val complementary = LocalPoseEstimator(
            context,
            createLocation(),
            attitudeSource = AttitudeSource.COMPLEMENTARY,
            useMagnetometer = false,
            timestamp = Date(WMM_TIME_MILLIS)
        ).complementaryProcessor()
        assertEquals(
            ComplementaryAttitudeProcessor.Mode.TILT_ONLY,
            requireNotNull(complementary).mode
        )
        assertFalse(complementary.useWorldMagneticModel)
        assertNull(complementary.currentDate)
        assertNull(complementary.worldMagneticModel)

        val kalman = LocalPoseEstimator(
            context,
            createLocation(),
            attitudeSource = AttitudeSource.KALMAN,
            useMagnetometer = false,
            timestamp = Date(WMM_TIME_MILLIS)
        ).kalmanProcessor()
        assertFalse(requireNotNull(kalman).useMagnetometer)
        assertFalse(kalman.useWorldMagneticModel)
        assertNull(kalman.currentDate)
        assertNull(kalman.worldMagneticModel)
        // the World Magnetic Model coefficients are never read in this mode
        assertNull(kalman.getPrivateProperty<KalmanAbsoluteAttitudeProcessor, Any?>("wmmEstimator"))
    }

    @Test
    fun constructor_whenMagnetometerDisabledAndInvalidHeadingTuning_ignoresIt() {
        val estimator = LocalPoseEstimator(
            context,
            attitudeSource = AttitudeSource.COMPLEMENTARY,
            useMagnetometer = false,
            headingTimeConstant = -1.0,
            magnetometerNormTolerance = -1.0
        )

        assertNotNull(estimator.complementaryProcessor())
    }

    @Test
    fun constructor_whenMagnetometerDisabledAndLocation_hasNoDeclination() {
        val date = Date(WMM_TIME_MILLIS)

        val withMagnetometer = LocalPoseEstimator(context, createLocation(), timestamp = date)
        assertTrue(abs(withMagnetometer.rotationVectorDeclination) > 0.0)

        val estimator = LocalPoseEstimator(
            context, createLocation(), timestamp = date, useMagnetometer = false
        )
        assertEquals(0.0, estimator.rotationVectorDeclination, 0.0)
        assertNull(estimator.getPrivateProperty<LocalPoseEstimator, Quaternion?>("declinationRotation"))
    }

    @Test
    fun start_whenMagnetometerDisabled_neverRegistersMagnetometer() {
        for (source in AttitudeSource.entries) {
            val registered = startWithMockedSensors(source, false)

            assertFalse(registered.contains(Sensor.TYPE_MAGNETIC_FIELD))
            assertFalse(registered.contains(Sensor.TYPE_MAGNETIC_FIELD_UNCALIBRATED))
            assertFalse(registered.contains(Sensor.TYPE_ROTATION_VECTOR))
            if (source == AttitudeSource.ROTATION_VECTOR) {
                assertTrue(registered.contains(Sensor.TYPE_GAME_ROTATION_VECTOR))
            }
            assertTrue(registered.contains(Sensor.TYPE_ACCELEROMETER_UNCALIBRATED))
            assertTrue(registered.contains(Sensor.TYPE_GYROSCOPE_UNCALIBRATED))
        }
    }

    @Test
    fun start_whenMagnetometerEnabled_registersExpectedSensors() {
        for (source in AttitudeSource.entries) {
            val registered = startWithMockedSensors(source, true)

            if (source == AttitudeSource.ROTATION_VECTOR) {
                assertTrue(registered.contains(Sensor.TYPE_ROTATION_VECTOR))
                assertFalse(registered.contains(Sensor.TYPE_GAME_ROTATION_VECTOR))
            } else {
                assertTrue(registered.contains(Sensor.TYPE_MAGNETIC_FIELD_UNCALIBRATED))
            }
        }
    }

    @Test
    fun start_whenMagnetometerDisabled_startsAndStopsCollectorWithoutMagnetometer() {
        for (source in listOf(AttitudeSource.COMPLEMENTARY, AttitudeSource.KALMAN)) {
            val estimator =
                LocalPoseEstimator(context, attitudeSource = source, useMagnetometer = false)
            val spy = spyk(requireNotNull(estimator.fusedWithoutMagnetometerCollector()))
            every { spy.start(any()) }.returns(true)
            every { spy.stop() }.returns(Unit)
            estimator.setPrivateProperty("fusedWithoutMagnetometerCollector", spy)

            assertTrue(estimator.start(START_TIMESTAMP))
            assertTrue(estimator.running)
            verify(exactly = 1) { spy.start(START_TIMESTAMP) }

            estimator.stop()
            assertFalse(estimator.running)
            verify(exactly = 1) { spy.stop() }
        }
    }

    @Test
    fun accuracyChanged_whenMagnetometerDisabled_forwardsSensorTypeAndAccuracy() {
        for (source in listOf(AttitudeSource.COMPLEMENTARY, AttitudeSource.KALMAN)) {
            val notified = ArrayList<Pair<SensorType, SensorAccuracy?>>()
            val estimator = LocalPoseEstimator(
                context,
                attitudeSource = source,
                useMagnetometer = false,
                accuracyChangedListener = { _, type, accuracy -> notified.add(type to accuracy) }
            )
            val collector = requireNotNull(estimator.fusedWithoutMagnetometerCollector())

            requireNotNull(collector.accuracyChangedListener).onAccuracyChanged(
                collector, SensorType.GYROSCOPE, SensorAccuracy.HIGH
            )

            assertEquals(
                listOf<Pair<SensorType, SensorAccuracy?>>(
                    SensorType.GYROSCOPE to SensorAccuracy.HIGH
                ),
                notified
            )
        }
    }

    @Test
    fun measurement_whenMagnetometerDisabledAndComplementary_integratesWithTiltOnlyAttitude() {
        val poses = ArrayList<Pose>()
        val estimator = LocalPoseEstimator(
            context,
            attitudeSource = AttitudeSource.COMPLEMENTARY,
            useMagnetometer = false,
            poseAvailableListener = { _, timestamp, transformation ->
                poses.add(Pose(timestamp, transformation))
            }
        )
        val measurements = accelerometerGyroscopeMeasurements(ACCELERATION)

        feedWithoutMagnetometer(estimator, measurements)

        val attitudeProcessor =
            ComplementaryAttitudeProcessor(ComplementaryAttitudeProcessor.Mode.TILT_ONLY)
        val poseProcessor = LocalPoseProcessor(filterSettings = PoseFilterSettings())
        val expected = ArrayList<Pose>()
        for (measurement in measurements) {
            if (!attitudeProcessor.process(measurement)) {
                continue
            }
            if (poseProcessor.process(
                    attitudeProcessor.fusedAttitude,
                    requireNotNull(measurement.accelerometerMeasurement),
                    requireNotNull(measurement.gyroscopeMeasurement),
                    measurement.timestamp
                )
            ) {
                expected.add(Pose(measurement.timestamp, poseProcessor.poseTransformation))
            }
        }

        assertTrue(poses.isNotEmpty())
        assertPosesEqual(expected, poses)
    }

    @Test
    fun measurement_whenMagnetometerDisabledAndKalman_integratesWithKalmanAttitude() {
        val poses = ArrayList<Pose>()
        val estimator = LocalPoseEstimator(
            context,
            attitudeSource = AttitudeSource.KALMAN,
            useMagnetometer = false,
            poseAvailableListener = { _, timestamp, transformation ->
                poses.add(Pose(timestamp, transformation))
            }
        )
        val measurements = accelerometerGyroscopeMeasurements(ACCELERATION)

        feedWithoutMagnetometer(estimator, measurements)

        val attitudeProcessor = KalmanAbsoluteAttitudeProcessor(
            useMagnetometer = false,
            computeExternalAcceleration = false,
            computeEulerAngles = false,
            computeCovariances = false,
            computeEulerAnglesCovariance = false
        )
        attitudeProcessor.useWorldMagneticModel = false
        val poseProcessor = LocalPoseProcessor(filterSettings = PoseFilterSettings())
        val expected = ArrayList<Pose>()
        for (measurement in measurements) {
            if (!attitudeProcessor.process(measurement)) {
                continue
            }
            if (poseProcessor.process(
                    attitudeProcessor.bodyAttitude,
                    requireNotNull(measurement.accelerometerMeasurement),
                    requireNotNull(measurement.gyroscopeMeasurement),
                    measurement.timestamp
                )
            ) {
                expected.add(Pose(measurement.timestamp, poseProcessor.poseTransformation))
            }
        }

        assertTrue(poses.isNotEmpty())
        assertPosesEqual(expected, poses)
    }

    @Test
    fun measurement_whenMagnetometerDisabledAndNoAccelerometer_isIgnored() {
        val poses = ArrayList<Pose>()
        val estimator = LocalPoseEstimator(
            context,
            attitudeSource = AttitudeSource.COMPLEMENTARY,
            useMagnetometer = false,
            poseAvailableListener = { _, timestamp, transformation ->
                poses.add(Pose(timestamp, transformation))
            }
        )
        val measurements = accelerometerGyroscopeMeasurements(ACCELERATION).map {
            AccelerometerAndGyroscopeSyncedSensorMeasurement(
                null, it.gyroscopeMeasurement, it.timestamp
            )
        }

        feedWithoutMagnetometer(estimator, measurements)

        assertTrue(poses.isEmpty())
    }

    @Test
    fun measurement_whenMagnetometerDisabledAndRotationVector_usesGameRotationVectorWithoutDeclination() {
        val poses = ArrayList<Pose>()
        val estimator = LocalPoseEstimator(
            context,
            createLocation(),
            useMagnetometer = false,
            timestamp = Date(WMM_TIME_MILLIS),
            poseAvailableListener = { _, timestamp, transformation ->
                poses.add(Pose(timestamp, transformation))
            }
        )

        feed(estimator, ACCELERATION)

        assertEquals(0.0, estimator.rotationVectorDeclination, 0.0)
        assertTrue(poses.isNotEmpty())
    }

    @Test
    fun calibration_whenMagnetometerDisabled_acceptsMagnetometerSolvedWithAnotherType() {
        val calibration = CalibrationResult(
            accelerometer = AccelerometerCalibration(biasX = 0.1),
            magnetometer = MagnetometerCalibration(sensorType = MagnetometerSensorType.MAGNETOMETER)
        )
        for (source in AttitudeSource.entries) {
            val enabled = LocalPoseEstimator(context, attitudeSource = source)
            if (source != AttitudeSource.ROTATION_VECTOR) {
                assertThrows(IllegalArgumentException::class.java) {
                    enabled.calibration = calibration
                }
                assertNull(enabled.calibration)
            }

            val disabled =
                LocalPoseEstimator(context, attitudeSource = source, useMagnetometer = false)
            disabled.calibration = calibration

            assertSame(calibration, disabled.calibration)
            assertTrue(requireNotNull(disabled.poseProcessor().measurementCorrector).hasAccelerometer)
            assertFalse(requireNotNull(disabled.poseProcessor().measurementCorrector).hasMagnetometer)
        }
    }

    @Test
    fun calibration_whenMagnetometerDisabled_doesNotApplyMagnetometerToAttitudeProcessors() {
        val calibration = CalibrationResult(
            accelerometer = AccelerometerCalibration(biasX = 0.1),
            magnetometer = MagnetometerCalibration(sensorType = MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED)
        )
        for (source in listOf(AttitudeSource.COMPLEMENTARY, AttitudeSource.KALMAN)) {
            val enabled = LocalPoseEstimator(context, attitudeSource = source)
            val disabled =
                LocalPoseEstimator(context, attitudeSource = source, useMagnetometer = false)
            enabled.calibration = calibration
            disabled.calibration = calibration

            val enabledCorrector = if (source == AttitudeSource.COMPLEMENTARY) {
                requireNotNull(enabled.complementaryProcessor()).measurementCorrector
            } else {
                requireNotNull(enabled.kalmanProcessor()).measurementCorrector
            }
            val disabledCorrector = if (source == AttitudeSource.COMPLEMENTARY) {
                requireNotNull(disabled.complementaryProcessor()).measurementCorrector
            } else {
                requireNotNull(disabled.kalmanProcessor()).measurementCorrector
            }
            assertTrue(requireNotNull(enabledCorrector).hasMagnetometer)
            assertTrue(requireNotNull(disabledCorrector).hasAccelerometer)
            assertFalse(disabledCorrector.hasMagnetometer)
        }
    }

    @Test
    fun getNedFrame_whenMagnetometerDisabled_returnsFalseAndLeavesResultUntouched() {
        for (source in AttitudeSource.entries) {
            val estimator = LocalPoseEstimator(
                context, createLocation(), attitudeSource = source, useMagnetometer = false
            )
            val frame = NEDFrame()

            assertFalse(estimator.getNedFrame(frame))

            assertEquals(NEDFrame(), frame)
        }
    }

    @Test
    fun getEcefFrame_whenMagnetometerDisabled_returnsFalseAndLeavesResultUntouched() {
        for (source in AttitudeSource.entries) {
            val estimator = LocalPoseEstimator(
                context, createLocation(), attitudeSource = source, useMagnetometer = false
            )
            val frame = ECEFFrame()

            assertFalse(estimator.getEcefFrame(frame))

            assertEquals(ECEFFrame(), frame)
        }
    }

    @Test
    fun getFrames_whenMagnetometerEnabledAndLocation_returnTrue() {
        for (source in AttitudeSource.entries) {
            val estimator = LocalPoseEstimator(
                context, createLocation(), attitudeSource = source, useMagnetometer = true
            )
            val ned = NEDFrame()
            val ecef = ECEFFrame()

            assertTrue(estimator.getNedFrame(ned))
            assertTrue(estimator.getEcefFrame(ecef))

            assertEquals(Math.toRadians(LATITUDE_DEGREES), ned.latitude, ANGLE_ERROR)
            assertNotEquals(ECEFFrame(), ecef)
        }
    }

    @Test
    fun uncertaintyDefaults_whenCreated_areDisabled() {
        val estimator = LocalPoseEstimator(context)

        assertFalse(estimator.estimateAttitudeCovariance)
        assertFalse(estimator.estimatePositionCovariance)
        assertNull(estimator.uncertaintyListener)
        assertNull(estimator.headingAccuracy)
        assertEquals(ConfidenceFactor.DEFAULT_CONFIDENCE, estimator.errorMarginConfidence, 0.0)
        assertEquals(1.959964, estimator.errorMarginFactor, 1e-5)
        assertEquals(2.447747, estimator.errorMarginFactor2d, 1e-5)
        assertEquals(2.795483, estimator.errorMarginFactor3d, 1e-5)
        assertFalse(estimator.getPositionCovariance(PositionCovariance()))
        assertFalse(estimator.getPositionErrorMargins(DoubleArray(3)))
        assertFalse(estimator.getAttitudeCovariance(AttitudeCovariance()))
        assertFalse(estimator.getAttitudeErrorMargins(DoubleArray(3)))
        assertNull(estimator.kalmanProcessor())
    }

    @Test
    fun getters_whenFlagsDisabled_returnFalseAfterSamples() {
        for (source in AttitudeSource.entries) {
            val estimator = LocalPoseEstimator(context, attitudeSource = source)
            spyCollector(estimator, true)
            assertTrue(estimator.start(START_TIMESTAMP))
            feed(estimator, 0.0)

            assertFalse(estimator.getPositionCovariance(PositionCovariance()))
            assertFalse(estimator.getPositionErrorMargins(DoubleArray(3)))
            assertFalse(estimator.getAttitudeCovariance(AttitudeCovariance()))
            assertFalse(estimator.getAttitudeErrorMargins(DoubleArray(3)))
            // diagnostic of the drift filter, independent of the flags
            assertTrue(estimator.getFilterAttitudeCovariance(AttitudeCovariance()))
            estimator.stop()
        }
    }

    @Test
    fun estimateAttitudeCovariance_whenChanged_addsNoPerSampleWork() {
        val estimator = LocalPoseEstimator(context, attitudeSource = AttitudeSource.KALMAN)
        val kalman = requireNotNull(estimator.kalmanProcessor())
        assertFalse(kalman.computeCovariances)
        assertFalse(kalman.computeEulerAnglesCovariance)

        estimator.estimateAttitudeCovariance = true

        // the per-sample quaternion covariance stays off: the getters read the filter covariance
        assertTrue(estimator.estimateAttitudeCovariance)
        assertFalse(kalman.computeCovariances)
        assertFalse(kalman.computeEulerAnglesCovariance)

        estimator.estimateAttitudeCovariance = false
        assertFalse(estimator.estimateAttitudeCovariance)
        assertFalse(kalman.computeCovariances)

        // other sources have no Kalman processor and the flag is simply stored
        val other = LocalPoseEstimator(context, attitudeSource = AttitudeSource.COMPLEMENTARY)
        other.estimateAttitudeCovariance = true
        assertTrue(other.estimateAttitudeCovariance)
    }

    @Test
    fun positionCovariance_whenOnlyPositionEnabled_enablesOnlyPosition() {
        for (source in AttitudeSource.entries) {
            val estimator = LocalPoseEstimator(context, attitudeSource = source)
            estimator.estimatePositionCovariance = true
            spyCollector(estimator, true)
            assertTrue(estimator.start(START_TIMESTAMP))
            feed(estimator, 0.0)

            val covariance = PositionCovariance()
            assertTrue(estimator.getPositionCovariance(covariance))
            assertEquals(PositionFrame.LOCAL_NED, covariance.frame)
            val margins = DoubleArray(3)
            assertTrue(estimator.getPositionErrorMargins(margins))
            val deviations = DoubleArray(3)
            assertTrue(estimator.getPositionStandardDeviations(deviations))
            for (i in 0 until 3) {
                assertTrue(margins[i] > 0.0)
                assertEquals(estimator.errorMarginFactor * deviations[i], margins[i], 1e-9)
            }
            assertFalse(estimator.getAttitudeCovariance(AttitudeCovariance()))
            assertFalse(estimator.getAttitudeErrorMargins(DoubleArray(3)))
            // frames that need a location are unavailable without it
            assertFalse(estimator.getPositionCovariance(covariance, PositionFrame.ECEF))
            assertFalse(estimator.getPositionCovariance(covariance, PositionFrame.GEODETIC))
            assertTrue(estimator.getPositionCovariance(covariance, PositionFrame.POSE))
            estimator.stop()
        }
    }

    @Test
    fun positionCovariance_whenFilterDisabled_returnsFalse() {
        val estimator = LocalPoseEstimator(
            context,
            attitudeSource = AttitudeSource.COMPLEMENTARY,
            poseFilterSettings = null
        )
        estimator.estimatePositionCovariance = true
        spyCollector(estimator, true)
        assertTrue(estimator.start(START_TIMESTAMP))
        feed(estimator, 0.0)

        assertFalse(estimator.getPositionCovariance(PositionCovariance()))
        assertFalse(estimator.getPositionErrorMargins(DoubleArray(3)))
        assertFalse(estimator.getFilterAttitudeCovariance(AttitudeCovariance()))
        estimator.stop()
    }

    @Test
    fun attitudeCovariance_whenKalmanAndOnlyAttitudeEnabled_enablesOnlyAttitude() {
        val estimator = LocalPoseEstimator(context, attitudeSource = AttitudeSource.KALMAN)
        estimator.estimateAttitudeCovariance = true
        spyCollector(estimator, true)
        assertTrue(estimator.start(START_TIMESTAMP))
        feed(estimator, 0.0)

        val covariance = AttitudeCovariance()
        assertTrue(estimator.getAttitudeCovariance(covariance))
        assertEquals(AttitudeErrorFrame.BODY, covariance.frame)
        assertTrue(trace(covariance) > 0.0)
        val margins = DoubleArray(3)
        assertTrue(estimator.getAttitudeErrorMargins(margins))
        val expected = DoubleArray(3)
        covariance.getEulerAnglesMargins(estimator.errorMarginFactor, expected)
        assertArrayEquals(expected, margins, 1e-12)
        assertFalse(estimator.getPositionCovariance(PositionCovariance()))
        assertFalse(estimator.getPositionErrorMargins(DoubleArray(3)))
        estimator.stop()
    }

    @Test
    fun maxTiltCorrectionPauseSeconds_whenInvalid_throws() {
        val estimator = LocalPoseEstimator(context, attitudeSource = AttitudeSource.KALMAN)

        assertEquals(0.0, estimator.maxTiltCorrectionPauseSeconds, 0.0)
        for (value in doubleArrayOf(-1.0, Double.NaN, Double.POSITIVE_INFINITY)) {
            assertThrows(IllegalArgumentException::class.java) {
                estimator.maxTiltCorrectionPauseSeconds = value
            }
        }
    }

    @Test
    fun maxTiltCorrectionPauseSeconds_whenMovingAfterARest_pausesTheAccelerometerCorrection() {
        for (seconds in doubleArrayOf(0.0, 5.0)) {
            val estimator = LocalPoseEstimator(context, attitudeSource = AttitudeSource.KALMAN)
            estimator.maxTiltCorrectionPauseSeconds = seconds
            spyCollector(estimator, true)
            assertTrue(estimator.start(START_TIMESTAMP))
            val kalman = requireNotNull(estimator.kalmanProcessor())

            feed(estimator, 0.0)
            assertTrue(estimator.isStationary)
            assertTrue(kalman.isAccelerometerCorrectionEnabled)

            // the device rotates: no longer at rest
            val moving = (SAMPLES until 2 * SAMPLES).map {
                SensorFrame(
                    timestamp(it), flatForce(0.0), doubleArrayOf(0.0, 0.0, ROTATION_RATE),
                    doubleArrayOf(0.0, 25.0, -40.0)
                ).toAccelerometerGyroscopeMagnetometer()
            }
            feedFused(estimator, moving)
            assertFalse(estimator.isStationary)
            assertEquals(seconds == 0.0, kalman.isAccelerometerCorrectionEnabled)

            // a restart forgets the rest
            estimator.stop()
            assertTrue(estimator.start(START_TIMESTAMP))
            feedFused(estimator, moving)
            assertTrue(kalman.isAccelerometerCorrectionEnabled)
            estimator.stop()
        }
    }

    @Test
    fun attitudeCovariance_whenKalmanConverges_traceShrinks() {
        val estimator = LocalPoseEstimator(context, attitudeSource = AttitudeSource.KALMAN)
        estimator.estimateAttitudeCovariance = true
        spyCollector(estimator, true)
        assertTrue(estimator.start(START_TIMESTAMP))
        val measurements = fusedMeasurements(0.0)
        val collector = requireNotNull(estimator.fusedCollector())
        val listener = requireNotNull(collector.measurementListener)
        val covariance = AttitudeCovariance()
        var early = Double.NaN
        for ((index, measurement) in measurements.withIndex()) {
            listener.onMeasurement(collector, measurement)
            if (early.isNaN() && estimator.getAttitudeCovariance(covariance)) {
                early = trace(covariance)
            }
            if (index == measurements.size - 1) {
                assertTrue(estimator.getAttitudeCovariance(covariance))
            }
        }

        assertTrue(early > 0.0)
        val late = trace(covariance)
        assertTrue(late > 0.0)
        assertTrue(late < early)
        estimator.stop()
    }

    @Test
    fun attitudeGetters_whenNotKalmanSource_returnFalse() {
        for (source in listOf(AttitudeSource.COMPLEMENTARY, AttitudeSource.ROTATION_VECTOR)) {
            val estimator = LocalPoseEstimator(context, attitudeSource = source)
            estimator.estimateAttitudeCovariance = true
            estimator.estimatePositionCovariance = true
            spyCollector(estimator, true)
            assertTrue(estimator.start(START_TIMESTAMP))
            feed(estimator, 0.0)

            assertFalse(estimator.getAttitudeCovariance(AttitudeCovariance()))
            assertFalse(estimator.getAttitudeErrorMargins(DoubleArray(3)))
            assertTrue(estimator.getPositionCovariance(PositionCovariance()))
            estimator.stop()
        }
    }

    @Test
    fun getErrorMargins_whenResultTooSmall_throwsIllegalArgumentException() {
        val estimator = LocalPoseEstimator(context)

        assertThrows(IllegalArgumentException::class.java) {
            estimator.getPositionErrorMargins(DoubleArray(2))
        }
        assertThrows(IllegalArgumentException::class.java) {
            estimator.getAttitudeErrorMargins(DoubleArray(2))
        }
    }

    @Test
    fun errorMarginConfidence_whenValid_scalesMarginsAndFactors() {
        val estimator = LocalPoseEstimator(context, attitudeSource = AttitudeSource.COMPLEMENTARY)
        estimator.estimatePositionCovariance = true
        spyCollector(estimator, true)
        assertTrue(estimator.start(START_TIMESTAMP))
        feed(estimator, 0.0)
        val reference = DoubleArray(3)
        assertTrue(estimator.getPositionErrorMargins(reference))
        val k95 = estimator.errorMarginFactor

        estimator.errorMarginConfidence = 0.5

        assertEquals(0.5, estimator.errorMarginConfidence, 0.0)
        assertEquals(ConfidenceFactor.perAxis(0.5), estimator.errorMarginFactor, 0.0)
        assertEquals(ConfidenceFactor.joint(0.5, 2), estimator.errorMarginFactor2d, 0.0)
        assertEquals(ConfidenceFactor.joint(0.5, 3), estimator.errorMarginFactor3d, 0.0)
        val scaled = DoubleArray(3)
        assertTrue(estimator.getPositionErrorMargins(scaled))
        for (i in 0 until 3) {
            assertEquals(reference[i] * estimator.errorMarginFactor / k95, scaled[i], 1e-12)
        }
        estimator.stop()
    }

    @Test
    fun errorMarginConfidence_whenInvalid_throwsAndKeepsValue() {
        val estimator = LocalPoseEstimator(context)

        for (value in listOf(0.0, 1.0, Double.NaN, -0.1, 1.5)) {
            assertThrows(IllegalArgumentException::class.java) {
                estimator.errorMarginConfidence = value
            }
        }

        assertEquals(ConfidenceFactor.DEFAULT_CONFIDENCE, estimator.errorMarginConfidence, 0.0)
        assertEquals(1.959964, estimator.errorMarginFactor, 1e-5)
    }

    @Test
    fun uncertaintyListener_whenFlagsEnabled_receivesReusedInstances() {
        val attitudes = ArrayList<AttitudeCovariance?>()
        val positions = ArrayList<PositionCovariance?>()
        val timestamps = ArrayList<Long>()
        var poseEvents = 0
        val order = ArrayList<String>()
        val estimator = LocalPoseEstimator(
            context,
            attitudeSource = AttitudeSource.KALMAN,
            poseAvailableListener = { _, _, _ ->
                poseEvents++
                order.add("pose")
            }
        )
        estimator.estimateAttitudeCovariance = true
        estimator.estimatePositionCovariance = true
        estimator.uncertaintyListener =
            LocalPoseEstimator.OnUncertaintyAvailableListener { e, timestamp, attitude, position ->
                assertSame(estimator, e)
                order.add("uncertainty")
                timestamps.add(timestamp)
                attitudes.add(attitude)
                positions.add(position)
            }
        spyCollector(estimator, true)
        assertTrue(estimator.start(START_TIMESTAMP))
        feed(estimator, 0.0)

        assertTrue(poseEvents > 1)
        assertEquals(poseEvents, attitudes.size)
        assertEquals(poseEvents, positions.size)
        assertTrue(attitudes.all { it != null })
        assertTrue(positions.all { it != null })
        assertSame(attitudes.first(), attitudes.last())
        assertSame(positions.first(), positions.last())
        assertTrue(trace(requireNotNull(attitudes.last())) > 0.0)
        assertEquals(PositionFrame.LOCAL_NED, requireNotNull(positions.last()).frame)
        assertTrue(timestamps.zipWithNext().all { (a, b) -> b > a })
        // each uncertainty event follows its pose event
        for (i in order.indices step 2) {
            assertEquals("pose", order[i])
            assertEquals("uncertainty", order[i + 1])
        }
        estimator.stop()
    }

    @Test
    fun uncertaintyListener_whenFlagsDisabled_receivesNulls() {
        var events = 0
        var attitudeNotNull = false
        var positionNotNull = false
        val estimator = LocalPoseEstimator(context, attitudeSource = AttitudeSource.KALMAN)
        estimator.uncertaintyListener =
            LocalPoseEstimator.OnUncertaintyAvailableListener { _, _, attitude, position ->
                events++
                attitudeNotNull = attitudeNotNull || attitude != null
                positionNotNull = positionNotNull || position != null
            }
        spyCollector(estimator, true)
        assertTrue(estimator.start(START_TIMESTAMP))
        feed(estimator, 0.0)

        assertTrue(events > 0)
        assertFalse(attitudeNotNull)
        assertFalse(positionNotNull)

        // only the position is enabled
        events = 0
        estimator.estimatePositionCovariance = true
        feed(estimator, 0.0, RESTART_TIMESTAMP)
        assertTrue(events > 0)
        assertFalse(attitudeNotNull)
        assertTrue(positionNotNull)
        estimator.stop()
    }

    @Test
    fun uncertaintyListener_whenNotKalmanSource_receivesNullAttitude() {
        var attitudeNotNull = false
        var events = 0
        val estimator = LocalPoseEstimator(context, attitudeSource = AttitudeSource.COMPLEMENTARY)
        estimator.estimateAttitudeCovariance = true
        estimator.estimatePositionCovariance = true
        estimator.uncertaintyListener =
            LocalPoseEstimator.OnUncertaintyAvailableListener { _, _, attitude, position ->
                events++
                attitudeNotNull = attitudeNotNull || attitude != null
                assertNotNull(position)
            }
        spyCollector(estimator, true)
        assertTrue(estimator.start(START_TIMESTAMP))
        feed(estimator, 0.0)

        assertTrue(events > 0)
        assertFalse(attitudeNotNull)
        estimator.stop()
    }

    @Test
    fun headingAccuracy_whenFusedSource_isNull() {
        for (source in listOf(AttitudeSource.COMPLEMENTARY, AttitudeSource.KALMAN)) {
            val estimator = LocalPoseEstimator(context, attitudeSource = source)
            spyCollector(estimator, true)
            assertTrue(estimator.start(START_TIMESTAMP))
            feed(estimator, 0.0)

            assertNull(estimator.headingAccuracy)
            estimator.stop()
        }
    }

    @Test
    fun headingAccuracy_whenRotationVector_followsMeasurementAndResets() {
        val estimator = LocalPoseEstimator(context, attitudeSource = AttitudeSource.ROTATION_VECTOR)
        spyCollector(estimator, true)
        assertTrue(estimator.start(START_TIMESTAMP))
        assertNull(estimator.headingAccuracy)

        feedRotationVector(
            estimator,
            listOf(
                rotationVectorMeasurement(
                    timestamp(0), FLAT_ATTITUDE, flatForce(0.0), headingAccuracy = 0.05f
                )
            )
        )
        assertEquals(0.05f, estimator.headingAccuracy)

        feedRotationVector(
            estimator,
            listOf(
                rotationVectorMeasurement(
                    timestamp(1), FLAT_ATTITUDE, flatForce(0.0), headingAccuracy = 0.1f
                )
            )
        )
        assertEquals(0.1f, estimator.headingAccuracy)

        feedRotationVector(
            estimator,
            listOf(rotationVectorMeasurement(timestamp(2), FLAT_ATTITUDE, flatForce(0.0)))
        )
        assertNull(estimator.headingAccuracy)

        feedRotationVector(
            estimator,
            listOf(
                rotationVectorMeasurement(
                    timestamp(3), FLAT_ATTITUDE, flatForce(0.0), headingAccuracy = 0.2f
                )
            )
        )
        estimator.stop()
        assertTrue(estimator.start(RESTART_TIMESTAMP))
        assertNull(estimator.headingAccuracy)
        estimator.stop()
    }

    @Test
    fun getMapPositionAt_delegatesToPoseProcessorUnderLock() {
        val estimator = LocalPoseEstimator(context, externalSettings = ExternalMeasurementSettings())
        val lock: Any = requireNotNull(estimator.getPrivateProperty("lock"))
        val poseProcessor = spyk(estimator.poseProcessor())
        var lockHeld = false
        every { poseProcessor.getMapPositionAt(any(), any()) }.answers {
            lockHeld = Thread.holdsLock(lock)
            HistoricPositionStatus.TOO_OLD
        }
        estimator.setPrivateProperty("poseProcessor", poseProcessor)
        val result = HistoricMapPosition()

        assertFalse(Thread.holdsLock(lock))
        assertEquals(
            HistoricPositionStatus.TOO_OLD,
            estimator.getMapPositionAt(START_TIMESTAMP, result)
        )

        assertTrue(lockHeld)
        assertFalse(Thread.holdsLock(lock))
        verify(exactly = 1) { poseProcessor.getMapPositionAt(START_TIMESTAMP, result) }
    }

    @Test
    fun getMapPositionAt_whenSamplesProcessed_returnsMapPositionOfThatTime() {
        val estimator = LocalPoseEstimator(context, externalSettings = ExternalMeasurementSettings())
        feed(estimator, ACCELERATION)
        val result = HistoricMapPosition()
        val current = DoubleArray(HistoricMapPosition.POSITION_SIZE)

        // at the last processed sample the past position is the current one
        assertEquals(
            HistoricPositionStatus.AVAILABLE,
            estimator.getMapPositionAt(timestamp(SAMPLES - 1), result)
        )
        estimator.getMapPosition(current)
        assertEquals(timestamp(SAMPLES - 1), result.timestampNs)
        assertArrayEquals(current, result.position, SMALL_ERROR)

        // the history is not extrapolated, and the result is left as it was
        assertEquals(
            HistoricPositionStatus.IN_FUTURE,
            estimator.getMapPositionAt(timestamp(SAMPLES), result)
        )
        assertEquals(timestamp(SAMPLES - 1), result.timestampNs)
        assertArrayEquals(current, result.position, SMALL_ERROR)
    }

    @Test
    fun getMapPositionAt_whenNoExternalSettings_returnsNotAvailable() {
        val estimator = LocalPoseEstimator(context)
        feed(estimator, 0.0)
        val result = untouchedHistoricPosition()

        assertNull(estimator.externalSettings)
        assertEquals(
            HistoricPositionStatus.NOT_AVAILABLE,
            estimator.getMapPositionAt(timestamp(SAMPLES - 1), result)
        )
        assertEquals(UNTOUCHED_TIMESTAMP, result.timestampNs)
    }

    @Test
    fun getMapPositionAt_whenNoSampleProcessed_returnsNotAvailable() {
        val estimator = LocalPoseEstimator(context, externalSettings = ExternalMeasurementSettings())
        val result = untouchedHistoricPosition()

        assertEquals(
            HistoricPositionStatus.NOT_AVAILABLE,
            estimator.getMapPositionAt(START_TIMESTAMP, result)
        )
        assertEquals(UNTOUCHED_TIMESTAMP, result.timestampNs)
    }

    @Test
    fun getMapPositionAt_afterReset_returnsNotAvailable() {
        val estimator = LocalPoseEstimator(context, externalSettings = ExternalMeasurementSettings())
        spyCollector(estimator, true)
        assertTrue(estimator.start(START_TIMESTAMP))
        feed(estimator, 0.0)
        assertEquals(
            HistoricPositionStatus.AVAILABLE,
            estimator.getMapPositionAt(timestamp(SAMPLES - 1), HistoricMapPosition())
        )
        estimator.stop()

        // start resets the pose processor, which empties the history
        assertTrue(estimator.start(RESTART_TIMESTAMP))

        val result = untouchedHistoricPosition()
        assertEquals(
            HistoricPositionStatus.NOT_AVAILABLE,
            estimator.getMapPositionAt(timestamp(SAMPLES - 1), result)
        )
        assertEquals(UNTOUCHED_TIMESTAMP, result.timestampNs)
        estimator.stop()
    }

    @Test
    fun getMapPositionAt_whenProcessorRebuiltBySettingsChange_returnsNotAvailableUntilNextSample() {
        val estimator = LocalPoseEstimator(context, externalSettings = ExternalMeasurementSettings())
        feed(estimator, 0.0)
        val previous = estimator.poseProcessor()
        assertEquals(
            HistoricPositionStatus.AVAILABLE,
            estimator.getMapPositionAt(timestamp(SAMPLES - 1), HistoricMapPosition())
        )

        // a calibration replaces the pose processor: its states start again
        estimator.calibration = CalibrationResult(accelerometer = AccelerometerCalibration())

        assertNotSame(previous, estimator.poseProcessor())
        val result = untouchedHistoricPosition()
        assertEquals(
            HistoricPositionStatus.NOT_AVAILABLE,
            estimator.getMapPositionAt(timestamp(SAMPLES - 1), result)
        )
        assertEquals(UNTOUCHED_TIMESTAMP, result.timestampNs)

        // the new processor answers again once it has processed samples
        feed(estimator, 0.0, RESTART_TIMESTAMP)
        assertEquals(
            HistoricPositionStatus.AVAILABLE,
            estimator.getMapPositionAt(timestamp(SAMPLES - 1, RESTART_TIMESTAMP), result)
        )
        assertEquals(timestamp(SAMPLES - 1, RESTART_TIMESTAMP), result.timestampNs)
    }

    /**
     * Result of a past position query marked with [UNTOUCHED_TIMESTAMP], to check that a query
     * that does not return [HistoricPositionStatus.AVAILABLE] leaves it as it was.
     */
    private fun untouchedHistoricPosition() =
        HistoricMapPosition().apply { timestampNs = UNTOUCHED_TIMESTAMP }

    private fun LocalPoseEstimator.poseProcessor(): LocalPoseProcessor =
        requireNotNull(getPrivateProperty("poseProcessor"))

    private fun LocalPoseEstimator.rotationVectorProcessor(): AttitudeProcessor? =
        getPrivateProperty("rotationVectorProcessor")

    private fun LocalPoseEstimator.complementaryProcessor(): ComplementaryAttitudeProcessor? =
        getPrivateProperty("complementaryProcessor")

    private fun LocalPoseEstimator.kalmanProcessor(): KalmanAbsoluteAttitudeProcessor? =
        getPrivateProperty("kalmanProcessor")

    private fun assertDefaultKalmanNoise(estimator: LocalPoseEstimator) {
        val processor = requireNotNull(estimator.kalmanProcessor())
        assertEquals(
            KalmanAbsoluteAttitudeProcessor.DEFAULT_GYROSCOPE_NOISE_PSD,
            processor.gyroscopeNoisePsd,
            0.0
        )
        assertEquals(
            KalmanAbsoluteAttitudeProcessor.DEFAULT_ACCELEROMETER_NOISE_STANDARD_DEVIATION,
            processor.accelerometerNoiseStandardDeviation,
            0.0
        )
        assertEquals(
            KalmanAbsoluteAttitudeProcessor.DEFAULT_MAGNETOMETER_NOISE_STANDARD_DEVIATION,
            processor.magnetometerNoiseStandardDeviation,
            0.0
        )
        assertFalse(processor.isAccelerometerNoiseMeasured)
        assertFalse(processor.isMagnetometerNoiseMeasured)
    }

    private fun LocalPoseEstimator.rotationVectorCollector():
            AttitudeAccelerometerAndGyroscopeSyncedSensorCollector? =
        getPrivateProperty("rotationVectorCollector")

    private fun LocalPoseEstimator.fusedCollector():
            AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector? =
        getPrivateProperty("fusedCollector")

    private fun LocalPoseEstimator.fusedWithoutMagnetometerCollector():
            AccelerometerAndGyroscopeSyncedSensorCollector? =
        getPrivateProperty("fusedWithoutMagnetometerCollector")

    private fun LocalPoseEstimator.notifyAccuracy(type: SensorType, accuracy: SensorAccuracy) {
        val rotationVector = rotationVectorCollector()
        if (rotationVector != null) {
            requireNotNull(rotationVector.accuracyChangedListener)
                .onAccuracyChanged(rotationVector, type, accuracy)
        } else {
            val fused = requireNotNull(fusedCollector())
            requireNotNull(fused.accuracyChangedListener).onAccuracyChanged(fused, type, accuracy)
        }
    }

    /**
     * Replaces the collector of the estimator by a spy that does not touch the sensors and whose
     * start returns [startResult]. The listeners of the collector are kept.
     */
    private fun spyCollector(
        estimator: LocalPoseEstimator,
        startResult: Boolean
    ): com.irurueta.android.navigation.inertial.collectors.SyncedSensorCollector<*, *> {
        val rotationVector = estimator.rotationVectorCollector()
        return if (rotationVector != null) {
            val spy = spyk(rotationVector)
            every { spy.start(any()) }.returns(startResult)
            every { spy.stop() }.returns(Unit)
            estimator.setPrivateProperty("rotationVectorCollector", spy)
            spy
        } else {
            val spy = spyk(requireNotNull(estimator.fusedCollector()))
            every { spy.start(any()) }.returns(startResult)
            every { spy.stop() }.returns(Unit)
            estimator.setPrivateProperty("fusedCollector", spy)
            spy
        }
    }

    /**
     * Feeds [SAMPLES] samples of a flat device accelerating along its x axis through the
     * collector of the estimator, whatever its attitude source (see [fusedMeasurements] for the
     * fused sources).
     */
    private fun feed(
        estimator: LocalPoseEstimator,
        acceleration: Double,
        startTimestamp: Long = START_TIMESTAMP
    ) {
        if (estimator.attitudeSource == AttitudeSource.ROTATION_VECTOR) {
            feedRotationVector(
                estimator,
                (0 until SAMPLES).map {
                    rotationVectorMeasurement(
                        timestamp(it, startTimestamp),
                        FLAT_ATTITUDE,
                        flatForce(acceleration)
                    )
                }
            )
        } else {
            feedFused(estimator, fusedMeasurements(acceleration, startTimestamp))
        }
    }

    /**
     * Feeds [SAMPLES] samples of a flat device at rest to the estimator and to a reference pose
     * processor that runs the drift filter with default settings and receives the attitude of
     * the source of the estimator, the accelerometer and the gyroscope.
     *
     * @return the reference processor after the last sample.
     */
    private fun feedAtRestWithReference(
        estimator: LocalPoseEstimator,
        initialVelocity: NEDVelocity
    ): LocalPoseProcessor {
        val reference = LocalPoseProcessor(
            initialVelocity = initialVelocity,
            filterSettings = PoseFilterSettings()
        )
        when (estimator.attitudeSource) {
            AttitudeSource.ROTATION_VECTOR -> {
                val measurements = (0 until SAMPLES).map {
                    rotationVectorMeasurement(timestamp(it), FLAT_ATTITUDE, flatForce(0.0))
                }
                feedRotationVector(estimator, measurements)
                val attitudeProcessor = AttitudeProcessor()
                for (measurement in measurements) {
                    reference.process(
                        attitudeProcessor.process(requireNotNull(measurement.attitudeMeasurement)),
                        requireNotNull(measurement.accelerometerMeasurement),
                        requireNotNull(measurement.gyroscopeMeasurement),
                        measurement.timestamp
                    )
                }
            }

            AttitudeSource.COMPLEMENTARY -> {
                val measurements = fusedMeasurements(0.0)
                feedFused(estimator, measurements)
                val attitudeProcessor = ComplementaryAttitudeProcessor(
                    ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING
                )
                for (measurement in measurements) {
                    if (attitudeProcessor.process(measurement)) {
                        reference.process(
                            attitudeProcessor.fusedAttitude,
                            requireNotNull(measurement.accelerometerMeasurement),
                            requireNotNull(measurement.gyroscopeMeasurement),
                            measurement.timestamp
                        )
                    }
                }
            }

            AttitudeSource.KALMAN -> {
                val measurements = fusedMeasurements(0.0)
                feedFused(estimator, measurements)
                val attitudeProcessor = KalmanAbsoluteAttitudeProcessor(
                    computeExternalAcceleration = false,
                    computeEulerAngles = false,
                    computeCovariances = false,
                    computeEulerAnglesCovariance = false
                )
                attitudeProcessor.useWorldMagneticModel = false
                for (measurement in measurements) {
                    if (attitudeProcessor.process(measurement)) {
                        reference.process(
                            attitudeProcessor.bodyAttitude,
                            requireNotNull(measurement.accelerometerMeasurement),
                            requireNotNull(measurement.gyroscopeMeasurement),
                            measurement.timestamp
                        )
                    }
                }
            }
        }
        return reference
    }

    /**
     * Starts a real estimator on a mocked [SensorManager] that offers every sensor, and returns
     * the types of the sensors that were registered. The estimator is stopped afterwards.
     */
    private fun startWithMockedSensors(source: AttitudeSource, useMagnetometer: Boolean): List<Int> {
        val sensorManager = mockk<SensorManager>()
        val sensors = HashMap<Int, Sensor>()
        val registered = ArrayList<Int>()
        every { context.getSystemService(Context.SENSOR_SERVICE) }.returns(sensorManager)
        every { sensorManager.getDefaultSensor(any<Int>()) } answers {
            val type = firstArg<Int>()
            sensors.getOrPut(type) {
                mockk<Sensor>().also { every { it.type }.returns(type) }
            }
        }
        every {
            sensorManager.registerListener(
                any<SensorEventListener>(), any<Sensor>(), any<Int>(), any<Handler>()
            )
        } answers {
            registered.add(secondArg<Sensor>().type)
            true
        }
        every { sensorManager.unregisterListener(any<SensorEventListener>(), any<Sensor>()) }
            .returns(Unit)
        every { sensorManager.unregisterListener(any<SensorEventListener>()) }.returns(Unit)

        val estimator = LocalPoseEstimator(
            context, attitudeSource = source, useMagnetometer = useMagnetometer
        )
        try {
            assertTrue(estimator.start(START_TIMESTAMP))
        } finally {
            estimator.stop()
        }
        return registered
    }

    private fun feedWithoutMagnetometer(
        estimator: LocalPoseEstimator,
        measurements: List<AccelerometerAndGyroscopeSyncedSensorMeasurement>
    ) {
        val collector = requireNotNull(estimator.fusedWithoutMagnetometerCollector())
        val listener = requireNotNull(collector.measurementListener)
        for (measurement in measurements) {
            listener.onMeasurement(collector, measurement)
        }
    }

    /**
     * Same samples as [fusedMeasurements], without the magnetometer.
     */
    private fun accelerometerGyroscopeMeasurements(acceleration: Double) =
        (0 until SAMPLES).map {
            SensorFrame(
                timestamp(it),
                flatForce(if (it < STATIC_SAMPLES) 0.0 else acceleration),
                doubleArrayOf(0.0, 0.0, 0.0),
                doubleArrayOf(0.0, 25.0, -40.0)
            ).toAccelerometerGyroscope()
        }

    private fun feedRotationVector(
        estimator: LocalPoseEstimator,
        measurements: List<AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement>
    ) {
        val collector = requireNotNull(estimator.rotationVectorCollector())
        val listener = requireNotNull(collector.measurementListener)
        for (measurement in measurements) {
            listener.onMeasurement(collector, measurement)
        }
    }

    private fun feedFused(
        estimator: LocalPoseEstimator,
        measurements: List<AccelerometerGyroscopeAndMagnetometerSyncedSensorMeasurement>
    ) {
        val collector = requireNotNull(estimator.fusedCollector())
        val listener = requireNotNull(collector.measurementListener)
        for (measurement in measurements) {
            listener.onMeasurement(collector, measurement)
        }
    }

    /**
     * Builds [SAMPLES] samples of a flat device for the fused sources. The device stays at rest
     * during the first [STATIC_SAMPLES] samples, so that the attitude filter initialises with the
     * true tilt, and then accelerates along its x axis.
     */
    private fun fusedMeasurements(
        acceleration: Double,
        startTimestamp: Long = START_TIMESTAMP
    ) = (0 until SAMPLES).map {
        SensorFrame(
            timestamp(it, startTimestamp),
            flatForce(if (it < STATIC_SAMPLES) 0.0 else acceleration),
            doubleArrayOf(0.0, 0.0, 0.0),
            doubleArrayOf(0.0, 25.0, -40.0)
        ).toAccelerometerGyroscopeMagnetometer()
    }

    private fun rotationVectorMeasurement(
        timestamp: Long,
        enuAttitude: Quaternion,
        force: DoubleArray,
        angularSpeed: DoubleArray = doubleArrayOf(0.0, 0.0, 0.0),
        headingAccuracy: Float? = null
    ) = AttitudeAccelerometerAndGyroscopeSyncedSensorMeasurement(
        AttitudeSensorMeasurement(
            Quaternion(enuAttitude.a, enuAttitude.b, enuAttitude.c, enuAttitude.d),
            headingAccuracy,
            timestamp,
            SensorAccuracy.HIGH
        ),
        AccelerometerSensorMeasurement(
            force[0].toFloat(), force[1].toFloat(), force[2].toFloat(),
            null, null, null,
            timestamp, SensorAccuracy.HIGH, AccelerometerSensorType.ACCELEROMETER
        ),
        GyroscopeSensorMeasurement(
            angularSpeed[0].toFloat(), angularSpeed[1].toFloat(), angularSpeed[2].toFloat(),
            null, null, null,
            timestamp, SensorAccuracy.HIGH, GyroscopeSensorType.GYROSCOPE
        ),
        timestamp
    )

    /**
     * Specific force of a flat device (screen up) accelerating along its x axis, in the Android
     * device frame.
     */
    private fun flatForce(acceleration: Double) = doubleArrayOf(acceleration, 0.0, G)

    /**
     * Specific force of a device rolled [TILT] radians about its x axis and accelerating along
     * that axis, in the Android device frame: `Rᵀ [0, 0, g]` plus the acceleration.
     */
    private fun tiltedForce(acceleration: Double) =
        doubleArrayOf(acceleration, G * sin(TILT), G * cos(TILT))

    private fun timestamp(index: Int, startTimestamp: Long = START_TIMESTAMP) =
        startTimestamp + index * INTERVAL_NANOS

    private fun createLocation() = Location("test").apply {
        latitude = LATITUDE_DEGREES
        longitude = LONGITUDE_DEGREES
        altitude = HEIGHT
    }

    private fun assertAbout(expected: Location, actual: Location?) {
        assertEquals(expected.latitude, requireNotNull(actual).latitude, 0.0)
        assertEquals(expected.longitude, actual.longitude, 0.0)
        assertEquals(expected.altitude, actual.altitude, 0.0)
    }

    private fun assertLocation(location: Location) {
        assertEquals(LATITUDE_DEGREES, location.latitude, 0.0)
        assertEquals(LONGITUDE_DEGREES, location.longitude, 0.0)
        assertEquals(HEIGHT, location.altitude, 0.0)
    }

    private fun assertPosesEqual(expected: List<Pose>, actual: List<Pose>) {
        assertEquals(expected.size, actual.size)
        for (i in expected.indices) {
            assertEquals(expected[i].timestamp, actual[i].timestamp)
            assertArrayEquals(expected[i].rotation, actual[i].rotation, ABSOLUTE_ERROR)
            assertArrayEquals(expected[i].translation, actual[i].translation, ABSOLUTE_ERROR)
        }
    }

    private fun trace(covariance: AttitudeCovariance) =
        covariance.covariance[0] + covariance.covariance[4] + covariance.covariance[8]

    private fun norm(values: DoubleArray) =
        sqrt(values[0] * values[0] + values[1] * values[1] + values[2] * values[2])

    /**
     * Copy of a notified pose, taken because the estimator reuses the notified instance.
     */
    private inner class Pose(val timestamp: Long, transformation: EuclideanTransformation3D) {
        val rotation: DoubleArray = (transformation.rotation as Quaternion).let {
            doubleArrayOf(it.a, it.b, it.c, it.d)
        }

        val translation: DoubleArray = doubleArrayOf(
            transformation.translationX,
            transformation.translationY,
            transformation.translationZ
        )

        fun translationNorm() = norm(translation)
    }

    private companion object {
        const val G = 9.80665

        const val LATITUDE_DEGREES = 40.4

        const val LONGITUDE_DEGREES = -3.7

        const val HEIGHT = 650.0

        const val START_TIMESTAMP = 1_000_000_000L

        const val RESTART_TIMESTAMP = 60_000_000_000L

        /** Time (ns) written in a past position result to detect that a query changed it. */
        const val UNTOUCHED_TIMESTAMP = -1L

        const val INTERVAL_NANOS = 20_000_000L

        const val INTERVAL_SECONDS = 0.02

        const val SAMPLES = 100

        const val STATIC_SAMPLES = 25

        const val ACCELERATION = 1.0

        /** Minimum position change (m) produced by the accelerometer bias of the calibration. */
        const val MIN_CALIBRATION_EFFECT = 1e-3

        const val TILT = Math.PI / 6.0

        const val ABSOLUTE_ERROR = 1e-12

        /** Tolerance for values computed from single-precision sensor samples. */
        const val SMALL_ERROR = 1e-6

        /** Wrong initial speed (m/s) given to an estimator whose device is at rest. */
        const val REST_VELOCITY = 0.05

        /** Angular speed (rad/s) of a steady rotation, far above the detector threshold. */
        const val ROTATION_RATE = 0.5

        const val ANGLE_ERROR = 1e-11

        const val HEIGHT_ERROR = 1e-5

        /** Minimum displacement (m) or speed (m/s) expected after accelerating for two seconds. */
        const val MIN_DRIFT = 0.1

        /** Date at which the World Magnetic Model is evaluated: 1 July 2026 UTC. */
        const val WMM_TIME_MILLIS = 1_782_864_000_000L

        /** Minimum change of latitude or longitude (rad) expected after drifting. */
        const val MIN_ANGLE_DRIFT = 1e-9

        /** Largest translation (m) accepted for the first pose after a restart. */
        const val MAX_RESTART_TRANSLATION = 1e-3

        /** Measured noise of every sensor, different from the defaults. */
        val NOISE = SensorNoiseProfile(
            accelerometerStandardDeviation = 0.05,
            gyroscopeStandardDeviation = 0.002,
            magnetometerStandardDeviation = null,
            accelerometerPsd = 3e-5,
            gyroscopePsd = 4e-7,
            magnetometerPsd = null
        )

        /** Attitude of a flat device (screen up, top to the north) in ENU. */
        val FLAT_ATTITUDE = Quaternion(1.0, 0.0, 0.0, 0.0)

        /** Attitude of a device rolled [TILT] radians about its x axis, in ENU. */
        val TILTED_ATTITUDE = Quaternion(cos(TILT / 2.0), sin(TILT / 2.0), 0.0, 0.0)

        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
