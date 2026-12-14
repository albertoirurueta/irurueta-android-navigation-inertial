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

package com.irurueta.android.navigation.inertial.estimators.attitude

import android.content.Context
import android.location.Location
import android.os.SystemClock
import com.irurueta.android.navigation.inertial.collectors.AccelerometerAndGyroscopeSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.GravityAndGyroscopeSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.GravityGyroscopeAndMagnetometerSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.SensorDelay
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorType
import com.irurueta.android.navigation.inertial.processors.attitude.ComplementaryAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.attitude.ComplementaryAttitudeProcessor.Mode
import com.irurueta.android.navigation.inertial.processors.attitude.ComplementaryAttitudeProcessor.StepType
import com.irurueta.android.navigation.inertial.releaseMocks
import com.irurueta.android.navigation.inertial.simulation.SensorFrame
import com.irurueta.android.testutils.getPrivateProperty
import com.irurueta.android.testutils.setPrivateProperty
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.CoordinateTransformation
import com.irurueta.navigation.inertial.wmm.WorldMagneticModel
import io.mockk.Called
import io.mockk.every
import io.mockk.impl.annotations.MockK
import io.mockk.junit4.MockKRule
import io.mockk.mockkStatic
import io.mockk.spyk
import io.mockk.verify
import org.junit.AfterClass
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Rule
import org.junit.Test
import java.util.Date
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin

class ComplementaryAttitudeEstimatorTest {

    @get:Rule
    val mockkRule = MockKRule(this)

    @MockK(relaxUnitFun = true)
    private lateinit var attitudeListener: ComplementaryAttitudeEstimator.OnAttitudeAvailableListener

    @MockK(relaxUnitFun = true)
    private lateinit var accuracyChangedListener:
            ComplementaryAttitudeEstimator.OnAccuracyChangedListener

    @MockK
    private lateinit var context: Context

    @MockK
    private lateinit var location: Location

    @Test
    fun constructor_whenRequiredProperties_setsDefaultValues() {
        val estimator = ComplementaryAttitudeEstimator(context)

        assertSame(context, estimator.context)
        assertEquals(Mode.TILT_AND_HEADING, estimator.mode)
        assertNull(estimator.location)
        assertEquals(SensorDelay.GAME, estimator.sensorDelay)
        assertTrue(estimator.useAccelerometer)
        assertEquals(
            AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED,
            estimator.accelerometerSensorType
        )
        assertEquals(
            MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED,
            estimator.magnetometerSensorType
        )
        assertEquals(GyroscopeSensorType.GYROSCOPE_UNCALIBRATED, estimator.gyroscopeSensorType)
        assertNull(estimator.worldMagneticModel)
        assertNull(estimator.timestamp)
        assertFalse(estimator.useWorldMagneticModel)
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
        assertEquals(StepType.RUNGE_KUTTA, estimator.stepType)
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
        assertFalse(estimator.estimateCoordinateTransformation)
        assertTrue(estimator.estimateEulerAngles)
        assertNull(estimator.attitudeAvailableListener)
        assertNull(estimator.accuracyChangedListener)
        assertFalse(estimator.running)

        // processor defaults match the estimator defaults
        val processor = estimator.processor
        assertEquals(Mode.TILT_AND_HEADING, processor.mode)
        assertEquals(estimator.tiltTimeConstant, processor.tiltTimeConstant, 0.0)
        assertEquals(estimator.headingTimeConstant, processor.headingTimeConstant, 0.0)
        assertEquals(estimator.stepType, processor.stepType)
        assertEquals(estimator.accelerationGate, processor.accelerationGate, 0.0)
        assertEquals(estimator.magnetometerNormTolerance, processor.magnetometerNormTolerance, 0.0)
    }

    @Test
    fun constructor_whenAllProperties_forwardsEverythingToProcessorAndCollectors() {
        val worldMagneticModel = WorldMagneticModel()
        val timestamp = Date()
        val estimator = ComplementaryAttitudeEstimator(
            context,
            Mode.TILT_ONLY,
            location,
            SensorDelay.NORMAL,
            useAccelerometer = false,
            AccelerometerSensorType.ACCELEROMETER,
            MagnetometerSensorType.MAGNETOMETER,
            GyroscopeSensorType.GYROSCOPE,
            worldMagneticModel,
            timestamp,
            useWorldMagneticModel = true,
            tiltTimeConstant = 2.0,
            headingTimeConstant = 7.0,
            stepType = StepType.EULER,
            accelerationGate = 3.0,
            magnetometerNormTolerance = 0.5,
            estimateCoordinateTransformation = true,
            estimateEulerAngles = false,
            attitudeAvailableListener = attitudeListener,
            accuracyChangedListener = accuracyChangedListener
        )

        assertEquals(Mode.TILT_ONLY, estimator.mode)
        assertSame(location, estimator.location)
        assertEquals(SensorDelay.NORMAL, estimator.sensorDelay)
        assertFalse(estimator.useAccelerometer)
        assertEquals(AccelerometerSensorType.ACCELEROMETER, estimator.accelerometerSensorType)
        assertEquals(MagnetometerSensorType.MAGNETOMETER, estimator.magnetometerSensorType)
        assertEquals(GyroscopeSensorType.GYROSCOPE, estimator.gyroscopeSensorType)
        assertSame(worldMagneticModel, estimator.worldMagneticModel)
        assertSame(timestamp, estimator.timestamp)
        assertTrue(estimator.useWorldMagneticModel)
        assertEquals(2.0, estimator.tiltTimeConstant, 0.0)
        assertEquals(7.0, estimator.headingTimeConstant, 0.0)
        assertEquals(StepType.EULER, estimator.stepType)
        assertEquals(3.0, estimator.accelerationGate, 0.0)
        assertEquals(0.5, estimator.magnetometerNormTolerance, 0.0)
        assertTrue(estimator.estimateCoordinateTransformation)
        assertFalse(estimator.estimateEulerAngles)
        assertSame(attitudeListener, estimator.attitudeAvailableListener)
        assertSame(accuracyChangedListener, estimator.accuracyChangedListener)

        val processor = estimator.processor
        assertEquals(Mode.TILT_ONLY, processor.mode)
        assertSame(location, processor.location)
        assertSame(worldMagneticModel, processor.worldMagneticModel)
        assertSame(timestamp, processor.currentDate)
        assertTrue(processor.useWorldMagneticModel)
        assertEquals(2.0, processor.tiltTimeConstant, 0.0)
        assertEquals(7.0, processor.headingTimeConstant, 0.0)
        assertEquals(StepType.EULER, processor.stepType)
        assertEquals(3.0, processor.accelerationGate, 0.0)
        assertEquals(0.5, processor.magnetometerNormTolerance, 0.0)

        // sensor settings reach the collectors
        val accelerometerCollector = estimator.accelerometerAndGyroscopeCollector()
        assertEquals(AccelerometerSensorType.ACCELEROMETER, accelerometerCollector.accelerometerSensorType)
        assertEquals(GyroscopeSensorType.GYROSCOPE, accelerometerCollector.gyroscopeSensorType)
        assertEquals(SensorDelay.NORMAL, accelerometerCollector.accelerometerSensorDelay)
        assertEquals(SensorDelay.NORMAL, accelerometerCollector.gyroscopeSensorDelay)

        val gravityCollector = estimator.gravityAndGyroscopeCollector()
        assertEquals(GyroscopeSensorType.GYROSCOPE, gravityCollector.gyroscopeSensorType)
        assertEquals(SensorDelay.NORMAL, gravityCollector.gravitySensorDelay)
        assertEquals(SensorDelay.NORMAL, gravityCollector.gyroscopeSensorDelay)

        val accelerometerMagnetometerCollector = estimator.accelerometerMagnetometerCollector()
        assertEquals(
            AccelerometerSensorType.ACCELEROMETER,
            accelerometerMagnetometerCollector.accelerometerSensorType
        )
        assertEquals(
            MagnetometerSensorType.MAGNETOMETER,
            accelerometerMagnetometerCollector.magnetometerSensorType
        )
        assertEquals(
            GyroscopeSensorType.GYROSCOPE,
            accelerometerMagnetometerCollector.gyroscopeSensorType
        )
        assertEquals(SensorDelay.NORMAL, accelerometerMagnetometerCollector.magnetometerSensorDelay)

        val gravityMagnetometerCollector = estimator.gravityMagnetometerCollector()
        assertEquals(
            MagnetometerSensorType.MAGNETOMETER,
            gravityMagnetometerCollector.magnetometerSensorType
        )
        assertEquals(SensorDelay.NORMAL, gravityMagnetometerCollector.gravitySensorDelay)
    }

    @Test
    fun constructor_whenInvalidSettings_throwsIllegalArgumentException() {
        assertThrows(IllegalArgumentException::class.java) {
            ComplementaryAttitudeEstimator(context, tiltTimeConstant = 0.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            ComplementaryAttitudeEstimator(context, headingTimeConstant = -1.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            ComplementaryAttitudeEstimator(context, accelerationGate = 0.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            ComplementaryAttitudeEstimator(context, magnetometerNormTolerance = Double.NaN)
        }
    }

    @Test
    fun setters_whenValid_forwardToProcessor() {
        val estimator = ComplementaryAttitudeEstimator(context)
        val worldMagneticModel = WorldMagneticModel()
        val date = Date()

        estimator.location = location
        estimator.worldMagneticModel = worldMagneticModel
        estimator.timestamp = date
        estimator.useWorldMagneticModel = true
        estimator.tiltTimeConstant = 3.0
        estimator.headingTimeConstant = 9.0
        estimator.stepType = StepType.EULER
        estimator.accelerationGate = 4.0
        estimator.magnetometerNormTolerance = 0.2

        val processor = estimator.processor
        assertSame(location, estimator.location)
        assertSame(location, processor.location)
        assertSame(worldMagneticModel, estimator.worldMagneticModel)
        assertSame(worldMagneticModel, processor.worldMagneticModel)
        assertSame(date, estimator.timestamp)
        assertSame(date, processor.currentDate)
        assertTrue(estimator.useWorldMagneticModel)
        assertTrue(processor.useWorldMagneticModel)
        assertEquals(3.0, estimator.tiltTimeConstant, 0.0)
        assertEquals(3.0, processor.tiltTimeConstant, 0.0)
        assertEquals(9.0, estimator.headingTimeConstant, 0.0)
        assertEquals(9.0, processor.headingTimeConstant, 0.0)
        assertEquals(StepType.EULER, estimator.stepType)
        assertEquals(StepType.EULER, processor.stepType)
        assertEquals(4.0, estimator.accelerationGate, 0.0)
        assertEquals(4.0, processor.accelerationGate, 0.0)
        assertEquals(0.2, estimator.magnetometerNormTolerance, 0.0)
        assertEquals(0.2, processor.magnetometerNormTolerance, 0.0)
    }

    @Test
    fun setters_whenInvalid_throwIllegalArgumentExceptionAndKeepValue() {
        val estimator = ComplementaryAttitudeEstimator(context)

        assertThrows(IllegalArgumentException::class.java) { estimator.tiltTimeConstant = 0.0 }
        assertThrows(IllegalArgumentException::class.java) { estimator.headingTimeConstant = 0.0 }
        assertThrows(IllegalArgumentException::class.java) { estimator.accelerationGate = -1.0 }
        assertThrows(IllegalArgumentException::class.java) {
            estimator.magnetometerNormTolerance = 0.0
        }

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
    }

    @Test
    fun setters_whenRunning_throwIllegalStateException() {
        val estimator = ComplementaryAttitudeEstimator(context)
        startWithSucceedingCollector(estimator)
        assertTrue(estimator.running)

        assertThrows(IllegalStateException::class.java) {
            estimator.worldMagneticModel = WorldMagneticModel()
        }
        assertThrows(IllegalStateException::class.java) {
            estimator.useWorldMagneticModel = true
        }
        // live tunable properties can be changed while running
        estimator.tiltTimeConstant = 2.0
        estimator.location = null
        assertEquals(2.0, estimator.processor.tiltTimeConstant, 0.0)
    }

    @Test
    fun start_whenRunning_throwsIllegalStateException() {
        val estimator = ComplementaryAttitudeEstimator(context)
        startWithSucceedingCollector(estimator)

        assertThrows(IllegalStateException::class.java) { estimator.start(System.nanoTime()) }
    }

    @Test
    fun start_whenDefaultTimestamp_usesElapsedRealtime() {
        mockkStatic(SystemClock::class) {
            val timestamp = System.nanoTime()
            every { SystemClock.elapsedRealtimeNanos() }.returns(timestamp)

            val estimator = ComplementaryAttitudeEstimator(context)
            val collector = spyk(estimator.accelerometerMagnetometerCollector())
            every { collector.start(any()) }.returns(true)
            estimator.setPrivateProperty("accelerometerGyroscopeAndMagnetometerCollector", collector)

            assertTrue(estimator.start())

            verify(exactly = 1) { collector.start(timestamp) }
        }
    }

    @Test
    fun start_selectsCollectorFromModeAndUseAccelerometer() {
        for (mode in Mode.values()) {
            for (useAccelerometer in listOf(true, false)) {
                for (succeeds in listOf(true, false)) {
                    val estimator = ComplementaryAttitudeEstimator(
                        context,
                        mode,
                        useAccelerometer = useAccelerometer
                    )
                    val processorSpy = spyk(estimator.processor)
                    estimator.setPrivateProperty("processor", processorSpy)

                    val spies = spyAllCollectors(estimator, succeeds)

                    val timestamp = System.nanoTime()
                    assertEquals(succeeds, estimator.start(timestamp))
                    assertEquals(succeeds, estimator.running)

                    verify(exactly = 1) { processorSpy.reset() }

                    val expected = when {
                        mode == Mode.TILT_AND_HEADING && useAccelerometer -> 2
                        mode == Mode.TILT_AND_HEADING -> 3
                        useAccelerometer -> 0
                        else -> 1
                    }
                    spies.forEachIndexed { index, spy ->
                        if (index == expected) {
                            verify(exactly = 1) { spy.start(timestamp) }
                        } else {
                            verify(exactly = 0) { spy.start(any()) }
                        }
                    }
                }
            }
        }
    }

    @Test
    fun stop_stopsAllCollectorsAndClearsRunning() {
        val estimator = ComplementaryAttitudeEstimator(context)
        val spies = spyAllCollectors(estimator, true)
        assertTrue(estimator.start(System.nanoTime()))
        assertTrue(estimator.running)

        estimator.stop()

        assertFalse(estimator.running)
        spies.forEach { verify(exactly = 1) { it.stop() } }
    }

    @Test
    fun accuracyChanged_whenNoListener_makesNoAction() {
        val estimator = ComplementaryAttitudeEstimator(context)
        assertNull(estimator.accuracyChangedListener)

        val collector = estimator.accelerometerAndGyroscopeCollector()
        requireNotNull(collector.accuracyChangedListener)
            .onAccuracyChanged(collector, SensorType.GYROSCOPE, SensorAccuracy.LOW)

        verify { accuracyChangedListener wasNot Called }
    }

    @Test
    fun accuracyChanged_whenListener_notifiesForEveryCollector() {
        val estimator = ComplementaryAttitudeEstimator(
            context,
            accuracyChangedListener = accuracyChangedListener
        )

        estimator.accelerometerAndGyroscopeCollector().let {
            requireNotNull(it.accuracyChangedListener)
                .onAccuracyChanged(it, SensorType.GYROSCOPE_UNCALIBRATED, SensorAccuracy.LOW)
        }
        estimator.gravityAndGyroscopeCollector().let {
            requireNotNull(it.accuracyChangedListener)
                .onAccuracyChanged(it, SensorType.GRAVITY, SensorAccuracy.MEDIUM)
        }
        estimator.accelerometerMagnetometerCollector().let {
            requireNotNull(it.accuracyChangedListener)
                .onAccuracyChanged(it, SensorType.MAGNETOMETER, SensorAccuracy.HIGH)
        }
        estimator.gravityMagnetometerCollector().let {
            requireNotNull(it.accuracyChangedListener)
                .onAccuracyChanged(it, SensorType.MAGNETOMETER_UNCALIBRATED, SensorAccuracy.HIGH)
        }

        verify(exactly = 1) {
            accuracyChangedListener.onAccuracyChanged(
                estimator, SensorType.GYROSCOPE_UNCALIBRATED, SensorAccuracy.LOW
            )
        }
        verify(exactly = 1) {
            accuracyChangedListener.onAccuracyChanged(
                estimator, SensorType.GRAVITY, SensorAccuracy.MEDIUM
            )
        }
        verify(exactly = 1) {
            accuracyChangedListener.onAccuracyChanged(
                estimator, SensorType.MAGNETOMETER, SensorAccuracy.HIGH
            )
        }
        verify(exactly = 1) {
            accuracyChangedListener.onAccuracyChanged(
                estimator, SensorType.MAGNETOMETER_UNCALIBRATED, SensorAccuracy.HIGH
            )
        }
    }

    @Test
    fun measurement_whenNotProcessed_doesNotNotify() {
        val estimator = ComplementaryAttitudeEstimator(
            context,
            Mode.TILT_ONLY,
            attitudeAvailableListener = attitudeListener
        )

        // measurement without sensor data is not processed
        val collector = estimator.accelerometerAndGyroscopeCollector()
        requireNotNull(collector.measurementListener).onMeasurement(
            collector,
            com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerAndGyroscopeSyncedSensorMeasurement()
        )

        verify { attitudeListener wasNot Called }
    }

    @Test
    fun measurement_whenAccelerometerTiltOnly_notifiesWithEulerAnglesAndTransformation() {
        val estimator = ComplementaryAttitudeEstimator(
            context,
            Mode.TILT_ONLY,
            estimateCoordinateTransformation = true,
            estimateEulerAngles = true,
            attitudeAvailableListener = attitudeListener
        )

        feed(estimator, flatFrames(10))

        verify(atLeast = 1) {
            attitudeListener.onAttitudeAvailable(
                estimator,
                any(),
                any(),
                isNull(inverse = true),
                isNull(inverse = true),
                isNull(inverse = true),
                isNull(inverse = true)
            )
        }
    }

    @Test
    fun measurement_whenAllCollectors_notifiesWithoutOptionalData() {
        for (mode in Mode.values()) {
            for (useAccelerometer in listOf(true, false)) {
                val listener = io.mockk.mockk<ComplementaryAttitudeEstimator.OnAttitudeAvailableListener>(
                    relaxUnitFun = true
                )
                val estimator = ComplementaryAttitudeEstimator(
                    context,
                    mode,
                    useAccelerometer = useAccelerometer,
                    estimateCoordinateTransformation = false,
                    estimateEulerAngles = false,
                    attitudeAvailableListener = listener
                )

                feed(estimator, flatFrames(10))

                verify(atLeast = 1) {
                    listener.onAttitudeAvailable(estimator, any(), any(), null, null, null, null)
                }
            }
        }
    }

    @Test
    fun notifiedAttitude_isCopyOfProcessorAttitude() {
        var notified: Quaternion? = null
        val estimator = ComplementaryAttitudeEstimator(
            context,
            Mode.TILT_ONLY,
            attitudeAvailableListener = { _, attitude, _, _, _, _, _ -> notified = attitude }
        )

        feed(estimator, flatFrames(5))

        val attitude = requireNotNull(notified)
        assertEquals(estimator.processor.fusedAttitude, attitude)
        assertTrue(attitude !== estimator.processor.fusedAttitude)
    }

    // --- every constructor argument changes behaviour ---

    @Test
    fun tiltTimeConstant_changesHowFastTiltIsCorrected() {
        val fast = tiltOf(ComplementaryAttitudeEstimator(context, Mode.TILT_ONLY, tiltTimeConstant = 0.05))
        val slow = tiltOf(ComplementaryAttitudeEstimator(context, Mode.TILT_ONLY, tiltTimeConstant = 50.0))

        assertTrue("fast=$fast slow=$slow", fast > slow + Math.toRadians(5.0))
    }

    @Test
    fun accelerationGate_changesWhetherDisturbedSamplesAreUsed() {
        val tight = tiltOf(
            ComplementaryAttitudeEstimator(
                context, Mode.TILT_ONLY, tiltTimeConstant = 0.05, accelerationGate = 0.1
            ),
            tiltedMagnitudeFactor = 1.5
        )
        val wide = tiltOf(
            ComplementaryAttitudeEstimator(
                context, Mode.TILT_ONLY, tiltTimeConstant = 0.05, accelerationGate = 100.0
            ),
            tiltedMagnitudeFactor = 1.5
        )

        assertTrue("tight=$tight wide=$wide", wide > tight + Math.toRadians(5.0))
    }

    @Test
    fun stepType_changesIntegratedAttitude() {
        val euler = attitudeAfterOscillatingGyroscope(StepType.EULER)
        val rungeKutta = attitudeAfterOscillatingGyroscope(StepType.RUNGE_KUTTA)

        assertTrue(abs(euler.a - rungeKutta.a) + abs(euler.b - rungeKutta.b) +
                abs(euler.c - rungeKutta.c) + abs(euler.d - rungeKutta.d) > 1e-6)
    }

    @Test
    fun mode_changesWhetherHeadingFollowsMagnetometer() {
        val tiltOnly = yawChangeAfterMagneticRotation(Mode.TILT_ONLY, 0.2, 1.0, 0.3)
        val withHeading = yawChangeAfterMagneticRotation(Mode.TILT_AND_HEADING, 0.2, 1.0, 0.3)

        assertTrue("tiltOnly=$tiltOnly withHeading=$withHeading", withHeading > tiltOnly + Math.toRadians(5.0))
    }

    @Test
    fun headingTimeConstant_changesHowFastHeadingIsCorrected() {
        val fast = yawChangeAfterMagneticRotation(Mode.TILT_AND_HEADING, 0.05, 1.0, 0.3)
        val slow = yawChangeAfterMagneticRotation(Mode.TILT_AND_HEADING, 100.0, 1.0, 0.3)

        assertTrue("fast=$fast slow=$slow", fast > slow + Math.toRadians(5.0))
    }

    @Test
    fun magnetometerNormTolerance_changesWhetherDisturbedMagnetometerIsUsed() {
        val strict = yawChangeAfterMagneticRotation(Mode.TILT_AND_HEADING, 0.05, 1.5, 0.1)
        val lax = yawChangeAfterMagneticRotation(Mode.TILT_AND_HEADING, 0.05, 1.5, 10.0)

        assertTrue("strict=$strict lax=$lax", lax > strict + Math.toRadians(5.0))
    }

    @Test
    fun useAccelerometer_changesWhichSensorIsRead() {
        val gravityEstimator = ComplementaryAttitudeEstimator(
            context, Mode.TILT_ONLY, useAccelerometer = false, tiltTimeConstant = 0.05
        )
        val accelerometerEstimator = ComplementaryAttitudeEstimator(
            context, Mode.TILT_ONLY, useAccelerometer = true, tiltTimeConstant = 0.05
        )

        // the accelerometer reports flat and the gravity sensor tilted: results must differ
        val tiltedGravity = gravityFrames(tilted = true)
        feed(gravityEstimator, flatGravityFrames() + tiltedGravity)
        feed(accelerometerEstimator, flatFrames(60))

        val gravityTilt = tiltFromProcessor(gravityEstimator.processor.fusedAttitude)
        val accelerometerTilt = tiltFromProcessor(accelerometerEstimator.processor.fusedAttitude)
        assertTrue("g=$gravityTilt a=$accelerometerTilt", gravityTilt > accelerometerTilt + Math.toRadians(5.0))
    }

    @Test
    fun locationAndWorldMagneticModel_changeHeading() {
        every { location.latitude }.returns(40.0)
        every { location.longitude }.returns(-3.0)
        every { location.altitude }.returns(600.0)
        val date = Date(1_700_000_000_000L)

        val withoutModel = initialYaw(
            ComplementaryAttitudeEstimator(context, Mode.TILT_AND_HEADING)
        )
        val withModel = initialYaw(
            ComplementaryAttitudeEstimator(
                context,
                Mode.TILT_AND_HEADING,
                location,
                timestamp = date,
                useWorldMagneticModel = true
            )
        )
        val withModelNoLocation = initialYaw(
            ComplementaryAttitudeEstimator(
                context,
                Mode.TILT_AND_HEADING,
                null,
                timestamp = date,
                useWorldMagneticModel = true
            )
        )

        // declination in Madrid is a fraction of a degree to a few degrees: must differ
        assertTrue("without=$withoutModel with=$withModel", abs(withModel - withoutModel) > 1e-4)
        assertEquals(withoutModel, withModelNoLocation, 1e-9)
    }

    @Test
    fun uncalibratedMeasurements_areBiasCompensated() {
        val estimator = ComplementaryAttitudeEstimator(
            context, Mode.TILT_ONLY, tiltTimeConstant = 0.05
        )
        // uncalibrated = calibrated + bias, so subtracting the bias gives a flat phone
        val frames = (0 until 60).map { i ->
            SensorFrame(
                timestampNs = i * DT_NS,
                accelerometer = doubleArrayOf(0.5, 0.0, G),
                gyroscope = doubleArrayOf(0.0, 0.0, 0.0),
                magnetometer = doubleArrayOf(0.0, 25.0, -40.0),
                accelerometerBias = doubleArrayOf(0.5, 0.0, 0.0),
                gyroscopeBias = doubleArrayOf(0.0, 0.0, 0.0)
            )
        }
        feed(estimator, frames)

        assertEquals(0.0, tiltFromProcessor(estimator.processor.fusedAttitude), Math.toRadians(0.5))
    }

    // --- helpers ---

    private fun ComplementaryAttitudeEstimator.accelerometerAndGyroscopeCollector():
            AccelerometerAndGyroscopeSyncedSensorCollector =
        requireNotNull(getPrivateProperty("accelerometerAndGyroscopeCollector"))

    private fun ComplementaryAttitudeEstimator.gravityAndGyroscopeCollector():
            GravityAndGyroscopeSyncedSensorCollector =
        requireNotNull(getPrivateProperty("gravityAndGyroscopeCollector"))

    private fun ComplementaryAttitudeEstimator.accelerometerMagnetometerCollector():
            AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector =
        requireNotNull(getPrivateProperty("accelerometerGyroscopeAndMagnetometerCollector"))

    private fun ComplementaryAttitudeEstimator.gravityMagnetometerCollector():
            GravityGyroscopeAndMagnetometerSyncedSensorCollector =
        requireNotNull(getPrivateProperty("gravityGyroscopeAndMagnetometerCollector"))

    private fun startWithSucceedingCollector(estimator: ComplementaryAttitudeEstimator) {
        spyAllCollectors(estimator, true)
        assertTrue(estimator.start(System.nanoTime()))
    }

    /**
     * Replaces the four collectors by spies whose start returns [startResult]. Order:
     * accelerometer+gyro, gravity+gyro, accelerometer+gyro+magnetometer, gravity+gyro+magnetometer.
     */
    private fun spyAllCollectors(
        estimator: ComplementaryAttitudeEstimator,
        startResult: Boolean
    ): List<com.irurueta.android.navigation.inertial.collectors.SyncedSensorCollector<*, *>> {
        val a = spyk(estimator.accelerometerAndGyroscopeCollector())
        val g = spyk(estimator.gravityAndGyroscopeCollector())
        val am = spyk(estimator.accelerometerMagnetometerCollector())
        val gm = spyk(estimator.gravityMagnetometerCollector())
        every { a.start(any()) }.returns(startResult)
        every { g.start(any()) }.returns(startResult)
        every { am.start(any()) }.returns(startResult)
        every { gm.start(any()) }.returns(startResult)
        every { a.stop() }.returns(Unit)
        every { g.stop() }.returns(Unit)
        every { am.stop() }.returns(Unit)
        every { gm.stop() }.returns(Unit)
        estimator.setPrivateProperty("accelerometerAndGyroscopeCollector", a)
        estimator.setPrivateProperty("gravityAndGyroscopeCollector", g)
        estimator.setPrivateProperty("accelerometerGyroscopeAndMagnetometerCollector", am)
        estimator.setPrivateProperty("gravityGyroscopeAndMagnetometerCollector", gm)
        return listOf(a, g, am, gm)
    }

    /**
     * Feeds frames to the collector that matches the estimator's mode and sensor selection, as the
     * sensor stack would do.
     */
    private fun feed(estimator: ComplementaryAttitudeEstimator, frames: List<SensorFrame>) {
        val withHeading = estimator.mode == Mode.TILT_AND_HEADING
        for (frame in frames) {
            when {
                withHeading && estimator.useAccelerometer -> {
                    val c = estimator.accelerometerMagnetometerCollector()
                    requireNotNull(c.measurementListener)
                        .onMeasurement(c, frame.toAccelerometerGyroscopeMagnetometer())
                }

                withHeading -> {
                    val c = estimator.gravityMagnetometerCollector()
                    requireNotNull(c.measurementListener)
                        .onMeasurement(c, frame.toGravityGyroscopeMagnetometer())
                }

                estimator.useAccelerometer -> {
                    val c = estimator.accelerometerAndGyroscopeCollector()
                    requireNotNull(c.measurementListener)
                        .onMeasurement(c, frame.toAccelerometerGyroscope())
                }

                else -> {
                    val c = estimator.gravityAndGyroscopeCollector()
                    requireNotNull(c.measurementListener)
                        .onMeasurement(c, frame.toGravityGyroscope())
                }
            }
        }
    }

    private fun frame(
        index: Int,
        accelerometer: DoubleArray = doubleArrayOf(0.0, 0.0, G),
        gyroscope: DoubleArray = doubleArrayOf(0.0, 0.0, 0.0),
        magnetometer: DoubleArray = doubleArrayOf(0.0, 25.0, -40.0),
        gravity: DoubleArray = accelerometer
    ) = SensorFrame(index * DT_NS, accelerometer, gyroscope, magnetometer, gravity)

    private fun flatFrames(count: Int) = (0 until count).map { frame(it) }

    private fun flatGravityFrames() = flatFrames(30)

    private fun gravityFrames(tilted: Boolean): List<SensorFrame> {
        val angle = if (tilted) Math.toRadians(40.0) else 0.0
        val g = doubleArrayOf(0.0, G * sin(angle), G * cos(angle))
        return (30 until 90).map { frame(it, accelerometer = g, gravity = g) }
    }

    /**
     * Runs 30 flat samples followed by 60 tilted ones (40 degrees about x) and returns the final
     * tilt angle in radians.
     */
    private fun tiltOf(
        estimator: ComplementaryAttitudeEstimator,
        tiltedMagnitudeFactor: Double = 1.0
    ): Double {
        val angle = Math.toRadians(40.0)
        val tilted = doubleArrayOf(
            0.0,
            G * sin(angle) * tiltedMagnitudeFactor,
            G * cos(angle) * tiltedMagnitudeFactor
        )
        val frames = flatFrames(30) +
                (30 until 90).map { frame(it, accelerometer = tilted, gravity = tilted) }
        feed(estimator, frames)
        return tiltFromProcessor(estimator.processor.fusedAttitude)
    }

    /**
     * Angle between the body z axis and the navigation down axis.
     */
    private fun tiltFromProcessor(attitude: Quaternion): Double {
        val euler = DoubleArray(Quaternion.N_ANGLES)
        attitude.toEulerAngles(euler)
        // roll and pitch combine into the tilt of the z axis
        return kotlin.math.acos((cos(euler[0]) * cos(euler[1])).coerceIn(-1.0, 1.0))
    }

    private fun attitudeAfterOscillatingGyroscope(stepType: StepType): Quaternion {
        val estimator = ComplementaryAttitudeEstimator(
            context,
            Mode.TILT_ONLY,
            tiltTimeConstant = 1e6,
            stepType = stepType
        )
        val frames = (0 until 100).map { i ->
            val t = i * DT_NS * 1e-9
            frame(i, gyroscope = doubleArrayOf(5.0 * sin(40.0 * t), 3.0 * cos(25.0 * t), 0.0))
        }
        feed(estimator, frames)
        return Quaternion(estimator.processor.fusedAttitude)
    }

    /**
     * Initialises with a magnetic field and then rotates it 60 degrees about the vertical, with
     * the gyroscope still, returning the absolute yaw change in radians.
     */
    private fun yawChangeAfterMagneticRotation(
        mode: Mode,
        headingTimeConstant: Double,
        magneticScale: Double,
        magnetometerNormTolerance: Double
    ): Double {
        val estimator = ComplementaryAttitudeEstimator(
            context,
            mode,
            headingTimeConstant = headingTimeConstant,
            magnetometerNormTolerance = magnetometerNormTolerance
        )
        val first = (0 until 30).map { frame(it) }
        val h = Math.toRadians(60.0)
        val rotated = doubleArrayOf(
            25.0 * sin(h) * magneticScale,
            25.0 * cos(h) * magneticScale,
            -40.0 * magneticScale
        )
        val second = (30 until 90).map { frame(it, magnetometer = rotated) }

        feed(estimator, first)
        val before = yawOf(estimator.processor.fusedAttitude)
        feed(estimator, second)
        val after = yawOf(estimator.processor.fusedAttitude)
        return abs(wrap(after - before))
    }

    private fun initialYaw(estimator: ComplementaryAttitudeEstimator): Double {
        feed(estimator, flatFrames(3))
        return yawOf(estimator.processor.fusedAttitude)
    }

    /**
     * Heading of the body y axis (north of a flat phone) in the NED frame.
     */
    private fun yawOf(attitude: Quaternion): Double {
        val a = attitude.a
        val b = attitude.b
        val c = attitude.c
        val d = attitude.d
        val north = 2.0 * (b * c - a * d)
        val east = 1.0 - 2.0 * (b * b + d * d)
        return kotlin.math.atan2(east, north)
    }

    private fun wrap(angle: Double): Double {
        var a = angle
        while (a > Math.PI) a -= 2 * Math.PI
        while (a < -Math.PI) a += 2 * Math.PI
        return a
    }

    private companion object {
        const val G = 9.80665
        const val DT_NS = 20_000_000L

        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
