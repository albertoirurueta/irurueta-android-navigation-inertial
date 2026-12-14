/*
 * Copyright (C) 2025 Alberto Irurueta Carro (alberto@irurueta.com)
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

package com.irurueta.android.navigation.inertial.calibration

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.location.Location
import android.os.Handler
import com.irurueta.android.navigation.inertial.GravityHelper
import com.irurueta.android.navigation.inertial.calibration.builder.InternalAccelerometerCalibratorBuilder
import com.irurueta.android.navigation.inertial.calibration.intervals.AccelerometerIntervalDetector
import com.irurueta.android.navigation.inertial.calibration.intervals.IntervalDetector
import com.irurueta.android.navigation.inertial.calibration.intervals.measurements.AccelerometerMeasurementGenerator
import com.irurueta.android.navigation.inertial.calibration.intervals.measurements.SingleSensorCalibrationMeasurementGenerator
import com.irurueta.android.navigation.inertial.calibration.noise.AccelerometerNoiseEstimator
import com.irurueta.android.navigation.inertial.calibration.noise.AccumulatedMeasurementEstimator
import com.irurueta.android.navigation.inertial.calibration.noise.GravityNormEstimator
import com.irurueta.android.navigation.inertial.releaseMocks
import com.irurueta.android.testutils.getPrivateProperty
import com.irurueta.navigation.inertial.calibration.StandardDeviationBodyKinematics
import com.irurueta.navigation.inertial.calibration.accelerometer.AccelerometerNonLinearCalibrator
import com.irurueta.navigation.inertial.calibration.accelerometer.KnownPositionAccelerometerCalibrator
import io.mockk.every
import io.mockk.justRun
import io.mockk.mockk
import io.mockk.mockkConstructor
import io.mockk.spyk
import io.mockk.verify
import java.util.concurrent.Executor
import org.junit.AfterClass
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner

/**
 * Verifies the lifecycle contract of calibrators and of the estimators they use:
 * - `start()` is atomic: a failure leaves nothing running or registered and a later `start()`
 * succeeds.
 * - `calibrate()` is valid once calibrator is ready, without needing to call `stop()`, also from
 * the listener notifying that calibrator is ready, which is notified once collection has stopped.
 * - internal calibrators are built when the solve starts, using the settings at that moment.
 * - `gravityNorm` obtained from a location survives `start()`.
 */
@RunWith(RobolectricTestRunner::class)
class CalibratorLifecycleTest {

    private val context = mockk<Context>()
    private val sensorManager = mockk<SensorManager>()
    private val sensors = mutableMapOf<Int, Sensor>()
    private val failingSensorTypes = mutableSetOf<Int>()
    private val registeredSensors = mutableSetOf<Sensor>()
    private val attemptedSensorTypes = mutableListOf<Int>()

    @Before
    fun setUp() {
        every { context.getSystemService(Context.SENSOR_SERVICE) }.returns(sensorManager)
        every { sensorManager.getDefaultSensor(any()) }.answers {
            sensors.getOrPut(firstArg<Int>()) {
                mockk<Sensor>(relaxed = true).also { sensor ->
                    every { sensor.type }.returns(firstArg<Int>())
                }
            }
        }
        every {
            sensorManager.registerListener(
                any<SensorEventListener>(),
                any<Sensor>(),
                any<Int>(),
                any<Handler>()
            )
        }.answers {
            val sensor = secondArg<Sensor>()
            attemptedSensorTypes.add(sensor.type)
            if (failingSensorTypes.contains(sensor.type)) {
                false
            } else {
                registeredSensors.add(sensor)
                true
            }
        }
        every { sensorManager.unregisterListener(any<SensorEventListener>(), any<Sensor>()) }
            .answers {
                registeredSensors.remove(secondArg<Sensor>())
                Unit
            }
        every { sensorManager.unregisterListener(any<SensorEventListener>()) }.answers {
            registeredSensors.clear()
            Unit
        }
    }

    @Test
    fun start_whenAnySensorMissing_leavesCalibratorsStoppedAndNothingRegistered() {
        data class Case(
            val name: String,
            val failingTypes: List<Int>,
            val create: () -> Lifecycle
        )

        val cases = listOf(
            Case(
                "accelerometer",
                listOf(ACCELEROMETER, GRAVITY)
            ) { lifecycle(StaticIntervalAccelerometerCalibrator(context)) },
            Case(
                "single sensor accelerometer",
                listOf(ACCELEROMETER, GRAVITY)
            ) { lifecycle(SingleSensorStaticIntervalAccelerometerCalibrator(context)) },
            Case(
                "accelerometer and gyroscope",
                listOf(ACCELEROMETER, GYROSCOPE, GRAVITY)
            ) { lifecycle(StaticIntervalAccelerometerAndGyroscopeCalibrator(context)) },
            Case(
                "accelerometer, gyroscope and magnetometer",
                listOf(ACCELEROMETER, GYROSCOPE, MAGNETOMETER, GRAVITY)
            ) { lifecycle(StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator(context)) },
            Case(
                "gyroscope",
                listOf(ACCELEROMETER, GYROSCOPE)
            ) { lifecycle(StaticIntervalGyroscopeCalibrator(context)) },
            Case(
                "magnetometer",
                listOf(ACCELEROMETER, MAGNETOMETER)
            ) { lifecycle(StaticIntervalMagnetometerCalibrator(context)) },
            Case(
                "single sensor magnetometer",
                listOf(MAGNETOMETER)
            ) { lifecycle(SingleSensorStaticIntervalMagnetometerCalibrator(context)) }
        )

        for (case in cases) {
            for (failingType in case.failingTypes) {
                failingSensorTypes.clear()
                registeredSensors.clear()
                failingSensorTypes.add(failingType)

                val lifecycle = case.create()
                val message = "${case.name} failing sensor type $failingType"

                assertThrows(message, IllegalStateException::class.java) { lifecycle.start() }
                assertFalse(message, lifecycle.running())
                assertTrue(message, registeredSensors.isEmpty())

                // once sensor becomes available, a new start succeeds
                failingSensorTypes.clear()
                lifecycle.start()
                assertTrue(message, lifecycle.running())
                assertFalse(message, registeredSensors.isEmpty())

                lifecycle.stop()
                assertFalse(message, lifecycle.running())
                assertTrue(message, registeredSensors.isEmpty())
            }
        }
    }

    @Test
    fun start_whenGravitySensorMissing_doesNotStartAccelerometer() {
        failingSensorTypes.add(GRAVITY)

        val calibrator = StaticIntervalAccelerometerCalibrator(context)
        assertThrows(IllegalStateException::class.java) { calibrator.start() }

        assertFalse(calibrator.running)
        assertFalse(attemptedSensorTypes.contains(ACCELEROMETER))
    }

    @Test
    fun start_whenGeneratorFails_stopsGravityEstimator() {
        val calibrator = StaticIntervalAccelerometerCalibrator(context)
        failingSensorTypes.add(ACCELEROMETER)

        assertThrows(IllegalStateException::class.java) { calibrator.start() }

        val gravityNormEstimator: GravityNormEstimator? =
            calibrator.getPrivateProperty("gravityNormEstimator")
        requireNotNull(gravityNormEstimator)
        assertFalse(gravityNormEstimator.running)
        assertFalse(calibrator.running)
        assertTrue(registeredSensors.isEmpty())
    }

    @Test
    fun start_whenEstimatorsAndDetectorsFail_leavesThemStopped() {
        failingSensorTypes.add(GRAVITY)
        failingSensorTypes.add(ACCELEROMETER)

        val gravityEstimator = GravityNormEstimator(context)
        assertThrows(IllegalStateException::class.java) { gravityEstimator.start() }
        assertFalse(gravityEstimator.running)

        val noiseEstimator = AccelerometerNoiseEstimator(context)
        assertThrows(IllegalStateException::class.java) { noiseEstimator.start() }
        assertFalse(noiseEstimator.running)

        val detector = AccelerometerIntervalDetector(context)
        assertThrows(IllegalStateException::class.java) { detector.start() }
        assertFalse(detector.running)

        assertTrue(registeredSensors.isEmpty())

        failingSensorTypes.clear()
        gravityEstimator.start()
        noiseEstimator.start()
        detector.start()
        assertTrue(gravityEstimator.running)
        assertTrue(noiseEstimator.running)
        assertTrue(detector.running)

        gravityEstimator.stop()
        noiseEstimator.stop()
        detector.stop()
        assertTrue(registeredSensors.isEmpty())
    }

    @Test
    fun calibrate_whenReadyAfterAutomaticStop_worksWithoutStop() {
        val readyListener = mockk<
                StaticIntervalWithMeasurementGeneratorCalibrator.OnReadyToSolveCalibrationListener<StaticIntervalAccelerometerCalibrator>>(
            relaxUnitFun = true
        )
        val completedListener = mockk<
                StaticIntervalWithMeasurementGeneratorCalibrator.OnCalibrationCompletedListener<StaticIntervalAccelerometerCalibrator>>(
            relaxUnitFun = true
        )
        val stoppedListener = mockk<
                StaticIntervalWithMeasurementGeneratorCalibrator.OnStoppedListener<StaticIntervalAccelerometerCalibrator>>(
            relaxUnitFun = true
        )
        val calibrator = StaticIntervalAccelerometerCalibrator(
            context,
            solveCalibrationWhenEnoughMeasurements = false,
            location = getLocation(),
            readyToSolveCalibrationListener = readyListener,
            calibrationCompletedListener = completedListener,
            stoppedListener = stoppedListener
        )
        calibrator.solveExecutor = Executor { it.run() }

        // not ready
        assertFalse(calibrator.isReadyToSolveCalibration)
        assertThrows(IllegalStateException::class.java) { calibrator.calibrate() }

        calibrator.start()
        assertTrue(calibrator.running)

        // collect all but one measurement: still collecting
        val measurement = StandardDeviationBodyKinematics()
        (1 until calibrator.requiredMeasurements).forEach { _ ->
            calibrator.accelerometerMeasurements.add(measurement)
        }
        assertThrows(IllegalStateException::class.java) { calibrator.calibrate() }

        // last measurement triggers the automatic stop
        generateAccelerometerMeasurement(calibrator, measurement)

        verify(exactly = 1) { readyListener.onReadyToSolveCalibration(calibrator) }
        verify(exactly = 1) { stoppedListener.onStopped(calibrator) }
        assertFalse(calibrator.running)
        assertTrue(registeredSensors.isEmpty())
        assertTrue(calibrator.isReadyToSolveCalibration)

        // nothing is built nor solved until requested
        assertNull(calibrator.getPrivateProperty("accelerometerInternalCalibrator"))
        assertFalse(calibrator.isSolving)

        val internalCalibrator = mockk<AccelerometerNonLinearCalibrator>()
        justRun { internalCalibrator.calibrate() }
        usingInternalCalibrator(internalCalibrator) {
            assertTrue(calibrator.calibrate())
        }

        assertSame(
            internalCalibrator,
            calibrator.getPrivateProperty("accelerometerInternalCalibrator")
        )
        verify(exactly = 1) { internalCalibrator.calibrate() }
        verify(exactly = 1) { completedListener.onCalibrationCompleted(calibrator) }
        assertFalse(calibrator.running)
    }

    @Test
    fun calibrate_whenSolveInProgress_throwsIllegalStateException() {
        var reentrantFailure: Exception? = null
        lateinit var calibrator: StaticIntervalAccelerometerCalibrator
        calibrator = StaticIntervalAccelerometerCalibrator(
            context,
            location = getLocation(),
            calibrationSolvingStartedListener = {
                try {
                    calibrator.calibrate()
                } catch (e: IllegalStateException) {
                    reentrantFailure = e
                }
            }
        )
        calibrator.solveExecutor = Executor { it.run() }
        val measurement = StandardDeviationBodyKinematics()
        (1..calibrator.requiredMeasurements).forEach { _ ->
            calibrator.accelerometerMeasurements.add(measurement)
        }
        val internalCalibrator = mockk<AccelerometerNonLinearCalibrator>()
        justRun { internalCalibrator.calibrate() }
        usingInternalCalibrator(internalCalibrator) {
            assertTrue(calibrator.calibrate())
        }

        assertTrue(reentrantFailure is IllegalStateException)
        verify(exactly = 1) { internalCalibrator.calibrate() }
    }

    @Test
    fun calibrate_whenSingleSensorReadyAfterAutomaticStop_worksWithoutStop() {
        val calibrator = SingleSensorStaticIntervalAccelerometerCalibrator(
            context,
            solveCalibrationWhenEnoughMeasurements = false,
            location = getLocation()
        )
        calibrator.solveExecutor = Executor { it.run() }
        assertFalse(calibrator.isReadyToSolveCalibration)
        assertThrows(IllegalStateException::class.java) { calibrator.calibrate() }

        calibrator.start()
        (1..calibrator.requiredMeasurements).forEach { _ ->
            assertThrows(IllegalStateException::class.java) { calibrator.calibrate() }
            detectDynamicInterval(calibrator)
        }

        assertFalse(calibrator.running)
        assertTrue(calibrator.isReadyToSolveCalibration)
        assertTrue(registeredSensors.isEmpty())

        // nothing is built nor solved until requested
        assertNull(calibrator.getPrivateProperty("internalCalibrator"))
        assertFalse(calibrator.isSolving)

        val internalCalibrator = mockk<AccelerometerNonLinearCalibrator>()
        justRun { internalCalibrator.calibrate() }
        usingInternalCalibrator(internalCalibrator) {
            assertTrue(calibrator.calibrate())
        }

        assertSame(internalCalibrator, calibrator.getPrivateProperty("internalCalibrator"))
        verify(exactly = 1) { internalCalibrator.calibrate() }
    }

    @Test
    fun calibrate_whenInternalCalibratorCannotBeBuilt_throwsIllegalStateExceptionAndDoesNotSolve() {
        // neither location nor an estimated gravity norm are available
        val calibrator = StaticIntervalAccelerometerCalibrator(context)
        val pending = mutableListOf<Runnable>()
        calibrator.solveExecutor = Executor { pending.add(it) }
        val measurement = StandardDeviationBodyKinematics()
        (1..calibrator.requiredMeasurements).forEach { _ ->
            calibrator.accelerometerMeasurements.add(measurement)
        }
        assertTrue(calibrator.isReadyToSolveCalibration)
        assertNull(calibrator.gravityNorm)

        assertThrows(IllegalStateException::class.java) { calibrator.calibrate() }

        assertFalse(calibrator.isSolving)
        assertTrue(pending.isEmpty())
        assertNull(calibrator.getPrivateProperty("accelerometerInternalCalibrator"))
    }

    @Test
    fun calibrate_whenSettingsChangeAfterReady_buildsInternalCalibratorWithCurrentSettings() {
        val calibrator = StaticIntervalAccelerometerCalibrator(
            context,
            solveCalibrationWhenEnoughMeasurements = false,
            location = getLocation()
        )
        // the solve is held, so that only what calibrate() builds is checked
        val pending = mutableListOf<Runnable>()
        calibrator.solveExecutor = Executor { pending.add(it) }

        calibrator.start()
        val measurement = StandardDeviationBodyKinematics()
        (1 until calibrator.requiredMeasurements).forEach { _ ->
            calibrator.accelerometerMeasurements.add(measurement)
        }
        generateAccelerometerMeasurement(calibrator, measurement)

        assertFalse(calibrator.running)
        assertTrue(calibrator.isReadyToSolveCalibration)
        assertNull(calibrator.getPrivateProperty("accelerometerInternalCalibrator"))

        // settings changed once measurements have been collected
        calibrator.accelerometerInitialBiasX = INITIAL_BIAS_X
        calibrator.accelerometerInitialBiasY = INITIAL_BIAS_Y
        calibrator.accelerometerInitialBiasZ = INITIAL_BIAS_Z
        calibrator.isAccelerometerCommonAxisUsed = true
        assertTrue(calibrator.isReadyToSolveCalibration)

        assertTrue(calibrator.calibrate())

        val internalCalibrator: AccelerometerNonLinearCalibrator? =
            calibrator.getPrivateProperty("accelerometerInternalCalibrator")
        val built = internalCalibrator as KnownPositionAccelerometerCalibrator
        assertSame(calibrator.accelerometerMeasurements, built.measurements)
        assertEquals(INITIAL_BIAS_X, built.initialBiasX, 0.0)
        assertEquals(INITIAL_BIAS_Y, built.initialBiasY, 0.0)
        assertEquals(INITIAL_BIAS_Z, built.initialBiasZ, 0.0)
        assertTrue(built.isCommonAxisUsed)
        assertEquals(1, pending.size)
    }

    @Test
    fun calibrate_whenSingleSensorSettingsChangeAfterReady_buildsInternalCalibratorWithCurrentSettings() {
        val calibrator = SingleSensorStaticIntervalAccelerometerCalibrator(
            context,
            solveCalibrationWhenEnoughMeasurements = false,
            location = getLocation()
        )
        // the solve is held, so that only what calibrate() builds is checked
        val pending = mutableListOf<Runnable>()
        calibrator.solveExecutor = Executor { pending.add(it) }

        calibrator.start()
        (1..calibrator.requiredMeasurements).forEach { _ ->
            detectDynamicInterval(calibrator)
        }

        assertFalse(calibrator.running)
        assertTrue(calibrator.isReadyToSolveCalibration)
        assertNull(calibrator.getPrivateProperty("internalCalibrator"))

        // settings changed once measurements have been collected
        calibrator.initialBiasX = INITIAL_BIAS_X
        calibrator.initialBiasY = INITIAL_BIAS_Y
        calibrator.initialBiasZ = INITIAL_BIAS_Z
        calibrator.isCommonAxisUsed = true
        assertTrue(calibrator.isReadyToSolveCalibration)

        assertTrue(calibrator.calibrate())

        val internalCalibrator: AccelerometerNonLinearCalibrator? =
            calibrator.getPrivateProperty("internalCalibrator")
        val built = internalCalibrator as KnownPositionAccelerometerCalibrator
        assertSame(calibrator.measurements, built.measurements)
        assertEquals(INITIAL_BIAS_X, built.initialBiasX, 0.0)
        assertEquals(INITIAL_BIAS_Y, built.initialBiasY, 0.0)
        assertEquals(INITIAL_BIAS_Z, built.initialBiasZ, 0.0)
        assertTrue(built.isCommonAxisUsed)
        assertEquals(1, pending.size)
    }

    @Test
    fun readyToSolveCalibration_whenEnoughMeasurements_isNotifiedOnceStoppedAndBeforeStopped() {
        val events = mutableListOf<String>()
        val pending = mutableListOf<Runnable>()
        var runningWhenReady: Boolean? = null
        var registeredSensorsWhenReady: Int? = null
        var readyToSolveWhenReady: Boolean? = null
        var calibrateResult: Boolean? = null
        val calibrator = StaticIntervalAccelerometerCalibrator(
            context,
            solveCalibrationWhenEnoughMeasurements = false,
            location = getLocation(),
            readyToSolveCalibrationListener = { c ->
                events.add("ready")
                runningWhenReady = c.running
                registeredSensorsWhenReady = registeredSensors.size
                readyToSolveWhenReady = c.isReadyToSolveCalibration
                // calibration can be solved from the listener
                calibrateResult = c.calibrate()
            },
            calibrationSolvingStartedListener = { events.add("started") },
            calibrationCompletedListener = { events.add("completed") },
            errorListener = { _, _ -> events.add("error") },
            stoppedListener = { events.add("stopped") }
        )
        calibrator.solveExecutor = Executor { pending.add(it) }

        calibrator.start()
        assertFalse(registeredSensors.isEmpty())
        val measurement = StandardDeviationBodyKinematics()
        (1 until calibrator.requiredMeasurements).forEach { _ ->
            calibrator.accelerometerMeasurements.add(measurement)
        }
        assertTrue(events.isEmpty())

        val internalCalibrator = mockk<AccelerometerNonLinearCalibrator>()
        justRun { internalCalibrator.calibrate() }
        usingInternalCalibrator(internalCalibrator) {
            // last measurement triggers the automatic stop
            generateAccelerometerMeasurement(calibrator, measurement)
        }

        // ready is notified once collection has stopped, and before stopped is notified
        assertEquals(listOf("ready", "stopped"), events)
        assertEquals(false, runningWhenReady)
        assertEquals(0, registeredSensorsWhenReady)
        assertEquals(true, readyToSolveWhenReady)
        assertEquals(true, calibrateResult)
        assertFalse(calibrator.running)
        assertTrue(calibrator.isSolving)
        assertEquals(1, pending.size)
        assertSame(
            internalCalibrator,
            calibrator.getPrivateProperty("accelerometerInternalCalibrator")
        )

        // the solve requested from the listener completes
        pending[0].run()

        assertEquals(listOf("ready", "stopped", "started", "completed"), events)
        assertFalse(calibrator.isSolving)
        verify(exactly = 1) { internalCalibrator.calibrate() }
    }

    @Test
    fun calibrate_whenCalledFromReadyListenerAndSolvedAutomatically_solvesOnlyOnce() {
        val events = mutableListOf<String>()
        val pending = mutableListOf<Runnable>()
        var calibrateResult: Boolean? = null
        var internalCalibratorWhenReady: Any? = null
        val calibrator = StaticIntervalAccelerometerCalibrator(
            context,
            solveCalibrationWhenEnoughMeasurements = true,
            location = getLocation(),
            readyToSolveCalibrationListener = { c ->
                events.add("ready")
                calibrateResult = c.calibrate()
                internalCalibratorWhenReady =
                    c.getPrivateProperty("accelerometerInternalCalibrator")
            },
            calibrationSolvingStartedListener = { events.add("started") },
            calibrationCompletedListener = { events.add("completed") },
            errorListener = { _, _ -> events.add("error") },
            stoppedListener = { events.add("stopped") }
        )
        calibrator.solveExecutor = Executor { pending.add(it) }

        calibrator.start()
        val measurement = StandardDeviationBodyKinematics()
        (1 until calibrator.requiredMeasurements).forEach { _ ->
            calibrator.accelerometerMeasurements.add(measurement)
        }

        // last measurement triggers the automatic stop and the automatic solve; real internal
        // calibrators are built, so that a second build would yield a different instance
        generateAccelerometerMeasurement(calibrator, measurement)

        // the solve requested from the listener is the only one dispatched, and the automatic
        // one does not replace its internal calibrator
        assertEquals(true, calibrateResult)
        assertEquals(1, pending.size)
        assertTrue(calibrator.isSolving)
        assertNotNull(internalCalibratorWhenReady)
        assertSame(
            internalCalibratorWhenReady,
            calibrator.getPrivateProperty("accelerometerInternalCalibrator")
        )
        assertEquals(listOf("ready", "stopped"), events)
    }

    @Test
    fun readyToSolveCalibration_whenSingleSensorEnoughMeasurements_isNotifiedOnceStoppedAndBeforeStopped() {
        val events = mutableListOf<String>()
        val pending = mutableListOf<Runnable>()
        var runningWhenReady: Boolean? = null
        var registeredSensorsWhenReady: Int? = null
        var readyToSolveWhenReady: Boolean? = null
        var calibrateResult: Boolean? = null
        val calibrator = SingleSensorStaticIntervalAccelerometerCalibrator(
            context,
            solveCalibrationWhenEnoughMeasurements = false,
            location = getLocation(),
            readyToSolveCalibrationListener = { c ->
                events.add("ready")
                runningWhenReady = c.running
                registeredSensorsWhenReady = registeredSensors.size
                readyToSolveWhenReady = c.isReadyToSolveCalibration
                // calibration can be solved from the listener
                calibrateResult = c.calibrate()
            },
            calibrationSolvingStartedListener = { events.add("started") },
            calibrationCompletedListener = { events.add("completed") },
            errorListener = { _, _ -> events.add("error") },
            stoppedListener = { events.add("stopped") }
        )
        calibrator.solveExecutor = Executor { pending.add(it) }

        calibrator.start()
        assertFalse(registeredSensors.isEmpty())
        (1 until calibrator.requiredMeasurements).forEach { _ ->
            detectDynamicInterval(calibrator)
        }
        assertTrue(events.isEmpty())
        assertTrue(calibrator.running)

        val internalCalibrator = mockk<AccelerometerNonLinearCalibrator>()
        justRun { internalCalibrator.calibrate() }
        usingInternalCalibrator(internalCalibrator) {
            // last measurement triggers the automatic stop
            detectDynamicInterval(calibrator)
        }

        // ready is notified once collection has stopped, and before stopped is notified
        assertEquals(listOf("ready", "stopped"), events)
        assertEquals(false, runningWhenReady)
        assertEquals(0, registeredSensorsWhenReady)
        assertEquals(true, readyToSolveWhenReady)
        assertEquals(true, calibrateResult)
        assertFalse(calibrator.running)
        assertTrue(calibrator.isSolving)
        assertEquals(1, pending.size)
        assertSame(internalCalibrator, calibrator.getPrivateProperty("internalCalibrator"))

        // the solve requested from the listener completes
        pending[0].run()

        assertEquals(listOf("ready", "stopped", "started", "completed"), events)
        assertFalse(calibrator.isSolving)
        verify(exactly = 1) { internalCalibrator.calibrate() }
    }

    @Test
    fun stop_whenCalledManually_doesNotNotifyReadyToSolveCalibration() {
        val events = mutableListOf<String>()
        val calibrator = StaticIntervalAccelerometerCalibrator(
            context,
            location = getLocation(),
            readyToSolveCalibrationListener = { events.add("ready") },
            stoppedListener = { events.add("stopped") }
        )
        val singleSensorCalibrator = SingleSensorStaticIntervalAccelerometerCalibrator(
            context,
            location = getLocation(),
            readyToSolveCalibrationListener = { events.add("single sensor ready") },
            stoppedListener = { events.add("single sensor stopped") }
        )

        calibrator.start()
        calibrator.stop()
        singleSensorCalibrator.start()
        singleSensorCalibrator.stop()

        assertEquals(listOf("stopped", "single sensor stopped"), events)
    }

    @Test
    fun gravityNorm_whenLocationProvided_isKeptAcrossStartAndReset() {
        val location = getLocation()
        val expected = GravityHelper.getGravityNormForLocation(location)

        val accelerometer = StaticIntervalAccelerometerCalibrator(context, location = location)
        assertEquals(expected, accelerometer.gravityNorm!!, 0.0)
        accelerometer.start()
        assertEquals(expected, accelerometer.gravityNorm!!, 0.0)
        invokeInitializationCompleted(accelerometer, "generatorInitializationCompletedListener")
        assertEquals(expected, accelerometer.gravityNorm!!, 0.0)
        accelerometer.stop()
        accelerometer.start()
        assertEquals(expected, accelerometer.gravityNorm!!, 0.0)
        accelerometer.stop()

        val singleSensor =
            SingleSensorStaticIntervalAccelerometerCalibrator(context, location = location)
        assertEquals(expected, singleSensor.gravityNorm!!, 0.0)
        singleSensor.start()
        assertEquals(expected, singleSensor.gravityNorm!!, 0.0)
        singleSensor.stop()

        val withGyroscope =
            StaticIntervalAccelerometerAndGyroscopeCalibrator(context, location = location)
        assertEquals(expected, withGyroscope.gravityNorm!!, 0.0)
        withGyroscope.start()
        assertEquals(expected, withGyroscope.gravityNorm!!, 0.0)
        withGyroscope.stop()

        val full =
            StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator(
                context,
                location = location
            )
        assertEquals(expected, full.gravityNorm!!, 0.0)
        full.start()
        assertEquals(expected, full.gravityNorm!!, 0.0)
        full.stop()
    }

    @Test
    fun gravityNorm_whenEstimatedBySensor_isReplacedByEstimatorAndClearedOnStart() {
        val calibrator = StaticIntervalAccelerometerCalibrator(context)
        assertNull(calibrator.gravityNorm)

        val originalEstimator: GravityNormEstimator? =
            calibrator.getPrivateProperty("gravityNormEstimator")
        requireNotNull(originalEstimator)
        val estimator = spyk(originalEstimator)
        every { estimator.averageNorm }.returns(9.8)
        val completedListener: AccumulatedMeasurementEstimator.OnEstimationCompletedListener<GravityNormEstimator>? =
            calibrator.getPrivateProperty("gravityNormCompletedListener")
        requireNotNull(completedListener)

        completedListener.onEstimationCompleted(estimator)
        assertEquals(9.8, calibrator.gravityNorm!!, 0.0)

        // a new run discards the previous estimation
        calibrator.start()
        assertNull(calibrator.gravityNorm)
        calibrator.stop()
    }

    @Test
    fun gravityNorm_whenLocationProvided_isNotReplacedByEstimator() {
        val location = getLocation()
        val expected = GravityHelper.getGravityNormForLocation(location)
        val calibrator = StaticIntervalAccelerometerCalibrator(context, location = location)

        val originalEstimator: GravityNormEstimator? =
            calibrator.getPrivateProperty("gravityNormEstimator")
        requireNotNull(originalEstimator)
        val estimator = spyk(originalEstimator)
        every { estimator.averageNorm }.returns(1.0)
        val completedListener: AccumulatedMeasurementEstimator.OnEstimationCompletedListener<GravityNormEstimator>? =
            calibrator.getPrivateProperty("gravityNormCompletedListener")
        requireNotNull(completedListener)

        completedListener.onEstimationCompleted(estimator)

        assertEquals(expected, calibrator.gravityNorm!!, 0.0)
    }

    private fun invokeInitializationCompleted(
        calibrator: StaticIntervalAccelerometerCalibrator,
        propertyName: String
    ) {
        val listener: SingleSensorCalibrationMeasurementGenerator.OnInitializationCompletedListener<AccelerometerMeasurementGenerator>? =
            calibrator.getPrivateProperty(propertyName)
        requireNotNull(listener)
        val generator: AccelerometerMeasurementGenerator? =
            calibrator.getPrivateProperty("generator")
        requireNotNull(generator)
        listener.onInitializationCompleted(generator, 1.0)
    }

    private fun generateAccelerometerMeasurement(
        calibrator: StaticIntervalAccelerometerCalibrator,
        measurement: StandardDeviationBodyKinematics
    ) {
        val listener: SingleSensorCalibrationMeasurementGenerator.OnGeneratedMeasurementListener<AccelerometerMeasurementGenerator, StandardDeviationBodyKinematics>? =
            calibrator.getPrivateProperty("generatorGeneratedMeasurementListener")
        requireNotNull(listener)
        val generator: AccelerometerMeasurementGenerator? =
            calibrator.getPrivateProperty("generator")
        requireNotNull(generator)
        listener.onGeneratedMeasurement(generator, measurement)
    }

    private fun detectDynamicInterval(
        calibrator: SingleSensorStaticIntervalAccelerometerCalibrator
    ) {
        val listener: IntervalDetector.OnDynamicIntervalDetectedListener<AccelerometerIntervalDetector>? =
            calibrator.getPrivateProperty("intervalDetectorDynamicIntervalDetectedListener")
        requireNotNull(listener)
        val detector: AccelerometerIntervalDetector? =
            calibrator.getPrivateProperty("intervalDetector")
        requireNotNull(detector)
        listener.onDynamicIntervalDetected(
            detector, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0, 11.0, 12.0
        )
    }

    /**
     * Executes provided block making calibrators use provided internal calibrator instead of
     * building one when the solve starts.
     */
    private fun usingInternalCalibrator(
        internalCalibrator: AccelerometerNonLinearCalibrator,
        block: () -> Unit
    ) {
        mockkConstructor(InternalAccelerometerCalibratorBuilder::class) {
            every { anyConstructed<InternalAccelerometerCalibratorBuilder>().build() }
                .returns(internalCalibrator)
            block()
        }
    }

    private fun getLocation(): Location {
        val location = Location("test")
        location.latitude = 41.0
        location.longitude = 2.0
        location.altitude = 100.0
        return location
    }

    private class Lifecycle(
        val start: () -> Unit,
        val stop: () -> Unit,
        val running: () -> Boolean
    )

    private fun lifecycle(calibrator: StaticIntervalAccelerometerCalibrator) =
        Lifecycle(calibrator::start, calibrator::stop, calibrator::running)

    private fun lifecycle(calibrator: SingleSensorStaticIntervalAccelerometerCalibrator) =
        Lifecycle(calibrator::start, calibrator::stop, calibrator::running)

    private fun lifecycle(calibrator: StaticIntervalAccelerometerAndGyroscopeCalibrator) =
        Lifecycle(calibrator::start, calibrator::stop, calibrator::running)

    private fun lifecycle(calibrator: StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator) =
        Lifecycle(calibrator::start, calibrator::stop, calibrator::running)

    private fun lifecycle(calibrator: StaticIntervalGyroscopeCalibrator) =
        Lifecycle(calibrator::start, calibrator::stop, calibrator::running)

    private fun lifecycle(calibrator: StaticIntervalMagnetometerCalibrator) =
        Lifecycle(calibrator::start, calibrator::stop, calibrator::running)

    private fun lifecycle(calibrator: SingleSensorStaticIntervalMagnetometerCalibrator) =
        Lifecycle(calibrator::start, calibrator::stop, calibrator::running)

    private companion object {
        const val ACCELEROMETER = Sensor.TYPE_ACCELEROMETER_UNCALIBRATED
        const val GYROSCOPE = Sensor.TYPE_GYROSCOPE_UNCALIBRATED
        const val MAGNETOMETER = Sensor.TYPE_MAGNETIC_FIELD_UNCALIBRATED
        const val GRAVITY = Sensor.TYPE_GRAVITY

        const val INITIAL_BIAS_X = 0.1
        const val INITIAL_BIAS_Y = -0.2
        const val INITIAL_BIAS_Z = 0.3

        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
