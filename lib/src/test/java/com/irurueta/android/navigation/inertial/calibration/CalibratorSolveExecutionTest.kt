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
import android.hardware.SensorManager
import android.location.Location
import android.os.Looper
import com.irurueta.android.testutils.setPrivateProperty
import com.irurueta.navigation.inertial.calibration.StandardDeviationBodyKinematics
import com.irurueta.navigation.inertial.calibration.accelerometer.AccelerometerNonLinearCalibrator
import io.mockk.every
import io.mockk.justRun
import io.mockk.mockk
import io.mockk.verify
import java.util.concurrent.CountDownLatch
import java.util.concurrent.Executor
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicReference
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertSame
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.Shadows.shadowOf

/**
 * Verifies that calibration is solved on the solve executor, that events are notified on the
 * callback handler and that starting, solving again and stopping while solving are well defined.
 */
@RunWith(RobolectricTestRunner::class)
class CalibratorSolveExecutionTest {

    private val context = mockk<Context>()
    private val sensorManager = mockk<SensorManager>(relaxed = true)

    @Before
    fun setUp() {
        every { context.getSystemService(Context.SENSOR_SERVICE) }.returns(sensorManager)
    }

    @Test
    fun calibrate_withDirectExecutor_notifiesSolvingStartedAndCompletedInOrder() {
        val events = mutableListOf<String>()
        val calibrator = readyCalibrator(
            calibrationSolvingStartedListener = { events.add("started") },
            calibrationCompletedListener = { events.add("completed") }
        )
        val internalCalibrator = mockk<AccelerometerNonLinearCalibrator>()
        every { internalCalibrator.calibrate() }.answers { events.add("solve") }
        calibrator.setPrivateProperty("accelerometerInternalCalibrator", internalCalibrator)
        calibrator.solveExecutor = Executor { it.run() }

        assertTrue(calibrator.calibrate())

        assertEquals(listOf("started", "solve", "completed"), events)
        assertFalse(calibrator.isSolving)
    }

    @Test
    fun calibrate_withDirectExecutorAndNumericalError_notifiesError() {
        var reason: CalibratorErrorReason? = null
        var completed = false
        val calibrator = readyCalibrator(
            errorListener = { _, r -> reason = r },
            calibrationCompletedListener = { completed = true }
        )
        val internalCalibrator = mockk<AccelerometerNonLinearCalibrator>()
        every { internalCalibrator.calibrate() }.throws(
            com.irurueta.navigation.inertial.calibration.CalibrationException()
        )
        calibrator.setPrivateProperty("accelerometerInternalCalibrator", internalCalibrator)
        calibrator.solveExecutor = Executor { it.run() }

        assertTrue(calibrator.calibrate())

        assertEquals(CalibratorErrorReason.NUMERICAL_INSTABILITY_DURING_CALIBRATION, reason)
        assertFalse(completed)
        assertFalse(calibrator.isSolving)
    }

    @Test
    fun solve_whenInProgress_rejectsCalibrateStartAndConfigurationChanges() {
        val pending = mutableListOf<Runnable>()
        var completed = 0
        val calibrator = readyCalibrator(calibrationCompletedListener = { completed++ })
        setInternalCalibrator(calibrator)
        calibrator.solveExecutor = Executor { pending.add(it) }

        assertTrue(calibrator.calibrate())
        assertTrue(calibrator.isSolving)

        assertThrows(IllegalStateException::class.java) { calibrator.calibrate() }
        assertThrows(IllegalStateException::class.java) { calibrator.start() }
        assertThrows(IllegalStateException::class.java) {
            calibrator.solveExecutor = Executor { it.run() }
        }
        assertEquals(1, pending.size)

        pending[0].run()

        assertFalse(calibrator.isSolving)
        assertEquals(1, completed)
    }

    @Test
    fun stop_whenSolving_discardsResultWithoutCompletedNotification() {
        val pending = mutableListOf<Runnable>()
        var completed = false
        var error = false
        var stopped = 0
        val calibrator = readyCalibrator(
            calibrationCompletedListener = { completed = true },
            errorListener = { _, _ -> error = true },
            stoppedListener = { stopped++ }
        )
        setInternalCalibrator(calibrator)
        calibrator.solveExecutor = Executor { pending.add(it) }

        assertTrue(calibrator.calibrate())
        calibrator.stop()
        assertEquals(1, stopped)
        // still solving until the running task finishes
        assertTrue(calibrator.isSolving)

        pending[0].run()

        assertFalse(calibrator.isSolving)
        assertFalse(completed)
        assertFalse(error)
    }

    @Test
    fun calibrate_withRealExecutor_solvesOffCallbackThreadAndNotifiesOnIt() {
        val solveThread = AtomicReference<Thread>()
        val completedThread = AtomicReference<Thread>()
        val done = CountDownLatch(1)
        val calibrator = readyCalibrator(calibrationCompletedListener = {
            completedThread.set(Thread.currentThread())
            done.countDown()
        })
        val internalCalibrator = mockk<AccelerometerNonLinearCalibrator>()
        every { internalCalibrator.calibrate() }.answers {
            solveThread.set(Thread.currentThread())
        }
        calibrator.setPrivateProperty("accelerometerInternalCalibrator", internalCalibrator)

        assertTrue(calibrator.calibrate())

        val deadline = System.currentTimeMillis() + 5000
        while (done.count > 0 && System.currentTimeMillis() < deadline) {
            shadowOf(Looper.getMainLooper()).idle()
            Thread.sleep(5)
        }

        assertEquals(0L, done.count)
        assertNotEquals(Thread.currentThread(), solveThread.get())
        assertSame(Thread.currentThread(), completedThread.get())
        assertFalse(calibrator.isSolving)
        verify(exactly = 1) { internalCalibrator.calibrate() }

        calibrator.stop()
    }

    @Test
    fun singleSensorCalibrate_whenSolvingAndStopped_discardsResult() {
        val pending = mutableListOf<Runnable>()
        var completed = 0
        val calibrator = SingleSensorStaticIntervalAccelerometerCalibrator(
            context,
            location = getLocation(),
            calibrationCompletedListener = { completed++ }
        )
        val measurement = StandardDeviationBodyKinematics()
        (1..calibrator.requiredMeasurements).forEach { _ ->
            calibrator.measurements.add(measurement)
        }
        val internalCalibrator = mockk<AccelerometerNonLinearCalibrator>()
        justRun { internalCalibrator.calibrate() }
        calibrator.setPrivateProperty("internalCalibrator", internalCalibrator)
        calibrator.solveExecutor = Executor { pending.add(it) }

        assertTrue(calibrator.calibrate())
        assertTrue(calibrator.isSolving)
        assertThrows(IllegalStateException::class.java) { calibrator.calibrate() }
        assertThrows(IllegalStateException::class.java) { calibrator.start() }

        calibrator.stop()
        pending[0].run()

        assertFalse(calibrator.isSolving)
        assertEquals(0, completed)

        // a later solve completes normally
        calibrator.solveExecutor = Executor { it.run() }
        assertTrue(calibrator.calibrate())
        assertEquals(1, completed)
    }

    @Test
    fun callbackHandler_whenSet_isReturned() {
        val calibrator = StaticIntervalAccelerometerCalibrator(context)
        val handler = android.os.Handler(Looper.getMainLooper())

        calibrator.callbackHandler = handler

        assertSame(handler, calibrator.callbackHandler)
    }

    private fun readyCalibrator(
        calibrationSolvingStartedListener: StaticIntervalWithMeasurementGeneratorCalibrator.OnCalibrationSolvingStartedListener<StaticIntervalAccelerometerCalibrator>? = null,
        calibrationCompletedListener: StaticIntervalWithMeasurementGeneratorCalibrator.OnCalibrationCompletedListener<StaticIntervalAccelerometerCalibrator>? = null,
        errorListener: StaticIntervalWithMeasurementGeneratorCalibrator.OnErrorListener<StaticIntervalAccelerometerCalibrator>? = null,
        stoppedListener: StaticIntervalWithMeasurementGeneratorCalibrator.OnStoppedListener<StaticIntervalAccelerometerCalibrator>? = null
    ): StaticIntervalAccelerometerCalibrator {
        val calibrator = StaticIntervalAccelerometerCalibrator(
            context,
            location = getLocation(),
            calibrationSolvingStartedListener = calibrationSolvingStartedListener,
            calibrationCompletedListener = calibrationCompletedListener,
            errorListener = errorListener,
            stoppedListener = stoppedListener
        )
        val measurement = StandardDeviationBodyKinematics()
        (1..calibrator.requiredMeasurements).forEach { _ ->
            calibrator.accelerometerMeasurements.add(measurement)
        }
        return calibrator
    }

    private fun setInternalCalibrator(calibrator: StaticIntervalAccelerometerCalibrator) {
        val internalCalibrator = mockk<AccelerometerNonLinearCalibrator>()
        justRun { internalCalibrator.calibrate() }
        calibrator.setPrivateProperty("accelerometerInternalCalibrator", internalCalibrator)
    }

    private fun getLocation(): Location {
        val location = Location("test")
        location.latitude = 41.0
        location.longitude = 2.0
        location.altitude = 100.0
        return location
    }
}
