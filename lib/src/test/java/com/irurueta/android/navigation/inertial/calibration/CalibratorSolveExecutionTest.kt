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
import android.os.Looper
import com.irurueta.android.navigation.inertial.calibration.builder.InternalAccelerometerCalibratorBuilder
import com.irurueta.android.navigation.inertial.releaseMocks
import com.irurueta.android.testutils.getPrivateProperty
import com.irurueta.navigation.inertial.calibration.StandardDeviationBodyKinematics
import com.irurueta.navigation.inertial.calibration.accelerometer.AccelerometerNonLinearCalibrator
import io.mockk.every
import io.mockk.justRun
import io.mockk.mockk
import io.mockk.mockkConstructor
import io.mockk.unmockkConstructor
import io.mockk.verify
import java.util.Collections
import java.util.concurrent.CountDownLatch
import java.util.concurrent.Executor
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicReference
import org.junit.After
import org.junit.AfterClass
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertNull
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
 *
 * Internal calibrators are built when the solve starts, so the ones used by these tests are
 * provided by mocking the constructor of the internal calibrator builder.
 */
@RunWith(RobolectricTestRunner::class)
class CalibratorSolveExecutionTest {

    private val context = mockk<Context>()
    private val sensorManager = mockk<SensorManager>(relaxed = true)

    @Before
    fun setUp() {
        every { context.getSystemService(Context.SENSOR_SERVICE) }.returns(sensorManager)
        every {
            sensorManager.registerListener(
                any<SensorEventListener>(),
                any<Sensor>(),
                any<Int>(),
                any<Handler>()
            )
        }.returns(true)
        mockkConstructor(InternalAccelerometerCalibratorBuilder::class)
    }

    @After
    fun tearDown() {
        unmockkConstructor(InternalAccelerometerCalibratorBuilder::class)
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
        useInternalCalibrator(internalCalibrator)
        calibrator.solveExecutor = Executor { it.run() }

        assertTrue(calibrator.calibrate())

        assertEquals(listOf("started", "solve", "completed"), events)
        assertFalse(calibrator.isSolving)
        assertSame(
            internalCalibrator,
            calibrator.getPrivateProperty("accelerometerInternalCalibrator")
        )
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
        useInternalCalibrator(internalCalibrator)
        calibrator.solveExecutor = Executor { it.run() }

        assertTrue(calibrator.calibrate())

        assertEquals(CalibratorErrorReason.NUMERICAL_INSTABILITY_DURING_CALIBRATION, reason)
        assertFalse(completed)
        assertFalse(calibrator.isSolving)
        verify(exactly = 1) { internalCalibrator.calibrate() }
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
        useInternalCalibrator(internalCalibrator)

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
    fun solve_whenInProgress_rejectsCalibrateStartAndConfigurationChanges() {
        val pending = mutableListOf<Runnable>()
        var completed = 0
        val calibrator = readyCalibrator(calibrationCompletedListener = { completed++ })
        val internalCalibrator = useInternalCalibrator()
        calibrator.solveExecutor = Executor { pending.add(it) }

        assertTrue(calibrator.calibrate())
        assertTrue(calibrator.isSolving)

        assertThrows(IllegalStateException::class.java) { calibrator.calibrate() }
        assertThrows(IllegalStateException::class.java) { calibrator.start() }
        assertThrows(IllegalStateException::class.java) {
            calibrator.solveExecutor = Executor { it.run() }
        }
        assertEquals(1, pending.size)
        assertFalse(calibrator.running)

        pending[0].run()

        assertFalse(calibrator.isSolving)
        assertEquals(1, completed)
        verify(exactly = 1) { internalCalibrator.calibrate() }
    }

    @Test
    fun stop_whenSolveNotBegun_discardsSolveAndAllowsStartWithoutWaiting() {
        val pending = mutableListOf<Runnable>()
        val events = mutableListOf<String>()
        val calibrator = readyCalibrator(
            calibrationSolvingStartedListener = { events.add("started") },
            calibrationCompletedListener = { events.add("completed") },
            errorListener = { _, _ -> events.add("error") },
            stoppedListener = { events.add("stopped") }
        )
        val internalCalibrator = useInternalCalibrator()
        calibrator.solveExecutor = Executor { pending.add(it) }

        assertTrue(calibrator.calibrate())
        assertTrue(calibrator.isSolving)

        calibrator.stop()

        // the discarded solve is not in progress anymore, without waiting for it
        assertFalse(calibrator.isSolving)
        assertEquals(listOf("stopped"), events)
        assertEquals(1, pending.size)

        // so calibrator can be started right away
        calibrator.start()
        assertTrue(calibrator.running)
        assertFalse(calibrator.isSolving)

        // the discarded solve is skipped and notifies nothing
        pending[0].run()

        assertEquals(listOf("stopped"), events)
        verify(exactly = 0) { internalCalibrator.calibrate() }
        assertTrue(calibrator.running)
        assertFalse(calibrator.isSolving)

        calibrator.stop()
    }

    @Test
    fun stop_whenSolveInFlight_finishesSilentlyAndAllowsStartWithoutWaiting() {
        val events = Collections.synchronizedList(mutableListOf<String>())
        val solveEntered = CountDownLatch(1)
        val releaseSolve = CountDownLatch(1)
        val solveThread = AtomicReference<Thread>()
        val calibrator = readyCalibrator(
            calibrationSolvingStartedListener = { events.add("started") },
            calibrationCompletedListener = { events.add("completed") },
            errorListener = { _, _ -> events.add("error") },
            stoppedListener = { events.add("stopped") }
        )
        val internalCalibrator = mockk<AccelerometerNonLinearCalibrator>()
        every { internalCalibrator.calibrate() }.answers {
            solveEntered.countDown()
            releaseSolve.await(TIMEOUT_MILLIS, TimeUnit.MILLISECONDS)
        }
        useInternalCalibrator(internalCalibrator)
        calibrator.solveExecutor = Executor { work ->
            Thread(work).also { solveThread.set(it) }.start()
        }

        assertTrue(calibrator.calibrate())
        assertTrue(solveEntered.await(TIMEOUT_MILLIS, TimeUnit.MILLISECONDS))
        assertTrue(calibrator.isSolving)

        // the solve is executing and cannot be interrupted, but it is not in progress anymore
        calibrator.stop()

        assertFalse(calibrator.isSolving)
        assertEquals(1L, releaseSolve.count)

        // so calibrator can be started right away, while the discarded solve still executes
        calibrator.start()
        assertTrue(calibrator.running)
        assertFalse(calibrator.isSolving)

        releaseSolve.countDown()
        solveThread.get().join(TIMEOUT_MILLIS)
        assertFalse(solveThread.get().isAlive)
        shadowOf(Looper.getMainLooper()).idle()

        // neither solving started, completion nor error are notified
        assertEquals(listOf("stopped"), events)
        verify(exactly = 1) { internalCalibrator.calibrate() }
        assertTrue(calibrator.running)
        assertFalse(calibrator.isSolving)

        calibrator.stop()
    }

    @Test
    fun stop_whenSolveInFlight_dropsInternalCalibratorSoDiscardedResultIsNotExposed() {
        val solveEntered = CountDownLatch(1)
        val releaseSolve = CountDownLatch(1)
        val solveThread = AtomicReference<Thread>()
        val calibrator = readyCalibrator()
        val internalCalibrator = mockk<AccelerometerNonLinearCalibrator>()
        every { internalCalibrator.calibrate() }.answers {
            solveEntered.countDown()
            releaseSolve.await(TIMEOUT_MILLIS, TimeUnit.MILLISECONDS)
        }
        useInternalCalibrator(internalCalibrator)
        calibrator.solveExecutor = Executor { work ->
            Thread(work).also { solveThread.set(it) }.start()
        }

        assertTrue(calibrator.calibrate())
        assertTrue(solveEntered.await(TIMEOUT_MILLIS, TimeUnit.MILLISECONDS))
        assertSame(
            internalCalibrator,
            calibrator.getPrivateProperty("accelerometerInternalCalibrator")
        )

        calibrator.stop()

        // the internal calibrator of the discarded solve is dropped at once
        assertNull(calibrator.getPrivateProperty("accelerometerInternalCalibrator"))

        releaseSolve.countDown()
        solveThread.get().join(TIMEOUT_MILLIS)
        shadowOf(Looper.getMainLooper()).idle()

        // and it stays dropped once the discarded solve finishes, while measurements are kept
        assertNull(calibrator.getPrivateProperty("accelerometerInternalCalibrator"))
        assertNull(calibrator.estimatedAccelerometerBiasX)
        assertTrue(calibrator.isReadyToSolveCalibration)
    }

    @Test
    fun stop_whenSolveCompleted_keepsInternalCalibrator() {
        val calibrator = readyCalibrator()
        val internalCalibrator = mockk<AccelerometerNonLinearCalibrator>()
        justRun { internalCalibrator.calibrate() }
        useInternalCalibrator(internalCalibrator)
        calibrator.solveExecutor = Executor { it.run() }

        assertTrue(calibrator.calibrate())
        assertFalse(calibrator.isSolving)

        calibrator.stop()

        // results of a completed solve remain available after stopping
        assertSame(
            internalCalibrator,
            calibrator.getPrivateProperty("accelerometerInternalCalibrator")
        )
    }

    @Test
    fun stop_whenSolveInFlightFails_notifiesNoError() {
        val pending = mutableListOf<Runnable>()
        val events = mutableListOf<String>()
        lateinit var calibrator: StaticIntervalAccelerometerCalibrator
        calibrator = readyCalibrator(
            calibrationSolvingStartedListener = { events.add("started") },
            calibrationCompletedListener = { events.add("completed") },
            errorListener = { _, _ -> events.add("error") },
            stoppedListener = { events.add("stopped") }
        )
        val internalCalibrator = mockk<AccelerometerNonLinearCalibrator>()
        every { internalCalibrator.calibrate() }.answers {
            // stopped while the solve is executing, which then fails
            calibrator.stop()
            throw com.irurueta.navigation.inertial.calibration.CalibrationException()
        }
        useInternalCalibrator(internalCalibrator)
        calibrator.solveExecutor = Executor { pending.add(it) }

        assertTrue(calibrator.calibrate())
        pending[0].run()

        // solving started was notified before the stop; the failure is not notified
        assertEquals(listOf("started", "stopped"), events)
        assertFalse(calibrator.isSolving)
        assertFalse(calibrator.running)
    }

    @Test
    fun singleSensorCalibrate_whenSolvingAndStopped_discardsResult() {
        val pending = mutableListOf<Runnable>()
        val events = mutableListOf<String>()
        val calibrator = SingleSensorStaticIntervalAccelerometerCalibrator(
            context,
            location = getLocation(),
            calibrationSolvingStartedListener = { events.add("started") },
            calibrationCompletedListener = { events.add("completed") },
            errorListener = { _, _ -> events.add("error") }
        )
        val measurement = StandardDeviationBodyKinematics()
        (1..calibrator.requiredMeasurements).forEach { _ ->
            calibrator.measurements.add(measurement)
        }
        val internalCalibrator = useInternalCalibrator()
        calibrator.solveExecutor = Executor { pending.add(it) }

        assertTrue(calibrator.calibrate())
        assertTrue(calibrator.isSolving)
        assertThrows(IllegalStateException::class.java) { calibrator.calibrate() }
        assertThrows(IllegalStateException::class.java) { calibrator.start() }

        calibrator.stop()

        // the discarded solve is not in progress anymore, without waiting for it
        assertFalse(calibrator.isSolving)

        // so calibrator can be started right away
        calibrator.start()
        assertTrue(calibrator.running)
        calibrator.stop()

        // the discarded solve is skipped and notifies nothing
        pending[0].run()

        assertFalse(calibrator.isSolving)
        assertTrue(events.isEmpty())
        verify(exactly = 0) { internalCalibrator.calibrate() }

        // a later solve completes normally (measurements were cleared by start)
        (1..calibrator.requiredMeasurements).forEach { _ ->
            calibrator.measurements.add(measurement)
        }
        calibrator.solveExecutor = Executor { it.run() }
        assertTrue(calibrator.calibrate())
        assertEquals(listOf("started", "completed"), events)
        verify(exactly = 1) { internalCalibrator.calibrate() }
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

    /**
     * Makes calibrators use provided internal calibrator instead of building one when the solve
     * starts.
     */
    private fun useInternalCalibrator(
        internalCalibrator: AccelerometerNonLinearCalibrator = mockk<AccelerometerNonLinearCalibrator>()
            .also { justRun { it.calibrate() } }
    ): AccelerometerNonLinearCalibrator {
        every { anyConstructed<InternalAccelerometerCalibratorBuilder>().build() }
            .returns(internalCalibrator)
        return internalCalibrator
    }

    private fun getLocation(): Location {
        val location = Location("test")
        location.latitude = 41.0
        location.longitude = 2.0
        location.altitude = 100.0
        return location
    }

    private companion object {
        const val TIMEOUT_MILLIS = 5000L

        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
