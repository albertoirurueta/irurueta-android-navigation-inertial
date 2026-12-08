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
package com.irurueta.android.navigation.inertial

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorManager
import android.os.Looper
import androidx.test.core.app.ApplicationProvider
import com.irurueta.android.navigation.inertial.app.R
import com.irurueta.android.navigation.inertial.calibration.BaseStaticIntervalWithMeasurementGeneratorCalibrator
import com.irurueta.android.navigation.inertial.calibration.CalibrationResult
import com.irurueta.android.navigation.inertial.calibration.CalibratorErrorReason
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalAccelerometerCalibrator
import com.irurueta.navigation.inertial.calibration.StandardDeviationBodyKinematics
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import org.robolectric.Shadows.shadowOf
import org.robolectric.shadows.ShadowSensor
import java.time.Duration

/**
 * Tests of [AndroidCalibrationRunner]: every calibrator event raised on a background (sensor
 * collector) thread reaches the [CalibrationRunner.Listener] on the main looper, events of a
 * stopped run are dropped, error reasons become readable texts and the initialization progress is
 * polled until initialization completes or the run is stopped (issue #49).
 */
@RunWith(RobolectricTestRunner::class)
class AndroidCalibrationRunnerTest {

    private lateinit var context: Context

    private lateinit var runner: AndroidCalibrationRunner

    private lateinit var listener: RecordingListener

    @Before
    fun setUp() {
        context = ApplicationProvider.getApplicationContext()
        runner = AndroidCalibrationRunner(context)
        listener = RecordingListener()
    }

    @Test
    fun start_whenSensorsAvailable_returnsTrueAndPollsInitializationProgress() {
        addSensors()

        assertTrue(runner.start(listener))
        idleMainLooper()

        assertEquals(1, listener.progress.size)
        assertEquals(0, listener.progress[0].first)
        assertTrue(listener.progress[0].second > 0)

        advanceMainLooper(AndroidCalibrationRunner.PROGRESS_POLLING_PERIOD_MILLIS)
        assertEquals(2, listener.progress.size)
        runner.stop()
    }

    @Test
    fun stop_whilePolling_cancelsProgressPolling() {
        addSensors()
        assertTrue(runner.start(listener))
        idleMainLooper()
        val polls = listener.progress.size

        runner.stop()
        advanceMainLooper(10 * AndroidCalibrationRunner.PROGRESS_POLLING_PERIOD_MILLIS)

        assertEquals(polls, listener.progress.size)
    }

    @Test
    fun initializationCompleted_whilePolling_cancelsProgressPollingAndNotifiesInitialized() {
        addSensors()
        assertTrue(runner.start(listener))
        idleMainLooper()
        val calibrator = currentCalibrator()

        onBackgroundThread {
            calibrator.initializationCompletedListener?.onInitializationCompleted(calibrator)
        }
        idleMainLooper()
        val polls = listener.progress.size
        advanceMainLooper(10 * AndroidCalibrationRunner.PROGRESS_POLLING_PERIOD_MILLIS)

        assertEquals(listOf("onInitialized"), listener.events)
        assertEquals(polls, listener.progress.size)
        runner.stop()
    }

    @Test
    fun initializationStartedListener_whenCalledOnBackgroundThread_notifiesOnMainLooper() {
        assertForwardedOnMainLooper("onInitializing") { calibrator ->
            calibrator.initializationStartedListener?.onInitializationStarted(calibrator)
        }
    }

    @Test
    fun initializationCompletedListener_whenCalledOnBackgroundThread_notifiesOnMainLooper() {
        assertForwardedOnMainLooper("onInitialized") { calibrator ->
            calibrator.initializationCompletedListener?.onInitializationCompleted(calibrator)
        }
    }

    @Test
    fun staticIntervalDetectedListener_whenCalledOnBackgroundThread_notifiesOnMainLooper() {
        assertForwardedOnMainLooper("onStill") { calibrator ->
            calibrator.staticIntervalDetectedListener?.onStaticIntervalDetected(calibrator)
        }
    }

    @Test
    fun dynamicIntervalDetectedListener_whenCalledOnBackgroundThread_notifiesOnMainLooper() {
        assertForwardedOnMainLooper("onMoving") { calibrator ->
            calibrator.dynamicIntervalDetectedListener?.onDynamicIntervalDetected(calibrator)
        }
    }

    @Test
    fun staticIntervalSkippedListener_whenCalledOnBackgroundThread_notifiesOnMainLooper() {
        assertForwardedOnMainLooper("onPositionSkipped") { calibrator ->
            calibrator.staticIntervalSkippedListener?.onStaticIntervalSkipped(calibrator)
        }
    }

    @Test
    fun generatedAccelerometerMeasurementListener_whenCalledOnBackgroundThread_notifiesOnMainLooper() {
        assertForwardedOnMainLooper("onPositionRecorded") { calibrator ->
            calibrator.generatedAccelerometerMeasurementListener?.onGeneratedAccelerometerMeasurement(
                calibrator,
                StandardDeviationBodyKinematics(),
                FOUND,
                REQUIRED
            )
        }
    }

    @Test
    fun createCalibrator_keepsTheLibraryOverallMovementCheckOfTheInitialization() {
        val calibrator = runner.createCalibrator(listener)

        assertEquals(
            BaseStaticIntervalWithMeasurementGeneratorCalibrator.DEFAULT_BASE_NOISE_LEVEL_ABSOLUTE_THRESHOLD,
            calibrator.baseNoiseLevelAbsoluteThreshold,
            0.0
        )
        assertEquals(0.1, calibrator.baseNoiseLevelAbsoluteThresholdAsMeasurement.value.toDouble(), 1e-12)
    }

    @Test
    fun generatedAccelerometerMeasurementListener_passesFoundAndRequiredMeasurements() {
        val calibrator = runner.createCalibrator(listener)

        onBackgroundThread {
            calibrator.generatedAccelerometerMeasurementListener?.onGeneratedAccelerometerMeasurement(
                calibrator,
                StandardDeviationBodyKinematics(),
                FOUND,
                REQUIRED
            )
        }
        idleMainLooper()

        assertEquals(listOf(FOUND to REQUIRED), listener.positions)
    }

    @Test
    fun errorListener_whenCalledOnBackgroundThread_notifiesOnMainLooper() {
        assertForwardedOnMainLooper("onError") { calibrator ->
            calibrator.errorListener?.onError(calibrator, CalibratorErrorReason.UNRELIABLE_SENSOR)
        }
    }

    @Test
    fun errorListener_forEveryReason_notifiesReadableText() {
        val calibrator = runner.createCalibrator(listener)

        for (reason in CalibratorErrorReason.entries) {
            listener.errors.clear()
            onBackgroundThread { calibrator.errorListener?.onError(calibrator, reason) }
            idleMainLooper()

            assertEquals(1, listener.errors.size)
            val text = listener.errors[0]
            assertTrue(text.isNotBlank())
            assertNotEquals(reason.name, text)
            assertFalse(text.contains(reason.name))
        }
    }

    @Test
    fun errorListener_whenInitializationMovement_notifiesMovedDuringInitializationText() {
        val calibrator = runner.createCalibrator(listener)
        val expected = context.getString(R.string.calibrator_error_moved_during_initialization)

        calibrator.errorListener?.onError(
            calibrator,
            CalibratorErrorReason.SUDDEN_EXCESSIVE_MOVEMENT_DETECTED_DURING_INITIALIZATION
        )
        calibrator.errorListener?.onError(
            calibrator,
            CalibratorErrorReason.OVERALL_EXCESSIVE_MOVEMENT_DETECTED_DURING_INITIALIZATION
        )
        idleMainLooper()

        assertEquals(listOf(expected, expected), listener.errors)
    }

    @Test
    fun errorListener_whilePolling_cancelsProgressPolling() {
        addSensors()
        assertTrue(runner.start(listener))
        idleMainLooper()
        val calibrator = currentCalibrator()

        onBackgroundThread {
            calibrator.errorListener?.onError(calibrator, CalibratorErrorReason.UNRELIABLE_SENSOR)
        }
        idleMainLooper()
        val polls = listener.progress.size
        advanceMainLooper(10 * AndroidCalibrationRunner.PROGRESS_POLLING_PERIOD_MILLIS)

        assertEquals(1, listener.errors.size)
        assertEquals(polls, listener.progress.size)
        runner.stop()
    }

    @Test
    fun calibrationSolvingStartedListener_whenCalledOnMainThread_notifiesSolving() {
        val calibrator = runner.createCalibrator(listener)

        calibrator.calibrationSolvingStartedListener?.onCalibrationSolvingStarted(calibrator)

        assertEquals(listOf("onSolving"), listener.events)
    }

    @Test
    fun calibrationCompletedListener_whenNotSolved_notifiesNoResultText() {
        val calibrator = runner.createCalibrator(listener)

        calibrator.calibrationCompletedListener?.onCalibrationCompleted(calibrator)

        assertEquals(
            listOf(context.getString(R.string.calibrator_error_no_result)),
            listener.errors
        )
        assertTrue(listener.results.isEmpty())
    }

    @Test
    fun stop_beforePostedEventRuns_dropsEvent() {
        val calibrator = runner.createCalibrator(listener)

        onBackgroundThread {
            calibrator.staticIntervalDetectedListener?.onStaticIntervalDetected(calibrator)
            calibrator.errorListener?.onError(calibrator, CalibratorErrorReason.UNRELIABLE_SENSOR)
        }
        runner.stop()
        idleMainLooper()
        calibrator.calibrationSolvingStartedListener?.onCalibrationSolvingStarted(calibrator)

        assertTrue(listener.events.isEmpty())
        assertTrue(listener.errors.isEmpty())
    }

    /**
     * Invokes [invoke] on a background thread with a calibrator built by
     * [AndroidCalibrationRunner.createCalibrator] and checks that [expectedEvent] is not
     * delivered before the main looper runs, and is delivered on it afterwards.
     */
    private fun assertForwardedOnMainLooper(
        expectedEvent: String,
        invoke: (StaticIntervalAccelerometerCalibrator) -> Unit
    ) {
        val calibrator = runner.createCalibrator(listener)

        onBackgroundThread { invoke(calibrator) }

        assertTrue(listener.events.isEmpty())
        idleMainLooper()
        assertEquals(listOf(expectedEvent), listener.events)
        assertEquals(listOf(Looper.getMainLooper()), listener.loopers)
    }

    private fun onBackgroundThread(action: () -> Unit) {
        val thread = Thread(action)
        thread.start()
        thread.join()
    }

    private fun idleMainLooper() {
        shadowOf(Looper.getMainLooper()).idle()
    }

    private fun advanceMainLooper(millis: Long) {
        shadowOf(Looper.getMainLooper()).idleFor(Duration.ofMillis(millis))
    }

    private fun addSensors() {
        val sensorManager = context.getSystemService(SensorManager::class.java)
        val shadowSensorManager = shadowOf(sensorManager)
        shadowSensorManager.addSensor(ShadowSensor.newInstance(Sensor.TYPE_ACCELEROMETER_UNCALIBRATED))
        shadowSensorManager.addSensor(ShadowSensor.newInstance(Sensor.TYPE_GRAVITY))
    }

    private fun currentCalibrator(): StaticIntervalAccelerometerCalibrator {
        val field = AndroidCalibrationRunner::class.java.getDeclaredField("calibrator")
        field.isAccessible = true
        val calibrator = field.get(runner) as? StaticIntervalAccelerometerCalibrator
        return checkNotNull(calibrator) { "no running calibrator" }
    }

    /**
     * Listener that records every event, the looper it arrived on and its arguments.
     */
    private class RecordingListener : CalibrationRunner.Listener {
        val events = mutableListOf<String>()
        val loopers = mutableListOf<Looper?>()
        val progress = mutableListOf<Pair<Int, Int>>()
        val positions = mutableListOf<Pair<Int, Int>>()
        val errors = mutableListOf<String>()
        val results = mutableListOf<CalibrationResult>()

        override fun onCompleted(result: CalibrationResult) {
            results.add(result)
            record("onCompleted")
        }

        override fun onError(reason: String) {
            errors.add(reason)
            record("onError")
        }

        override fun onInitializing() = record("onInitializing")

        override fun onInitializationProgress(processed: Int, total: Int) {
            progress.add(processed to total)
        }

        override fun onInitialized() = record("onInitialized")

        override fun onStill() = record("onStill")

        override fun onMoving() = record("onMoving")

        override fun onPositionSkipped() = record("onPositionSkipped")

        override fun onPositionRecorded(found: Int, required: Int) {
            positions.add(found to required)
            record("onPositionRecorded")
        }

        override fun onSolving() = record("onSolving")

        private fun record(event: String) {
            events.add(event)
            loopers.add(Looper.myLooper())
        }
    }

    private companion object {
        const val FOUND = 4
        const val REQUIRED = 13
    }
}
