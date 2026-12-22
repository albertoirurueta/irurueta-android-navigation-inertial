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
import android.location.Location
import android.os.Looper
import androidx.test.core.app.ApplicationProvider
import com.irurueta.android.navigation.inertial.app.R
import com.irurueta.android.navigation.inertial.calibration.BaseStaticIntervalWithMeasurementGeneratorCalibrator
import com.irurueta.android.navigation.inertial.calibration.CalibrationResult
import com.irurueta.android.navigation.inertial.calibration.CalibratorErrorReason
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator
import com.irurueta.android.navigation.inertial.calibration.noise.AccelerometerNoiseEstimator
import com.irurueta.android.navigation.inertial.calibration.noise.GyroscopeNoiseEstimator
import com.irurueta.android.navigation.inertial.calibration.noise.MagnetometerNoiseEstimator
import com.irurueta.android.navigation.inertial.calibration.noise.SensorNoiseProfile
import com.irurueta.algebra.Matrix
import com.irurueta.navigation.inertial.calibration.BodyKinematicsSequence
import com.irurueta.navigation.inertial.calibration.StandardDeviationBodyKinematics
import com.irurueta.navigation.inertial.calibration.StandardDeviationTimedBodyKinematics
import com.irurueta.navigation.inertial.calibration.StandardDeviationBodyMagneticFluxDensity
import io.mockk.every
import io.mockk.mockk
import io.mockk.verify
import org.junit.AfterClass
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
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

    private lateinit var accelerometerNoise: AccelerometerNoiseEstimator

    private lateinit var gyroscopeNoise: GyroscopeNoiseEstimator

    private lateinit var magnetometerNoise: MagnetometerNoiseEstimator

    @Before
    fun setUp() {
        context = ApplicationProvider.getApplicationContext()
        accelerometerNoise = mockk(relaxed = true)
        gyroscopeNoise = mockk(relaxed = true)
        magnetometerNoise = mockk(relaxed = true)
        val estimators = NoiseEstimators(accelerometerNoise, gyroscopeNoise, magnetometerNoise)
        runner = AndroidCalibrationRunner(context, { estimators })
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
    fun generatedMeasurementListeners_whenAllSensorsRecorded_notifyOnMainLooper() {
        assertForwardedOnMainLooper("onPositionRecorded") { calibrator ->
            accelerometerRecorded(calibrator, FOUND)
            gyroscopeRecorded(calibrator, FOUND)
            magnetometerRecorded(calibrator, FOUND)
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
    fun generatedMeasurementListeners_reportTheSmallestCountOnce() {
        val calibrator = runner.createCalibrator(listener)

        onBackgroundThread {
            accelerometerRecorded(calibrator, 2)
            magnetometerRecorded(calibrator, 2)
            gyroscopeRecorded(calibrator, 1)
            accelerometerRecorded(calibrator, 3)
            gyroscopeRecorded(calibrator, 2)
            magnetometerRecorded(calibrator, 3)
        }
        idleMainLooper()

        assertEquals(listOf(1 to REQUIRED, 2 to REQUIRED), listener.positions)
    }

    @Test
    fun generatedMeasurementListeners_neverExceedTheRequiredCount() {
        val calibrator = runner.createCalibrator(listener)

        onBackgroundThread {
            accelerometerRecorded(calibrator, REQUIRED + 2)
            gyroscopeRecorded(calibrator, REQUIRED + 1)
            magnetometerRecorded(calibrator, REQUIRED + 3)
        }
        idleMainLooper()

        assertEquals(listOf(REQUIRED to REQUIRED), listener.positions)
    }

    @Test
    fun unreliableGravity_stopsTheRunAndNotifiesReadableText() {
        addSensors()
        assertTrue(runner.start(listener))
        idleMainLooper()
        every { accelerometerNoise.running } returns true
        val calibrator = currentCalibrator()

        onBackgroundThread {
            calibrator.unreliableGravityNormEstimationListener
                ?.onUnreliableGravityEstimation(calibrator)
            calibrator.staticIntervalDetectedListener?.onStaticIntervalDetected(calibrator)
        }
        idleMainLooper()

        assertEquals(
            listOf(context.getString(R.string.calibrator_error_unreliable_gravity)),
            listener.errors
        )
        assertEquals(listOf("onError"), listener.events)
        assertFalse(calibrator.running)
        verify { accelerometerNoise.stop() }
    }

    @Test
    fun start_startsTheThreeNoiseEstimatorsAndStopStopsTheRunningOnes() {
        addSensors()

        assertTrue(runner.start(listener))
        // the estimators wait for the vibration of the start tap to end
        advanceMainLooper(NoiseEstimators.START_DELAY_MILLIS - 1)
        verify(exactly = 0) { accelerometerNoise.start() }
        advanceMainLooper(1)
        verify {
            accelerometerNoise.start()
            gyroscopeNoise.start()
            magnetometerNoise.start()
        }
        every { gyroscopeNoise.running } returns true
        runner.stop()

        verify { gyroscopeNoise.stop() }
        verify(exactly = 0) { accelerometerNoise.stop() }
    }

    @Test
    fun stop_beforeTheNoiseDelayEnds_neverStartsTheNoiseEstimators() {
        addSensors()
        assertTrue(runner.start(listener))

        runner.stop()
        advanceMainLooper(10 * NoiseEstimators.START_DELAY_MILLIS)

        verify(exactly = 0) { accelerometerNoise.start() }
    }

    @Test
    fun initializationCompleted_beforeTheNoiseDelayEnds_neverStartsTheNoiseEstimators() {
        addSensors()
        assertTrue(runner.start(listener))
        val calibrator = currentCalibrator()

        calibrator.initializationCompletedListener?.onInitializationCompleted(calibrator)
        advanceMainLooper(10 * NoiseEstimators.START_DELAY_MILLIS)

        verify(exactly = 0) { accelerometerNoise.start() }
        runner.stop()
    }

    @Test
    fun start_whenANoiseEstimatorCannotStart_stillStarts() {
        addSensors()
        every { magnetometerNoise.start() } throws IllegalStateException("no sensor")

        assertTrue(runner.start(listener))
        advanceMainLooper(NoiseEstimators.START_DELAY_MILLIS)

        verify { magnetometerNoise.start() }
        runner.stop()
    }

    @Test
    fun start_whenMagnetometerUnavailable_returnsFalseWithoutNoiseEstimation() {
        addSensors(Sensor.TYPE_MAGNETIC_FIELD_UNCALIBRATED)

        assertFalse(runner.start(listener))

        verify(exactly = 0) { accelerometerNoise.start() }
    }

    @Test
    fun initializationCompleted_stopsTheRunningNoiseEstimators() {
        val calibrator = runner.createCalibrator(listener)
        every { magnetometerNoise.running } returns true

        calibrator.initializationCompletedListener?.onInitializationCompleted(calibrator)
        idleMainLooper()

        verify { magnetometerNoise.stop() }
    }

    @Test
    fun errorListener_stopsTheRunningNoiseEstimators() {
        val calibrator = runner.createCalibrator(listener)
        every { accelerometerNoise.running } returns true

        calibrator.errorListener?.onError(calibrator, CalibratorErrorReason.UNRELIABLE_SENSOR)
        idleMainLooper()

        verify { accelerometerNoise.stop() }
    }

    @Test
    fun calibrationCompleted_buildsResultWithTheThreeSensorsAndTheNoise() {
        stubNoise()
        val estimators = NoiseEstimators(accelerometerNoise, gyroscopeNoise, magnetometerNoise)
        val located = AndroidCalibrationRunner(context, { estimators }, { createLocation() })
        val calibrator = located.createCalibrator(listener)
        assertNotNull(calibrator.location)
        calibrator.initializationCompletedListener?.onInitializationCompleted(calibrator)
        idleMainLooper()

        calibrator.calibrationCompletedListener?.onCalibrationCompleted(solvedCalibrator())

        val result = listener.results.single()
        assertEquals(0.1, checkNotNull(result.accelerometer).biasX, 0.0)
        assertEquals(0.2, checkNotNull(result.gyroscope).biasX, 0.0)
        assertEquals(0.3, checkNotNull(result.magnetometer).hardIronX, 0.0)
        assertEquals(
            SensorNoiseProfile(
                accelerometerStandardDeviation = 1.0,
                gyroscopeStandardDeviation = 2.0,
                accelerometerPsd = 3.0,
                gyroscopePsd = 4.0
            ),
            result.noise
        )
    }

    @Test
    fun calibrationCompleted_whenNoLocation_buildsResultWithoutMagnetometer() {
        val calibrator = runner.createCalibrator(listener)
        assertNull(calibrator.location)

        calibrator.calibrationCompletedListener?.onCalibrationCompleted(solvedCalibrator())

        val result = listener.results.single()
        assertNotNull(result.accelerometer)
        assertNotNull(result.gyroscope)
        assertNull(result.magnetometer)
    }

    @Test
    fun calibrationCompleted_whenNoNoiseResult_buildsResultWithoutProfile() {
        val calibrator = runner.createCalibrator(listener)
        calibrator.initializationCompletedListener?.onInitializationCompleted(calibrator)
        idleMainLooper()

        calibrator.calibrationCompletedListener?.onCalibrationCompleted(solvedCalibrator())

        assertNull(listener.results.single().noise)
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
        invoke: (StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator) -> Unit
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

    private fun addSensors(except: Int? = null) {
        val sensorManager = context.getSystemService(SensorManager::class.java)
        val shadowSensorManager = shadowOf(sensorManager)
        listOf(
            Sensor.TYPE_ACCELEROMETER_UNCALIBRATED,
            Sensor.TYPE_GYROSCOPE_UNCALIBRATED,
            Sensor.TYPE_MAGNETIC_FIELD_UNCALIBRATED,
            Sensor.TYPE_GRAVITY
        ).filter { it != except }
            .forEach { shadowSensorManager.addSensor(ShadowSensor.newInstance(it)) }
    }

    private fun accelerometerRecorded(
        calibrator: StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator,
        found: Int
    ) {
        calibrator.generatedAccelerometerMeasurementListener?.onGeneratedAccelerometerMeasurement(
            calibrator,
            StandardDeviationBodyKinematics(),
            found,
            REQUIRED
        )
    }

    private fun gyroscopeRecorded(
        calibrator: StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator,
        found: Int
    ) {
        calibrator.generatedGyroscopeMeasurementListener?.onGeneratedGyroscopeMeasurement(
            calibrator,
            BodyKinematicsSequence<StandardDeviationTimedBodyKinematics>(),
            found,
            REQUIRED
        )
    }

    private fun magnetometerRecorded(
        calibrator: StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator,
        found: Int
    ) {
        calibrator.generatedMagnetometerMeasurementListener?.onGeneratedMagnetometerMeasurement(
            calibrator,
            StandardDeviationBodyMagneticFluxDensity(),
            found,
            REQUIRED
        )
    }

    /**
     * Gives the accelerometer and gyroscope estimators a result; the magnetometer one has none.
     */
    private fun stubNoise() {
        every { accelerometerNoise.resultAvailable } returns true
        every { accelerometerNoise.averageStandardDeviation } returns 1.0
        every { accelerometerNoise.averageNoisePsd } returns 3.0
        every { gyroscopeNoise.resultAvailable } returns true
        every { gyroscopeNoise.averageStandardDeviation } returns 2.0
        every { gyroscopeNoise.averageNoisePsd } returns 4.0
        every { magnetometerNoise.resultAvailable } returns false
    }

    /**
     * Creates a location for the calibrator.
     *
     * @return a location with latitude, longitude and altitude.
     */
    private fun createLocation(): Location = Location("test").apply {
        latitude = 41.38
        longitude = 2.17
        altitude = 12.0
    }

    private fun solvedCalibrator(): StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator {
        val solved = mockk<StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator>(
            relaxed = true
        )
        every { solved.estimatedAccelerometerBiasX } returns 0.1
        every { solved.estimatedAccelerometerBiasY } returns 0.0
        every { solved.estimatedAccelerometerBiasZ } returns 0.0
        every { solved.estimatedAccelerometerMa } returns Matrix(3, 3)
        every { solved.estimatedGyroscopeBiasX } returns 0.2
        every { solved.estimatedGyroscopeBiasY } returns 0.0
        every { solved.estimatedGyroscopeBiasZ } returns 0.0
        every { solved.estimatedGyroscopeMg } returns Matrix(3, 3)
        every { solved.estimatedGyroscopeGg } returns Matrix(3, 3)
        every { solved.estimatedMagnetometerHardIronX } returns 0.3
        every { solved.estimatedMagnetometerHardIronY } returns 0.0
        every { solved.estimatedMagnetometerHardIronZ } returns 0.0
        every { solved.estimatedMagnetometerMm } returns Matrix(3, 3)
        return solved
    }

    private fun currentCalibrator(): StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator {
        val field = AndroidCalibrationRunner::class.java.getDeclaredField("calibrator")
        field.isAccessible = true
        val calibrator = field.get(runner) as? StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator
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

    companion object {
        private const val FOUND = 4
        private const val REQUIRED = 13

        @AfterClass
        @JvmStatic
        fun tearDownClass() {
            releaseMocks()
        }
    }
}
