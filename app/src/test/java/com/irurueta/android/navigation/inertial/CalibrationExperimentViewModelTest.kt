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

import com.irurueta.android.navigation.inertial.calibration.AccelerometerCalibration
import com.irurueta.android.navigation.inertial.calibration.CalibrationResult
import com.irurueta.android.navigation.inertial.calibration.noise.SensorNoiseProfile
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Before
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder
import java.io.File
import kotlin.math.cos
import kotlin.math.sin

/**
 * Tests of [CalibrationExperimentViewModel] with a fake calibrator and a fake engine.
 */
class CalibrationExperimentViewModelTest {

    @get:Rule
    val folder = TemporaryFolder()

    private class FakeRunner(var canStart: Boolean = true, var throwOnStart: Boolean = false) :
        CalibrationRunner {
        var listener: CalibrationRunner.Listener? = null
        var stops = 0

        override fun start(listener: CalibrationRunner.Listener): Boolean {
            if (throwOnStart) throw IllegalStateException("busy")
            this.listener = listener
            return canStart
        }

        override fun stop() {
            stops++
        }
    }

    private class FakeEngine(var failures: Map<ExperimentVariant, String> = emptyMap()) :
        ExperimentEngine {
        var listener: ExperimentEngine.Listener? = null
        var started: Set<ExperimentVariant>? = null
        var calibration: CalibrationResult? = null
        var attitudeFilter: ExperimentAttitudeFilter? = null
        var stops = 0

        override fun start(
            variants: Set<ExperimentVariant>,
            calibration: CalibrationResult?,
            attitudeFilter: ExperimentAttitudeFilter,
            listener: ExperimentEngine.Listener
        ): Map<ExperimentVariant, String> {
            started = variants
            this.calibration = calibration
            this.attitudeFilter = attitudeFilter
            this.listener = listener
            return failures
        }

        override fun stop() {
            stops++
        }
    }

    private val result = CalibrationResult(
        accelerometer = AccelerometerCalibration(0.01, 0.02, 0.03), timestampMillis = 5L
    )

    private val messages = ExperimentMessages("no sensor", "no calibration", "no noise", "no saved", { "storage: $it" })

    private lateinit var runner: FakeRunner
    private lateinit var engine: FakeEngine
    private lateinit var store: CalibrationResultStore
    private lateinit var viewModel: CalibrationExperimentViewModel

    @Before
    fun setUp() {
        runner = FakeRunner()
        engine = FakeEngine()
        store = CalibrationResultStore(File(folder.root, "result.properties"))
        viewModel = newViewModel()
    }

    @Test
    fun initialState_hasOneEmptyRowPerVariant() {
        val state = viewModel.state

        assertEquals(CalibratorPhase.IDLE, state.calibratorPhase)
        assertFalse(state.running)
        assertFalse(state.hasSavedResult)
        assertEquals(ExperimentVariant.entries.map { it.name }, state.variants.map { it.id })
        assertTrue(state.variants.all { it.status == VariantStatus.EMPTY })
        assertFalse(state.canExport)
        assertNull(viewModel.buildReport())
    }

    @Test
    fun initialState_withSavedResult_enablesRestore() {
        store.save(result)

        assertTrue(newViewModel().state.hasSavedResult)
    }

    @Test
    fun calibration_completes_andResultIsAvailable() {
        viewModel.startCalibration()
        assertEquals(CalibratorPhase.RUNNING, viewModel.state.calibratorPhase)

        runner.listener?.onCompleted(result)

        assertEquals(CalibratorPhase.DONE, viewModel.state.calibratorPhase)
        assertTrue(viewModel.state.hasResult)
        assertEquals(result, viewModel.result)
    }

    @Test
    fun calibration_whenSensorMissing_reportsError() {
        runner.canStart = false

        viewModel.startCalibration()

        assertEquals(CalibratorPhase.ERROR, viewModel.state.calibratorPhase)
        assertEquals("no sensor", viewModel.state.calibratorError)
    }

    @Test
    fun calibration_whenStartThrows_reportsItsMessage() {
        runner.throwOnStart = true

        viewModel.startCalibration()

        assertEquals("busy", viewModel.state.calibratorError)
    }

    @Test
    fun calibration_errorFromCalibrator_isShown() {
        viewModel.startCalibration()

        runner.listener?.onError("UNRELIABLE_SENSOR")

        assertEquals(CalibratorPhase.ERROR, viewModel.state.calibratorPhase)
        assertEquals("UNRELIABLE_SENSOR", viewModel.state.calibratorError)
    }

    @Test
    fun stopCalibration_withoutResult_returnsToIdle_andWithResultToDone() {
        viewModel.stopCalibration()
        assertEquals(0, runner.stops)

        viewModel.startCalibration()
        viewModel.stopCalibration()
        assertEquals(1, runner.stops)
        assertEquals(CalibratorPhase.IDLE, viewModel.state.calibratorPhase)

        viewModel.startCalibration()
        runner.listener?.onCompleted(result)
        viewModel.startCalibration() // solved: running is false, restart allowed
        viewModel.stopCalibration()
        assertEquals(CalibratorPhase.DONE, viewModel.state.calibratorPhase)
    }

    @Test
    fun startCalibration_whileRunning_isIgnored() {
        viewModel.startCalibration()
        val first = runner.listener

        viewModel.startCalibration()

        assertTrue(first === runner.listener)
    }

    @Test
    fun calibrationProgress_fullSequence_updatesTheStateAfterEachStep() {
        // event order of the library: a position is recorded when the device starts moving away
        // from it, right before the movement is reported; a too-short hold is reported as
        // skipped at the same moment, without a recorded position
        viewModel.startCalibration()
        val listener = requireNotNull(runner.listener)
        assertProgress(CalibrationStep.INITIALIZING, 0f, 0, 0, skipped = false, recorded = false)

        listener.onInitializing()
        assertProgress(CalibrationStep.INITIALIZING, 0f, 0, 0, skipped = false, recorded = false)

        listener.onInitializationProgress(50, 200)
        assertProgress(CalibrationStep.INITIALIZING, 0.25f, 0, 0, skipped = false, recorded = false)

        listener.onInitialized()
        assertProgress(CalibrationStep.WAITING_FOR_POSITION, 1f, 0, 0, skipped = false, recorded = false)

        // still right after initialization: the instruction to move stays on screen
        listener.onStill()
        assertProgress(CalibrationStep.WAITING_FOR_POSITION, 1f, 0, 0, skipped = false, recorded = false)

        // the device moves away from the initialization position, which becomes position 1
        listener.onPositionRecorded(1, REQUIRED)
        assertProgress(CalibrationStep.MOVING, 1f, 1, REQUIRED, skipped = false, recorded = true)
        listener.onMoving()
        assertProgress(CalibrationStep.MOVING, 1f, 1, REQUIRED, skipped = false, recorded = true)

        listener.onStill()
        assertProgress(CalibrationStep.STILL, 1f, 1, REQUIRED, skipped = false, recorded = false)

        // held too briefly: skipped, not recorded; the note survives the next still interval
        listener.onPositionSkipped()
        listener.onMoving()
        assertProgress(CalibrationStep.MOVING, 1f, 1, REQUIRED, skipped = true, recorded = false)
        listener.onStill()
        assertProgress(CalibrationStep.STILL, 1f, 1, REQUIRED, skipped = true, recorded = false)

        for (found in 2 until REQUIRED) {
            listener.onPositionRecorded(found, REQUIRED)
            assertProgress(CalibrationStep.MOVING, 1f, found, REQUIRED, skipped = false, recorded = true)
            listener.onMoving()
            assertProgress(CalibrationStep.MOVING, 1f, found, REQUIRED, skipped = false, recorded = true)
            listener.onStill()
            assertProgress(CalibrationStep.STILL, 1f, found, REQUIRED, skipped = false, recorded = false)
        }

        // last position: the solve starts before the movement event reaches the main thread
        listener.onPositionRecorded(REQUIRED, REQUIRED)
        listener.onSolving()
        assertProgress(CalibrationStep.SOLVING, 1f, REQUIRED, REQUIRED, skipped = false, recorded = true)

        listener.onMoving()
        listener.onStill()
        listener.onPositionRecorded(REQUIRED, REQUIRED)
        assertProgress(CalibrationStep.SOLVING, 1f, REQUIRED, REQUIRED, skipped = false, recorded = true)

        listener.onCompleted(result)
        assertEquals(CalibratorPhase.DONE, viewModel.state.calibratorPhase)
        assertEquals(CalibrationStep.SOLVING, viewModel.state.calibrationStep)
    }

    @Test
    fun stopCalibration_whileSolving_isIgnored_andTheResultStillArrives() {
        viewModel.startCalibration()
        val listener = requireNotNull(runner.listener)
        listener.onInitialized()
        listener.onPositionRecorded(REQUIRED, REQUIRED)
        listener.onSolving()

        viewModel.stopCalibration()

        assertEquals(CalibratorPhase.RUNNING, viewModel.state.calibratorPhase)
        assertEquals(CalibrationStep.SOLVING, viewModel.state.calibrationStep)
        assertEquals(0, runner.stops)

        listener.onCompleted(result)

        assertEquals(CalibratorPhase.DONE, viewModel.state.calibratorPhase)
        assertTrue(viewModel.state.hasResult)
    }

    @Test
    fun calibrationProgress_waitingForPosition_isReachedOnlyOnInitialized() {
        viewModel.startCalibration()
        val listener = requireNotNull(runner.listener)

        listener.onInitializing()
        listener.onInitializationProgress(199, 200)
        listener.onStill()
        listener.onMoving()
        listener.onPositionSkipped()
        assertEquals(CalibrationStep.INITIALIZING, viewModel.state.calibrationStep)

        listener.onInitialized()
        assertEquals(CalibrationStep.WAITING_FOR_POSITION, viewModel.state.calibrationStep)
    }

    @Test
    fun calibrationProgress_eventsAfterStop_areIgnored() {
        viewModel.startCalibration()
        val listener = requireNotNull(runner.listener)
        listener.onInitialized()
        listener.onPositionRecorded(3, REQUIRED)
        viewModel.stopCalibration()
        val stopped = viewModel.state
        assertEquals(CalibratorPhase.IDLE, stopped.calibratorPhase)
        assertEquals(3, stopped.measurementsFound)
        assertEquals(REQUIRED, stopped.measurementsRequired)

        listener.onInitializing()
        listener.onInitializationProgress(1, 2)
        listener.onInitialized()
        listener.onStill()
        listener.onMoving()
        listener.onPositionSkipped()
        listener.onPositionRecorded(4, REQUIRED)
        listener.onSolving()

        assertEquals(stopped, viewModel.state)
    }

    @Test
    fun calibrationProgress_errorKeepsTheCounts() {
        viewModel.startCalibration()
        val listener = requireNotNull(runner.listener)
        listener.onInitialized()
        listener.onPositionRecorded(2, REQUIRED)

        listener.onError("UNRELIABLE_SENSOR")

        assertEquals(CalibratorPhase.ERROR, viewModel.state.calibratorPhase)
        assertProgress(CalibrationStep.MOVING, 1f, 2, REQUIRED, skipped = false, recorded = true)
    }

    @Test
    fun startCalibration_resetsTheProgress() {
        viewModel.startCalibration()
        val listener = requireNotNull(runner.listener)
        listener.onInitialized()
        listener.onStill()
        listener.onPositionSkipped()
        listener.onPositionRecorded(5, REQUIRED)
        listener.onPositionSkipped()
        viewModel.stopCalibration()

        viewModel.startCalibration()

        assertEquals(CalibratorPhase.RUNNING, viewModel.state.calibratorPhase)
        assertProgress(CalibrationStep.INITIALIZING, 0f, 0, 0, skipped = false, recorded = false)
    }

    @Test
    fun initializationProgress_isClamped_andNonPositiveTotalIsIgnored() {
        viewModel.startCalibration()
        val listener = requireNotNull(runner.listener)

        listener.onInitializationProgress(300, 200)
        assertEquals(1f, viewModel.state.initializationProgress, 0f)

        listener.onInitializationProgress(-5, 200)
        assertEquals(0f, viewModel.state.initializationProgress, 0f)

        listener.onInitializationProgress(100, 200)
        listener.onInitializationProgress(10, 0)
        listener.onInitializationProgress(10, -1)
        assertEquals(0.5f, viewModel.state.initializationProgress, 0f)
    }

    @Test
    fun saveAndRestore_roundTripsTheResult() {
        viewModel.startCalibration()
        runner.listener?.onCompleted(result)
        assertEquals(CalibrationResultSummary.from(result), viewModel.state.resultSummary)
        assertFalse(viewModel.state.resultSaved)

        viewModel.saveResult()
        assertTrue(viewModel.state.hasSavedResult)
        assertTrue(viewModel.state.resultSaved)

        val other = newViewModel()
        assertNull(other.state.resultSummary)
        other.restoreResult()
        assertEquals(result, other.result)
        assertTrue(other.state.hasResult)
        assertEquals(CalibrationResultSummary.from(result), other.state.resultSummary)
        assertTrue(other.state.resultSaved)
        assertNull(other.state.storageError)
    }

    @Test
    fun saveResult_withoutResult_doesNothing() {
        viewModel.saveResult()

        assertFalse(viewModel.state.hasSavedResult)
        assertFalse(store.exists)
    }

    @Test
    fun saveResult_whenStorageFails_reportsError() {
        val blocker = folder.newFile("blocker")
        val failing = newViewModel(CalibrationResultStore(File(blocker, "r.properties")))
        failing.startCalibration()
        runner.listener?.onCompleted(result)

        failing.saveResult()

        assertNotNull(failing.state.storageError)
        assertTrue(failing.state.storageError!!.startsWith("storage:"))
        assertFalse(failing.state.hasSavedResult)
    }

    @Test
    fun restoreResult_withNothingSaved_reportsNoSavedResult() {
        viewModel.restoreResult()

        assertEquals("no saved", viewModel.state.storageError)
        assertFalse(viewModel.state.hasResult)
    }

    @Test
    fun restoreResult_withCorruptFile_reportsStorageError() {
        File(folder.root, "result.properties").writeText("version=999\n")

        viewModel.restoreResult()

        assertTrue(viewModel.state.storageError!!.startsWith("storage:"))
    }

    @Test
    fun startExperiment_withoutCalibration_failsOnlyTheLibraryVariant() {
        viewModel.startExperiment()

        assertTrue(viewModel.state.running)
        assertEquals(
            setOf(ExperimentVariant.ANDROID_CALIBRATED, ExperimentVariant.ANDROID_UNCALIBRATED),
            engine.started
        )
        val library = viewModel.state.variants.first { it.id == ExperimentVariant.LIBRARY_CALIBRATION.name }
        assertEquals(VariantStatus.ERROR, library.status)
        assertEquals("no calibration", library.error)
        val withoutNoise = row(ExperimentVariant.LIBRARY_CALIBRATION_WITHOUT_NOISE)
        assertEquals(VariantStatus.ERROR, withoutNoise.status)
        assertEquals("no noise", withoutNoise.error)
        assertEquals(VariantStatus.RUNNING, viewModel.state.variants.first().status)
    }

    @Test
    fun startExperiment_withCalibrationAndNoise_runsAllVariantsWithIt() {
        val withNoise = result.copy(noise = SensorNoiseProfile(accelerometerStandardDeviation = 0.02))
        viewModel.startCalibration()
        runner.listener?.onCompleted(withNoise)

        viewModel.startExperiment()

        assertEquals(ExperimentVariant.entries.toSet(), engine.started)
        assertEquals(withNoise, engine.calibration)
        assertEquals(ExperimentAttitudeFilter.COMPLEMENTARY, engine.attitudeFilter)
        assertTrue(viewModel.state.variants.all { it.status == VariantStatus.RUNNING })
    }

    @Test
    fun startExperiment_withCalibrationWithoutNoise_skipsTheVariantWithoutNoise() {
        viewModel.startCalibration()
        runner.listener?.onCompleted(result)

        viewModel.startExperiment()

        assertEquals(
            ExperimentVariant.entries.toSet() - ExperimentVariant.LIBRARY_CALIBRATION_WITHOUT_NOISE,
            engine.started
        )
        val skipped = row(ExperimentVariant.LIBRARY_CALIBRATION_WITHOUT_NOISE)
        assertEquals(VariantStatus.ERROR, skipped.status)
        assertEquals("no noise", skipped.error)
        assertEquals(VariantStatus.RUNNING, row(ExperimentVariant.LIBRARY_CALIBRATION).status)
    }

    @Test
    fun selectAttitudeFilter_isUsedByTheRunAndItsReport_andIgnoredWhileRunning() {
        viewModel.selectAttitudeFilter(ExperimentAttitudeFilter.KALMAN)
        assertEquals(ExperimentAttitudeFilter.KALMAN, viewModel.state.attitudeFilter)
        viewModel.startExperiment()

        viewModel.selectAttitudeFilter(ExperimentAttitudeFilter.COMPLEMENTARY)

        assertEquals(ExperimentAttitudeFilter.KALMAN, viewModel.state.attitudeFilter)
        assertEquals(ExperimentAttitudeFilter.KALMAN, engine.attitudeFilter)
        sample(ExperimentVariant.ANDROID_CALIBRATED, 0L, 0.0, 0.0)
        viewModel.stopExperiment()
        // a selection made after the run does not change its report
        viewModel.selectAttitudeFilter(ExperimentAttitudeFilter.COMPLEMENTARY)
        assertEquals(ExperimentAttitudeFilter.KALMAN, viewModel.buildReport()?.attitudeFilter)
    }

    @Test
    fun rotationProtocol_reportsRotationErrorInsteadOfDrift() {
        viewModel.selectProtocol(ExperimentProtocol.ROTATION)
        viewModel.startExperiment()

        sample(ExperimentVariant.ANDROID_CALIBRATED, 0L, 0.0, 0.0)
        sample(ExperimentVariant.ANDROID_CALIBRATED, 1_000_000_000L, 87.0, 0.02)
        viewModel.stopExperiment()

        val row = row(ExperimentVariant.ANDROID_CALIBRATED)
        assertEquals(3.0, row.rotationErrorDegrees!!, 1e-9)
        assertNull(row.attitudeDriftDegrees)
        assertEquals(0.02, row.positionErrorMeters!!, 1e-9)
    }

    @Test
    fun halfTurnProtocol_runsForSixtySeconds() {
        viewModel.selectProtocol(ExperimentProtocol.HALF_TURN)
        viewModel.startExperiment()

        sample(ExperimentVariant.ANDROID_CALIBRATED, 0L, 0.0, 0.0)
        sample(ExperimentVariant.ANDROID_CALIBRATED, 59_000_000_000L, 182.0, 0.0)
        assertTrue(viewModel.state.running)
        sample(ExperimentVariant.ANDROID_CALIBRATED, 60_000_000_000L, 182.0, 0.0)

        assertFalse(viewModel.state.running)
        assertEquals(
            2.0, row(ExperimentVariant.ANDROID_CALIBRATED).rotationErrorDegrees!!, 1e-9
        )
    }

    @Test
    fun startExperiment_whenEngineFailsAllVariants_doesNotRun() {
        engine.failures = ExperimentVariant.entries.associateWith { "sensor unavailable" }

        viewModel.startExperiment()

        assertFalse(viewModel.state.running)
        assertTrue(viewModel.state.variants.all { it.status == VariantStatus.ERROR })
    }

    @Test
    fun startExperiment_whileCalibrating_isIgnored() {
        viewModel.startCalibration()

        viewModel.startExperiment()

        assertFalse(viewModel.state.running)
        assertNull(engine.started)
    }

    @Test
    fun samples_publishRunningRows_thenStopGivesDefaultRows() {
        viewModel.startCalibration()
        runner.listener?.onCompleted(result)
        viewModel.selectProtocol(ExperimentProtocol.MOVE)
        viewModel.startExperiment()

        sample(ExperimentVariant.ANDROID_CALIBRATED, 0L, 0.0, 0.0)
        sample(ExperimentVariant.ANDROID_CALIBRATED, 1_000_000_000L, 2.0, 0.54)

        val running = viewModel.state.variants.first { it.id == ExperimentVariant.ANDROID_CALIBRATED.name }
        assertEquals(VariantStatus.RUNNING, running.status)
        assertEquals(2.0, running.attitudeDriftDegrees!!, 1e-9)
        assertEquals(0.04, running.positionErrorMeters!!, 1e-9)
        assertEquals(1, viewModel.state.elapsedSeconds)

        viewModel.stopExperiment()

        assertEquals(1, engine.stops)
        assertFalse(viewModel.state.running)
        val done = viewModel.state.variants
        assertEquals(VariantStatus.DEFAULT, done.first { it.id == ExperimentVariant.ANDROID_CALIBRATED.name }.status)
        assertEquals(VariantStatus.EMPTY, done.first { it.id == ExperimentVariant.ANDROID_UNCALIBRATED.name }.status)
        assertTrue(viewModel.state.canExport)
    }

    @Test
    fun samples_areThrottledToThePublishPeriod() {
        viewModel.startExperiment()

        sample(ExperimentVariant.ANDROID_CALIBRATED, 0L, 0.0, 0.0)
        sample(ExperimentVariant.ANDROID_CALIBRATED, 100_000_000L, 5.0, 0.0)

        // the second sample is within 500 ms of the first publication
        assertEquals(0.0, viewModel.state.variants.first().attitudeDriftDegrees ?: 0.0, 0.0)
        sample(ExperimentVariant.ANDROID_CALIBRATED, 600_000_000L, 6.0, 0.0)
        assertEquals(6.0, viewModel.state.variants.first().attitudeDriftDegrees!!, 1e-9)
    }

    @Test
    fun experiment_stopsAutomaticallyAfterTheProtocolDuration() {
        viewModel.selectProtocol(ExperimentProtocol.REST_POSE)
        viewModel.startExperiment()

        sample(ExperimentVariant.ANDROID_CALIBRATED, 10L, 0.0, 0.0)
        sample(ExperimentVariant.ANDROID_CALIBRATED, 10L + 60_000_000_000L, 1.0, 0.0)

        assertFalse(viewModel.state.running)
        assertEquals(1, engine.stops)
        assertEquals(VariantStatus.DEFAULT, viewModel.state.variants.first().status)
    }

    @Test
    fun invalidSample_marksTheVariantAsFailed() {
        viewModel.startExperiment()

        viewModel.onSample(
            ExperimentVariant.ANDROID_CALIBRATED, 0L,
            doubleArrayOf(Double.NaN, 0.0, 0.0, 0.0), DoubleArray(3)
        )
        sample(ExperimentVariant.ANDROID_UNCALIBRATED, 1L, 0.0, 0.0)
        viewModel.stopExperiment()

        assertEquals(VariantStatus.ERROR, viewModel.state.variants.first().status)
    }

    @Test
    fun samplesAfterStop_orOfVariantsNotRunning_areIgnored() {
        sample(ExperimentVariant.ANDROID_CALIBRATED, 0L, 0.0, 0.0)
        viewModel.startExperiment()
        sample(ExperimentVariant.LIBRARY_CALIBRATION, 0L, 0.0, 0.0)
        viewModel.stopExperiment()
        sample(ExperimentVariant.ANDROID_CALIBRATED, 1L, 0.0, 0.0)
        viewModel.stopExperiment()

        assertEquals(1, engine.stops)
        assertTrue(viewModel.state.variants.none { it.status == VariantStatus.DEFAULT })
    }

    @Test
    fun selectProtocol_whileRunning_isIgnored() {
        viewModel.selectProtocol(ExperimentProtocol.REST_ATTITUDE)
        assertEquals(ExperimentProtocol.REST_ATTITUDE, viewModel.state.protocol)
        viewModel.startExperiment()

        viewModel.selectProtocol(ExperimentProtocol.MOVE)

        assertEquals(ExperimentProtocol.REST_ATTITUDE, viewModel.state.protocol)
    }

    @Test
    fun buildReport_afterRun_containsDeviceProtocolAndRows() {
        viewModel.selectProtocol(ExperimentProtocol.MOVE)
        viewModel.startExperiment()
        sample(ExperimentVariant.ANDROID_CALIBRATED, 0L, 0.0, 0.0)
        viewModel.stopExperiment()

        val report = viewModel.buildReport()

        assertNotNull(report)
        assertEquals(DEVICE, report!!.device)
        assertEquals(ExperimentProtocol.MOVE, report.protocol)
        assertEquals(ExperimentVariant.entries.size, report.variants.size)
        assertNull(report.calibrationTimestampMillis)
    }

    private fun newViewModel(
        resultStore: CalibrationResultStore = store
    ) = CalibrationExperimentViewModel(
        calibrationRunner = runner,
        experimentEngine = engine,
        store = resultStore,
        messages = messages,
        variantName = { it.name.lowercase() },
        deviceInfo = { DEVICE }
    )

    private fun assertProgress(
        step: CalibrationStep,
        progress: Float,
        found: Int,
        required: Int,
        skipped: Boolean,
        recorded: Boolean
    ) {
        val state = viewModel.state
        assertEquals(step, state.calibrationStep)
        assertEquals(progress, state.initializationProgress, 0f)
        assertEquals(found, state.measurementsFound)
        assertEquals(required, state.measurementsRequired)
        assertEquals(skipped, state.lastPositionSkipped)
        assertEquals(recorded, state.lastPositionRecorded)
    }

    /** Row of [variant] in the current state. */
    private fun row(variant: ExperimentVariant) =
        viewModel.state.variants.first { it.id == variant.name }

    private fun sample(variant: ExperimentVariant, timestamp: Long, yawDegrees: Double, y: Double) {
        val half = Math.toRadians(yawDegrees) / 2.0
        viewModel.onSample(
            variant, timestamp,
            doubleArrayOf(cos(half), 0.0, 0.0, sin(half)), doubleArrayOf(0.0, y, 0.0)
        )
    }

    private companion object {
        val DEVICE = DeviceInfo("model", "15 (API 35)", 1L, 30.0)
        const val REQUIRED = 13
    }
}
