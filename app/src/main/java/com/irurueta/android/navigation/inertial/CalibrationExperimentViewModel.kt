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

import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue
import com.irurueta.android.navigation.inertial.calibration.CalibrationResult
import java.io.IOException

/**
 * User-facing messages produced by [CalibrationExperimentViewModel], resolved from string
 * resources by the host so the view model stays free of Android classes.
 *
 * @property sensorUnavailable calibrator or estimator could not start because a sensor is missing.
 * @property noCalibration the library variant needs a calibration result and there is none.
 * @property noNoiseProfile the variant without noise needs a calibration result with a noise
 * profile and there is none.
 * @property noSavedResult there is no saved calibration result to restore.
 * @property storageFailed template of the storage failure, receives the detail.
 */
data class ExperimentMessages(
    val sensorUnavailable: String,
    val noCalibration: String,
    val noNoiseProfile: String,
    val noSavedResult: String,
    val storageFailed: (String) -> String
)

/**
 * Logic of [CalibrationExperimentScreen]: runs a calibrator, saves and restores its
 * [CalibrationResult], runs every [ExperimentVariant] at once for a protocol, computes their
 * [ExperimentMetrics] and builds the exportable [ExperimentReport].
 *
 * It owns no Android objects (sensors, storage and device information are injected), so it is unit
 * tested with fakes. It is a plain class held by the hosting activity. Methods that change the
 * state must be called on the UI thread; samples may arrive on a sensor thread, and the state they
 * produce is handed over through [postToUi], at most once per [PUBLISH_PERIOD_NANOS] of sensor
 * time.
 *
 * @property calibrationRunner calibrator of the "Calibrate" region.
 * @property experimentEngine engine that runs the variants.
 * @property store storage of the calibration result.
 * @property messages user-facing messages.
 * @property variantName display name of a variant.
 * @property deviceInfo provider of the device information of a report.
 * @property postToUi runs a block on the UI thread; runs it immediately by default.
 */
class CalibrationExperimentViewModel(
    private val calibrationRunner: CalibrationRunner,
    private val experimentEngine: ExperimentEngine,
    private val store: CalibrationResultStore,
    private val messages: ExperimentMessages,
    private val variantName: (ExperimentVariant) -> String,
    private val deviceInfo: () -> DeviceInfo,
    private val postToUi: (() -> Unit) -> Unit = { it() }
) {

    /**
     * State to render.
     */
    var state by mutableStateOf(
        CalibrationExperimentUiState(
            hasSavedResult = store.exists,
            variants = ExperimentVariant.entries.map { emptyRow(it) }
        )
    )
        private set

    /**
     * Calibration result in memory, or null. It is the one used by the library variant.
     */
    var result: CalibrationResult? = null
        private set

    /**
     * Monitor guarding the fields of a run ([metrics], [failures], [running],
     * [firstTimestampNanos], [lastPublishNanos], [runProtocol],
     * [runAttitudeFilter] and [reportCalibrationTimestamp]), which are shared by the UI thread and the sensor threads.
     */
    private val lock = Any()

    /**
     * Metrics of the variants of the current or last run that started and have not failed.
     * Guarded by [lock].
     */
    private val metrics = HashMap<ExperimentVariant, ExperimentMetrics>()

    /**
     * Reason of the failure of each variant of the current or last run that could not start or
     * received an invalid sample. Guarded by [lock].
     */
    private val failures = HashMap<ExperimentVariant, String>()

    /**
     * True while the experiment accepts samples. Samples that arrive when it is false are
     * discarded. Guarded by [lock].
     */
    private var running = false

    /**
     * Sensor timestamp of the first sample accepted in the current run in nanoseconds, or a
     * negative value when no sample has been accepted yet. Guarded by [lock].
     */
    private var firstTimestampNanos = -1L

    /**
     * Sensor timestamp, in nanoseconds, of the sample that last published a state to the UI
     * thread (the first sample of the run until a state is published). Guarded by [lock].
     */
    private var lastPublishNanos = 0L

    /**
     * Protocol of the current or last run. It is captured when the run starts, so selecting
     * another protocol afterwards does not change the report. Written under [lock].
     */
    private var runProtocol = ExperimentProtocol.REST_POSE

    /**
     * Attitude filter of the current or last run, captured when the run starts like
     * [runProtocol]. Written under [lock].
     */
    private var runAttitudeFilter = ExperimentAttitudeFilter.COMPLEMENTARY

    /**
     * Time of the calibration result used by the library variant in the current or last run, in
     * milliseconds since the epoch, or null when the run had no calibration. Written under
     * [lock].
     */
    private var reportCalibrationTimestamp: Long? = null

    /**
     * Listener given to [calibrationRunner]: follows the progress of the running calibration
     * (initialization at rest, still and moving intervals, recorded positions, solving), stores
     * the solved result and moves the calibrator phase to done or error. It changes [state], so it
     * must be called on the UI thread. The progress events are ignored unless the calibrator phase
     * is [CalibratorPhase.RUNNING], so a late event after [stopCalibration] changes nothing; the
     * progress counts are kept when the calibration completes, fails or is stopped.
     */
    private val calibrationListener = object : CalibrationRunner.Listener {
        /**
         * Keeps the solved calibration in memory, shows its summary as not saved and marks the
         * calibrator as done.
         *
         * @param result solved calibration.
         */
        override fun onCompleted(result: CalibrationResult) {
            this@CalibrationExperimentViewModel.result = result
            state = state.copy(
                calibratorPhase = CalibratorPhase.DONE,
                calibratorError = null,
                hasResult = true,
                resultSummary = CalibrationResultSummary.from(result),
                resultSaved = false
            )
        }

        /**
         * Marks the calibrator as failed, keeping any previous result in memory.
         *
         * @param reason description of the failure, shown to the user.
         */
        override fun onError(reason: String) {
            state = state.copy(calibratorPhase = CalibratorPhase.ERROR, calibratorError = reason)
        }

        /**
         * Moves to the initialization at rest with no progress.
         */
        override fun onInitializing() {
            updateRunning {
                it.copy(calibrationStep = CalibrationStep.INITIALIZING, initializationProgress = 0f)
            }
        }

        /**
         * Updates the fraction of the initialization at rest completed, clamped to 0..1.
         * Ignored when [total] is not positive.
         *
         * @param processed number of samples processed so far.
         * @param total number of samples needed to finish the initialization.
         */
        override fun onInitializationProgress(processed: Int, total: Int) {
            if (total <= 0) {
                return
            }
            val progress = (processed.toFloat() / total).coerceIn(0f, 1f)
            updateRunning { it.copy(initializationProgress = progress) }
        }

        /**
         * Completes the initialization and waits for the device to be held in a position.
         */
        override fun onInitialized() {
            updateRunning {
                it.copy(
                    calibrationStep = CalibrationStep.WAITING_FOR_POSITION,
                    initializationProgress = 1f
                )
            }
        }

        /**
         * Marks the device as still and clears the recorded-position note.
         *
         * It only applies after a movement ([CalibrationStep.MOVING] or [CalibrationStep.STILL]).
         * Right after initialization the library reports the device as still almost at once,
         * because it is still where it was initialized; the step stays
         * [CalibrationStep.WAITING_FOR_POSITION] until the first movement, so the instruction to
         * move the device into different positions stays visible. The step never goes back from
         * initialization or solving. The skipped-position warning is kept until the next
         * position is recorded.
         */
        override fun onStill() {
            updateRunning {
                if (it.calibrationStep == CalibrationStep.MOVING ||
                    it.calibrationStep == CalibrationStep.STILL
                ) {
                    it.copy(calibrationStep = CalibrationStep.STILL, lastPositionRecorded = false)
                } else {
                    it
                }
            }
        }

        /**
         * Marks the device as moving, only when it was still or waiting for a position, so the
         * step never goes back from initialization or solving.
         */
        override fun onMoving() {
            updateRunning {
                if (it.calibrationStep == CalibrationStep.STILL ||
                    it.calibrationStep == CalibrationStep.WAITING_FOR_POSITION
                ) {
                    it.copy(calibrationStep = CalibrationStep.MOVING)
                } else {
                    it
                }
            }
        }

        /**
         * Warns that the last still interval was too short to be counted as a position.
         */
        override fun onPositionSkipped() {
            updateRunning { it.copy(lastPositionSkipped = true) }
        }

        /**
         * Updates the recorded positions, marks that a position was just recorded and clears the
         * skipped-position warning.
         *
         * The library records a position when the device starts moving away from it, right
         * before it reports the movement, so the step is moved to [CalibrationStep.MOVING] here
         * and [lastPositionRecorded][CalibrationExperimentUiState.lastPositionRecorded] keeps the
         * "position recorded" text on screen while the device moves.
         *
         * @param found number of positions recorded so far.
         * @param required number of positions required to solve the calibration.
         */
        override fun onPositionRecorded(found: Int, required: Int) {
            updateRunning {
                it.copy(
                    calibrationStep = if (it.calibrationStep == CalibrationStep.SOLVING) {
                        CalibrationStep.SOLVING
                    } else {
                        CalibrationStep.MOVING
                    },
                    measurementsFound = found,
                    measurementsRequired = required,
                    lastPositionRecorded = true,
                    lastPositionSkipped = false
                )
            }
        }

        /**
         * Moves to solving the calibration.
         */
        override fun onSolving() {
            updateRunning { it.copy(calibrationStep = CalibrationStep.SOLVING) }
        }

        /**
         * Applies [update] to [state] only while the calibrator is running.
         *
         * @param update builds the new state from the current one.
         */
        private inline fun updateRunning(
            update: (CalibrationExperimentUiState) -> CalibrationExperimentUiState
        ) {
            if (state.calibratorPhase == CalibratorPhase.RUNNING) {
                state = update(state)
            }
        }
    }

    /**
     * Starts the calibrator, resetting the progress of the previous calibration. Ignored while the
     * calibrator or the experiment is running.
     */
    fun startCalibration() {
        if (state.calibratorPhase == CalibratorPhase.RUNNING || state.running) {
            return
        }
        state = state.copy(
            calibratorPhase = CalibratorPhase.RUNNING,
            calibratorError = null,
            calibrationStep = CalibrationStep.INITIALIZING,
            initializationProgress = 0f,
            measurementsFound = 0,
            measurementsRequired = 0,
            lastPositionSkipped = false,
            lastPositionRecorded = false
        )
        val started = try {
            calibrationRunner.start(calibrationListener)
        } catch (e: IllegalStateException) {
            state = state.copy(
                calibratorPhase = CalibratorPhase.ERROR,
                calibratorError = e.message ?: messages.sensorUnavailable
            )
            return
        }
        if (!started) {
            state = state.copy(
                calibratorPhase = CalibratorPhase.ERROR,
                calibratorError = messages.sensorUnavailable
            )
        }
    }

    /**
     * Stops the calibrator, keeping any result that was already solved and the progress counts,
     * so the last progress stays visible.
     *
     * Ignored while the calibration is solving ([CalibrationStep.SOLVING]): every position has
     * been recorded, the calibrator has already stopped collecting, and stopping now would
     * discard the result. This also applies when the activity is paused during the solve.
     */
    fun stopCalibration() {
        if (state.calibratorPhase != CalibratorPhase.RUNNING ||
            state.calibrationStep == CalibrationStep.SOLVING
        ) {
            return
        }
        calibrationRunner.stop()
        state = state.copy(
            calibratorPhase = if (result != null) CalibratorPhase.DONE else CalibratorPhase.IDLE
        )
    }

    /**
     * Saves the calibration result in memory to the app storage. Does nothing when there is no
     * result in memory; a failure is reported through [CalibrationExperimentUiState.storageError].
     */
    fun saveResult() {
        val current = result ?: return
        state = try {
            store.save(current)
            state.copy(hasSavedResult = true, resultSaved = true, storageError = null)
        } catch (e: IOException) {
            state.copy(storageError = messages.storageFailed(e.message.orEmpty()))
        }
    }

    /**
     * Restores the saved calibration result into memory and shows its summary as saved.
     */
    fun restoreResult() {
        state = try {
            val restored = store.restore()
            if (restored == null) {
                state.copy(hasSavedResult = false, storageError = messages.noSavedResult)
            } else {
                result = restored
                state.copy(
                    hasResult = true,
                    hasSavedResult = true,
                    resultSummary = CalibrationResultSummary.from(restored),
                    resultSaved = true,
                    storageError = null
                )
            }
        } catch (e: IOException) {
            state.copy(storageError = messages.storageFailed(e.message.orEmpty()))
        } catch (e: IllegalArgumentException) {
            state.copy(storageError = messages.storageFailed(e.message.orEmpty()))
        }
    }

    /**
     * Selects the protocol of the next run. Ignored while the experiment is running.
     *
     * @param protocol protocol to select.
     */
    fun selectProtocol(protocol: ExperimentProtocol) {
        if (!state.running) {
            state = state.copy(protocol = protocol)
        }
    }

    /**
     * Selects the attitude filter of the next run. Ignored while the experiment is running.
     *
     * @param attitudeFilter filter to select.
     */
    fun selectAttitudeFilter(attitudeFilter: ExperimentAttitudeFilter) {
        if (!state.running) {
            state = state.copy(attitudeFilter = attitudeFilter)
        }
    }

    /**
     * Starts every variant with the selected protocol and attitude filter. The library variant
     * fails when there is no calibration result, and the variant without noise also when the
     * result has no noise profile. Ignored while the experiment or the calibrator is running.
     */
    fun startExperiment() {
        if (state.running || state.calibratorPhase == CalibratorPhase.RUNNING) {
            return
        }
        val protocol = state.protocol
        val attitudeFilter = state.attitudeFilter
        val calibration = result
        val failed = HashMap<ExperimentVariant, String>()
        if (calibration == null) {
            failed[ExperimentVariant.LIBRARY_CALIBRATION] = messages.noCalibration
        }
        if (calibration?.noise == null) {
            failed[ExperimentVariant.LIBRARY_CALIBRATION_WITHOUT_NOISE] = messages.noNoiseProfile
        }
        val toRun = ExperimentVariant.entries.filterTo(HashSet()) { it !in failed }
        synchronized(lock) {
            metrics.clear()
            failures.clear()
            failures.putAll(failed)
            firstTimestampNanos = -1L
            lastPublishNanos = 0L
            runProtocol = protocol
            runAttitudeFilter = attitudeFilter
            reportCalibrationTimestamp = calibration?.timestampMillis
            toRun.forEach { metrics[it] = ExperimentMetrics(protocol.expectedDisplacementMeters) }
            running = true
        }
        val engineFailures = experimentEngine.start(
            toRun, calibration, attitudeFilter
        ) { variant, timestamp, attitude, position ->
            onSample(variant, timestamp, attitude, position)
        }
        synchronized(lock) {
            engineFailures.forEach { (variant, reason) ->
                metrics.remove(variant)
                failures[variant] = reason
            }
            running = metrics.isNotEmpty()
        }
        state = state.copy(
            running = running,
            elapsedSeconds = 0,
            variants = rows()
        )
    }

    /**
     * Stops the experiment and keeps the metrics gathered so far.
     */
    fun stopExperiment() {
        val wasRunning = synchronized(lock) {
            val was = running
            running = false
            was
        }
        if (!wasRunning) {
            return
        }
        experimentEngine.stop()
        state = state.copy(running = false, variants = rows())
    }

    /**
     * Builds the report of the last run.
     *
     * @return the report, or null when no variant has metrics to export.
     */
    fun buildReport(): ExperimentReport? {
        if (!state.canExport) {
            return null
        }
        return ExperimentReport(
            deviceInfo(), runProtocol, state.variants, reportCalibrationTimestamp, runAttitudeFilter
        )
    }

    /**
     * Handles a sample of a variant. It is called on a sensor thread.
     *
     * @param variant variant that produced the sample.
     * @param timestampNanos time of the sample in nanoseconds.
     * @param attitude attitude quaternion (w, x, y, z).
     * @param position displacement from the start in meters.
     */
    internal fun onSample(
        variant: ExperimentVariant,
        timestampNanos: Long,
        attitude: DoubleArray,
        position: DoubleArray
    ) {
        var publish: CalibrationExperimentUiState? = null
        var finished = false
        synchronized(lock) {
            if (!running) {
                return
            }
            val variantMetrics = metrics[variant] ?: return
            try {
                variantMetrics.addSample(
                    timestampNanos, attitude[0], attitude[1], attitude[2], attitude[3],
                    position[0], position[1], position[2]
                )
            } catch (e: IllegalArgumentException) {
                metrics.remove(variant)
                failures[variant] = e.message.orEmpty()
                return
            }
            if (firstTimestampNanos < 0) {
                firstTimestampNanos = timestampNanos
                lastPublishNanos = timestampNanos
            }
            val elapsedNanos = timestampNanos - firstTimestampNanos
            finished = elapsedNanos >= runProtocol.durationSeconds * NANOS_PER_SECOND
            if (finished || timestampNanos - lastPublishNanos >= PUBLISH_PERIOD_NANOS) {
                lastPublishNanos = timestampNanos
                publish = state.copy(
                    elapsedSeconds = (elapsedNanos / NANOS_PER_SECOND).toInt(),
                    variants = rows()
                )
            }
        }
        publish?.let { next -> postToUi { if (state.running) state = next } }
        if (finished) {
            postToUi { stopExperiment() }
        }
    }

    /**
     * Row of a variant that has no metrics yet.
     *
     * @param variant variant of the row.
     * @return row with the name of the variant and the [VariantStatus.EMPTY] status.
     */
    private fun emptyRow(variant: ExperimentVariant) =
        VariantMetricsState(id = variant.name, name = variantName(variant))

    /**
     * Rows of the variants from the current metrics. The caller must hold [lock] or be on the
     * UI thread.
     *
     * @return one row per variant, in declaration order: an error row when the variant failed,
     * an empty or running row when it has no samples yet, and otherwise its position error and
     * either its attitude drift or, for a protocol with a rotation, its rotation error (the
     * angle from the start is then the rotation itself, not drift).
     */
    private fun rows(): List<VariantMetricsState> = ExperimentVariant.entries.map { variant ->
        val failure = failures[variant]
        val variantMetrics = metrics[variant]
        when {
            failure != null -> VariantMetricsState(
                id = variant.name, name = variantName(variant),
                status = VariantStatus.ERROR, error = failure
            )

            variantMetrics == null || variantMetrics.sampleCount == 0 ->
                VariantMetricsState(
                    id = variant.name, name = variantName(variant),
                    status = if (running && variantMetrics != null) VariantStatus.RUNNING else VariantStatus.EMPTY
                )

            else -> VariantMetricsState(
                id = variant.name, name = variantName(variant),
                status = if (running) VariantStatus.RUNNING else VariantStatus.DEFAULT,
                attitudeDriftDegrees = if (runProtocol.expectedRotationDegrees == null) {
                    variantMetrics.attitudeDriftDegrees
                } else {
                    null
                },
                positionErrorMeters = variantMetrics.positionErrorMeters,
                rotationErrorDegrees = runProtocol.expectedRotationDegrees?.let {
                    variantMetrics.rotationErrorDegrees(it)
                }
            )
        }
    }

    /**
     * Constants of the view model.
     */
    companion object {
        /**
         * Minimum sensor time between two state updates, in nanoseconds (500 ms).
         */
        const val PUBLISH_PERIOD_NANOS = 500_000_000L

        /**
         * Number of nanoseconds in one second, to convert sensor timestamps.
         */
        private const val NANOS_PER_SECOND = 1_000_000_000L
    }
}
