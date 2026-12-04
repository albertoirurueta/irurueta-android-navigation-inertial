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
 * @property noSavedResult there is no saved calibration result to restore.
 * @property storageFailed template of the storage failure, receives the detail.
 */
data class ExperimentMessages(
    val sensorUnavailable: String,
    val noCalibration: String,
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

    private val lock = Any()
    private val metrics = HashMap<ExperimentVariant, ExperimentMetrics>()
    private val failures = HashMap<ExperimentVariant, String>()
    private var running = false
    private var firstTimestampNanos = -1L
    private var lastPublishNanos = 0L
    private var runProtocol = ExperimentProtocol.REST_POSE
    private var reportCalibrationTimestamp: Long? = null

    private val calibrationListener = object : CalibrationRunner.Listener {
        override fun onCompleted(result: CalibrationResult) {
            this@CalibrationExperimentViewModel.result = result
            state = state.copy(
                calibratorPhase = CalibratorPhase.DONE,
                calibratorError = null,
                hasResult = true
            )
        }

        override fun onError(reason: String) {
            state = state.copy(calibratorPhase = CalibratorPhase.ERROR, calibratorError = reason)
        }
    }

    /**
     * Starts the calibrator. Ignored while the calibrator or the experiment is running.
     */
    fun startCalibration() {
        if (state.calibratorPhase == CalibratorPhase.RUNNING || state.running) {
            return
        }
        state = state.copy(calibratorPhase = CalibratorPhase.RUNNING, calibratorError = null)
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
     * Stops the calibrator, keeping any result that was already solved.
     */
    fun stopCalibration() {
        if (state.calibratorPhase != CalibratorPhase.RUNNING) {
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
            state.copy(hasSavedResult = true, storageError = null)
        } catch (e: IOException) {
            state.copy(storageError = messages.storageFailed(e.message.orEmpty()))
        }
    }

    /**
     * Restores the saved calibration result into memory.
     */
    fun restoreResult() {
        state = try {
            val restored = store.restore()
            if (restored == null) {
                state.copy(hasSavedResult = false, storageError = messages.noSavedResult)
            } else {
                result = restored
                state.copy(hasResult = true, hasSavedResult = true, storageError = null)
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
     * Starts every variant with the selected protocol. The library variant fails when there is no
     * calibration result. Ignored while the experiment or the calibrator is running.
     */
    fun startExperiment() {
        if (state.running || state.calibratorPhase == CalibratorPhase.RUNNING) {
            return
        }
        val protocol = state.protocol
        val calibration = result
        val toRun = ExperimentVariant.entries.filterTo(HashSet()) {
            it != ExperimentVariant.LIBRARY_CALIBRATION || calibration != null
        }
        val failed = HashMap<ExperimentVariant, String>()
        if (calibration == null) {
            failed[ExperimentVariant.LIBRARY_CALIBRATION] = messages.noCalibration
        }
        synchronized(lock) {
            metrics.clear()
            failures.clear()
            failures.putAll(failed)
            firstTimestampNanos = -1L
            lastPublishNanos = 0L
            runProtocol = protocol
            reportCalibrationTimestamp = calibration?.timestampMillis
            toRun.forEach { metrics[it] = ExperimentMetrics(protocol.expectedDisplacementMeters) }
            running = true
        }
        val engineFailures = experimentEngine.start(toRun, calibration) { variant, timestamp, attitude, position ->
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
        return ExperimentReport(deviceInfo(), runProtocol, state.variants, reportCalibrationTimestamp)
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

    private fun emptyRow(variant: ExperimentVariant) =
        VariantMetricsState(id = variant.name, name = variantName(variant))

    /**
     * Rows of the variants from the current metrics. The caller must hold [lock] or be on the
     * UI thread.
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
                attitudeDriftDegrees = variantMetrics.attitudeDriftDegrees,
                positionErrorMeters = variantMetrics.positionErrorMeters
            )
        }
    }

    companion object {
        /**
         * Minimum sensor time between two state updates, in nanoseconds (500 ms).
         */
        const val PUBLISH_PERIOD_NANOS = 500_000_000L

        private const val NANOS_PER_SECOND = 1_000_000_000L
    }
}
