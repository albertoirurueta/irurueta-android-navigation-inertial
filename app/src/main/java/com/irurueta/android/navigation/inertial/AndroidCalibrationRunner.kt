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
import android.os.Handler
import android.os.Looper
import com.irurueta.android.navigation.inertial.app.R
import com.irurueta.android.navigation.inertial.calibration.CalibrationResult
import com.irurueta.android.navigation.inertial.calibration.CalibratorErrorReason
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalAccelerometerCalibrator
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalAccelerometerCalibrator.OnGeneratedAccelerometerMeasurementListener
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator.OnCalibrationCompletedListener
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator.OnCalibrationSolvingStartedListener
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator.OnDynamicIntervalDetectedListener
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator.OnErrorListener
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator.OnInitializationCompletedListener
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator.OnInitializationStartedListener
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator.OnStaticIntervalDetectedListener
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator.OnStaticIntervalSkippedListener

/**
 * [CalibrationRunner] backed by a [StaticIntervalAccelerometerCalibrator]: the device is first
 * kept completely still while the calibrator measures the noise at rest (initialization), then
 * held still in several different positions. Once enough positions are recorded, the
 * accelerometer bias and scale/cross-coupling are solved in the background.
 *
 * Every event reaches the [CalibrationRunner.Listener] on the main thread:
 * - the initialization, still, moving, skipped-position, recorded-position and generator error
 *   events are raised by the calibrator on the sensor collector thread and are posted to the main
 *   looper;
 * - solving started, the solved result and solve errors already arrive on the calibrator's
 *   `callbackHandler`, which is the main thread.
 *
 * Each forwarded event first checks that its calibrator still belongs to the current run, so a
 * posted event of a run that was stopped (or replaced by a new [start]) is dropped instead of
 * reaching the listener. [start] and [stop] must be called on the main thread.
 *
 * While initializing, the number of processed samples is polled every
 * [PROGRESS_POLLING_PERIOD_MILLIS] and notified through
 * [CalibrationRunner.Listener.onInitializationProgress], because the calibrator raises no event
 * per sample.
 *
 * @property context Android context used to access the sensors and the error texts.
 * @property temperatureCelsius provider of the device temperature stored with the result.
 */
class AndroidCalibrationRunner(
    private val context: Context,
    private val temperatureCelsius: () -> Double? = { null }
) : CalibrationRunner {

    /**
     * Handler of the main looper, where every event is delivered and the progress is polled.
     */
    private val mainHandler = Handler(Looper.getMainLooper())

    /**
     * Calibrator of the current run, or null when none has been started or it was stopped. It is
     * only set when the calibrator started successfully.
     */
    private var calibrator: StaticIntervalAccelerometerCalibrator? = null

    /**
     * Identifier of the current run. It is incremented by [stop] (and therefore by every [start]),
     * so a calibrator built by [createCalibrator] before the last stop no longer belongs to the
     * current run and its pending events are dropped. Only accessed on the main thread.
     */
    private var run = 0

    /**
     * Pending polling of the initialization progress, or null when none is scheduled.
     */
    private var progressPolling: Runnable? = null

    /**
     * Starts a new calibrator, stopping the previous one first. Must be called on the main
     * thread.
     *
     * After a successful start, the initialization progress is polled until the calibrator
     * reports that initialization has completed, the run fails or [stop] is called.
     *
     * @param listener receives the progress and the outcome on the main thread.
     * @return false when the accelerometer (or the gravity sensor used to estimate the gravity
     * norm) is not available.
     */
    override fun start(listener: CalibrationRunner.Listener): Boolean {
        stop()
        val newCalibrator = createCalibrator(listener)
        return try {
            newCalibrator.start()
            calibrator = newCalibrator
            startProgressPolling(newCalibrator, listener)
            true
        } catch (_: IllegalStateException) {
            false
        }
    }

    /**
     * Stops the current calibrator, if any, cancels the progress polling and drops every event
     * of the stopped run that is still pending. Must be called on the main thread.
     *
     * A calibrator that is solving (every position recorded, collection already stopped) is
     * left alone: its run stays current, so the solved result or the solve error is still
     * delivered instead of being discarded.
     */
    override fun stop() {
        cancelProgressPolling()
        if (calibrator?.isSolving == true) {
            return
        }
        run++
        calibrator?.let { if (it.running) it.stop() }
        calibrator = null
    }

    /**
     * Builds, without starting it, the calibrator of a new run, with every listener forwarding
     * its event to [listener] on the main thread. Events are forwarded only while the calibrator
     * belongs to the current run, that is until the next [stop] or [start].
     *
     * The overall movement check of the initialization is enabled with
     * [INITIALIZATION_NOISE_THRESHOLD] (the library disables it by default). Without it, a device
     * that moves from the start of the initialization is not detected: the noise level measured
     * includes the motion, the still/moving threshold derived from it is never crossed, and no
     * position is ever counted. With it, the calibrator raises
     * `OVERALL_EXCESSIVE_MOVEMENT_DETECTED_DURING_INITIALIZATION` and stops collecting.
     *
     * @param listener receives the progress and the outcome on the main thread.
     * @return a calibrator that is not running.
     */
    internal fun createCalibrator(
        listener: CalibrationRunner.Listener
    ): StaticIntervalAccelerometerCalibrator {
        val calibratorRun = run
        val isCurrent = { calibratorRun == run }
        return StaticIntervalAccelerometerCalibrator(
            context,
            initializationStartedListener = OnInitializationStartedListener {
                postIfCurrent(isCurrent) { listener.onInitializing() }
            },
            initializationCompletedListener = OnInitializationCompletedListener {
                postIfCurrent(isCurrent) {
                    cancelProgressPolling()
                    listener.onInitialized()
                }
            },
            errorListener = OnErrorListener { _, reason ->
                postIfCurrent(isCurrent) {
                    cancelProgressPolling()
                    listener.onError(errorText(reason))
                }
            },
            staticIntervalDetectedListener = OnStaticIntervalDetectedListener {
                postIfCurrent(isCurrent) { listener.onStill() }
            },
            dynamicIntervalDetectedListener = OnDynamicIntervalDetectedListener {
                postIfCurrent(isCurrent) { listener.onMoving() }
            },
            staticIntervalSkippedListener = OnStaticIntervalSkippedListener {
                postIfCurrent(isCurrent) { listener.onPositionSkipped() }
            },
            generatedAccelerometerMeasurementListener =
                OnGeneratedAccelerometerMeasurementListener { _, _, found, required ->
                    postIfCurrent(isCurrent) { listener.onPositionRecorded(found, required) }
                },
            calibrationSolvingStartedListener = OnCalibrationSolvingStartedListener {
                // already on the main thread (calibrator callbackHandler)
                if (isCurrent()) listener.onSolving()
            },
            calibrationCompletedListener = OnCalibrationCompletedListener { solved ->
                // already on the main thread (calibrator callbackHandler)
                if (isCurrent()) {
                    cancelProgressPolling()
                    val result = CalibrationResult.fromAccelerometerCalibrator(
                        solved,
                        System.currentTimeMillis(),
                        temperatureCelsius()
                    )
                    if (result != null) {
                        listener.onCompleted(result)
                    } else {
                        listener.onError(context.getString(R.string.calibrator_error_no_result))
                    }
                }
            }
        ).apply {
            baseNoiseLevelAbsoluteThreshold =
                INITIALIZATION_NOISE_THRESHOLD * INITIALIZATION_NOISE_THRESHOLD
        }
    }

    /**
     * Posts [action] to the main looper, running it only if the run of the calibrator that raised
     * the event is still the current one when the action executes.
     *
     * @param isCurrent tells whether the calibrator still belongs to the current run.
     * @param action event forwarding to run on the main thread.
     */
    private fun postIfCurrent(isCurrent: () -> Boolean, action: () -> Unit) {
        mainHandler.post { if (isCurrent()) action() }
    }

    /**
     * Schedules the polling of the initialization progress of [calibrator]: immediately and then
     * every [PROGRESS_POLLING_PERIOD_MILLIS] until cancelled.
     *
     * [StaticIntervalAccelerometerCalibrator.numberOfProcessedAccelerometerMeasurements] is
     * written on the sensor collector thread without synchronization and is read here, on the main
     * thread, only to display the progress: a value that is one or a few samples behind is
     * harmless.
     *
     * @param calibrator calibrator of the current run.
     * @param listener receives [CalibrationRunner.Listener.onInitializationProgress].
     */
    private fun startProgressPolling(
        calibrator: StaticIntervalAccelerometerCalibrator,
        listener: CalibrationRunner.Listener
    ) {
        cancelProgressPolling()
        val polling = object : Runnable {
            override fun run() {
                listener.onInitializationProgress(
                    calibrator.numberOfProcessedAccelerometerMeasurements,
                    calibrator.initialStaticSamples
                )
                mainHandler.postDelayed(this, PROGRESS_POLLING_PERIOD_MILLIS)
            }
        }
        progressPolling = polling
        mainHandler.post(polling)
    }

    /**
     * Cancels the pending polling of the initialization progress, if any.
     */
    private fun cancelProgressPolling() {
        progressPolling?.let { mainHandler.removeCallbacks(it) }
        progressPolling = null
    }

    /**
     * Converts a calibrator error reason into a readable text for the screen.
     *
     * @param reason reason reported by the calibrator.
     * @return localized description of the failure, telling the user what to do.
     */
    private fun errorText(reason: CalibratorErrorReason): String = context.getString(
        when (reason) {
            CalibratorErrorReason.SUDDEN_EXCESSIVE_MOVEMENT_DETECTED_DURING_INITIALIZATION,
            CalibratorErrorReason.OVERALL_EXCESSIVE_MOVEMENT_DETECTED_DURING_INITIALIZATION ->
                R.string.calibrator_error_moved_during_initialization
            CalibratorErrorReason.UNRELIABLE_SENSOR -> R.string.calibrator_error_unreliable_sensor
            CalibratorErrorReason.NUMERICAL_INSTABILITY_DURING_CALIBRATION ->
                R.string.calibrator_error_solve_failed
        }
    )

    companion object {
        /**
         * Period, in milliseconds, of the polling of the initialization progress.
         */
        const val PROGRESS_POLLING_PERIOD_MILLIS = 500L

        /**
         * Largest accepted noise level during the initialization at rest, in m/s². The
         * calibrator compares the norm of the per-axis variances,
         * `sqrt(varX² + varY² + varZ²)`, with the square of this value (about 0.076 m/s² of
         * standard deviation per axis). Phone accelerometers at rest read about 0.01 to 0.05 m/s²
         * and moving the device by hand reads 0.3 m/s² or more. It is an order of magnitude,
         * still to be validated on devices.
         */
        const val INITIALIZATION_NOISE_THRESHOLD = 0.1
    }
}
