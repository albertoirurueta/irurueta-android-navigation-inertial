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
import android.location.Location
import android.os.Handler
import android.os.Looper
import com.irurueta.android.navigation.inertial.app.R
import com.irurueta.android.navigation.inertial.calibration.BaseStaticIntervalWithMeasurementGeneratorCalibrator
import com.irurueta.android.navigation.inertial.calibration.CalibrationResult
import com.irurueta.android.navigation.inertial.calibration.CalibratorErrorReason
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator.OnGeneratedAccelerometerMeasurementListener
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator.OnGeneratedGyroscopeMeasurementListener
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator.OnGeneratedMagnetometerMeasurementListener
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator.OnUnreliableGravityEstimationListener
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator.OnCalibrationCompletedListener
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator.OnCalibrationSolvingStartedListener
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator.OnDynamicIntervalDetectedListener
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator.OnErrorListener
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator.OnInitializationCompletedListener
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator.OnInitializationStartedListener
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator.OnStaticIntervalDetectedListener
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator.OnStaticIntervalSkippedListener
import com.irurueta.android.navigation.inertial.calibration.noise.SensorNoiseProfile

/**
 * [CalibrationRunner] backed by a [StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator]
 * on the uncalibrated sensors: the device is first kept completely still while the calibrator
 * measures the noise at rest (initialization), then held still in several different positions.
 * Once enough positions are recorded, the accelerometer bias and scale/cross-coupling, the
 * gyroscope bias and scale/cross-coupling and the magnetometer hard and soft iron are solved in
 * the background (g-dependent gyroscope biases are not estimated, the calibrator's default).
 *
 * When [location] gives a location, the calibrator takes the gravity norm from the WGS84 model
 * and the norm of the magnetic field from the World Magnetic Model at that place and at the
 * current date. Without one, the gravity norm comes from the gravity sensor and the magnetometer
 * could only be fitted to the raw field norm of the initialization, which includes the hard iron
 * of the uncalibrated sensor: the corrected field would then have an arbitrary scale, and a filter
 * that compares its norm with the World Magnetic Model (the norm gate of the Kalman attitude
 * filter) would reject every sample. So without a location the result has no magnetometer block,
 * and the estimators keep the compensation Android reports for that sensor.
 *
 * During the initialization, [NoiseEstimators] also measure the noise of the three sensors. They
 * start [NoiseEstimators.START_DELAY_MILLIS] after the calibrator, so that the vibration of the
 * tap that started the run is not measured as noise; they are stopped when the initialization
 * ends and the resulting profile is stored in the [CalibrationResult]. A sensor without a
 * reliable noise estimation leaves its values null without failing the run.
 *
 * The recorded positions reported to the listener are the smallest of the accelerometer,
 * gyroscope and magnetometer measurement counts, never more than the required number. The
 * gyroscope measures the turn between two still positions and its measurement is generated when
 * the device leaves the second one, so its count is the smallest: the position of the
 * initialization is the starting reference and is not counted, and position `n` is reported when
 * the device moves away from the still position `n + 1` of the run.
 *
 * Every event reaches the [CalibrationRunner.Listener] on the main thread:
 * - the initialization, still, moving, skipped-position, recorded-position, unreliable gravity and
 *   generator error events are raised on sensor collector threads and are posted to the main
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
 * @property noiseEstimatorsFactory creates the noise estimators of a run.
 * @property location provider of the location of the device, read when a run starts, or of null
 * when it is not known (the magnetometer is then not calibrated).
 * @property temperatureCelsius provider of the device temperature stored with the result.
 */
class AndroidCalibrationRunner(
    private val context: Context,
    private val noiseEstimatorsFactory: (Context) -> NoiseEstimators = NoiseEstimators::create,
    private val location: () -> Location? = { null },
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
    private var calibrator: StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator? = null

    /**
     * Noise estimators of the last calibrator built by [createCalibrator], or null before the
     * first one.
     */
    private var noiseEstimators: NoiseEstimators? = null

    /**
     * Pending delayed start of the noise estimators, or null when none is scheduled.
     */
    private var noiseStart: Runnable? = null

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
     * @return false when the accelerometer, gyroscope or magnetometer (or the gravity sensor used
     * to estimate the gravity norm) is not available.
     */
    override fun start(listener: CalibrationRunner.Listener): Boolean {
        stop()
        val newCalibrator = createCalibrator(listener)
        return try {
            newCalibrator.start()
            calibrator = newCalibrator
            scheduleNoiseStart()
            startProgressPolling(newCalibrator, listener)
            true
        } catch (_: IllegalStateException) {
            false
        }
    }

    /**
     * Stops the current calibrator, if any, and the noise estimators, cancels the progress polling
     * and drops every event of the stopped run that is still pending. Must be called on the main thread.
     *
     * A calibrator that is solving (every position recorded, collection already stopped) is
     * left alone: its run stays current, so the solved result or the solve error is still
     * delivered instead of being discarded.
     */
    override fun stop() {
        cancelProgressPolling()
        cancelNoiseStart()
        noiseEstimators?.stop()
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
     * The calibrator keeps the library default of the overall movement check of the
     * initialization
     * ([BaseStaticIntervalWithMeasurementGeneratorCalibrator.DEFAULT_BASE_NOISE_LEVEL_ABSOLUTE_THRESHOLD],
     * (0.1 m/s²)²): a device that moves during the initialization makes the calibrator raise
     * `OVERALL_EXCESSIVE_MOVEMENT_DETECTED_DURING_INITIALIZATION`, which is shown as a readable
     * error, and stop collecting.
     *
     * The noise estimators of the run are created here, without starting them: they are stopped
     * when initialization ends, on error and on [stop].
     *
     * The location is read here once: the calibrator uses it for the gravity and magnetic field
     * norms, and the magnetometer block is removed from the result when there is none (see the
     * class description).
     *
     * @param listener receives the progress and the outcome on the main thread.
     * @return a calibrator that is not running.
     */
    internal fun createCalibrator(
        listener: CalibrationRunner.Listener
    ): StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator {
        val calibratorRun = run
        val isCurrent = { calibratorRun == run }
        val estimators = noiseEstimatorsFactory(context)
        noiseEstimators = estimators
        // only accessed on the main thread
        var noise: SensorNoiseProfile? = null
        val positions = PositionProgress(listener)
        val calibrationLocation = location()
        return StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator(
            context,
            location = calibrationLocation,
            initializationStartedListener = OnInitializationStartedListener {
                postIfCurrent(isCurrent) { listener.onInitializing() }
            },
            initializationCompletedListener = OnInitializationCompletedListener {
                postIfCurrent(isCurrent) {
                    cancelProgressPolling()
                    cancelNoiseStart()
                    estimators.stop()
                    noise = estimators.profile()
                    listener.onInitialized()
                }
            },
            errorListener = OnErrorListener { _, reason ->
                postIfCurrent(isCurrent) {
                    cancelProgressPolling()
                    cancelNoiseStart()
                    estimators.stop()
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
                    postIfCurrent(isCurrent) { positions.onAccelerometer(found, required) }
                },
            generatedGyroscopeMeasurementListener =
                OnGeneratedGyroscopeMeasurementListener { _, _, found, required ->
                    postIfCurrent(isCurrent) { positions.onGyroscope(found, required) }
                },
            generatedMagnetometerMeasurementListener =
                OnGeneratedMagnetometerMeasurementListener { _, _, found, required ->
                    postIfCurrent(isCurrent) { positions.onMagnetometer(found, required) }
                },
            unreliableGravityNormEstimationListener = OnUnreliableGravityEstimationListener {
                postIfCurrent(isCurrent) {
                    // the calibrator keeps collecting after this event, so the run is stopped here
                    stop()
                    listener.onError(
                        context.getString(R.string.calibrator_error_unreliable_gravity)
                    )
                }
            },
            calibrationSolvingStartedListener = OnCalibrationSolvingStartedListener {
                // already on the main thread (calibrator callbackHandler)
                if (isCurrent()) listener.onSolving()
            },
            calibrationCompletedListener = OnCalibrationCompletedListener { solved ->
                // already on the main thread (calibrator callbackHandler)
                if (isCurrent()) {
                    cancelProgressPolling()
                    val result = CalibrationResult.fromAccelerometerGyroscopeAndMagnetometerCalibrator(
                        solved,
                        System.currentTimeMillis(),
                        temperatureCelsius(),
                        noise
                    )
                    if (result != null) {
                        // without a location the scale of the magnetometer calibration is unknown
                        listener.onCompleted(
                            if (calibrationLocation != null) result else result.copy(magnetometer = null)
                        )
                    } else {
                        listener.onError(context.getString(R.string.calibrator_error_no_result))
                    }
                }
            }
        )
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
     * Schedules the start of the noise estimators of the current run
     * [NoiseEstimators.START_DELAY_MILLIS] from now, replacing a pending one.
     */
    private fun scheduleNoiseStart() {
        cancelNoiseStart()
        val estimators = noiseEstimators ?: return
        val start = Runnable {
            noiseStart = null
            estimators.start()
        }
        noiseStart = start
        mainHandler.postDelayed(start, NoiseEstimators.START_DELAY_MILLIS)
    }

    /**
     * Cancels the pending start of the noise estimators, if any.
     */
    private fun cancelNoiseStart() {
        noiseStart?.let { mainHandler.removeCallbacks(it) }
        noiseStart = null
    }

    /**
     * Schedules the polling of the initialization progress of [calibrator]: immediately and then
     * every [PROGRESS_POLLING_PERIOD_MILLIS] until cancelled.
     *
     * [StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator]
     * `.numberOfProcessedAccelerometerMeasurements` is written on the sensor collector thread without synchronization and is read here, on the main
     * thread, only to display the progress: a value that is one or a few samples behind is
     * harmless.
     *
     * @param calibrator calibrator of the current run.
     * @param listener receives [CalibrationRunner.Listener.onInitializationProgress].
     */
    private fun startProgressPolling(
        calibrator: StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator,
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

    /**
     * Number of positions recorded by a run: the smallest of the counts of the three sensors,
     * because the calibration can only be solved once all of them have enough measurements. Only
     * accessed on the main thread.
     *
     * @property listener receives the new number of positions when it increases.
     */
    private class PositionProgress(private val listener: CalibrationRunner.Listener) {

        /**
         * Measurements generated by the accelerometer so far.
         */
        private var accelerometer = 0

        /**
         * Measurements generated by the gyroscope so far.
         */
        private var gyroscope = 0

        /**
         * Measurements generated by the magnetometer so far.
         */
        private var magnetometer = 0

        /**
         * Last number of positions notified.
         */
        private var reported = 0

        /**
         * Updates the accelerometer count.
         *
         * @param found measurements of the accelerometer so far.
         * @param required measurements needed to solve.
         */
        fun onAccelerometer(found: Int, required: Int) {
            accelerometer = found
            report(required)
        }

        /**
         * Updates the gyroscope count.
         *
         * @param found measurements of the gyroscope so far.
         * @param required measurements needed to solve.
         */
        fun onGyroscope(found: Int, required: Int) {
            gyroscope = found
            report(required)
        }

        /**
         * Updates the magnetometer count.
         *
         * @param found measurements of the magnetometer so far.
         * @param required measurements needed to solve.
         */
        fun onMagnetometer(found: Int, required: Int) {
            magnetometer = found
            report(required)
        }

        /**
         * Notifies the listener when the number of positions of all sensors has increased.
         *
         * @param required measurements needed to solve.
         */
        private fun report(required: Int) {
            val found = minOf(accelerometer, gyroscope, magnetometer).coerceAtMost(required)
            if (found > reported) {
                reported = found
                listener.onPositionRecorded(found, required)
            }
        }
    }

    companion object {
        /**
         * Period, in milliseconds, of the polling of the initialization progress.
         */
        const val PROGRESS_POLLING_PERIOD_MILLIS = 500L
    }
}
