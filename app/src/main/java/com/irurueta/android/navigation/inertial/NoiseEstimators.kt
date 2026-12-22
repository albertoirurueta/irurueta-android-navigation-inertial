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
import android.util.Log
import com.irurueta.android.navigation.inertial.calibration.noise.AccelerometerNoiseEstimator
import com.irurueta.android.navigation.inertial.calibration.noise.GyroscopeNoiseEstimator
import com.irurueta.android.navigation.inertial.calibration.noise.MagnetometerNoiseEstimator
import com.irurueta.android.navigation.inertial.calibration.noise.SensorNoiseProfile
import com.irurueta.android.navigation.inertial.calibration.noise.StopMode

/**
 * The three noise estimators that [AndroidCalibrationRunner] runs while the calibrator measures
 * the device at rest (initialization), and the noise profile they produce.
 *
 * The estimators are independent of the calibrator and of each other: one whose sensor cannot be
 * started, that did not finish before [stop] or whose result is unreliable only leaves its values
 * of the profile null. All methods must be called on the main thread.
 *
 * @property accelerometer estimator of the noise of the accelerometer.
 * @property gyroscope estimator of the noise of the gyroscope.
 * @property magnetometer estimator of the noise of the magnetometer.
 */
class NoiseEstimators(
    val accelerometer: AccelerometerNoiseEstimator,
    val gyroscope: GyroscopeNoiseEstimator,
    val magnetometer: MagnetometerNoiseEstimator
) {

    /**
     * Starts the three estimators. An estimator that cannot be started is skipped.
     */
    fun start() {
        startIfAvailable { accelerometer.start() }
        startIfAvailable { gyroscope.start() }
        startIfAvailable { magnetometer.start() }
    }

    /**
     * Stops the estimators that are still running. An estimator that finished has already stopped
     * itself.
     */
    fun stop() {
        stopIfRunning(accelerometer.running) { accelerometer.stop() }
        stopIfRunning(gyroscope.running) { gyroscope.stop() }
        stopIfRunning(magnetometer.running) { magnetometer.stop() }
    }

    /**
     * Builds the noise profile of the estimations that finished with a reliable result.
     *
     * @return the measured profile, or null if no estimator has a reliable result, so that a
     * calibration result never holds an empty profile.
     */
    fun profile(): SensorNoiseProfile? =
        SensorNoiseProfile.fromEstimators(accelerometer, gyroscope, magnetometer)
            .takeIf { it != SensorNoiseProfile() }

    /**
     * Runs the start of one estimator, ignoring an unavailable sensor.
     *
     * @param start starts the estimator.
     */
    private fun startIfAvailable(start: () -> Unit) {
        try {
            start()
        } catch (e: IllegalStateException) {
            Log.w(TAG, "Noise estimator could not be started", e)
        }
    }

    /**
     * Stops one estimator if it is running.
     *
     * @param running whether the estimator was running.
     * @param stop stops the estimator.
     */
    private fun stopIfRunning(running: Boolean, stop: () -> Unit) {
        if (!running) {
            return
        }
        try {
            stop()
        } catch (e: IllegalStateException) {
            // the estimator finished on its sensor thread after running was read
            Log.d(TAG, "Noise estimator already stopped", e)
        }
    }

    companion object {
        /**
         * Time, in milliseconds, that [AndroidCalibrationRunner] waits after the start of a run
         * before it starts the estimators. The run starts with a tap on the screen, and the
         * vibration of that tap would otherwise be measured as sensor noise.
         */
        const val START_DELAY_MILLIS = 1500L

        /**
         * Duration of the estimation of each sensor, in milliseconds. Every estimator runs for
         * this time whatever its sample rate ([StopMode.MAX_DURATION_ONLY]), so the slow
         * magnetometer finishes too. With [START_DELAY_MILLIS] it ends 4.5 s after the start of
         * the run, before the initialization of the calibrator does (5000 samples, 5 s or more
         * up to 1000 Hz).
         */
        const val MAX_DURATION_MILLIS = 3000L

        /**
         * Tag of the log messages.
         */
        private const val TAG = "NoiseEstimators"

        /**
         * Creates the estimators of the uncalibrated sensors at the fastest delay, the ones the
         * calibrator uses.
         *
         * @param context Android context used to access the sensors.
         * @return estimators that are not running.
         */
        fun create(context: Context): NoiseEstimators = NoiseEstimators(
            AccelerometerNoiseEstimator(
                context,
                maxDurationMillis = MAX_DURATION_MILLIS,
                stopMode = StopMode.MAX_DURATION_ONLY
            ),
            GyroscopeNoiseEstimator(
                context,
                maxDurationMillis = MAX_DURATION_MILLIS,
                stopMode = StopMode.MAX_DURATION_ONLY
            ),
            MagnetometerNoiseEstimator(
                context,
                maxDurationMillis = MAX_DURATION_MILLIS,
                stopMode = StopMode.MAX_DURATION_ONLY
            )
        )
    }
}
