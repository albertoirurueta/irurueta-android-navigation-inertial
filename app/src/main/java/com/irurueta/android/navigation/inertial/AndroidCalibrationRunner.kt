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
import com.irurueta.android.navigation.inertial.calibration.CalibrationResult
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalAccelerometerCalibrator
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator.OnCalibrationCompletedListener
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalWithMeasurementGeneratorCalibrator.OnErrorListener

/**
 * [CalibrationRunner] backed by a [StaticIntervalAccelerometerCalibrator]: the user holds the
 * device still in several poses and, once enough static intervals are collected, the
 * accelerometer bias and scale/cross-coupling are solved in the background and notified on the
 * main thread.
 *
 * @property context Android context used to access the sensors.
 * @property temperatureCelsius provider of the device temperature stored with the result.
 */
class AndroidCalibrationRunner(
    private val context: Context,
    private val temperatureCelsius: () -> Double? = { null }
) : CalibrationRunner {

    /**
     * Calibrator of the current run, or null when none has been started or it was stopped. It is
     * only set when the calibrator started successfully.
     */
    private var calibrator: StaticIntervalAccelerometerCalibrator? = null

    /**
     * Starts a new calibrator.
     *
     * @param listener receives the outcome on the main thread.
     * @return false when the accelerometer is not available.
     */
    override fun start(listener: CalibrationRunner.Listener): Boolean {
        stop()
        val newCalibrator = StaticIntervalAccelerometerCalibrator(
            context,
            errorListener = OnErrorListener { _, reason -> listener.onError(reason.name) },
            calibrationCompletedListener = OnCalibrationCompletedListener { solved ->
                val result = CalibrationResult.fromAccelerometerCalibrator(
                    solved,
                    System.currentTimeMillis(),
                    temperatureCelsius()
                )
                if (result != null) {
                    listener.onCompleted(result)
                } else {
                    listener.onError("no result")
                }
            }
        )
        return try {
            newCalibrator.start()
            calibrator = newCalibrator
            true
        } catch (e: IllegalStateException) {
            false
        }
    }

    /**
     * Stops the current calibrator, if any.
     */
    override fun stop() {
        calibrator?.let { if (it.running) it.stop() }
        calibrator = null
    }
}
