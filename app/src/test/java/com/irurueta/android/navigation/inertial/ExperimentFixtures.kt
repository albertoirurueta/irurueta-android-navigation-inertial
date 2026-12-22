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

import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType

/**
 * Fixture data for the UI tests of the calibration experiment: every visual state of
 * [VariantMetricsRow] and [CalibrationExperimentScreen] with minimal, typical and many variants.
 */
object ExperimentFixtures {

    /** Sizes of the fixtures. */
    val SIZES = listOf("minimal", "typical", "many")

    /** Visual states of the row and of the screen. */
    val STATES = listOf("default", "running", "empty", "error")

    /**
     * Visual states of the row: [STATES] plus the rotation error of a rotation protocol.
     */
    val ROW_STATES = STATES + "rotation"

    /**
     * Visual states of the screen: [STATES] plus the steps of a running calibration
     * (initializing at 40 %, still with 3 of 13 positions recorded, solving) and a solved result
     * shown in the result card, a finished rotation run with the Kalman filter and a running
     * half-turn run. The rows have no calibration states of their own, so these are
     * not part of [STATES].
     */
    val SCREEN_STATES = STATES + listOf(
        "calibrating-initializing", "calibrating-still", "calibrating-solving", "result",
        "result-accelerometer-only", "rotation", "running-half-turn"
    )

    /**
     * Calibration result of the "result" screen state, in device axes: accelerometer bias in
     * m/s² and `Ma - I` (scale factor errors on the diagonal, cross-couplings off it), gyroscope
     * bias in rad/s, magnetometer hard iron in µT and a noise profile.
     */
    val RESULT_SUMMARY = CalibrationResultSummary(
        timestampMillis = 1_796_000_000_000L,
        temperatureCelsius = 31.5,
        accelerometer = AccelerometerSummary(
            sensorType = AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED,
            bias = listOf(0.0213, -0.0345, 0.0412),
            scaleAndCrossCoupling = listOf(
                0.0021, 0.0011, -0.0009,
                -0.0012, -0.0010, 0.0008,
                0.0010, -0.0011, 0.0016
            )
        ),
        gyroscopeBias = listOf(0.0123, -0.0234, 0.0345),
        magnetometerHardIron = listOf(12.34, -23.45, 34.56),
        hasNoiseProfile = true
    )

    /**
     * Calibration result of the "result-accelerometer-only" screen state: a result stored by a
     * version of the app that calibrated the accelerometer only.
     */
    val ACCELEROMETER_ONLY_SUMMARY = RESULT_SUMMARY.copy(
        gyroscopeBias = null, magnetometerHardIron = null, hasNoiseProfile = false
    )

    /**
     * State of a row.
     *
     * @param state one of [ROW_STATES].
     * @param size one of [SIZES]: a short name, a typical one or a long name with a long error.
     * @return row state.
     */
    fun row(state: String, size: String): VariantMetricsState {
        val name = when (size) {
            "minimal" -> "Android"
            "typical" -> "Uncalibrated sensors with Android bias"
            else -> "Uncalibrated sensors with Android bias compensated with the library calibration"
        }
        val error = when (size) {
            "minimal" -> "no sensor"
            "typical" -> "A required sensor is not available"
            else -> "A required sensor is not available on this device or it stopped reporting values while the experiment was running"
        }
        return when (state) {
            "default" -> VariantMetricsState("v", name, VariantStatus.DEFAULT, 0.3512, 0.0426)
            "running" -> VariantMetricsState("v", name, VariantStatus.RUNNING, 0.12, 0.0071)
            "empty" -> VariantMetricsState("v", name)
            "rotation" -> VariantMetricsState(
                "v", name, VariantStatus.DEFAULT,
                positionErrorMeters = 0.0312, rotationErrorDegrees = 1.2341
            )
            else -> VariantMetricsState("v", name, VariantStatus.ERROR, error = error)
        }
    }

    /**
     * State of the screen.
     *
     * @param state one of [SCREEN_STATES].
     * @param size one of [SIZES]: 1, 3 or 12 variants rows.
     * @return screen state.
     */
    fun screen(state: String, size: String): CalibrationExperimentUiState {
        val count = when (size) {
            "minimal" -> 1
            "typical" -> 3
            else -> 12
        }
        val rowState = when {
            state.startsWith("calibrating") || state.startsWith("result") -> "empty"
            state == "running-half-turn" -> "rotation"
            else -> state
        }
        val rows = (0 until count).map {
            val base = row(rowState, if (size == "many") "typical" else size)
            base.copy(id = "variant-$it", name = if (count > 3) "${base.name} ${it + 1}" else base.name)
        }
        return when (state) {
            "default" -> CalibrationExperimentUiState(
                calibratorPhase = CalibratorPhase.DONE, hasResult = true, hasSavedResult = true,
                variants = rows
            )

            "running" -> CalibrationExperimentUiState(
                calibratorPhase = CalibratorPhase.DONE, hasResult = true, running = true,
                elapsedSeconds = 42, variants = rows
            )

            "empty" -> CalibrationExperimentUiState(variants = rows)
            "rotation" -> CalibrationExperimentUiState(
                calibratorPhase = CalibratorPhase.DONE, hasResult = true,
                protocol = ExperimentProtocol.ROTATION,
                attitudeFilter = ExperimentAttitudeFilter.KALMAN, variants = rows
            )
            "running-half-turn" -> CalibrationExperimentUiState(
                calibratorPhase = CalibratorPhase.DONE, hasResult = true, running = true,
                elapsedSeconds = 12, protocol = ExperimentProtocol.HALF_TURN,
                variants = rows.map { it.copy(status = VariantStatus.RUNNING) }
            )
            "result" -> CalibrationExperimentUiState(
                calibratorPhase = CalibratorPhase.DONE, hasResult = true,
                resultSummary = RESULT_SUMMARY, resultSaved = false, variants = rows
            )
            "result-accelerometer-only" -> CalibrationExperimentUiState(
                calibratorPhase = CalibratorPhase.DONE, hasResult = true, hasSavedResult = true,
                resultSummary = ACCELEROMETER_ONLY_SUMMARY, resultSaved = true, variants = rows
            )
            "calibrating-initializing" -> CalibrationExperimentUiState(
                calibratorPhase = CalibratorPhase.RUNNING,
                calibrationStep = CalibrationStep.INITIALIZING, initializationProgress = 0.4f,
                variants = rows
            )

            "calibrating-still" -> CalibrationExperimentUiState(
                calibratorPhase = CalibratorPhase.RUNNING, calibrationStep = CalibrationStep.STILL,
                initializationProgress = 1f, measurementsFound = 3, measurementsRequired = 13,
                variants = rows
            )

            "calibrating-solving" -> CalibrationExperimentUiState(
                calibratorPhase = CalibratorPhase.RUNNING, calibrationStep = CalibrationStep.SOLVING,
                initializationProgress = 1f, measurementsFound = 13, measurementsRequired = 13,
                variants = rows
            )

            else -> CalibrationExperimentUiState(
                calibratorPhase = CalibratorPhase.ERROR, calibratorError = "UNRELIABLE_SENSOR",
                storageError = "There is no saved result", variants = rows
            )
        }
    }
}
