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
     * State of a row.
     *
     * @param state one of [STATES].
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
            else -> VariantMetricsState("v", name, VariantStatus.ERROR, error = error)
        }
    }

    /**
     * State of the screen.
     *
     * @param state one of [STATES].
     * @param size one of [SIZES]: 1, 3 or 12 variants rows.
     * @return screen state.
     */
    fun screen(state: String, size: String): CalibrationExperimentUiState {
        val count = when (size) {
            "minimal" -> 1
            "typical" -> 3
            else -> 12
        }
        val rows = (0 until count).map {
            val base = row(state, if (size == "many") "typical" else size)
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
            else -> CalibrationExperimentUiState(
                calibratorPhase = CalibratorPhase.ERROR, calibratorError = "UNRELIABLE_SENSOR",
                storageError = "There is no saved result", variants = rows
            )
        }
    }
}
