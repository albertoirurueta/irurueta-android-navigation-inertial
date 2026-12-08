/*
 * Copyright (C) 2025 Alberto Irurueta Carro (alberto@irurueta.com)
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

package com.irurueta.android.navigation.inertial.calibration

import com.irurueta.android.navigation.inertial.calibration.intervals.ErrorReason

/**
 * Reasons why a calibrator can fail.
 *
 * The first three reasons come from the interval detector or measurement generator that feeds the
 * calibrator (see [ErrorReason], translated by [mapErrorReason]) and can only happen while
 * measurements are being collected. The last one is raised by the calibrator itself when the
 * solve fails. In every case the calibrator stops, notifies its error listener with the reason and
 * must be started again to retry, which repeats the initialization.
 *
 * @see "Calibrators" page (calibrators.adoc, section "Assumptions, failure modes and limits") of
 * the documentation site.
 * @see "Static interval detection" page (static-interval-detection.adoc, section "Assumptions,
 * failure modes and limits") of the documentation site.
 */
enum class CalibratorErrorReason {
    /**
     * The device moved abruptly while the base noise level was being measured: before the
     * initialization period finished, the noise within the sliding window exceeded the noise
     * accumulated since the start by more than `instantaneousNoiseLevelFactor`.
     * Keep the device still on a stable surface and start again.
     */
    SUDDEN_EXCESSIVE_MOVEMENT_DETECTED_DURING_INITIALIZATION,

    /**
     * The whole initialization period was too noisy: when it finished, the estimated base noise
     * level exceeded `baseNoiseLevelAbsoluteThreshold`, typically because the device moved from the
     * start of the initialization (motion the sudden-movement check cannot see). The calibrators
     * enable this check by default; with the threshold set to `Double.MAX_VALUE` this reason is
     * never raised. Keep the device still on a stable surface and start again.
     */
    OVERALL_EXCESSIVE_MOVEMENT_DETECTED_DURING_INITIALIZATION,

    /**
     * Android reported that the accuracy of a sensor used by the calibrator became unreliable, so
     * its measurements can no longer be trusted.
     */
    UNRELIABLE_SENSOR,

    /**
     * The collected measurements could not be solved: the internal (upstream) calibrator threw
     * while estimating, typically because the solver did not converge or the measurements do not
     * constrain the parameters (for example too few different orientations).
     * This is the only reason raised after measurement collection, during the solve.
     */
    NUMERICAL_INSTABILITY_DURING_CALIBRATION;

    companion object {
        /**
         * Maps interval detector error reasons into error reasons returned by a calibrator.
         * Each detector reason maps to the calibrator reason of the same name;
         * [NUMERICAL_INSTABILITY_DURING_CALIBRATION] has no detector counterpart and is never
         * returned.
         *
         * @param reason reason reported by an interval detector or measurement generator.
         * @return calibrator reason with the same meaning.
         */
        fun mapErrorReason(reason: ErrorReason): CalibratorErrorReason {
            return when (reason) {
                ErrorReason.UNRELIABLE_SENSOR
                -> UNRELIABLE_SENSOR
                ErrorReason.SUDDEN_EXCESSIVE_MOVEMENT_DETECTED_DURING_INITIALIZATION
                -> SUDDEN_EXCESSIVE_MOVEMENT_DETECTED_DURING_INITIALIZATION
                ErrorReason.OVERALL_EXCESSIVE_MOVEMENT_DETECTED_DURING_INITIALIZATION
                -> OVERALL_EXCESSIVE_MOVEMENT_DETECTED_DURING_INITIALIZATION
            }
        }
    }
}