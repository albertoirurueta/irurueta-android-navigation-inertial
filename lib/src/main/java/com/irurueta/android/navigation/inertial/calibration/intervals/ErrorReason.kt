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

package com.irurueta.android.navigation.inertial.calibration.intervals

import com.irurueta.navigation.inertial.calibration.intervals.TriadStaticIntervalDetector

/**
 * Reason why interval detection fails.
 *
 * A detector can only fail during its initialization (while the base noise level is measured with
 * the device at rest) or when Android reports the sensor as unreliable. On any failure the
 * detector stops itself, its status becomes [Status.FAILED] and it must be started again, which
 * repeats the initialization.
 *
 * @see "Static interval detection" page (static-interval-detection.adoc, section "Assumptions,
 * failure modes and limits") of the documentation site.
 */
enum class ErrorReason {
    /**
     * The device moved abruptly during initialization: before the initial static period finished,
     * the noise within the sliding window exceeded the noise accumulated since the start by more
     * than `instantaneousNoiseLevelFactor` (a ratio of variance-based values).
     */
    SUDDEN_EXCESSIVE_MOVEMENT_DETECTED_DURING_INITIALIZATION,

    /**
     * The whole initialization was too noisy: when the initial static period finished, the base
     * noise level exceeded `baseNoiseLevelAbsoluteThreshold`. With the default threshold (no
     * limit) this reason is never raised.
     */
    OVERALL_EXCESSIVE_MOVEMENT_DETECTED_DURING_INITIALIZATION,

    /**
     * Android reported the accuracy of the sensor as unreliable, so its measurements cannot be
     * trusted. This reason takes precedence over the reason reported by the internal detector.
     */
    UNRELIABLE_SENSOR;

    companion object {
        /**
         * Maps a [com.irurueta.navigation.inertial.calibration.intervals.TriadStaticIntervalDetector.ErrorReason] into an [ErrorReason].
         * The upstream detector knows nothing about Android sensor accuracy, so the unreliable
         * flag is provided separately and wins over the upstream reason.
         *
         * @param reason reason to map from.
         * @param unreliable when true, mapping result is always [ErrorReason.UNRELIABLE_SENSOR].
         * @return mapped reason.
         */
        fun mapErrorReason(
            reason: TriadStaticIntervalDetector.ErrorReason,
            unreliable: Boolean
        ): ErrorReason {
            return if (unreliable) {
                UNRELIABLE_SENSOR
            } else {
                return when (reason) {
                    TriadStaticIntervalDetector.ErrorReason.OVERALL_EXCESSIVE_MOVEMENT_DETECTED ->
                        OVERALL_EXCESSIVE_MOVEMENT_DETECTED_DURING_INITIALIZATION
                    TriadStaticIntervalDetector.ErrorReason.SUDDEN_EXCESSIVE_MOVEMENT_DETECTED ->
                        SUDDEN_EXCESSIVE_MOVEMENT_DETECTED_DURING_INITIALIZATION
                }
            }
        }
    }
}