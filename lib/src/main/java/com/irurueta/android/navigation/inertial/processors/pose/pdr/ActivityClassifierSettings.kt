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

package com.irurueta.android.navigation.inertial.processors.pose.pdr

/**
 * Settings of an [ActivityClassifier].
 *
 * Walking is recognised when, within the last [windowSeconds], there are at least [minimumSteps]
 * consecutive steps, every interval between them corresponds to a cadence in
 * `[minimumCadenceHz, maximumCadenceHz]` and the intervals are regular: each one differs from
 * their mean by at most the fraction [maximumIntervalVariation].
 *
 * Time based hysteresis avoids chattering: walking is left only after [walkingExitTimeoutSeconds]
 * without a valid step, and rest is entered only after the rest verdict has held continuously for
 * [restEnterSeconds].
 *
 * @property minimumSteps minimum number of steps in the window, at least 2.
 * @property windowSeconds length of the window, in seconds.
 * @property minimumCadenceHz minimum cadence in steps per second.
 * @property maximumCadenceHz maximum cadence in steps per second.
 * @property maximumIntervalVariation maximum relative deviation of a step interval from the mean.
 * @property walkingExitTimeoutSeconds time without a valid step that ends walking.
 * @property restEnterSeconds time the rest verdict must hold to enter rest, not negative.
 * @throws IllegalArgumentException if any value is out of its range.
 */
data class ActivityClassifierSettings(
    val minimumSteps: Int = DEFAULT_MINIMUM_STEPS,
    val windowSeconds: Double = DEFAULT_WINDOW_SECONDS,
    val minimumCadenceHz: Double = DEFAULT_MINIMUM_CADENCE_HZ,
    val maximumCadenceHz: Double = DEFAULT_MAXIMUM_CADENCE_HZ,
    val maximumIntervalVariation: Double = DEFAULT_MAXIMUM_INTERVAL_VARIATION,
    val walkingExitTimeoutSeconds: Double = DEFAULT_WALKING_EXIT_TIMEOUT_SECONDS,
    val restEnterSeconds: Double = DEFAULT_REST_ENTER_SECONDS
) {
    init {
        require(minimumSteps in 2..ActivityClassifier.MAX_STEPS) {
            "minimumSteps must be in 2..${ActivityClassifier.MAX_STEPS}"
        }
        require(windowSeconds.isFinite() && windowSeconds > 0.0) {
            "windowSeconds must be positive and finite"
        }
        require(minimumCadenceHz.isFinite() && minimumCadenceHz > 0.0) {
            "minimumCadenceHz must be positive and finite"
        }
        require(maximumCadenceHz.isFinite() && maximumCadenceHz > minimumCadenceHz) {
            "maximumCadenceHz must be finite and greater than minimumCadenceHz"
        }
        require(maximumIntervalVariation.isFinite() && maximumIntervalVariation > 0.0) {
            "maximumIntervalVariation must be positive and finite"
        }
        require(walkingExitTimeoutSeconds.isFinite() && walkingExitTimeoutSeconds > 0.0) {
            "walkingExitTimeoutSeconds must be positive and finite"
        }
        require(restEnterSeconds.isFinite() && restEnterSeconds >= 0.0) {
            "restEnterSeconds must not be negative and must be finite"
        }
    }

    companion object {
        /** Default minimum number of steps in the window. */
        const val DEFAULT_MINIMUM_STEPS = 4

        /** Default window length, in seconds. */
        const val DEFAULT_WINDOW_SECONDS = 4.0

        /** Default minimum cadence, in Hz. */
        const val DEFAULT_MINIMUM_CADENCE_HZ = 1.2

        /** Default maximum cadence, in Hz. */
        const val DEFAULT_MAXIMUM_CADENCE_HZ = 2.8

        /** Default maximum relative deviation of a step interval from the mean. */
        const val DEFAULT_MAXIMUM_INTERVAL_VARIATION = 0.4

        /**
         * Default time without a valid step that ends walking, in seconds: three steps at the
         * minimum cadence, so that a missed step (two intervals) and the regular one that follows
         * it fit.
         */
        const val DEFAULT_WALKING_EXIT_TIMEOUT_SECONDS = 2.5

        /** Default time the rest verdict must hold to enter rest, in seconds. */
        const val DEFAULT_REST_ENTER_SECONDS = 0.5
    }
}
