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

import android.location.Location

/**
 * Settings of a [StepDetector].
 *
 * The detector band-pass filters the norm of the specific force `n = |f|` and looks for peaks of
 * the result, one per step. Its parameters are:
 *
 * | Parameter | Effect |
 * |---|---|
 * | [highPassTimeConstantSeconds] `τh` | removes gravity and slow drifts: `h = n − b`, with `b` a first-order low-pass of `n` |
 * | [lowPassTimeConstantSeconds] `τl` | removes the vibration of the impact: `s` is a first-order low-pass of `h` |
 * | [minimumStepIntervalSeconds] | peaks closer than this to the previous step are ignored |
 * | [maximumStepIntervalSeconds] | a longer interval ends the gait: the interval is not reported as a step duration |
 * | [peakAmplitudeThreshold] `a₀` | minimum height of a peak of `s`, in m/s² |
 * | [adaptiveThresholdFraction] `κ` | a peak must also reach `κ` times the recent average peak height |
 *
 * Both filters are first-order with `α = Δt / (τ + Δt)`, so their behavior does not depend on the
 * sampling rate. A peak is accepted when its height is at least `max(a₀, κ p̄)` where `p̄` is an
 * exponential average of the accepted peaks.
 *
 * @property location location used to model gravity, which is only used to start the high-pass
 * filter in its steady state (`b = g`); ignored when [gravityNorm] is set.
 * @property gravityNorm measured gravity norm in m/s², or null to use the model of [location] or
 * standard gravity.
 * @property lowPassTimeConstantSeconds time constant of the low-pass filter, in seconds.
 * @property highPassTimeConstantSeconds time constant of the baseline of the high-pass filter,
 * in seconds.
 * @property minimumStepIntervalSeconds minimum time between two steps, in seconds.
 * @property maximumStepIntervalSeconds maximum time between two consecutive steps of the same
 * gait, in seconds.
 * @property peakAmplitudeThreshold minimum peak height in m/s².
 * @property adaptiveThresholdFraction fraction `κ` of the average peak height, in `[0, 1)`; 0
 * disables the adaptive threshold.
 * @throws IllegalArgumentException if any value is out of its range.
 */
data class StepDetectorSettings(
    val location: Location? = null,
    val gravityNorm: Double? = null,
    val lowPassTimeConstantSeconds: Double = DEFAULT_LOW_PASS_TIME_CONSTANT_SECONDS,
    val highPassTimeConstantSeconds: Double = DEFAULT_HIGH_PASS_TIME_CONSTANT_SECONDS,
    val minimumStepIntervalSeconds: Double = DEFAULT_MINIMUM_STEP_INTERVAL_SECONDS,
    val maximumStepIntervalSeconds: Double = DEFAULT_MAXIMUM_STEP_INTERVAL_SECONDS,
    val peakAmplitudeThreshold: Double = DEFAULT_PEAK_AMPLITUDE_THRESHOLD,
    val adaptiveThresholdFraction: Double = DEFAULT_ADAPTIVE_THRESHOLD_FRACTION
) {
    init {
        require(gravityNorm == null || (gravityNorm.isFinite() && gravityNorm > 0.0)) {
            "gravityNorm must be positive and finite"
        }
        require(lowPassTimeConstantSeconds.isFinite() && lowPassTimeConstantSeconds >= 0.0) {
            "lowPassTimeConstantSeconds must not be negative and must be finite"
        }
        require(highPassTimeConstantSeconds.isFinite() && highPassTimeConstantSeconds > 0.0) {
            "highPassTimeConstantSeconds must be positive and finite"
        }
        require(minimumStepIntervalSeconds.isFinite() && minimumStepIntervalSeconds > 0.0) {
            "minimumStepIntervalSeconds must be positive and finite"
        }
        require(
            maximumStepIntervalSeconds.isFinite() &&
                    maximumStepIntervalSeconds > minimumStepIntervalSeconds
        ) { "maximumStepIntervalSeconds must be finite and greater than the minimum" }
        require(peakAmplitudeThreshold.isFinite() && peakAmplitudeThreshold > 0.0) {
            "peakAmplitudeThreshold must be positive and finite"
        }
        require(
            adaptiveThresholdFraction.isFinite() && adaptiveThresholdFraction >= 0.0 &&
                    adaptiveThresholdFraction < 1.0
        ) { "adaptiveThresholdFraction must be in [0, 1)" }
    }

    companion object {
        /**
         * Default time constant of the low-pass filter, in seconds. Passes the 1 to 3 Hz of the
         * step rate with a gain above 0.85 and attenuates the impact vibration.
         */
        const val DEFAULT_LOW_PASS_TIME_CONSTANT_SECONDS = 0.04

        /**
         * Default time constant of the high-pass baseline, in seconds.
         */
        const val DEFAULT_HIGH_PASS_TIME_CONSTANT_SECONDS = 1.0

        /**
         * Default minimum time between steps, in seconds (4 steps per second at most).
         */
        const val DEFAULT_MINIMUM_STEP_INTERVAL_SECONDS = 0.25

        /**
         * Default maximum time between steps of one gait, in seconds.
         */
        const val DEFAULT_MAXIMUM_STEP_INTERVAL_SECONDS = 2.0

        /**
         * Default minimum peak height, in m/s². Unvalidated order of magnitude: walking with a
         * phone in the hand produces peaks of 2 to 6 m/s².
         */
        const val DEFAULT_PEAK_AMPLITUDE_THRESHOLD = 1.0

        /**
         * Default fraction of the average peak height that a peak must reach.
         */
        const val DEFAULT_ADAPTIVE_THRESHOLD_FRACTION = 0.5

        /**
         * Standard gravity, in m/s², used when neither [gravityNorm] nor [location] are given.
         */
        const val DEFAULT_GRAVITY_NORM = 9.80665
    }
}
