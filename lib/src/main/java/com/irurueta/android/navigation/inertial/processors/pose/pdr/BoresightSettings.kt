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
 * Settings of a [BoresightEstimator].
 *
 * The boresight angle `ψ_bh` is the angle, about the vertical axis, between the heading of the
 * device and the direction in which its bearer walks. The estimator measures it as
 * `z = course − heading`, where `course = atan2(vE, vN)` is the direction of the horizontal
 * velocity (or of the displacement between steps) and `heading` the device heading, both measured
 * clockwise from north, with noise standard deviation `σz` ([measurementStandardDeviation]).
 *
 * A measurement made with the device heading constant cannot tell the boresight from an offset of
 * the heading, so each measurement is weighted by the heading change `Δ` accumulated since the
 * previous applied one:
 *
 * `w = clamp(Δ / Δfull, 0, 1)`, `R = σz² / w²`
 *
 * and it is skipped when `Δ < ` [minimumHeadingChange]. Without turns no measurement is applied
 * and the variance stays at its initial value.
 *
 * @property initialStandardDeviation initial standard deviation of `ψ_bh`, in rad. The default is
 * π (nothing is known). Must be positive and finite.
 * @property measurementStandardDeviation `σz`, in rad, of a measurement made with a full heading
 * change. Must be positive and finite.
 * @property minimumHeadingChange smallest accumulated heading change, in rad, for a measurement to
 * be applied. Must be positive and finite.
 * @property fullInformationHeadingChange heading change, in rad, from which a measurement has full
 * weight. Must be at least [minimumHeadingChange] and finite.
 * @property minimumSpeed smallest horizontal speed, in m/s, for the direction of the velocity to
 * be meaningful. Must not be negative.
 * @property processNoiseStandardDeviationPerSecond random walk of `ψ_bh` (the device moves in the
 * hand), in rad/√s, added to the variance only when a measurement is applied, over the time since
 * the previous one. Must not be negative.
 * @throws IllegalArgumentException if any value is out of the range stated above.
 * @see BoresightEstimator
 */
data class BoresightSettings(
    val initialStandardDeviation: Double = DEFAULT_INITIAL_STANDARD_DEVIATION,
    val measurementStandardDeviation: Double = DEFAULT_MEASUREMENT_STANDARD_DEVIATION,
    val minimumHeadingChange: Double = DEFAULT_MINIMUM_HEADING_CHANGE,
    val fullInformationHeadingChange: Double = DEFAULT_FULL_INFORMATION_HEADING_CHANGE,
    val minimumSpeed: Double = DEFAULT_MINIMUM_SPEED,
    val processNoiseStandardDeviationPerSecond: Double = DEFAULT_PROCESS_NOISE
) {
    init {
        require(initialStandardDeviation.isFinite() && initialStandardDeviation > 0.0) {
            "initialStandardDeviation must be positive and finite"
        }
        require(measurementStandardDeviation.isFinite() && measurementStandardDeviation > 0.0) {
            "measurementStandardDeviation must be positive and finite"
        }
        require(minimumHeadingChange.isFinite() && minimumHeadingChange > 0.0) {
            "minimumHeadingChange must be positive and finite"
        }
        require(
            fullInformationHeadingChange.isFinite() &&
                    fullInformationHeadingChange >= minimumHeadingChange
        ) { "fullInformationHeadingChange must be finite and not below minimumHeadingChange" }
        require(minimumSpeed.isFinite() && minimumSpeed >= 0.0) {
            "minimumSpeed must not be negative and must be finite"
        }
        require(
            processNoiseStandardDeviationPerSecond.isFinite() &&
                    processNoiseStandardDeviationPerSecond >= 0.0
        ) { "processNoiseStandardDeviationPerSecond must not be negative and must be finite" }
    }

    /**
     * Default values of every setting. They are orders of magnitude, not validated on a device.
     */
    companion object {
        /** Default initial standard deviation: π rad. */
        const val DEFAULT_INITIAL_STANDARD_DEVIATION = Math.PI

        /** Default measurement standard deviation: 0.35 rad (about 20 degrees). */
        const val DEFAULT_MEASUREMENT_STANDARD_DEVIATION = 0.35

        /** Default minimum heading change: 5 degrees, in rad. */
        const val DEFAULT_MINIMUM_HEADING_CHANGE = 0.0872664626

        /** Default heading change with full weight: 30 degrees, in rad. */
        const val DEFAULT_FULL_INFORMATION_HEADING_CHANGE = 0.5235987756

        /** Default minimum speed, in m/s. */
        const val DEFAULT_MINIMUM_SPEED = 0.3

        /** Default random walk of the boresight, in rad/√s. */
        const val DEFAULT_PROCESS_NOISE = 0.0
    }
}
