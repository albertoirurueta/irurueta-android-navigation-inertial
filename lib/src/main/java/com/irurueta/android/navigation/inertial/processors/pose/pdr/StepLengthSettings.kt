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
 * Settings of a [StepLengthModel].
 *
 * The step length is modelled with the linear regression of Groves §6.4 / §16.2.4 (eq. 6.43 and
 * 16.51):
 *
 * ```
 * Δr = c0 + c1 / τ + c2 σf² + c3 θ
 * ```
 *
 * where `τ` is the duration of the step, in seconds (`1 / τ` is the step frequency),
 * `σf²` is the variance of the specific force magnitude over the step, in (m/s²)², and `θ`
 * is the slope of the path, in radians. `c0` is the constant term and depends strongly on the
 * person (leg length), so it is the only coefficient that is estimated (see
 * [PedestrianCalibrator]); `c1`, `c2` and `c3` are kept at the values given here.
 *
 * Defaults are orders of magnitude for an adult walking on level ground, taken from the range
 * of values found in the step length literature (step length of 0.6 to 0.7 m at about 1.8 Hz,
 * growing with step frequency and with the vigour of the step). They have not been validated
 * on a device.
 *
 * @property c0 constant term, in meters. Must be positive and finite.
 * @property c1 coefficient of the step frequency `1 / τ`, in meters times seconds. Must be
 * finite.
 * @property c2 coefficient of the specific force variance, in m / (m/s²)². Must be finite.
 * @property c3 coefficient of the slope, in meters per radian. The default is 0 (slope is not
 * used). Must be finite.
 * @property c0Variance variance of the initial `c0`, in m². A large value means that `c0` is
 * practically unknown, so that the first measured distances dominate. Must be positive and
 * finite.
 * @throws IllegalArgumentException if any value is out of the range stated above.
 * @see StepLengthModel
 */
data class StepLengthSettings(
    val c0: Double = DEFAULT_C0,
    val c1: Double = DEFAULT_C1,
    val c2: Double = DEFAULT_C2,
    val c3: Double = DEFAULT_C3,
    val c0Variance: Double = DEFAULT_C0_VARIANCE
) {
    init {
        require(c0.isFinite() && c0 > 0.0) { "c0 must be positive and finite" }
        require(c1.isFinite()) { "c1 must be finite" }
        require(c2.isFinite()) { "c2 must be finite" }
        require(c3.isFinite()) { "c3 must be finite" }
        require(c0Variance.isFinite() && c0Variance > 0.0) {
            "c0Variance must be positive and finite"
        }
    }

    /** Default values of every setting. */
    companion object {
        /** Default constant term `c0`, in meters. */
        const val DEFAULT_C0 = 0.5

        /**
         * Default coefficient of the step frequency, in meters times seconds: about 0.09 m at
         * 1.8 Hz.
         */
        const val DEFAULT_C1 = 0.05

        /** Default coefficient of the specific force variance, in m / (m/s²)². */
        const val DEFAULT_C2 = 0.01

        /** Default coefficient of the slope, in meters per radian (slope not used). */
        const val DEFAULT_C3 = 0.0

        /** Default variance of `c0`, in m² (a standard deviation of 0.15 m). */
        const val DEFAULT_C0_VARIANCE = 0.0225
    }
}
