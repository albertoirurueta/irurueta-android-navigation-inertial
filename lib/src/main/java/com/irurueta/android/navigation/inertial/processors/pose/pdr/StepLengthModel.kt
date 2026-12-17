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
 * Step length model of pedestrian dead reckoning (Groves §6.4, eq. 6.43, and §16.2.4, eq. 16.51):
 *
 * ```
 * Δr = c0 + c1 / τ + c2 σf² + c3 θ
 * ```
 *
 * with `τ` the step duration (s), `σf²` the variance of the specific force magnitude over the
 * step ((m/s²)²) and `θ` the slope (rad). Only `c0` is estimated: it is held here, with its
 * variance, as [c0] and [c0Variance], and [PedestrianCalibrator] updates both. `c1`, `c2` and
 * `c3` stay at the values of [settings].
 *
 * The model does no allocation after construction, so it can be used on a per-step path. It is
 * not thread safe.
 *
 * @see StepLengthSettings
 * @see PedestrianCalibrator
 */
class StepLengthModel {

    /**
     * Settings of the model. Setting them resets [c0] and [c0Variance] to the values of the new
     * settings.
     */
    var settings: StepLengthSettings = StepLengthSettings()
        set(value) {
            field = value
            reset()
        }

    /** Current estimate of the constant term `c0`, in meters. */
    var c0: Double = settings.c0
        private set

    /** Current variance of [c0], in m². */
    var c0Variance: Double = settings.c0Variance
        private set

    /**
     * Length of a step, in meters, using the current [c0]. The result is never negative.
     *
     * @param durationSeconds duration `τ` of the step, in seconds. Must be positive and finite.
     * @param forceVariance variance of the specific force magnitude over the step, in (m/s²)².
     * Must not be negative and must be finite.
     * @param slopeRad slope of the path, in radians. Must be finite. Use 0 on level ground.
     * @return length of the step, in meters.
     * @throws IllegalArgumentException if any argument is out of range.
     */
    fun stepLength(durationSeconds: Double, forceVariance: Double, slopeRad: Double = 0.0): Double {
        require(durationSeconds.isFinite() && durationSeconds > 0.0) {
            "durationSeconds must be positive and finite"
        }
        require(forceVariance.isFinite() && forceVariance >= 0.0) {
            "forceVariance must not be negative and must be finite"
        }
        require(slopeRad.isFinite()) { "slopeRad must be finite" }
        val s = settings
        val result = c0 + s.c1 / durationSeconds + s.c2 * forceVariance + s.c3 * slopeRad
        return if (result > 0.0) result else 0.0
    }

    /**
     * Variance of the step length due to the uncertainty of [c0] only (the other coefficients are
     * taken as exact), in m². It equals [c0Variance] because `∂Δr / ∂c0 = 1`.
     *
     * @return variance of a step length, in m².
     */
    fun stepLengthVariance(): Double = c0Variance

    /**
     * Sets the estimate of `c0` and its variance. Used by the calibrator, or by the caller to
     * restore a stored value.
     *
     * @param c0 new constant term, in meters. Must be positive and finite.
     * @param c0Variance new variance, in m². Must be positive and finite.
     * @throws IllegalArgumentException if any value is out of range.
     */
    fun setC0(c0: Double, c0Variance: Double) {
        require(c0.isFinite() && c0 > 0.0) { "c0 must be positive and finite" }
        require(c0Variance.isFinite() && c0Variance > 0.0) {
            "c0Variance must be positive and finite"
        }
        this.c0 = c0
        this.c0Variance = c0Variance
    }

    /** Restores [c0] and [c0Variance] to the values of [settings]. */
    fun reset() {
        c0 = settings.c0
        c0Variance = settings.c0Variance
    }
}
