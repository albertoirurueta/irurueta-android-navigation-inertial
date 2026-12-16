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

import kotlin.math.abs

/**
 * Online scalar estimator of the constant term `c0` of a [StepLengthModel].
 *
 * Between two position references (for instance two Wi-Fi fixes) a pedestrian takes `N` steps
 * and covers a distance `D`. With the model of Groves §6.4 / §16.2.4 the predicted distance is
 * `Σ Δr_i = N c0 + Σ rest_i`, where `rest_i = c1 / τ_i + c2 σf_i² + c3 θ_i`, so `D` is a
 * measurement of `c0` with observation matrix `H = N`. The caller gives the distance
 * predicted with the current `c0` (the sum of [StepLengthModel.stepLength]), and with the
 * innovation `δz = D − D̂` the Kalman filter of one state is:
 *
 * ```
 * S = N² P + R + q          (q = processNoise)
 * K = N P / S
 * c0 ← c0 + K δz
 * P ← (1 − K N) P + q       (Joseph form is not needed for a scalar)
 * ```
 *
 * where `R` is the variance of the measured distance. The update is gated: it is rejected when
 * `δz² / S > gate²` ([gateSigma]), which protects the estimate from a wrong position fix or
 * from a missed or spurious step. The estimate is also kept inside [minimumC0] and [maximumC0].
 * A very large initial variance is handled as a first measurement that fully defines `c0`
 * (the gate then admits almost anything, because `S` is large).
 *
 * This estimator is separate from the 15-state filter: it only changes the constant term of the
 * model. It does no allocation. It is not thread safe.
 *
 * @see StepLengthModel
 */
class StepLengthCalibrator {

    /** Model whose [StepLengthModel.c0] and variance are estimated. */
    var model: StepLengthModel = StepLengthModel()

    /**
     * Gate, in standard deviations of the innovation. Must be positive and finite. The default is
     * 3.
     */
    var gateSigma: Double = DEFAULT_GATE_SIGMA
        set(value) {
            require(value.isFinite() && value > 0.0) { "gateSigma must be positive and finite" }
            field = value
        }

    /**
     * Variance added to `c0` on every update, in m², so that the estimate can follow a change
     * of the walking style. Must not be negative and must be finite. The default is 0.
     */
    var processNoise: Double = 0.0
        set(value) {
            require(value.isFinite() && value >= 0.0) {
                "processNoise must not be negative and must be finite"
            }
            field = value
        }

    /** Lower bound of the estimate of `c0`, in meters. Must be positive. */
    var minimumC0: Double = DEFAULT_MINIMUM_C0
        set(value) {
            require(value.isFinite() && value > 0.0) { "minimumC0 must be positive and finite" }
            field = value
        }

    /** Upper bound of the estimate of `c0`, in meters. Must be positive. */
    var maximumC0: Double = DEFAULT_MAXIMUM_C0
        set(value) {
            require(value.isFinite() && value > 0.0) { "maximumC0 must be positive and finite" }
            field = value
        }

    /** Number of updates applied since the last [reset]. */
    var acceptedCount: Int = 0
        private set

    /** Number of updates rejected by the gate since the last [reset]. */
    var rejectedCount: Int = 0
        private set

    /**
     * Applies one walked-distance measurement.
     *
     * @param measuredDistance distance walked between the two references, in meters. Must not be
     * negative and must be finite.
     * @param distanceVariance variance of [measuredDistance], in m². Must be positive and finite.
     * @param stepCount number of steps between the references. Must be positive.
     * @param predictedDistance distance predicted with the current `c0`, that is the sum of
     * the step lengths of those steps, in meters. Must be finite.
     * @return true if the measurement was used, false if the gate rejected it.
     * @throws IllegalArgumentException if any argument is out of range.
     */
    fun update(
        measuredDistance: Double,
        distanceVariance: Double,
        stepCount: Int,
        predictedDistance: Double
    ): Boolean {
        require(measuredDistance.isFinite() && measuredDistance >= 0.0) {
            "measuredDistance must not be negative and must be finite"
        }
        require(distanceVariance.isFinite() && distanceVariance > 0.0) {
            "distanceVariance must be positive and finite"
        }
        require(stepCount > 0) { "stepCount must be positive" }
        require(predictedDistance.isFinite()) { "predictedDistance must be finite" }

        val h = stepCount.toDouble()
        val p = model.c0Variance
        val innovation = measuredDistance - predictedDistance
        val s = h * h * p + distanceVariance
        if (abs(innovation) > gateSigma * kotlin.math.sqrt(s)) {
            rejectedCount++
            return false
        }
        val k = h * p / s
        var c0 = model.c0 + k * innovation
        val lower = minimumC0
        val upper = maximumC0
        if (c0 < lower) c0 = lower
        if (c0 > upper) c0 = upper
        // Joseph form keeps the variance positive even with rounding errors.
        val oneMinusKh = 1.0 - k * h
        val newP = oneMinusKh * oneMinusKh * p + k * k * distanceVariance + processNoise
        model.setC0(c0, if (newP > MIN_VARIANCE) newP else MIN_VARIANCE)
        acceptedCount++
        return true
    }

    /** Restores the model to its settings and clears the counters. */
    fun reset() {
        model.reset()
        acceptedCount = 0
        rejectedCount = 0
    }

    /** Default values. */
    companion object {
        /** Default gate, in standard deviations. */
        const val DEFAULT_GATE_SIGMA = 3.0

        /** Default lower bound of `c0`, in meters. */
        const val DEFAULT_MINIMUM_C0 = 0.2

        /** Default upper bound of `c0`, in meters. */
        const val DEFAULT_MAXIMUM_C0 = 1.2

        private const val MIN_VARIANCE = 1e-12
    }
}
