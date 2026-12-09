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

package com.irurueta.android.navigation.inertial.processors.distance

import kotlin.math.max
import kotlin.math.sqrt

/**
 * Allocation free formulas to turn a displacement and its covariance into a distance and its
 * variance.
 *
 * For a displacement `Δ` with covariance `Σ_Δ` the distance is `d = ‖Δ‖`. Linearising around
 * the estimate with `u = Δ / d` gives `σ_d² = uᵀ Σ_Δ u`. For the horizontal distance the same
 * expressions use only the first two components (north and east) and the upper left 2x2 block.
 *
 * When `d` is small compared with `σ_d` the linearisation is not valid and `d` is biased high:
 * `E‖Δ̂‖² = d² + tr Σ_Δ`. [resolved] flags that case (`d > k σ_d`) and [biasCorrected] removes
 * the bias in the squared distance.
 *
 * Matrices are 3x3, row-major, in `DoubleArray`s of at least 9 elements. The object is stateless
 * and thread safe.
 *
 * @see "Distance estimation page (distance-estimation.adoc), added by Task 13, of the documentation site."
 */
object DistanceMath {

    /**
     * Gets the Euclidean norm of a vector.
     *
     * @param vector vector of at least [count] elements.
     * @param count number of leading components to use (2 for horizontal, 3 for 3D).
     * @return norm of the first [count] components.
     * @throws IllegalArgumentException if [vector] has fewer than [count] elements.
     */
    @Throws(IllegalArgumentException::class)
    fun norm(vector: DoubleArray, count: Int = 3): Double {
        require(vector.size >= count)
        var sum = 0.0
        for (i in 0 until count) {
            sum += vector[i] * vector[i]
        }
        return sqrt(sum)
    }

    /**
     * Computes the distance `d = ‖Δ‖` and its variance `σ_d² = uᵀ Σ u`, `u = Δ / d`.
     *
     * When `d = 0` the direction is undefined and the variance is the isotropic bound
     * `tr Σ / n` (`n` = 3, or 2 when [horizontal]), the average of the variance over all
     * directions.
     *
     * @param delta displacement (north, east, down), at least 3 elements.
     * @param covariance 3x3 row-major covariance of the displacement, at least 9 elements.
     * @param horizontal true to use only the north and east components.
     * @param result array of at least 2 elements where distance (index 0) and variance (index 1)
     * are stored.
     * @throws IllegalArgumentException if an array is too short.
     */
    @Throws(IllegalArgumentException::class)
    fun distanceAndVariance(
        delta: DoubleArray,
        covariance: DoubleArray,
        horizontal: Boolean,
        result: DoubleArray
    ) {
        require(delta.size >= 3 && covariance.size >= 9 && result.size >= 2)
        val n = if (horizontal) 2 else 3
        val d = norm(delta, n)
        val variance = if (d > 0.0) {
            var sum = 0.0
            for (i in 0 until n) {
                for (j in 0 until n) {
                    sum += delta[i] * covariance[i * 3 + j] * delta[j]
                }
            }
            sum / (d * d)
        } else {
            trace(covariance, n) / n
        }
        result[0] = d
        result[1] = variance
    }

    /**
     * Tells whether a distance is resolved, that is, larger than `factor` standard deviations.
     *
     * @param distance distance in m.
     * @param variance variance of the distance in m². A NaN variance is never resolved.
     * @param factor number of standard deviations `k`.
     * @return true when `d > k σ_d`.
     */
    fun resolved(distance: Double, variance: Double, factor: Double): Boolean {
        return distance > factor * sqrt(max(variance, 0.0))
    }

    /**
     * Removes the bias of the squared distance: `sqrt(max(d² − tr Σ, 0))`.
     *
     * @param distance measured distance in m.
     * @param covariance 3x3 row-major covariance of the displacement.
     * @param horizontal true to use the 2x2 block (north and east) in the trace.
     * @return distance corrected for the bias, never negative.
     * @throws IllegalArgumentException if [covariance] has fewer than 9 elements.
     */
    @Throws(IllegalArgumentException::class)
    fun biasCorrected(distance: Double, covariance: DoubleArray, horizontal: Boolean = false): Double {
        require(covariance.size >= 9)
        return sqrt(max(distance * distance - trace(covariance, if (horizontal) 2 else 3), 0.0))
    }

    /**
     * Computes the covariance of a displacement from the current position to the start position:
     * `Σ_Δ = P_pp + Σ_SS − C_p − C_pᵀ`, where `P_pp` is the covariance of the current position,
     * `Σ_SS` that of the cloned start and `C_p` their cross-covariance. The result is symmetric;
     * arrays may alias.
     *
     * @param pCurrent 3x3 row-major covariance of the current position.
     * @param cStart 3x3 row-major cross-covariance between the current position and the start.
     * @param sigmaStart 3x3 row-major covariance of the start.
     * @param result 3x3 row-major array where the covariance is stored.
     * @throws IllegalArgumentException if an array has fewer than 9 elements.
     */
    @Throws(IllegalArgumentException::class)
    fun displacementCovariance(
        pCurrent: DoubleArray,
        cStart: DoubleArray,
        sigmaStart: DoubleArray,
        result: DoubleArray
    ) {
        require(
            pCurrent.size >= 9 && cStart.size >= 9 && sigmaStart.size >= 9 && result.size >= 9
        )
        for (i in 0 until 3) {
            for (j in i until 3) {
                val ij = i * 3 + j
                val ji = j * 3 + i
                val value = pCurrent[ij] + sigmaStart[ij] - cStart[ij] - cStart[ji]
                val mirror = pCurrent[ji] + sigmaStart[ji] - cStart[ji] - cStart[ij]
                result[ij] = 0.5 * (value + mirror)
                result[ji] = result[ij]
            }
        }
    }

    /**
     * Sums the leading diagonal elements of a 3x3 row-major matrix.
     *
     * @param matrix 3x3 row-major matrix, at least 9 elements.
     * @param n number of leading diagonal elements to sum (2 for horizontal, 3 for 3D).
     * @return trace of the leading `n`x`n` block.
     */
    private fun trace(matrix: DoubleArray, n: Int): Double {
        var sum = 0.0
        for (i in 0 until n) {
            sum += matrix[i * 3 + i]
        }
        return sum
    }
}
