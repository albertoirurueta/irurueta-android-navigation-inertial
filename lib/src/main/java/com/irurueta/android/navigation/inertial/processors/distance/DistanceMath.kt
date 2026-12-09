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

import com.irurueta.algebra.Matrix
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
 * Covariances are 3x3 [Matrix] instances. The object is stateless and thread safe.
 *
 * @see "Distance and path length" page (distance-estimation.adoc) of the documentation site.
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
     * @param covariance 3x3 covariance of the displacement.
     * @param horizontal true to use only the north and east components.
     * @param result array of at least 2 elements where distance (index 0) and variance (index 1)
     * are stored.
     * @throws IllegalArgumentException if an array is too short or [covariance] is not 3x3.
     */
    @Throws(IllegalArgumentException::class)
    fun distanceAndVariance(
        delta: DoubleArray,
        covariance: Matrix,
        horizontal: Boolean,
        result: DoubleArray
    ) {
        require(delta.size >= 3 && is3x3(covariance) && result.size >= 2)
        val n = if (horizontal) 2 else 3
        val d = norm(delta, n)
        val variance = if (d > 0.0) {
            var sum = 0.0
            for (i in 0 until n) {
                for (j in 0 until n) {
                    sum += delta[i] * covariance.getElementAt(i, j) * delta[j]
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
     * @param covariance 3x3 covariance of the displacement.
     * @param horizontal true to use the 2x2 block (north and east) in the trace.
     * @return distance corrected for the bias, never negative.
     * @throws IllegalArgumentException if [covariance] is not 3x3.
     */
    @Throws(IllegalArgumentException::class)
    fun biasCorrected(distance: Double, covariance: Matrix, horizontal: Boolean = false): Double {
        require(is3x3(covariance))
        return sqrt(max(distance * distance - trace(covariance, if (horizontal) 2 else 3), 0.0))
    }

    /**
     * Sums the leading diagonal elements of a 3x3 matrix.
     *
     * @param matrix 3x3 matrix.
     * @param n number of leading diagonal elements to sum (2 for horizontal, 3 for 3D).
     * @return trace of the leading `n`x`n` block.
     */
    private fun trace(matrix: Matrix, n: Int): Double {
        var sum = 0.0
        for (i in 0 until n) {
            sum += matrix.getElementAt(i, i)
        }
        return sum
    }

    /**
     * Tells whether a matrix is 3x3.
     *
     * @param matrix matrix to check.
     * @return true when it has 3 rows and 3 columns.
     */
    private fun is3x3(matrix: Matrix): Boolean = matrix.rows == 3 && matrix.columns == 3
}
