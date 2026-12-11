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

package com.irurueta.android.navigation.inertial.processors.uncertainty

import com.irurueta.statistics.ChiSqDist
import com.irurueta.statistics.MaxIterationsExceededException
import com.irurueta.statistics.NormalDist
import kotlin.math.sqrt

/**
 * Converts a confidence level (probability) into the factor `k` that multiplies a standard
 * deviation to obtain an error margin, and back.
 *
 * Two different semantics exist and must not be mixed:
 * - [perAxis]: the margin `k·σ` of a single scalar (one axis, one angle) contains the true error
 *   with probability `c` when `k = Φ⁻¹((1 + c) / 2)`, `Φ` being the standard normal cumulative
 *   distribution. For 95% this is about 1.95996.
 * - [joint]: the region `{e : eᵀ Σ⁻¹ e ≤ k²}` (ellipse for 2 dimensions, ellipsoid for 3) contains
 *   the true error with probability `c` when `k² = χ²ₙ⁻¹(c)`, the inverse of the chi-square
 *   cumulative distribution with `n` degrees of freedom. For 95% this is about 2.4477 (n = 2) and
 *   2.7955 (n = 3).
 *
 * Both agree for one dimension, because the square of a standard normal variable follows a
 * chi-square distribution with one degree of freedom. [perAxisConfidence] and [jointConfidence]
 * are the inverses: the probability that corresponds to a factor.
 *
 * The factor is computed once when the confidence is configured, never per sample.
 *
 * @see "Uncertainty of attitude and position" page (uncertainty.adoc) of the documentation site.
 * @see <a href="https://en.wikipedia.org/wiki/Chi-squared_distribution">Chi-squared distribution</a>
 */
object ConfidenceFactor {

    /**
     * Default confidence level (95%).
     */
    const val DEFAULT_CONFIDENCE = 0.95

    /**
     * Gets the factor `k = Φ⁻¹((1 + c) / 2)` of the margin `k·σ` of a single axis.
     *
     * @param confidence probability that the true error is inside the margin, in range (0, 1).
     * @return factor to multiply the standard deviation by.
     * @throws IllegalArgumentException if confidence is not in the open range (0, 1).
     */
    @Throws(IllegalArgumentException::class)
    fun perAxis(confidence: Double): Double {
        requireValidConfidence(confidence)
        return NormalDist.invcdf((1.0 + confidence) / 2.0, 0.0, 1.0)
    }

    /**
     * Gets the factor `k = sqrt(χ²ₙ⁻¹(c))` of the joint confidence region (ellipse for 2
     * dimensions, ellipsoid for 3) of a multivariate normal error.
     *
     * @param confidence probability that the true error is inside the region, in range (0, 1).
     * @param dimensions number of dimensions of the region (degrees of freedom), at least 1.
     * @return factor to multiply the standard deviations (the semi-axes of the unit region) by.
     * @throws IllegalArgumentException if confidence is not in the open range (0, 1) or
     * dimensions is less than 1.
     * @throws IllegalStateException if the numerical inversion of the chi-square distribution
     * does not converge.
     */
    @Throws(IllegalArgumentException::class, IllegalStateException::class)
    fun joint(confidence: Double, dimensions: Int): Double {
        requireValidConfidence(confidence)
        require(dimensions >= 1)
        try {
            return sqrt(ChiSqDist.invcdf(confidence, dimensions.toDouble()))
        } catch (e: MaxIterationsExceededException) {
            throw IllegalStateException(e)
        }
    }

    /**
     * Gets the probability `c = χ²₁(k²)` that the margin `k·σ` of a single axis contains the true
     * error. It is the inverse of [perAxis].
     *
     * @param standardDeviationFactor factor `k`, finite and not negative.
     * @return probability, in range [0, 1].
     * @throws IllegalArgumentException if the factor is negative or not finite.
     * @throws IllegalStateException if the numerical evaluation of the chi-square distribution
     * does not converge.
     */
    @Throws(IllegalArgumentException::class, IllegalStateException::class)
    fun perAxisConfidence(standardDeviationFactor: Double): Double =
        jointConfidence(standardDeviationFactor, 1)

    /**
     * Gets the probability `c = χ²ₙ(k²)` that the joint region of factor `k` contains the true
     * error. It is the inverse of [joint].
     *
     * @param standardDeviationFactor factor `k`, finite and not negative.
     * @param dimensions number of dimensions of the region (degrees of freedom), at least 1.
     * @return probability, in range [0, 1].
     * @throws IllegalArgumentException if the factor is negative or not finite, or dimensions is
     * less than 1.
     * @throws IllegalStateException if the numerical evaluation of the chi-square distribution
     * does not converge.
     */
    @Throws(IllegalArgumentException::class, IllegalStateException::class)
    fun jointConfidence(standardDeviationFactor: Double, dimensions: Int): Double {
        require(standardDeviationFactor.isFinite() && standardDeviationFactor >= 0.0)
        require(dimensions >= 1)
        try {
            return ChiSqDist.cdf(
                standardDeviationFactor * standardDeviationFactor,
                dimensions.toDouble()
            )
        } catch (e: MaxIterationsExceededException) {
            throw IllegalStateException(e)
        }
    }

    private fun requireValidConfidence(confidence: Double) {
        require(confidence > 0.0 && confidence < 1.0)
    }
}
