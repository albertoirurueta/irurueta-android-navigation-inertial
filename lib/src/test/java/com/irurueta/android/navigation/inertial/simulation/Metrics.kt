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

package com.irurueta.android.navigation.inertial.simulation

import com.irurueta.algebra.AlgebraException
import com.irurueta.algebra.Matrix
import com.irurueta.algebra.Utils
import com.irurueta.geometry.Quaternion
import com.irurueta.statistics.ChiSqDist
import com.irurueta.statistics.MaxIterationsExceededException
import com.irurueta.statistics.NormalDist
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.floor
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

/**
 * Error metrics used to compare estimated values against simulated ground truth.
 *
 * Attitude error is the rotation angle of the relative quaternion `q_est⁻¹ ⊗ q_true`,
 * computed as `2 * atan2(|v|, |w|)` where `(w, v)` are the scalar and vector parts. Using the
 * absolute value of `w` makes the metric invariant to the quaternion double cover (`q` and `-q`
 * represent the same rotation), and `atan2` keeps precision for very small angles.
 *
 * Positions are expressed in the ENU world frame of the fixture (east, north, up), so
 * [horizontalError] uses the first two components and [verticalError] the third one.
 *
 * Besides the size of an error, [nees] and [averageNeesBounds] check whether a reported
 * covariance is consistent with the real error: the normalized estimation error squared
 * `eᵀ P⁻¹ e` of a Gaussian error of dimension `n` with covariance `P` follows a chi-square
 * distribution with `n` degrees of freedom, so its mean over many samples must be close to `n`
 * (larger: the covariance is over-confident, smaller: it is pessimistic).
 *
 * @see <a href="https://en.wikipedia.org/wiki/Normalized_estimation_error_squared">Normalized
 * estimation error squared</a>
 */
object Metrics {

    /**
     * Default confidence level (95%) of [averageNeesBounds].
     */
    const val DEFAULT_CONFIDENCE = 0.95

    /** Full turn `2π`, in radians. */
    private const val TWO_PI = 2.0 * Math.PI

    /**
     * Computes the angle of the rotation between two attitudes.
     *
     * @param estimated estimated attitude (rotation quaternion, Hamilton convention).
     * @param truth true attitude, expressed in the same frames as [estimated].
     * @return smallest rotation angle between both attitudes in radians, in range [0, PI].
     */
    fun attitudeErrorRad(estimated: Quaternion, truth: Quaternion): Double {
        val en = norm(estimated.a, estimated.b, estimated.c, estimated.d)
        val tn = norm(truth.a, truth.b, truth.c, truth.d)
        // conj(est) ⊗ truth, Hamilton product, est conjugate = (a, -b, -c, -d)
        val ea = estimated.a / en
        val eb = -estimated.b / en
        val ec = -estimated.c / en
        val ed = -estimated.d / en
        val ta = truth.a / tn
        val tb = truth.b / tn
        val tc = truth.c / tn
        val td = truth.d / tn
        val w = ea * ta - eb * tb - ec * tc - ed * td
        val x = ea * tb + eb * ta + ec * td - ed * tc
        val y = ea * tc - eb * td + ec * ta + ed * tb
        val z = ea * td + eb * tc - ec * tb + ed * ta
        return 2.0 * atan2(norm(x, y, z), abs(w))
    }

    /**
     * Computes the heading (yaw) error between two device-to-world attitudes.
     *
     * The error rotation in the world frame is `q_err = q_est ⊗ q_true⁻¹`; the heading error is the
     * signed rotation of its twist about the vertical (z, up in ENU) axis, `2 * atan2(d, a)` for
     * `q_err = (a, b, c, d)`, wrapped into (-PI, PI]. A pure heading drift gives exactly the drift;
     * a tilt error is ignored (up to second order). Positive means the estimate is rotated
     * counter-clockwise (seen from above, in ENU) with respect to the truth.
     *
     * @param estimated estimated device-to-ENU attitude (rotation quaternion, Hamilton).
     * @param truth true device-to-ENU attitude, in the same frames as [estimated].
     * @return signed heading error in radians, in range (-PI, PI].
     */
    fun headingErrorRad(estimated: Quaternion, truth: Quaternion): Double {
        val en = norm(estimated.a, estimated.b, estimated.c, estimated.d)
        val tn = norm(truth.a, truth.b, truth.c, truth.d)
        val ea = estimated.a / en
        val eb = estimated.b / en
        val ec = estimated.c / en
        val ed = estimated.d / en
        // conj(truth)
        val ta = truth.a / tn
        val tb = -truth.b / tn
        val tc = -truth.c / tn
        val td = -truth.d / tn
        val a = ea * ta - eb * tb - ec * tc - ed * td
        val d = ea * td + eb * tc - ec * tb + ed * ta
        var angle = 2.0 * atan2(d, a)
        if (angle > Math.PI) {
            angle -= 2.0 * Math.PI
        } else if (angle <= -Math.PI) {
            angle += 2.0 * Math.PI
        }
        return angle
    }

    /**
     * Computes the signed difference between two angles, for example the heading of a walk
     * (the direction of travel), which is a plain angle and not an attitude.
     *
     * The difference `estimated − truth` is reduced modulo `2π` and then moved into the range
     * (-PI, PI], so that two headings on both sides of the `±π` discontinuity (for example
     * 179° and −179°) differ by 2° and not by 358°. The inputs may be any finite angle, not only
     * values in (-PI, PI]. A difference of exactly half a turn is reported as `+π`.
     *
     * @param estimated estimated angle in radians.
     * @param truth true angle in radians, measured with the same origin and sense as [estimated].
     * @return `estimated − truth` in radians, in range (-PI, PI]. Positive means the estimate is
     * ahead of the truth in the sense in which the angles grow.
     */
    fun angleDifferenceRad(estimated: Double, truth: Double): Double {
        // rem keeps the sign of the dividend, so the result is in (-2π, 2π)
        var angle = (estimated - truth).rem(TWO_PI)
        if (angle > Math.PI) {
            angle -= TWO_PI
        } else if (angle <= -Math.PI) {
            angle += TWO_PI
        }
        return angle
    }

    /**
     * Computes the Euclidean distance between two positions.
     *
     * @param estimated estimated position (x, y, z) in meters.
     * @param truth true position (x, y, z) in meters, same frame as [estimated].
     * @return distance in meters.
     * @throws IllegalArgumentException if both arrays have different sizes.
     */
    fun positionError(estimated: DoubleArray, truth: DoubleArray): Double {
        require(estimated.size == truth.size)
        var sum = 0.0
        for (i in estimated.indices) {
            val d = estimated[i] - truth[i]
            sum += d * d
        }
        return sqrt(sum)
    }

    /**
     * Computes the horizontal distance between two positions: the Euclidean norm of the
     * difference of their first two components, `sqrt(Δx² + Δy²)`. In the ENU frame of the
     * fixture these are east and north, so the result ignores the height.
     *
     * @param estimated estimated position (east, north and optionally up) in meters.
     * @param truth true position in meters, same frame and size as [estimated].
     * @return horizontal distance in meters, never negative.
     * @throws IllegalArgumentException if both arrays have different sizes or fewer than two
     * components.
     */
    fun horizontalError(estimated: DoubleArray, truth: DoubleArray): Double {
        require(estimated.size == truth.size)
        require(estimated.size >= 2)
        val dx = estimated[0] - truth[0]
        val dy = estimated[1] - truth[1]
        return sqrt(dx * dx + dy * dy)
    }

    /**
     * Computes the signed vertical error between two positions: the difference of their third
     * components, `estimated[2] − truth[2]`. In the ENU frame of the fixture the third component
     * is up, so a positive value means the estimate is above the truth.
     *
     * @param estimated estimated position (east, north, up) in meters.
     * @param truth true position in meters, same frame and size as [estimated].
     * @return signed vertical error in meters.
     * @throws IllegalArgumentException if both arrays have different sizes or fewer than three
     * components.
     */
    fun verticalError(estimated: DoubleArray, truth: DoubleArray): Double {
        require(estimated.size == truth.size)
        require(estimated.size >= 3)
        return estimated[2] - truth[2]
    }

    /**
     * Finds the first time at which the error stays below a threshold for a given hold time.
     *
     * @param errors error series.
     * @param timestampsNs timestamps in nanoseconds, one per error value.
     * @param thresholdRad threshold the error must be strictly below.
     * @param holdSeconds minimum time the error must stay below the threshold.
     * @return seconds elapsed from the first timestamp until the start of the first interval in
     * which the error remained below the threshold for at least [holdSeconds], or null if it
     * never converges.
     * @throws IllegalArgumentException if sizes differ, or [holdSeconds] is negative.
     */
    fun convergenceTimeSeconds(
        errors: DoubleArray,
        timestampsNs: LongArray,
        thresholdRad: Double,
        holdSeconds: Double
    ): Double? {
        require(errors.size == timestampsNs.size)
        require(holdSeconds >= 0.0)
        var start = -1
        for (i in errors.indices) {
            if (errors[i] < thresholdRad) {
                if (start < 0) {
                    start = i
                }
                val held = (timestampsNs[i] - timestampsNs[start]) * 1e-9
                if (held >= holdSeconds) {
                    return (timestampsNs[start] - timestampsNs[0]) * 1e-9
                }
            } else {
                start = -1
            }
        }
        return null
    }

    /**
     * Computes the noise of a series measured at rest.
     *
     * @param values samples.
     * @return population standard deviation, or 0 if [values] is empty.
     */
    fun noiseAtRest(values: DoubleArray): Double {
        if (values.isEmpty()) {
            return 0.0
        }
        val mean = values.average()
        var sum = 0.0
        for (v in values) {
            sum += (v - mean) * (v - mean)
        }
        return sqrt(sum / values.size)
    }

    /**
     * Computes the root mean square of an error series.
     *
     * @param errors errors.
     * @return RMSE, or 0 if [errors] is empty.
     */
    fun rmse(errors: DoubleArray): Double {
        if (errors.isEmpty()) {
            return 0.0
        }
        var sum = 0.0
        for (e in errors) {
            sum += e * e
        }
        return sqrt(sum / errors.size)
    }

    /**
     * Computes the maximum absolute error.
     *
     * @param errors errors.
     * @return maximum of absolute values, or 0 if [errors] is empty.
     */
    fun maxError(errors: DoubleArray): Double {
        var m = 0.0
        for (e in errors) {
            m = max(m, abs(e))
        }
        return m
    }

    /**
     * Computes a percentile of an error series, for example the 95th percentile of the
     * horizontal error with `fraction = 0.95`.
     *
     * The values are sorted in ascending order into the order statistics `x₀ ≤ … ≤ x₍ₙ₋₁₎` and
     * the result is read at the fractional rank `h = fraction · (n − 1)` by linear interpolation
     * between the two neighbouring order statistics:
     * `x_⌊h⌋ + (h − ⌊h⌋) · (x_⌊h⌋₊₁ − x_⌊h⌋)`. Hence 0 gives the minimum, 1 the maximum and 0.5
     * the median (the mean of the two central values when `n` is even). The values are used as
     * given (signed): pass magnitudes to get the percentile of the size of an error. The input
     * array is not modified.
     *
     * @param errors error series, in any order.
     * @param fraction fraction of the series at or below the result, in range [0, 1].
     * @return interpolated percentile, or 0 if [errors] is empty.
     * @throws IllegalArgumentException if [fraction] is not in range [0, 1].
     */
    fun percentile(errors: DoubleArray, fraction: Double): Double {
        require(fraction in 0.0..1.0)
        if (errors.isEmpty()) {
            return 0.0
        }
        val sorted = errors.sortedArray()
        val rank = fraction * (sorted.size - 1)
        val lower = floor(rank).toInt()
        val upper = min(lower + 1, sorted.size - 1)
        return sorted[lower] + (rank - lower) * (sorted[upper] - sorted[lower])
    }

    /**
     * Computes the normalized estimation error squared (NEES) `eᵀ P⁻¹ e` of an error against
     * the covariance reported for it: the squared Mahalanobis distance of the error.
     *
     * If the error is Gaussian with zero mean and its covariance really is `P`, the result
     * follows a chi-square distribution with as many degrees of freedom as the dimension of the
     * error, so its expected value is that dimension; see [averageNeesBounds] for the test on
     * the mean of many samples.
     *
     * `P⁻¹` is computed by `com.irurueta.algebra.Utils.inverse`, which solves `P · X = I` with an
     * LU decomposition with partial pivoting. That decomposition reports a singular matrix only
     * when a pivot is exactly zero, so a nearly singular covariance is not rejected and gives a
     * very large result instead.
     *
     * @param error estimation error `e` (estimated minus true), of dimension 2 or 3.
     * @param covarianceRowMajor covariance `P` of the error as reported by the estimator, in
     * row-major order (4 values for dimension 2, 9 for dimension 3) and in the units of [error]
     * squared.
     * @return `eᵀ P⁻¹ e`, dimensionless. It is not negative when `P` is positive definite.
     * @throws IllegalArgumentException if the dimension of [error] is not 2 or 3, the size of
     * [covarianceRowMajor] is not the square of that dimension, or `P` is singular.
     */
    fun nees(error: DoubleArray, covarianceRowMajor: DoubleArray): Double {
        val n = error.size
        require(n == 2 || n == 3)
        require(covarianceRowMajor.size == n * n)
        val inverse = try {
            val covariance = Matrix(n, n)
            covariance.fromArray(covarianceRowMajor, false)
            Utils.inverse(covariance)
        } catch (e: AlgebraException) {
            throw IllegalArgumentException(e)
        }
        var sum = 0.0
        for (i in 0 until n) {
            for (j in 0 until n) {
                sum += error[i] * inverse.getElementAt(i, j) * error[j]
            }
        }
        return sum
    }

    /**
     * Computes the two-sided bounds between which the mean NEES of a consistent estimator falls
     * with a given probability.
     *
     * The sum of the [nees] of `N` independent Gaussian errors of dimension `n`, each with the
     * covariance reported for it, follows a chi-square distribution with `N · n` degrees of
     * freedom. Its mean over the `N` samples therefore lies, with probability `c`, in
     * `[χ²_{N·n}⁻¹((1 − c) / 2) / N, χ²_{N·n}⁻¹((1 + c) / 2) / N]`, an interval around `n` that
     * narrows as `N` grows (roughly `n ± k · sqrt(2 · n / N)`, `k` being about 1.96 for 95%).
     * A mean above the upper bound shows an over-confident covariance (too small) and a mean
     * below the lower bound a pessimistic one (too large). The quantiles are those of
     * `com.irurueta.statistics.ChiSqDist`, the distribution `ConfidenceFactor` uses.
     *
     * With `irurueta-statistics` 1.4.1 that quantile does not converge for the lower bound when
     * `N · n` is between about 98 and 199 (a defect of its incomplete gamma series, recorded as
     * an ignored test in `MetricsTest`). The bound that fails is then replaced by the
     * Wilson-Hilferty approximation `ν (1 − 2 / (9ν) + z_p sqrt(2 / (9ν)))³`, with `ν = N · n`
     * and `z_p` the quantile of the standard normal distribution
     * (`com.irurueta.statistics.NormalDist`). At 98 degrees of freedom and more its relative
     * error is about 1e-4, far below the width of the interval.
     *
     * The bounds assume **independent** samples. The errors of a filter along one run are
     * correlated in time, so such a series has fewer effective samples than its length and the
     * true interval is wider than the one returned for it: thin the series (keep samples further
     * apart than the correlation time of the error, or one sample per independent run) or read
     * the result as indicative only.
     *
     * @param dimension dimension `n` of each error (2 for a horizontal position, 3 for a
     * position), at least 1.
     * @param samples number `N` of independent errors that are averaged, at least 1.
     * @param confidence probability `c` that the mean NEES of a consistent estimator is inside
     * the bounds, in range (0, 1).
     * @return closed range from the lower to the upper bound of the mean NEES.
     * @throws IllegalArgumentException if [dimension] or [samples] is less than 1, or
     * [confidence] is not in the open range (0, 1).
     */
    fun averageNeesBounds(
        dimension: Int,
        samples: Int,
        confidence: Double = DEFAULT_CONFIDENCE
    ): ClosedFloatingPointRange<Double> {
        require(dimension >= 1)
        require(samples >= 1)
        require(confidence > 0.0 && confidence < 1.0)
        val degreesOfFreedom = samples.toDouble() * dimension
        val lower = chiSquareQuantile((1.0 - confidence) / 2.0, degreesOfFreedom) / samples
        val upper = chiSquareQuantile((1.0 + confidence) / 2.0, degreesOfFreedom) / samples
        return lower..upper
    }

    /**
     * Computes a quantile of the chi-square distribution with `ChiSqDist.invcdf`, or with the
     * Wilson-Hilferty approximation when that does not converge (see [averageNeesBounds]).
     *
     * @param probability probability of the quantile, in range (0, 1).
     * @param degreesOfFreedom degrees of freedom, positive.
     * @return the quantile.
     */
    private fun chiSquareQuantile(probability: Double, degreesOfFreedom: Double): Double = try {
        ChiSqDist.invcdf(probability, degreesOfFreedom)
    } catch (_: MaxIterationsExceededException) {
        val a = 2.0 / (9.0 * degreesOfFreedom)
        val z = NormalDist.invcdf(probability, 0.0, 1.0)
        val root = 1.0 - a + z * sqrt(a)
        degreesOfFreedom * root * root * root
    }

    /**
     * Computes the Euclidean norm of a 3-vector.
     *
     * @param x first component.
     * @param y second component.
     * @param z third component.
     * @return `sqrt(x² + y² + z²)`.
     */
    private fun norm(x: Double, y: Double, z: Double): Double = sqrt(x * x + y * y + z * z)

    /**
     * Computes the Euclidean norm of a quaternion `(a, b, c, d)`, used to normalize the attitudes
     * before the products of [attitudeErrorRad] and [headingErrorRad].
     *
     * @param a scalar part.
     * @param b first vector component.
     * @param c second vector component.
     * @param d third vector component.
     * @return `sqrt(a² + b² + c² + d²)`.
     */
    private fun norm(a: Double, b: Double, c: Double, d: Double): Double =
        sqrt(a * a + b * b + c * c + d * d)
}
