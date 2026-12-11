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

import com.irurueta.geometry.Quaternion
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.max
import kotlin.math.sqrt

/**
 * Error metrics used to compare estimated values against simulated ground truth.
 *
 * Attitude error is the rotation angle of the relative quaternion `q_est⁻¹ ⊗ q_true`,
 * computed as `2 * atan2(|v|, |w|)` where `(w, v)` are the scalar and vector parts. Using the
 * absolute value of `w` makes the metric invariant to the quaternion double cover (`q` and `-q`
 * represent the same rotation), and `atan2` keeps precision for very small angles.
 */
object Metrics {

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

    private fun norm(x: Double, y: Double, z: Double): Double = sqrt(x * x + y * y + z * z)

    private fun norm(a: Double, b: Double, c: Double, d: Double): Double =
        sqrt(a * a + b * b + c * c + d * d)
}
