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
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Helpers of the fixture to simulate a pipeline that does not know its start heading, and to
 * judge how well the heading can be recovered from absolute position fixes.
 *
 * ## Heading offset of the injected attitude
 *
 * Attitudes are body-to-navigation Hamilton quaternions in NED (north, east, down), so the
 * heading is the rotation about the third (down) axis, positive from north towards east. An
 * attitude source with a wrong heading reports
 *
 * ```
 * q_reported = q_z(ψ) ⊗ q_true ,   q_z(ψ) = (cos ψ/2, 0, 0, sin ψ/2)
 * ```
 *
 * The rotation multiplies on the **left** because the offset is a rotation of the navigation
 * frame, not of the body: the ZYX yaw of `q_reported` is the yaw of `q_true` plus `ψ` and roll and
 * pitch (the tilt, hence the direction of gravity in the body frame) do not change.
 * [rotateAboutDown] computes that product and [driftingYaw] gives the offset `ψ(t)` of a source
 * whose heading drifts at a constant rate.
 *
 * ## Information bound of the yaw
 *
 * A yaw error `ε` of the frame of a perfect inertial track rotates the track about a point, so a
 * position `a_k` moves by `ε ẑ × (a_k − ā)` once the unknown translation has absorbed the motion
 * of the centroid `ā`. With `N` fixes of independent white error `σ` per horizontal axis, the
 * Fisher information of `ε` (translation unknown) is `Σ|a_k − ā|² / σ²`, so no unbiased estimator
 * has a yaw standard deviation below
 *
 * ```
 * σ_yaw = σ / sqrt(Σ_k |a_k − ā|²)
 * ```
 *
 * where `a_k` are the horizontal true positions at the fix times and `ā` their mean
 * ([yawInformationBound]). It is the bound for a perfect inertial track and exactly known `σ`:
 * a real estimator is worse. The bound only depends on distances, so it is the same in ENU, NED
 * or any map frame.
 */
object HeadingOffsets {

    /**
     * Rotates a body-to-NED attitude about the down axis: `result = q_z(yawRad) ⊗ attitudeNed`
     * (left product, see the description of the object). The heading reported by [result] is that
     * of [attitudeNed] plus [yawRad]; roll and pitch are unchanged. Nothing is allocated, and
     * [result] may be the same instance as [attitudeNed].
     *
     * @param attitudeNed body-to-NED attitude (Hamilton, `a` scalar part). It is not modified
     * unless it is also [result].
     * @param yawRad rotation about the down axis, in radians; positive turns the heading from
     * north towards east (clockwise seen from above). Any value, not only one turn.
     * @param result instance where the rotated attitude is stored. It has the norm of
     * [attitudeNed].
     */
    fun rotateAboutDown(attitudeNed: Quaternion, yawRad: Double, result: Quaternion) {
        val half = yawRad / 2.0
        val cz = cos(half)
        val sz = sin(half)
        val a = attitudeNed.a
        val b = attitudeNed.b
        val c = attitudeNed.c
        val d = attitudeNed.d
        // (cz, 0, 0, sz) ⊗ (a, b, c, d), Hamilton product as in Quaternion.product
        result.a = cz * a - sz * d
        result.b = cz * b - sz * c
        result.c = cz * c + sz * b
        result.d = cz * d + sz * a
    }

    /**
     * Heading offset of an attitude source that starts with an unknown yaw and drifts at a
     * constant rate: `ψ(t) = startYawRad + driftRadPerSecond · timeSeconds`. The result is not
     * wrapped, so it is continuous in time; [rotateAboutDown] accepts any angle.
     *
     * @param startYawRad offset at `timeSeconds = 0`, in radians.
     * @param driftRadPerSecond drift rate of the heading, in rad/s. Zero gives a constant offset.
     * @param timeSeconds time from the start, in seconds.
     * @return heading offset at [timeSeconds], in radians (not wrapped).
     */
    fun driftingYaw(startYawRad: Double, driftRadPerSecond: Double, timeSeconds: Double): Double =
        startYawRad + driftRadPerSecond * timeSeconds

    /**
     * Lower bound of the standard deviation of a yaw estimated from position fixes and a perfect
     * inertial track: `σ / sqrt(Σ|a_k − ā|²)` over the fixes whose time is not after
     * [upToSeconds] (see the description of the object).
     *
     * @param fixTimes time of each fix, in seconds (any origin, the same as [upToSeconds]).
     * @param truePositions true position of the device at each fix time, in meters; only the
     * first two components (the horizontal ones) are used, in any horizontal frame.
     * @param sigma standard deviation of the error of a fix per horizontal axis, in meters.
     * Positive.
     * @param upToSeconds only the fixes with `fixTimes[k] <= upToSeconds` are used. All of them
     * by default.
     * @return bound of the yaw standard deviation, in radians; [Double.POSITIVE_INFINITY] when the
     * selected fixes carry no yaw information (none, a single one, or all at the same place).
     * @throws IllegalArgumentException if [fixTimes] and [truePositions] differ in size, a
     * position has fewer than 2 components or [sigma] is not positive and finite.
     */
    fun yawInformationBound(
        fixTimes: DoubleArray,
        truePositions: List<DoubleArray>,
        sigma: Double,
        upToSeconds: Double = Double.POSITIVE_INFINITY
    ): Double {
        require(fixTimes.size == truePositions.size) {
            "fixTimes and truePositions must have the same size"
        }
        require(truePositions.all { it.size >= HORIZONTAL_COMPONENTS }) {
            "every position must have at least 2 components"
        }
        require(sigma > 0.0 && sigma.isFinite()) { "sigma must be positive and finite" }

        var count = 0
        var meanX = 0.0
        var meanY = 0.0
        for (k in fixTimes.indices) {
            if (fixTimes[k] <= upToSeconds) {
                meanX += truePositions[k][0]
                meanY += truePositions[k][1]
                count++
            }
        }
        if (count == 0) {
            return Double.POSITIVE_INFINITY
        }
        meanX /= count
        meanY /= count

        var spread = 0.0
        for (k in fixTimes.indices) {
            if (fixTimes[k] <= upToSeconds) {
                val dx = truePositions[k][0] - meanX
                val dy = truePositions[k][1] - meanY
                spread += dx * dx + dy * dy
            }
        }
        return if (spread > 0.0) sigma / sqrt(spread) else Double.POSITIVE_INFINITY
    }

    /** Number of horizontal components of a position. */
    private const val HORIZONTAL_COMPONENTS = 2
}
