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

import com.irurueta.android.navigation.inertial.processors.uncertainty.ConfidenceFactor
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionFrame
import kotlin.math.max
import kotlin.math.sqrt

/**
 * Kind of distance held by a [DistanceEstimate].
 */
enum class DistanceKind {
    /**
     * Straight-line 3D distance between the start and the end points.
     */
    DISTANCE_3D,

    /**
     * Straight-line distance between the start and the end points on the horizontal plane.
     */
    DISTANCE_HORIZONTAL,

    /**
     * Length of the path travelled between the start and the end points, in 3D.
     */
    PATH_LENGTH_3D,

    /**
     * Length of the path travelled between the start and the end points, horizontal only.
     */
    PATH_LENGTH_HORIZONTAL
}

/**
 * Distance measured between two marked points, with variances.
 *
 * Holds the displacement (local NED, m) with its covariance, the straight-line distances (3D and
 * horizontal) and the path lengths (3D and horizontal), each with value, variance and standard
 * deviation. Standard deviations are `NaN` when [hasCovariance] is false.
 * Margins for a confidence level are given by [getConfidenceMargin].
 *
 * Instances are mutable and meant to be reused; nothing here allocates after construction, except
 * [getConfidenceMargin]. They are not thread safe.
 *
 * @see DistanceMath
 * @see "Distance and path length" page (distance-estimation.adoc) of the documentation site.
 */
class DistanceEstimate {

    /**
     * Timestamp of the start mark, in ns.
     */
    var startTimestamp: Long = 0L

    /**
     * Timestamp of the end mark, in ns, or of the last processed sample while the end is not
     * marked.
     */
    var endTimestamp: Long = 0L

    /**
     * True once the end point has been marked.
     */
    var isEndMarked: Boolean = false

    /**
     * False after a filter fault, when the figures can no longer be trusted.
     */
    var isValid: Boolean = true

    /**
     * True when variances and standard deviations are available.
     */
    var hasCovariance: Boolean = false

    /**
     * True when the straight-line distance is larger than the configured number of standard
     * deviations, see [DistanceMath.resolved].
     */
    var isResolved: Boolean = false

    /**
     * Displacement from the start to the end (or current) point, local NED, in m.
     */
    val displacement = DoubleArray(3)

    /**
     * Covariance of [displacement], frame [PositionFrame.LOCAL_NED].
     */
    val displacementCovariance = PositionCovariance()

    /**
     * Straight-line 3D distance, in m.
     */
    var distance3d: Double = 0.0

    /**
     * Variance of [distance3d], in m².
     */
    var distance3dVariance: Double = Double.NaN

    /**
     * Straight-line horizontal distance, in m.
     */
    var distanceHorizontal: Double = 0.0

    /**
     * Variance of [distanceHorizontal], in m².
     */
    var distanceHorizontalVariance: Double = Double.NaN

    /**
     * Path length in 3D, in m.
     */
    var pathLength3d: Double = 0.0

    /**
     * Variance of [pathLength3d], in m².
     */
    var pathLength3dVariance: Double = Double.NaN

    /**
     * Horizontal path length, in m.
     */
    var pathLengthHorizontal: Double = 0.0

    /**
     * Variance of [pathLengthHorizontal], in m².
     */
    var pathLengthHorizontalVariance: Double = Double.NaN

    /**
     * Elapsed time between start and end (or last sample), in s.
     */
    val duration: Double
        get() = (endTimestamp - startTimestamp) * NANOS_TO_SECONDS

    /**
     * Standard deviation of [distance3d], in m, or NaN without covariance.
     */
    val distance3dStandardDeviation: Double
        get() = standardDeviation(distance3dVariance)

    /**
     * Standard deviation of [distanceHorizontal], in m, or NaN without covariance.
     */
    val distanceHorizontalStandardDeviation: Double
        get() = standardDeviation(distanceHorizontalVariance)

    /**
     * Standard deviation of [pathLength3d], in m, or NaN without covariance.
     */
    val pathLength3dStandardDeviation: Double
        get() = standardDeviation(pathLength3dVariance)

    /**
     * Standard deviation of [pathLengthHorizontal], in m, or NaN without covariance.
     */
    val pathLengthHorizontalStandardDeviation: Double
        get() = standardDeviation(pathLengthHorizontalVariance)

    /**
     * Gets the value of a kind of distance.
     *
     * @param kind kind of distance.
     * @return value in m.
     */
    fun getValue(kind: DistanceKind): Double {
        return when (kind) {
            DistanceKind.DISTANCE_3D -> distance3d
            DistanceKind.DISTANCE_HORIZONTAL -> distanceHorizontal
            DistanceKind.PATH_LENGTH_3D -> pathLength3d
            DistanceKind.PATH_LENGTH_HORIZONTAL -> pathLengthHorizontal
        }
    }

    /**
     * Gets the variance of a kind of distance.
     *
     * @param kind kind of distance.
     * @return variance in m², NaN without covariance.
     */
    fun getVariance(kind: DistanceKind): Double {
        return when (kind) {
            DistanceKind.DISTANCE_3D -> distance3dVariance
            DistanceKind.DISTANCE_HORIZONTAL -> distanceHorizontalVariance
            DistanceKind.PATH_LENGTH_3D -> pathLength3dVariance
            DistanceKind.PATH_LENGTH_HORIZONTAL -> pathLengthHorizontalVariance
        }
    }

    /**
     * Gets the standard deviation of a kind of distance.
     *
     * @param kind kind of distance.
     * @return standard deviation in m, NaN without covariance.
     */
    fun getStandardDeviation(kind: DistanceKind): Double {
        return standardDeviation(getVariance(kind))
    }

    /**
     * Gets the error margin of a kind of distance for a confidence level: the true value is
     * within `value ± margin` with that probability, for a normal error.
     *
     * The margin is `k·σ` with `k = sqrt(χ²₁⁻¹(c))`, see [ConfidenceFactor.joint] with one
     * dimension. The factor is computed on every call, so call this at display rate.
     *
     * @param kind kind of distance.
     * @param confidence probability that the true error is inside the margin, in range (0, 1).
     * @return margin in m, NaN without covariance.
     * @throws IllegalArgumentException if confidence is not in the open range (0, 1).
     * @see ConfidenceFactor.perAxisConfidence to convert a factor `k` into a confidence.
     */
    @Throws(IllegalArgumentException::class)
    fun getConfidenceMargin(
        kind: DistanceKind,
        confidence: Double = ConfidenceFactor.DEFAULT_CONFIDENCE
    ): Double {
        return ConfidenceFactor.joint(confidence, 1) * getStandardDeviation(kind)
    }

    /**
     * Copies this instance into [result].
     *
     * @param result instance where data is copied to.
     */
    fun copyTo(result: DistanceEstimate) {
        result.startTimestamp = startTimestamp
        result.endTimestamp = endTimestamp
        result.isEndMarked = isEndMarked
        result.isValid = isValid
        result.hasCovariance = hasCovariance
        result.isResolved = isResolved
        System.arraycopy(displacement, 0, result.displacement, 0, 3)
        displacementCovariance.copyTo(result.displacementCovariance)
        result.distance3d = distance3d
        result.distance3dVariance = distance3dVariance
        result.distanceHorizontal = distanceHorizontal
        result.distanceHorizontalVariance = distanceHorizontalVariance
        result.pathLength3d = pathLength3d
        result.pathLength3dVariance = pathLength3dVariance
        result.pathLengthHorizontal = pathLengthHorizontal
        result.pathLengthHorizontalVariance = pathLengthHorizontalVariance
    }

    /**
     * Resets this instance to its initial state: valid, zero distances and NaN variances.
     */
    fun clear() {
        startTimestamp = 0L
        endTimestamp = 0L
        isEndMarked = false
        isValid = true
        hasCovariance = false
        isResolved = false
        displacement.fill(0.0)
        displacementCovariance.covariance.fill(0.0)
        displacementCovariance.frame = PositionFrame.LOCAL_NED
        distance3d = 0.0
        distance3dVariance = Double.NaN
        distanceHorizontal = 0.0
        distanceHorizontalVariance = Double.NaN
        pathLength3d = 0.0
        pathLength3dVariance = Double.NaN
        pathLengthHorizontal = 0.0
        pathLengthHorizontalVariance = Double.NaN
    }

    /**
     * Converts a variance into a standard deviation, or NaN when there is no covariance.
     *
     * Negative variances, caused by round-off, are clamped to zero.
     *
     * @param variance variance in m².
     * @return standard deviation in m, NaN without covariance.
     */
    private fun standardDeviation(variance: Double): Double {
        return if (hasCovariance) sqrt(max(variance, 0.0)) else Double.NaN
    }

    /**
     * Constants of this class.
     */
    private companion object {
        /**
         * Conversion factor from nanoseconds to seconds.
         */
        const val NANOS_TO_SECONDS = 1e-9
    }
}
