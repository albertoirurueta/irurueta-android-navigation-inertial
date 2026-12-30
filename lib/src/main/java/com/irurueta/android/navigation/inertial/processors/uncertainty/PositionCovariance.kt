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

import com.irurueta.algebra.Matrix
import com.irurueta.algebra.NonSymmetricPositiveDefiniteMatrixException
import com.irurueta.navigation.Accuracy2D
import com.irurueta.navigation.Accuracy3D
import kotlin.math.sqrt

/**
 * Frame in which a [PositionCovariance] is expressed.
 */
enum class PositionFrame {
    /**
     * Local NED axes (north, east, down) of the start position, in m². In a
     * [com.irurueta.android.navigation.inertial.processors.external.GlobalPosition] they are the
     * true-north NED axes at the map origin.
     */
    LOCAL_NED,

    /**
     * Axes of the published pose (the start heading is removed and the axes follow the pose
     * frame convention of the local pose processor), in m².
     */
    POSE,

    /**
     * ECEF axes, in m².
     */
    ECEF,

    /**
     * Geodetic axes: latitude (rad²), longitude (rad²) and height (m²). Units are mixed, so
     * ellipse and ellipsoid conversions are not defined.
     */
    GEODETIC,

    /**
     * Map frame `(x, y, height)` of the external measurements, in m².
     */
    MAP
}

/**
 * 3x3 covariance of a position error together with the [PositionFrame] of its axes.
 *
 * The covariance is stored row-major in m² (rad² for latitude and longitude, and m² for height,
 * in [PositionFrame.GEODETIC]). Per-axis margins are `k·σ` with `k` from
 * [ConfidenceFactor.perAxis]; error regions (ellipse, ellipsoid) use the joint chi-square factor
 * [ConfidenceFactor.joint], passed as `standardDeviationFactor` to the upstream accuracy classes.
 * Since irurueta-navigation 1.9.0 (irurueta-geometry 1.7.0) their `setConfidence` converts with
 * the same chi-square distribution and gives the same region; up to 1.8.3 it converted with a 1D
 * normal and gave a smaller one (irurueta-geometry#88), so the factor is still set directly.
 *
 * Instances are mutable and meant to be reused; setters and getters do not allocate, while
 * [toAccuracy3D] and [toHorizontalAccuracy2D] do. Instances are not thread safe.
 *
 * @see "Uncertainty of attitude and position" page (uncertainty.adoc) of the documentation site.
 */
class PositionCovariance {

    /**
     * 3x3 covariance, row-major. Owned by this instance.
     */
    val covariance = DoubleArray(SIZE)

    /**
     * Frame of the covariance axes.
     */
    var frame: PositionFrame = PositionFrame.LOCAL_NED

    /**
     * Copies a 3x3 covariance, row-major, and sets its frame.
     *
     * @param source covariance to be copied.
     * @param frame frame of the covariance axes.
     * @throws IllegalArgumentException if [source] has fewer than 9 elements.
     */
    @Throws(IllegalArgumentException::class)
    fun set(source: DoubleArray, frame: PositionFrame) {
        require(source.size >= SIZE)
        System.arraycopy(source, 0, covariance, 0, SIZE)
        this.frame = frame
    }

    /**
     * Copies a 3x3 covariance and sets its frame.
     *
     * @param source covariance to be copied.
     * @param frame frame of the covariance axes.
     * @throws IllegalArgumentException if [source] is not 3x3.
     */
    @Throws(IllegalArgumentException::class)
    fun set(source: Matrix, frame: PositionFrame) {
        require(source.rows == 3 && source.columns == 3)
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                covariance[i * 3 + j] = source.getElementAt(i, j)
            }
        }
        this.frame = frame
    }

    /**
     * Copies this instance into [result].
     *
     * @param result instance where data is copied to.
     */
    fun copyTo(result: PositionCovariance) {
        result.set(covariance, frame)
    }

    /**
     * Gets the standard deviation of each axis (m, or rad for latitude and longitude). Tiny
     * negative diagonals caused by rounding are clamped to zero.
     *
     * @param result array of at least 3 elements where the values are stored.
     * @throws IllegalArgumentException if [result] has fewer than 3 elements.
     */
    @Throws(IllegalArgumentException::class)
    fun getStandardDeviations(result: DoubleArray) {
        getMargins(1.0, result)
    }

    /**
     * Gets the per-axis error margins `factor · σ`.
     *
     * @param standardDeviationFactor factor multiplying the standard deviations, see
     * [ConfidenceFactor.perAxis].
     * @param result array of at least 3 elements where the margins are stored.
     * @throws IllegalArgumentException if [result] has fewer than 3 elements.
     */
    @Throws(IllegalArgumentException::class)
    fun getMargins(standardDeviationFactor: Double, result: DoubleArray) {
        require(result.size >= 3)
        for (i in 0 until 3) {
            result[i] = standardDeviationFactor * sqrt(maxOf(covariance[i * 3 + i], 0.0))
        }
    }

    /**
     * Copies the covariance into a 3x3 matrix.
     *
     * @param result 3x3 matrix where the covariance is stored.
     * @throws IllegalArgumentException if [result] is not 3x3.
     */
    @Throws(IllegalArgumentException::class)
    fun getCovariance(result: Matrix) {
        require(result.rows == 3 && result.columns == 3)
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                result.setElementAt(i, j, covariance[i * 3 + j])
            }
        }
    }

    /**
     * Builds the 3D accuracy (error ellipsoid) of this covariance. This allocates.
     *
     * A covariance that is exactly singular (a state known exactly) has a degenerate ellipsoid
     * that cannot be turned into a proper figure by the upstream classes.
     *
     * @param jointFactor3d standard deviation factor of the ellipsoid, see
     * [ConfidenceFactor.joint] with 3 dimensions. It is set with `setStandardDeviationFactor`.
     * @return accuracy whose `toEllipsoid()` is the error ellipsoid.
     * @throws IllegalStateException if the frame is [PositionFrame.GEODETIC] (mixed units).
     * @throws NonSymmetricPositiveDefiniteMatrixException if the covariance is not symmetric
     * positive (semi)definite.
     */
    @Throws(
        IllegalStateException::class,
        NonSymmetricPositiveDefiniteMatrixException::class
    )
    fun toAccuracy3D(jointFactor3d: Double): Accuracy3D {
        check(frame != PositionFrame.GEODETIC)
        val matrix = Matrix(3, 3)
        getCovariance(matrix)
        val accuracy = Accuracy3D(matrix)
        accuracy.standardDeviationFactor = jointFactor3d
        return accuracy
    }

    /**
     * Builds the horizontal 2D accuracy (error ellipse) from the 2x2 block of axes 0 and 1
     * (north and east in [PositionFrame.LOCAL_NED], the horizontal axes in [PositionFrame.POSE]).
     * This allocates. See [toAccuracy3D] about singular covariances.
     *
     * @param jointFactor2d standard deviation factor of the ellipse, see
     * [ConfidenceFactor.joint] with 2 dimensions.
     * @return accuracy whose `toEllipse()` is the horizontal error ellipse.
     * @throws IllegalStateException if the frame is [PositionFrame.GEODETIC] or
     * [PositionFrame.ECEF] (axes 0 and 1 are not horizontal).
     * @throws NonSymmetricPositiveDefiniteMatrixException if the block is not symmetric
     * positive (semi)definite.
     */
    @Throws(
        IllegalStateException::class,
        NonSymmetricPositiveDefiniteMatrixException::class
    )
    fun toHorizontalAccuracy2D(jointFactor2d: Double): Accuracy2D {
        check(
            frame == PositionFrame.LOCAL_NED || frame == PositionFrame.POSE ||
                    frame == PositionFrame.MAP
        )
        val matrix = Matrix(2, 2)
        for (i in 0 until 2) {
            for (j in 0 until 2) {
                matrix.setElementAt(i, j, covariance[i * 3 + j])
            }
        }
        val accuracy = Accuracy2D(matrix)
        accuracy.standardDeviationFactor = jointFactor2d
        return accuracy
    }

    private companion object {
        /**
         * Number of entries of the 3x3 row-major covariance matrix.
         */
        const val SIZE = 9
    }
}
