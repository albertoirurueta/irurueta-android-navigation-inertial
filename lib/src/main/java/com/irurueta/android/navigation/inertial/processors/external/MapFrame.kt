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

package com.irurueta.android.navigation.inertial.processors.external

import com.irurueta.algebra.Matrix
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin

/**
 * Frame of a map (for example the plan of a floor of a building) and the allocation-free
 * conversions between it and the local NED frame of the filter.
 *
 * **Axis convention of the map.**
 * - `x` and `y` are horizontal, in meters.
 * - The third coordinate is the height above the floor, up positive, whatever [yDown] is.
 * - With [yDown] `false` the `y` axis is 90° counter-clockwise from `x` seen from above, and
 *   `(x, y, height)` is right-handed.
 * - With [yDown] `true` the `y` axis is 90° clockwise from `x` (image convention: rows grow
 *   downwards) and `(x, y, height)` is left-handed.
 * - To use a floor-plan image whose y grows downwards, use `yDown = true`, scale pixels to meters
 *   and take the plan origin as the map origin.
 *
 * **Local NED frame.** Origin at the start position of the filter, axes north, east, down
 * (displacements `dn/de/dd` of `LocalPoseProcessor`). The pose that the processor publishes
 * removes the start heading from it; these conversions work on the unrotated NED values.
 * [MapAlignment] gives the position of the origin in the map and the angle `α` from the map x axis
 * to the north axis, counter-clockwise seen from above.
 *
 * **Equations.** With `s = +1` (`s = -1` when [yDown]), alignment `(a_x, a_y, a_h, α)`:
 * ```
 * x = a_x + n cos α + e sin α
 * y = a_y + s (n sin α - e cos α)
 * h = a_h - d
 * ```
 * and the inverse, with `Δx = x - a_x`, `Δy' = s (y - a_y)`:
 * ```
 * n = Δx cos α + Δy' sin α
 * e = Δx sin α - Δy' cos α
 * d = a_h - h
 * ```
 * These are the equations of the fixture `FloorPlan` of the tests, where the local NED frame
 * plays the role of ENU with `α = π/2 - ψ` (`ψ` the yaw of the x axis from east). Directions and
 * velocities use only the rotation part (no offset). A covariance `Σ` transforms as `R Σ Rᵀ`
 * with `R` the rotation part. A device heading `h` (clockwise from north) is the map heading
 * `s (α - h)`, the angle of its direction from the x axis towards the y axis.
 *
 * The floor height is the height of the floor above the geo-reference height; it does not take
 * part in the conversions, which work in heights above the floor. [heightAboveReference] gives
 * the height above the geo-reference.
 *
 * All the conversions take the output array as argument, write its first 3 components and do not
 * allocate. They can be used with the same array as input and output of other calls, but the
 * arrays of a covariance conversion may alias.
 *
 * @property yDown `false` for a right-handed map, `true` for the image convention.
 * @property floorHeightMeters height of the floor above [MapGeoReference.heightMeters], in meters.
 * @property geoReference optional geographic reference of the map.
 * @throws IllegalArgumentException if [floorHeightMeters] is not finite.
 */
class MapFrame(
    val yDown: Boolean = false,
    val floorHeightMeters: Double = 0.0,
    val geoReference: MapGeoReference? = null
) {
    /** Sign of the y axis: +1 when right-handed, -1 when [yDown]. */
    /**
     * Sign applied to the map y axis: -1 when the map y axis points down, 1 otherwise.
     */
    private val ySign: Double = if (yDown) -1.0 else 1.0

    init {
        require(floorHeightMeters.isFinite()) { "floorHeightMeters must be finite" }
    }

    /**
     * Height above the geo-reference of a point at the given height above the floor.
     *
     * @param height height above the floor, in meters.
     * @return `floorHeightMeters + height`.
     */
    fun heightAboveReference(height: Double): Double = floorHeightMeters + height

    /**
     * Converts a map position to a displacement in the local NED frame of the filter.
     *
     * @param x map x coordinate, in meters.
     * @param y map y coordinate, in meters.
     * @param height height above the floor, in meters.
     * @param alignment pose of the start frame in the map.
     * @param result array of at least 3 components that receives `[n, e, d]`.
     * @throws IllegalArgumentException if [result] has fewer than 3 components.
     */
    fun mapToLocalNed(
        x: Double,
        y: Double,
        height: Double,
        alignment: MapAlignment,
        result: DoubleArray
    ) {
        checkSize(result)
        val c = cos(alignment.yawRad)
        val sn = sin(alignment.yawRad)
        val dx = x - alignment.x
        val dy = ySign * (y - alignment.y)
        val dh = height - alignment.height
        result[0] = dx * c + dy * sn
        result[1] = dx * sn - dy * c
        result[2] = -dh
    }

    /**
     * Converts a displacement in the local NED frame of the filter to a map position.
     *
     * @param n north displacement from the start, in meters.
     * @param e east displacement from the start, in meters.
     * @param d down displacement from the start, in meters.
     * @param alignment pose of the start frame in the map.
     * @param result array of at least 3 components that receives `[x, y, height]`.
     * @throws IllegalArgumentException if [result] has fewer than 3 components.
     */
    fun localNedToMap(
        n: Double,
        e: Double,
        d: Double,
        alignment: MapAlignment,
        result: DoubleArray
    ) {
        checkSize(result)
        val c = cos(alignment.yawRad)
        val sn = sin(alignment.yawRad)
        result[0] = alignment.x + n * c + e * sn
        result[1] = alignment.y + ySign * (n * sn - e * c)
        result[2] = alignment.height - d
    }

    /**
     * Rotates a vector (a direction) from the map frame to the local NED frame, without offset.
     *
     * @param x map x component.
     * @param y map y component.
     * @param height map height (up) component.
     * @param alignment pose of the start frame in the map; only its yaw is used.
     * @param result array of at least 3 components that receives `[n, e, d]`.
     * @throws IllegalArgumentException if [result] has fewer than 3 components.
     */
    fun mapToLocalNedVector(
        x: Double,
        y: Double,
        height: Double,
        alignment: MapAlignment,
        result: DoubleArray
    ) {
        checkSize(result)
        val c = cos(alignment.yawRad)
        val sn = sin(alignment.yawRad)
        val yy = ySign * y
        result[0] = x * c + yy * sn
        result[1] = x * sn - yy * c
        result[2] = -height
    }

    /**
     * Rotates a vector (a direction) from the local NED frame to the map frame, without offset.
     *
     * @param n north component.
     * @param e east component.
     * @param d down component.
     * @param alignment pose of the start frame in the map; only its yaw is used.
     * @param result array of at least 3 components that receives `[x, y, height]`.
     * @throws IllegalArgumentException if [result] has fewer than 3 components.
     */
    fun localNedToMapVector(
        n: Double,
        e: Double,
        d: Double,
        alignment: MapAlignment,
        result: DoubleArray
    ) {
        checkSize(result)
        val c = cos(alignment.yawRad)
        val sn = sin(alignment.yawRad)
        result[0] = n * c + e * sn
        result[1] = ySign * (n * sn - e * c)
        result[2] = -d
    }

    /**
     * Converts a velocity from the map frame to the local NED frame (rotation only).
     *
     * @param vx map x velocity, in m/s.
     * @param vy map y velocity, in m/s.
     * @param vh map vertical (up) velocity, in m/s.
     * @param alignment pose of the start frame in the map; only its yaw is used.
     * @param result array of at least 3 components that receives `[vn, ve, vd]`.
     * @throws IllegalArgumentException if [result] has fewer than 3 components.
     */
    fun mapToLocalNedVelocity(
        vx: Double,
        vy: Double,
        vh: Double,
        alignment: MapAlignment,
        result: DoubleArray
    ) = mapToLocalNedVector(vx, vy, vh, alignment, result)

    /**
     * Converts a velocity from the local NED frame to the map frame (rotation only).
     *
     * @param vn north velocity, in m/s.
     * @param ve east velocity, in m/s.
     * @param vd down velocity, in m/s.
     * @param alignment pose of the start frame in the map; only its yaw is used.
     * @param result array of at least 3 components that receives `[vx, vy, vh]`.
     * @throws IllegalArgumentException if [result] has fewer than 3 components.
     */
    fun localNedToMapVelocity(
        vn: Double,
        ve: Double,
        vd: Double,
        alignment: MapAlignment,
        result: DoubleArray
    ) = localNedToMapVector(vn, ve, vd, alignment, result)

    /**
     * Rotates a 3x3 covariance from the map frame to the local NED frame: `R Σ Rᵀ`. Does not
     * allocate.
     *
     * @param covariance 3x3 covariance in `(x, y, height)`.
     * @param alignment pose of the start frame in the map; only its yaw is used.
     * @param result 3x3 matrix that receives the covariance in `(n, e, d)`. It may be the same
     * instance as [covariance].
     * @throws IllegalArgumentException if [covariance] or [result] is not 3x3.
     */
    fun rotateCovarianceMapToNed(covariance: Matrix, alignment: MapAlignment, result: Matrix) {
        val c = cos(alignment.yawRad)
        val sn = sin(alignment.yawRad)
        rotateCovariance(covariance, result, c, ySign * sn, sn, -ySign * c)
    }

    /**
     * Rotates a 3x3 covariance from the local NED frame to the map frame: `Rᵀ Σ R`. Does not
     * allocate.
     *
     * @param covariance 3x3 covariance in `(n, e, d)`.
     * @param alignment pose of the start frame in the map; only its yaw is used.
     * @param result 3x3 matrix that receives the covariance in `(x, y, height)`. It may be the
     * same instance as [covariance].
     * @throws IllegalArgumentException if [covariance] or [result] is not 3x3.
     */
    fun rotateCovarianceNedToMap(covariance: Matrix, alignment: MapAlignment, result: Matrix) {
        val c = cos(alignment.yawRad)
        val sn = sin(alignment.yawRad)
        rotateCovariance(covariance, result, c, sn, ySign * sn, -ySign * c)
    }

    /**
     * Rotates a 3x3 covariance, given as a row-major array, from the map frame to the local NED
     * frame: `R Σ Rᵀ`. Array counterpart of the [Matrix] overload, for callers that keep their
     * covariances in arrays.
     *
     * @param covariance covariance in `(x, y, height)`, 9 components, row-major.
     * @param alignment pose of the start frame in the map; only its yaw is used.
     * @param result array of at least 9 components that receives the covariance in `(n, e, d)`,
     * row-major. It may be the same array as [covariance].
     * @throws IllegalArgumentException if [covariance] or [result] have fewer than 9 components.
     */
    fun rotateCovarianceMapToNed(
        covariance: DoubleArray,
        alignment: MapAlignment,
        result: DoubleArray
    ) {
        val c = cos(alignment.yawRad)
        val sn = sin(alignment.yawRad)
        rotateCovariance(covariance, result, c, ySign * sn, sn, -ySign * c)
    }

    /**
     * Rotates a 3x3 covariance, given as a row-major array, from the local NED frame to the map frame
     *
     * @param covariance covariance in `(n, e, d)`, 9 components, row-major.
     * @param alignment pose of the start frame in the map; only its yaw is used.
     * @param result array of at least 9 components that receives the covariance in
     * `(x, y, height)`, row-major. It may be the same array as [covariance].
     * @throws IllegalArgumentException if [covariance] or [result] have fewer than 9 components.
     */
    fun rotateCovarianceNedToMap(
        covariance: DoubleArray,
        alignment: MapAlignment,
        result: DoubleArray
    ) {
        val c = cos(alignment.yawRad)
        val sn = sin(alignment.yawRad)
        rotateCovariance(covariance, result, c, sn, ySign * sn, -ySign * c)
    }

    /**
     * Converts the heading of the device in the local NED frame to its heading in the map.
     *
     * @param headingRad heading of the device, clockwise from north seen from above, in radians.
     * @param alignment pose of the start frame in the map; only its yaw is used.
     * @return angle of the direction of the device from the map x axis towards the map y axis, in
     * radians, within `[-π, π]`.
     */
    fun localNedToMapHeading(headingRad: Double, alignment: MapAlignment): Double {
        val angle = ySign * (alignment.yawRad - headingRad)
        return atan2(sin(angle), cos(angle))
    }

    /**
     * Converts a heading in the map to the heading of the device in the local NED frame.
     *
     * @param mapHeadingRad angle from the map x axis towards the map y axis, in radians.
     * @param alignment pose of the start frame in the map; only its yaw is used.
     * @return heading clockwise from north, in radians, within `[-π, π]`.
     */
    fun mapToLocalNedHeading(mapHeadingRad: Double, alignment: MapAlignment): Double {
        val angle = alignment.yawRad - ySign * mapHeadingRad
        return atan2(sin(angle), cos(angle))
    }

    /**
     * Checks that an output array can receive a 3-component vector.
     *
     * @param result array to check.
     * @throws IllegalArgumentException if [result] has fewer than 3 components.
     */
    private fun checkSize(result: DoubleArray) {
        require(result.size >= COMPONENTS) { "result must have at least 3 components" }
    }

    /**
     * Computes `R Σ Rᵀ` where `R = [[a00, a01, 0], [a10, a11, 0], [0, 0, -1]]`, for matrices.
     *
     * @param cov 3x3 covariance to rotate.
     * @param result 3x3 matrix that receives the rotated covariance. It may be [cov].
     * @param a00 entry (0, 0) of the 2x2 rotation block.
     * @param a01 entry (0, 1) of the 2x2 rotation block.
     * @param a10 entry (1, 0) of the 2x2 rotation block.
     * @param a11 entry (1, 1) of the 2x2 rotation block.
     * @throws IllegalArgumentException if [cov] or [result] is not 3x3.
     */
    private fun rotateCovariance(
        cov: Matrix,
        result: Matrix,
        a00: Double,
        a01: Double,
        a10: Double,
        a11: Double
    ) {
        require(
            cov.rows == COMPONENTS && cov.columns == COMPONENTS &&
                    result.rows == COMPONENTS && result.columns == COMPONENTS
        ) { "covariance and result must be 3x3 matrices" }
        val s00 = cov.getElementAt(0, 0)
        val s01 = cov.getElementAt(0, 1)
        val s02 = cov.getElementAt(0, 2)
        val s10 = cov.getElementAt(1, 0)
        val s11 = cov.getElementAt(1, 1)
        val s12 = cov.getElementAt(1, 2)
        val s20 = cov.getElementAt(2, 0)
        val s21 = cov.getElementAt(2, 1)
        val s22 = cov.getElementAt(2, 2)

        // M = A * S11 (2x2)
        val m00 = a00 * s00 + a01 * s10
        val m01 = a00 * s01 + a01 * s11
        val m10 = a10 * s00 + a11 * s10
        val m11 = a10 * s01 + a11 * s11

        result.setElementAt(0, 0, m00 * a00 + m01 * a01)
        result.setElementAt(0, 1, m00 * a10 + m01 * a11)
        result.setElementAt(0, 2, -(a00 * s02 + a01 * s12))
        result.setElementAt(1, 0, m10 * a00 + m11 * a01)
        result.setElementAt(1, 1, m10 * a10 + m11 * a11)
        result.setElementAt(1, 2, -(a10 * s02 + a11 * s12))
        result.setElementAt(2, 0, -(s20 * a00 + s21 * a01))
        result.setElementAt(2, 1, -(s20 * a10 + s21 * a11))
        result.setElementAt(2, 2, s22)
    }

    /**
     * Computes `R Σ Rᵀ` where `R = [[a00, a01, 0], [a10, a11, 0], [0, 0, -1]]`, for arrays.
     *
     * @param cov covariance to rotate, 9 components, row-major.
     * @param result array that receives the rotated covariance, 9 components, row-major. It may be
     * the same array as [cov].
     * @param a00 entry (0, 0) of the 2x2 rotation block.
     * @param a01 entry (0, 1) of the 2x2 rotation block.
     * @param a10 entry (1, 0) of the 2x2 rotation block.
     * @param a11 entry (1, 1) of the 2x2 rotation block.
     * @throws IllegalArgumentException if [cov] or [result] have fewer than 9 components.
     */
    private fun rotateCovariance(
        cov: DoubleArray,
        result: DoubleArray,
        a00: Double,
        a01: Double,
        a10: Double,
        a11: Double
    ) {
        require(cov.size >= COV_SIZE && result.size >= COV_SIZE) {
            "covariance and result must have at least 9 components"
        }
        val s00 = cov[0]
        val s01 = cov[1]
        val s02 = cov[2]
        val s10 = cov[3]
        val s11 = cov[4]
        val s12 = cov[5]
        val s20 = cov[6]
        val s21 = cov[7]
        val s22 = cov[8]

        // M = A * S11 (2x2)
        val m00 = a00 * s00 + a01 * s10
        val m01 = a00 * s01 + a01 * s11
        val m10 = a10 * s00 + a11 * s10
        val m11 = a10 * s01 + a11 * s11
        // v = A * s12 (column), w = s21 * Aᵀ (row)
        val v0 = a00 * s02 + a01 * s12
        val v1 = a10 * s02 + a11 * s12
        val w0 = s20 * a00 + s21 * a01
        val w1 = s20 * a10 + s21 * a11

        result[0] = m00 * a00 + m01 * a01
        result[1] = m00 * a10 + m01 * a11
        result[2] = -v0
        result[3] = m10 * a00 + m11 * a01
        result[4] = m10 * a10 + m11 * a11
        result[5] = -v1
        result[6] = -w0
        result[7] = -w1
        result[8] = s22
    }

    private companion object {
        /**
         * Number of components of a position, velocity or direction.
         */
        const val COMPONENTS = 3

        /**
         * Number of entries of a row-major 3x3 covariance.
         */
        const val COV_SIZE = 9
    }
}
