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

package com.irurueta.android.navigation.inertial

import kotlin.math.abs
import kotlin.math.sqrt

/**
 * Range measured to a Wi-Fi access point.
 *
 * @property id identifier of the access point (see [FusedAccessPoint.id]).
 * @property distanceMeters measured distance, in meters.
 * @property stdMeters standard deviation of the measurement, in meters; must be positive.
 */
class WifiRange(val id: String, val distanceMeters: Double, val stdMeters: Double)

/**
 * Weighted Gauss-Newton position fix from Wi-Fi ranges to located access points.
 *
 * **Model.** For the unknown position `p` and an access point at `aᵢ`, the range model is
 * `ρᵢ = |p - aᵢ| + εᵢ` with `εᵢ` of variance `σᵢ² + sₐᵢ²` (measurement variance plus the variance of the
 * surveyed access point position, if it has one). With residual `rᵢ = ρᵢ - |p - aᵢ|` and Jacobian
 * row `Jᵢ = (p - aᵢ)ᵀ / |p - aᵢ|` (unit vector from the access point), each iteration solves
 * `(JᵀWJ) δ = JᵀW r` with `W = diag(1/variance)` and updates `p ← p + δ`. It stops when `|δ|` is
 * below [convergenceThreshold]. The covariance of the fix is `(JᵀWJ)⁻¹` at the solution.
 *
 * **Dimensions.** In 2D ([threeDimensional] `false`) the unknown is `(x, y)` at the fixed
 * [planarHeight]; in 3D it is `(x, y, z)`. At least 3 ranges are needed in 2D and 4 in 3D.
 *
 * **Rejections.** A fix is rejected (and [solve] returns `false`) if too few valid ranges remain
 * (unknown access points, non finite or negative distances and non positive deviations are
 * skipped), the access points are degenerate (collinear in 2D, coplanar in 3D, where two mirror
 * solutions exist: `det(S) / (trace(S)/n)ⁿ < [minimumGeometryMeasure]` for the scatter matrix
 * `S = Σ(aᵢ - ā)(aᵢ - ā)ᵀ` of the used access points), the normal matrix is singular, the iteration does not
 * converge in [maxIterations] or the result is not finite.
 *
 * The solver keeps its buffers between calls and does not allocate while solving. It is not
 * thread safe.
 *
 * @property threeDimensional `true` to estimate the height too.
 */
class WifiPositionSolver(val threeDimensional: Boolean = false) {

    /** Height above the floor used in 2D mode, in meters. */
    var planarHeight: Double = 0.0

    /** Maximum number of Gauss-Newton iterations. */
    var maxIterations: Int = DEFAULT_MAX_ITERATIONS
        set(value) {
            require(value > 0) { "maxIterations must be positive" }
            field = value
        }

    /** Step norm, in meters, below which the iteration has converged. */
    var convergenceThreshold: Double = DEFAULT_CONVERGENCE_THRESHOLD
        set(value) {
            require(value > 0.0) { "convergenceThreshold must be positive" }
            field = value
        }

    /** Minimum value of the geometry measure for a fix to be accepted. */
    var minimumGeometryMeasure: Double = DEFAULT_MINIMUM_GEOMETRY_MEASURE
        set(value) {
            require(value >= 0.0) { "minimumGeometryMeasure must be not negative" }
            field = value
        }

    /** Estimated x of the last accepted fix, in meters. */
    var x: Double = 0.0
        private set

    /** Estimated y of the last accepted fix, in meters. */
    var y: Double = 0.0
        private set

    /** Estimated height of the last accepted fix, in meters (the planar height in 2D). */
    var z: Double = 0.0
        private set

    /** Number of ranges used by the last call to [solve]. */
    var usedCount: Int = 0
        private set

    /** Number of iterations of the last call to [solve]. */
    var iterations: Int = 0
        private set

    /** Number of unknowns: 2 or 3. */
    val dimension: Int = if (threeDimensional) 3 else 2

    /** Position of the current iteration `(x, y, z)`. */
    private val position = DoubleArray(3)
    /** Normal matrix `JᵀWJ`, row major. */
    private val normal = DoubleArray(9)
    /** Inverse of [normal], row major: the covariance after the last iteration. */
    private val inverse = DoubleArray(9)
    /** Right hand side `JᵀWr`. */
    private val rhs = DoubleArray(3)
    /** Scatter matrix of the access points used, row major. */
    private val scatter = DoubleArray(9)
    /** Step of the current iteration. */
    private val delta = DoubleArray(3)
    /** Row of the Jacobian of one range, or the centred position of one access point. */
    private val row = DoubleArray(3)
    /** Augmented matrix of the inversion. */
    private val work = DoubleArray(18)

    /**
     * Covariance entry of the last accepted fix, in square meters.
     *
     * @param i row, in range [0, [dimension]).
     * @param j column, in range [0, [dimension]).
     * @return `(JᵀWJ)⁻¹[i][j]`.
     * @throws IllegalArgumentException if an index is out of range.
     */
    fun covariance(i: Int, j: Int): Double {
        require(i in 0 until dimension && j in 0 until dimension) { "index out of range" }
        return inverse[i * dimension + j]
    }

    /**
     * Computes a fix.
     *
     * @param ranges measured ranges (several ranges to the same access point are all used).
     * @param accessPoints located access points by id.
     * @return `true` if a fix was accepted (the results are then valid), `false` if it was
     * rejected (the previous results are not meaningful).
     */
    fun solve(ranges: List<WifiRange>, accessPoints: Map<String, FusedAccessPoint>): Boolean {
        usedCount = 0
        iterations = 0
        var cx = 0.0
        var cy = 0.0
        var cz = 0.0
        for (r in ranges) {
            if (isValid(r, accessPoints)) {
                val ap = accessPoints.getValue(r.id)
                cx += ap.x
                cy += ap.y
                cz += ap.z
                usedCount++
            }
        }
        val minimum = if (threeDimensional) MIN_RANGES_3D else MIN_RANGES_2D
        if (usedCount < minimum) {
            return false
        }
        cx /= usedCount
        cy /= usedCount
        cz /= usedCount
        position[0] = cx
        position[1] = cy
        // starting exactly in the plane of the access points makes the vertical column vanish
        position[2] = if (threeDimensional) cz + INITIAL_HEIGHT_OFFSET else planarHeight

        var converged = false
        while (iterations < maxIterations) {
            iterations++
            accumulate(ranges, accessPoints)
            if (!invertNormal()) {
                return false
            }
            var norm2 = 0.0
            for (i in 0 until dimension) {
                var s = 0.0
                for (j in 0 until dimension) {
                    s += inverse[i * dimension + j] * rhs[j]
                }
                delta[i] = s
                position[i] += s
                norm2 += s * s
            }
            if (!norm2.isFinite()) {
                return false
            }
            if (sqrt(norm2) < convergenceThreshold) {
                converged = true
                break
            }
        }
        if (!converged) {
            return false
        }
        // covariance at the solution
        accumulate(ranges, accessPoints)
        if (!invertNormal() || !geometryIsValid(ranges, accessPoints, cx, cy, cz)) {
            return false
        }
        x = position[0]
        y = position[1]
        z = if (threeDimensional) position[2] else planarHeight
        return x.isFinite() && y.isFinite() && z.isFinite()
    }

    /**
     * Tells whether a range can be used.
     *
     * @param r range to check.
     * @param accessPoints located access points by id.
     * @return `true` if its access point is known and its distance and deviation are valid.
     */
    private fun isValid(r: WifiRange, accessPoints: Map<String, FusedAccessPoint>): Boolean =
        accessPoints.containsKey(r.id) && r.distanceMeters.isFinite() && r.distanceMeters >= 0.0 &&
            r.stdMeters.isFinite() && r.stdMeters > 0.0

    /** Builds `JᵀWJ` and `JᵀWr` at the current position. */
    private fun accumulate(ranges: List<WifiRange>, accessPoints: Map<String, FusedAccessPoint>) {
        normal.fill(0.0)
        rhs.fill(0.0)
        for (r in ranges) {
            if (!isValid(r, accessPoints)) {
                continue
            }
            val ap = accessPoints.getValue(r.id)
            val dx = position[0] - ap.x
            val dy = position[1] - ap.y
            val dz = if (threeDimensional) position[2] - ap.z else planarHeight - ap.z
            val dist = sqrt(dx * dx + dy * dy + dz * dz)
            if (dist < MIN_DISTANCE) {
                row[0] = 1.0
                row[1] = 0.0
                row[2] = 0.0
            } else {
                row[0] = dx / dist
                row[1] = dy / dist
                row[2] = dz / dist
            }
            val sigmaAp = ap.sigmaMeters ?: 0.0
            val weight = 1.0 / (r.stdMeters * r.stdMeters + sigmaAp * sigmaAp)
            val residual = r.distanceMeters - dist
            for (i in 0 until dimension) {
                rhs[i] += weight * row[i] * residual
                for (j in 0 until dimension) {
                    normal[i * dimension + j] += weight * row[i] * row[j]
                }
            }
        }
    }

    /** Inverts [normal] into [inverse] by Gauss-Jordan with partial pivoting. */
    private fun invertNormal(): Boolean {
        val n = dimension
        val w = 2 * n
        for (i in 0 until n) {
            for (j in 0 until n) {
                work[i * w + j] = normal[i * n + j]
                work[i * w + n + j] = if (i == j) 1.0 else 0.0
            }
        }
        for (c in 0 until n) {
            var pivot = c
            for (r in c + 1 until n) {
                if (abs(work[r * w + c]) > abs(work[pivot * w + c])) {
                    pivot = r
                }
            }
            val p = work[pivot * w + c]
            if (!p.isFinite() || abs(p) < SINGULAR_PIVOT) {
                return false
            }
            if (pivot != c) {
                for (k in 0 until w) {
                    val t = work[c * w + k]
                    work[c * w + k] = work[pivot * w + k]
                    work[pivot * w + k] = t
                }
            }
            val inv = 1.0 / work[c * w + c]
            for (k in 0 until w) {
                work[c * w + k] *= inv
            }
            for (r in 0 until n) {
                if (r != c) {
                    val f = work[r * w + c]
                    if (f != 0.0) {
                        for (k in 0 until w) {
                            work[r * w + k] -= f * work[c * w + k]
                        }
                    }
                }
            }
        }
        for (i in 0 until n) {
            for (j in 0 until n) {
                inverse[i * n + j] = work[i * w + n + j]
            }
        }
        return true
    }

    /** Checks the spread of the used access points around their centroid. */
    private fun geometryIsValid(
        ranges: List<WifiRange>,
        accessPoints: Map<String, FusedAccessPoint>,
        cx: Double,
        cy: Double,
        cz: Double
    ): Boolean {
        val n = dimension
        scatter.fill(0.0)
        for (r in ranges) {
            if (!isValid(r, accessPoints)) {
                continue
            }
            val ap = accessPoints.getValue(r.id)
            row[0] = ap.x - cx
            row[1] = ap.y - cy
            row[2] = ap.z - cz
            for (i in 0 until n) {
                for (j in 0 until n) {
                    scatter[i * n + j] += row[i] * row[j]
                }
            }
        }
        val trace = (0 until n).sumOf { scatter[it * n + it] }
        val det = if (n == 2) {
            scatter[0] * scatter[3] - scatter[1] * scatter[2]
        } else {
            scatter[0] * (scatter[4] * scatter[8] - scatter[5] * scatter[7]) -
                scatter[1] * (scatter[3] * scatter[8] - scatter[5] * scatter[6]) +
                scatter[2] * (scatter[3] * scatter[7] - scatter[4] * scatter[6])
        }
        val mean = trace / n
        var denominator = 1.0
        repeat(n) { denominator *= mean }
        return denominator > 0.0 && det / denominator >= minimumGeometryMeasure
    }

    private companion object {
        /** Default value of [maxIterations]. */
        const val DEFAULT_MAX_ITERATIONS = 50
        /** Default value of [convergenceThreshold], in meters. */
        const val DEFAULT_CONVERGENCE_THRESHOLD = 1e-6
        /** Default value of [minimumGeometryMeasure]. */
        const val DEFAULT_MINIMUM_GEOMETRY_MEASURE = 1e-3
        /** Ranges needed to solve the horizontal position. */
        const val MIN_RANGES_2D = 3
        /** Ranges needed to solve the position with its height. */
        const val MIN_RANGES_3D = 4
        /** Height of the first iteration over the mean height of the access points in 3D, in meters. */
        const val INITIAL_HEIGHT_OFFSET = 1.0
        /** Distance to an access point, in meters, below which its direction is not defined. */
        const val MIN_DISTANCE = 1e-9
        /** Pivot below which the normal matrix is taken as singular. */
        const val SINGULAR_PIVOT = 1e-12
    }
}
