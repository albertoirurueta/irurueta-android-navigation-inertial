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

/**
 * Allocation-free first-order covariance propagation helpers.
 *
 * All matrices are stored as [DoubleArray] in row-major order. Given a map `y = f(x)` with
 * Jacobian `J = ∂f/∂x` evaluated at the estimate, the covariance of `y` is approximated by
 * `Σ_y = J Σ_x Jᵀ`. The approximation is exact for linear maps and valid for nonlinear ones only
 * while the uncertainty is small compared with the curvature of `f`.
 *
 * Functions never allocate; callers own the scratch and result arrays and can reuse them.
 *
 * @see "Uncertainty of attitude and position" page (uncertainty.adoc) of the documentation site.
 */
object CovarianceTransforms {

    /**
     * Computes `result = J Σ Jᵀ` and symmetrizes it.
     *
     * @param jacobian Jacobian of size [rows] x [columns].
     * @param rows number of rows of the Jacobian (size of the output covariance).
     * @param columns number of columns of the Jacobian (size of the input covariance).
     * @param covariance input covariance of size [columns] x [columns].
     * @param scratch work array of at least [rows] * [columns] elements, owned by the caller.
     * @param result output covariance of at least [rows] * [rows] elements. It must not be the same
     * array as [covariance] or [scratch].
     * @throws IllegalArgumentException if any array is too small.
     */
    @Throws(IllegalArgumentException::class)
    fun propagate(
        jacobian: DoubleArray,
        rows: Int,
        columns: Int,
        covariance: DoubleArray,
        scratch: DoubleArray,
        result: DoubleArray
    ) {
        require(rows > 0 && columns > 0)
        require(jacobian.size >= rows * columns)
        require(covariance.size >= columns * columns)
        require(scratch.size >= rows * columns)
        require(result.size >= rows * rows)

        // scratch = J * Σ
        for (i in 0 until rows) {
            for (j in 0 until columns) {
                var sum = 0.0
                for (k in 0 until columns) {
                    sum += jacobian[i * columns + k] * covariance[k * columns + j]
                }
                scratch[i * columns + j] = sum
            }
        }
        // result = scratch * Jᵀ
        for (i in 0 until rows) {
            for (j in 0 until rows) {
                var sum = 0.0
                for (k in 0 until columns) {
                    sum += scratch[i * columns + k] * jacobian[j * columns + k]
                }
                result[i * rows + j] = sum
            }
        }
        symmetrize(result, rows)
    }

    /**
     * Replaces a square matrix by `(M + Mᵀ) / 2`, in place.
     *
     * @param matrix square matrix of at least [n] * [n] elements.
     * @param n matrix size.
     * @throws IllegalArgumentException if the array is too small.
     */
    @Throws(IllegalArgumentException::class)
    fun symmetrize(matrix: DoubleArray, n: Int) {
        require(n > 0)
        require(matrix.size >= n * n)
        for (i in 0 until n) {
            for (j in i + 1 until n) {
                val value = 0.5 * (matrix[i * n + j] + matrix[j * n + i])
                matrix[i * n + j] = value
                matrix[j * n + i] = value
            }
        }
    }

    /**
     * Gets the 3x3 Jacobian of the map from a local NED displacement `(dn, de, dd)` to the
     * translation published by `LocalPoseProcessor`: `x = -s·dn + c·de`, `y = c·dn + s·de`,
     * `z = -dd`, where `c` and `s` are the cosine and sine of the start heading.
     *
     * @param cosHeading cosine of the start heading.
     * @param sinHeading sine of the start heading.
     * @param result array of at least 9 elements where the row-major Jacobian is stored.
     * @throws IllegalArgumentException if result is too small.
     */
    @Throws(IllegalArgumentException::class)
    fun nedToPoseJacobian(cosHeading: Double, sinHeading: Double, result: DoubleArray) {
        require(result.size >= 9)
        result[0] = -sinHeading
        result[1] = cosHeading
        result[2] = 0.0
        result[3] = cosHeading
        result[4] = sinHeading
        result[5] = 0.0
        result[6] = 0.0
        result[7] = 0.0
        result[8] = -1.0
    }

    /**
     * Gets the 3x3 matrix that maps a small rotation vector resolved in local NED to the same
     * rotation vector resolved in the published pose frame.
     *
     * The matrix is the same as [nedToPoseJacobian]. Its determinant is +1
     * (`(-s·s - c·c)·(-1) = 1`), so it is a proper rotation of the frame and an axial vector
     * (rotation vector) transforms with it directly, without the extra sign a reflection would
     * require.
     *
     * @param cosHeading cosine of the start heading.
     * @param sinHeading sine of the start heading.
     * @param result array of at least 9 elements where the row-major matrix is stored.
     * @throws IllegalArgumentException if result is too small.
     */
    @Throws(IllegalArgumentException::class)
    fun nedToPoseSmallRotationJacobian(
        cosHeading: Double,
        sinHeading: Double,
        result: DoubleArray
    ) {
        nedToPoseJacobian(cosHeading, sinHeading, result)
    }

    /**
     * Gets the 3x3 Jacobian of the map from a local NED displacement `(dn, de, dd)` in meters to
     * geodetic increments `(dLatitude, dLongitude, dHeight)` in radians, radians and meters:
     * `diag(1 / (R_N + h), 1 / ((R_E + h)·cos L), -1)` (Groves eq. 2.119, with the radii of
     * curvature of eqs. 2.105 and 2.106).
     *
     * This is a first-order approximation evaluated at one point (the start position), valid for
     * displacements that are small compared with the Earth radius, and singular at the poles.
     *
     * @param latitude geodetic latitude in radians.
     * @param height height above the ellipsoid in meters.
     * @param northRadius meridian radius of curvature `R_N` in meters.
     * @param eastRadius transverse radius of curvature `R_E` in meters.
     * @param result array of at least 9 elements where the row-major Jacobian is stored.
     * @throws IllegalArgumentException if result is too small.
     */
    @Throws(IllegalArgumentException::class)
    fun nedToGeodeticJacobian(
        latitude: Double,
        height: Double,
        northRadius: Double,
        eastRadius: Double,
        result: DoubleArray
    ) {
        require(result.size >= 9)
        result.fill(0.0, 0, 9)
        result[0] = 1.0 / (northRadius + height)
        result[4] = 1.0 / ((eastRadius + height) * Math.cos(latitude))
        result[8] = -1.0
    }
}
