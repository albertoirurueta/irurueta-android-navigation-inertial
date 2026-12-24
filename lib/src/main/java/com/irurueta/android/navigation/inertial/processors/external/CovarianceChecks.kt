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
import com.irurueta.algebra.Utils

/**
 * Validation and copy helpers of the 3x3 covariance matrices of the external measurements, which
 * are [Matrix] instances of irurueta-algebra.
 */
internal object CovarianceChecks {

    /**
     * Number of rows and columns of a covariance matrix.
     */
    const val ROWS = 3

    /**
     * Number of elements of the workspace that [isValid] needs.
     */
    const val WORKSPACE_SIZE = ROWS * ROWS

    /**
     * Checks that the leading `n x n` block of a 3x3 matrix is a valid covariance, and that its
     * diagonal is strictly positive when [strictlyPositive] is true.
     *
     * The covariance check is the one of irurueta-algebra, [Utils.isValidCovariance] with
     * [Utils.DEFAULT_COVARIANCE_THRESHOLD] (`t = 1e-9`). It is relative to the variances, so it
     * does not depend on the units of each component:
     *
     * - all elements are finite and no variance is negative;
     * - `|a_ij - a_ji| <= t * sqrt(a_ii * a_jj)` for every pair;
     * - the row and column of a zero variance are exactly zero;
     * - the correlation matrix `D^-1/2 A D^-1/2` (`D` the diagonal) is positive semi-definite up
     *   to `t`, so singular matrices, such as fully correlated components, are accepted.
     *
     * Because every pair is compared with its own variances, a large variance does not hide an
     * error of the other components. A rounding residue left on a component that should have zero
     * variance (for example after a rotation) can make a degenerate matrix invalid.
     *
     * The strictly positive diagonal is a rule of this library, not of a covariance: a position
     * fix with a zero variance would claim an exactly known coordinate.
     *
     * Nothing is allocated. The caller owns [workspace], which is overwritten: each instance that
     * validates covariances keeps its own, because measurements are validated on the threads of
     * the callers while the filter runs on the sensor thread.
     *
     * @param m 3x3 matrix; any other size is invalid. Not modified.
     * @param n dimension of the leading block, 2 or 3.
     * @param strictlyPositive true to require a diagonal greater than zero.
     * @param workspace temporary storage of at least [WORKSPACE_SIZE] elements.
     * @return true if the block is a valid covariance.
     * @throws IllegalArgumentException if, for a 3x3 matrix, [n] or the size of [workspace] is
     * rejected by [Utils.isValidCovariance].
     */
    fun isValid(m: Matrix, n: Int, strictlyPositive: Boolean, workspace: DoubleArray): Boolean {
        if (m.rows != ROWS || m.columns != ROWS) {
            return false
        }
        if (strictlyPositive) {
            for (i in 0 until n) {
                // negated comparison also rejects NaN
                if (!(m.getElementAt(i, i) > 0.0)) {
                    return false
                }
            }
        }
        return Utils.isValidCovariance(m, n, Utils.DEFAULT_COVARIANCE_THRESHOLD, workspace)
    }

    /**
     * Copies a covariance given as a 2x2 or a 3x3 matrix into a 3x3 matrix, without allocating.
     * A 2x2 matrix (a horizontal covariance, as the two-dimensional estimators of the irurueta
     * libraries give) fills the upper-left block and the rest is set to zero.
     *
     * @param source 2x2 or 3x3 covariance.
     * @param destination 3x3 matrix that receives the covariance.
     * @throws IllegalArgumentException if [source] is neither 2x2 nor 3x3.
     */
    fun copy(source: Matrix, destination: Matrix) {
        val n = source.rows
        require((n == ROWS || n == ROWS - 1) && source.columns == n) {
            "covariance must be a 2x2 or a 3x3 matrix"
        }
        if (n == ROWS) {
            destination.copyFrom(source)
            return
        }
        destination.initialize(0.0)
        for (i in 0 until n) {
            for (j in 0 until n) {
                destination.setElementAt(i, j, source.getElementAt(i, j))
            }
        }
    }
}
