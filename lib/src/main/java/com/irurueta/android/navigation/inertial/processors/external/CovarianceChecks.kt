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
import kotlin.math.abs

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
     * One half, to average a pair of elements.
     */
    private const val HALF = 0.5

    /**
     * Largest variance, relative to the largest one of the block, that [removeRotationResidue]
     * takes as the rounding residue of a variance that is zero. Rounding leaves about `1e-16`;
     * a variance this small against another one (a standard deviation a million times smaller)
     * is not a meaningful noise.
     */
    private const val RESIDUE_THRESHOLD = 1e-12

    /**
     * Temporary storage of [isValid], one array per thread: measurements are validated on the
     * threads of the callers and the filter on the sensor thread, and the check must stay a
     * read of the measurement that any thread can make. The array is created once per thread,
     * so the check allocates nothing afterwards.
     */
    private val workspace = ThreadLocal.withInitial { DoubleArray(ROWS * ROWS) }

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
     * The temporary storage of the upstream check is an array of the calling thread, so the check
     * can be called from any thread, also on the same matrix, and allocates nothing after the
     * first call of a thread.
     *
     * @param m 3x3 matrix; any other size is invalid. Not modified.
     * @param n dimension of the leading block, 2 or 3.
     * @param strictlyPositive true to require a diagonal greater than zero.
     * @return true if the block is a valid covariance.
     * @throws IllegalArgumentException if, for a 3x3 matrix, [n] is rejected by
     * [Utils.isValidCovariance].
     */
    fun isValid(m: Matrix, n: Int, strictlyPositive: Boolean): Boolean {
        if (m.rows != ROWS || m.columns != ROWS) {
            return false
        }
        if (strictlyPositive) {
            for (i in 0 until n) {
                val variance = m.getElementAt(i, i)
                // NaN compares false with everything, so it is rejected explicitly
                if (variance.isNaN() || variance <= 0.0) {
                    return false
                }
            }
        }
        return Utils.isValidCovariance(m, n, Utils.DEFAULT_COVARIANCE_THRESHOLD, workspace.get())
    }

    /**
     * Removes from the leading `n x n` block of a rotated covariance what the rounding of the
     * rotation left, so that a covariance that was valid before the rotation is valid after it.
     *
     * A rotation `R Σ Rᵀ` computed in floating point is not exactly symmetric, and a variance
     * that should be zero (a singular covariance whose null direction the rotation aligns with an
     * axis) comes out as a tiny number of either sign with covariances that are not zero.
     * [isValid] compares every pair with its own variances, so it rejects that residue. This
     * method:
     *
     * - replaces every pair `a_ij`, `a_ji` by its mean;
     * - sets to zero the row and the column of every variance whose absolute value is at most
     *   `1e-12` times the largest variance of the block.
     *
     * It is not a repair of an invalid covariance: a variance that is negative beyond that limit,
     * or a correlation above one, is left as it is and [isValid] rejects it. Nothing is
     * allocated, and a block with a non-finite or non-positive largest variance is not modified.
     *
     * @param m 3x3 matrix, modified in place.
     * @param n dimension of the leading block, 2 or 3.
     */
    fun removeRotationResidue(m: Matrix, n: Int) {
        var scale = 0.0
        for (i in 0 until n) {
            val d = m.getElementAt(i, i)
            if (d > scale) {
                scale = d
            }
        }
        // negated comparison also leaves a block with NaN or infinite variances untouched
        if (!(scale > 0.0 && scale.isFinite())) {
            return
        }
        for (i in 0 until n) {
            for (j in i + 1 until n) {
                val mean = HALF * m.getElementAt(i, j) + HALF * m.getElementAt(j, i)
                m.setElementAt(i, j, mean)
                m.setElementAt(j, i, mean)
            }
        }
        val limit = RESIDUE_THRESHOLD * scale
        for (i in 0 until n) {
            if (abs(m.getElementAt(i, i)) <= limit) {
                for (k in 0 until n) {
                    m.setElementAt(i, k, 0.0)
                    m.setElementAt(k, i, 0.0)
                }
            }
        }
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
