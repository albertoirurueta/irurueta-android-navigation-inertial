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
import kotlin.math.abs

/**
 * Validation and copy helpers of the 3x3 covariance matrices of the external measurements, which
 * are [Matrix] instances of irurueta-algebra.
 */
internal object CovarianceChecks {

    /**
     * Number of entries of a 3x3 matrix.
     */
    const val SIZE = 9

    /**
     * Number of rows and columns of a covariance matrix.
     */
    const val ROWS = 3

    /**
     * Relative tolerance used for the symmetry and positive semi-definiteness checks.
     */
    private const val TOLERANCE = 1e-9

    /**
     * Checks that the leading `n x n` block of a 3x3 matrix is finite, symmetric and
     * positive semi-definite, and that its diagonal is strictly positive when [strictlyPositive]
     * is true (not negative otherwise).
     *
     * @param m row-major 3x3 matrix with 9 entries.
     * @param n dimension of the leading block, 2 or 3.
     * @param strictlyPositive true to require a diagonal greater than zero.
     * @return true if the block is a valid covariance.
     */
    fun isValid(m: Matrix, n: Int, strictlyPositive: Boolean): Boolean {
        if (m.rows != ROWS || m.columns != ROWS) {
            return false
        }
        for (i in 0 until n) {
            for (j in 0 until n) {
                if (!m.getElementAt(i, j).isFinite()) {
                    return false
                }
            }
        }
        var scale = 0.0
        for (i in 0 until n) {
            val d = m.getElementAt(i, i)
            if (d < 0.0 || (strictlyPositive && d <= 0.0)) {
                return false
            }
            if (d > scale) {
                scale = d
            }
        }
        val tol = TOLERANCE * (if (scale > 0.0) scale else 1.0)
        for (i in 0 until n) {
            for (j in i + 1 until n) {
                val a = m.getElementAt(i, j)
                if (abs(a - m.getElementAt(j, i)) > tol) {
                    return false
                }
                // 2x2 principal minor
                if (m.getElementAt(i, i) * m.getElementAt(j, j) - a * a < -tol * scale) {
                    return false
                }
            }
        }
        if (n == 3) {
            val det = m.getElementAt(0, 0) *
                (m.getElementAt(1, 1) * m.getElementAt(2, 2) -
                    m.getElementAt(1, 2) * m.getElementAt(2, 1)) -
                m.getElementAt(0, 1) *
                (m.getElementAt(1, 0) * m.getElementAt(2, 2) -
                    m.getElementAt(1, 2) * m.getElementAt(2, 0)) +
                m.getElementAt(0, 2) *
                (m.getElementAt(1, 0) * m.getElementAt(2, 1) -
                    m.getElementAt(1, 1) * m.getElementAt(2, 0))
            if (det < -tol * scale * scale) {
                return false
            }
        }
        return true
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

    /**
     * Copies a row-major array of 9 entries into a 3x3 matrix, without allocating.
     *
     * @param source row-major 3x3 covariance.
     * @param destination 3x3 matrix that receives the covariance.
     * @throws IllegalArgumentException if [source] does not have 9 entries.
     */
    fun copy(source: DoubleArray, destination: Matrix) {
        require(source.size == SIZE) { "covariance must have $SIZE entries" }
        for (i in 0 until ROWS) {
            for (j in 0 until ROWS) {
                destination.setElementAt(i, j, source[i * ROWS + j])
            }
        }
    }
}
