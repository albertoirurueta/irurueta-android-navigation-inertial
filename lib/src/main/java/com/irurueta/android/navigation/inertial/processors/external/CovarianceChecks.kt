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

import kotlin.math.abs

/**
 * Validation helpers of row-major covariance matrices stored in a `DoubleArray(9)`.
 */
internal object CovarianceChecks {

    /**
     * Number of entries of a 3x3 matrix.
     */
    const val SIZE = 9

    /**
     * Relative tolerance used for the symmetry and positive semi-definiteness checks.
     */
    private const val TOLERANCE = 1e-9

    /**
     * Checks that the leading `n x n` block of a row-major 3x3 matrix is finite, symmetric and
     * positive semi-definite, and that its diagonal is strictly positive when [strictlyPositive]
     * is true (not negative otherwise).
     *
     * @param m row-major 3x3 matrix with 9 entries.
     * @param n dimension of the leading block, 2 or 3.
     * @param strictlyPositive true to require a diagonal greater than zero.
     * @return true if the block is a valid covariance.
     */
    fun isValid(m: DoubleArray, n: Int, strictlyPositive: Boolean): Boolean {
        if (m.size != SIZE) {
            return false
        }
        for (i in 0 until n) {
            for (j in 0 until n) {
                if (!m[i * 3 + j].isFinite()) {
                    return false
                }
            }
        }
        var scale = 0.0
        for (i in 0 until n) {
            val d = m[i * 3 + i]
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
                val a = m[i * 3 + j]
                if (abs(a - m[j * 3 + i]) > tol) {
                    return false
                }
                // 2x2 principal minor
                if (m[i * 3 + i] * m[j * 3 + j] - a * a < -tol * scale) {
                    return false
                }
            }
        }
        if (n == 3) {
            val det = m[0] * (m[4] * m[8] - m[5] * m[7]) -
                m[1] * (m[3] * m[8] - m[5] * m[6]) +
                m[2] * (m[3] * m[7] - m[4] * m[6])
            if (det < -tol * scale * scale) {
                return false
            }
        }
        return true
    }
}
