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

package com.irurueta.android.navigation.inertial.processors.pose

/**
 * Brute-force reference of the error-state filter with augmented states, for tests.
 *
 * It keeps the full joint covariance `P_a` of the 15 error states and `m` augmented states as a
 * dense `(15 + m) × (15 + m)` matrix and applies the textbook equations with no reduction and no
 * attention to allocation:
 *
 * - predict: `P_a ← Φ_a (P_a + Q_a/2) Φ_aᵀ + Q_a/2` with `Φ_a = [[Φ, 0], [G, I]]`, `Φ` taken from
 *   [PoseErrorStateKalmanFilter.getTransition] (never re-derived here), `G` the `m × 15` rows
 *   that drive the augmented states and `Q_a = diag(Q, 0)`.
 * - update with `H = −I` on a 3-element block of the 15 states: `S = P[block] + r I`,
 *   `K = −P_a[:, block] S⁻¹` with the row of the heading state zeroed (consider state), and the
 *   Joseph form `P_a ← M P_a Mᵀ + K R Kᵀ`, `M = I − K H_a`, `H_a = [H 0]`.
 *
 * The estimates are accumulated as `x̂ ← x̂ + K δz` for all `15 + m` states.
 *
 * @property augmentedCount number of augmented states `m`.
 */
internal class AugmentedFilterReference(val augmentedCount: Int) {

    private val size = STATE_SIZE + augmentedCount

    private var covariance = Array(size) { DoubleArray(size) }

    private var estimates = DoubleArray(size)

    /**
     * Sets the whole covariance and clears the estimates.
     *
     * @param p15 15×15 covariance of the error states, row-major.
     * @param augmented full `(15 + m)²` covariance row-major, or `null` to start with the
     * augmented rows and columns at zero.
     */
    fun setCovariance(p15: DoubleArray, augmented: DoubleArray? = null) {
        covariance = Array(size) { DoubleArray(size) }
        if (augmented != null) {
            for (i in 0 until size) {
                for (j in 0 until size) {
                    covariance[i][j] = augmented[i * size + j]
                }
            }
        } else {
            for (i in 0 until STATE_SIZE) {
                for (j in 0 until STATE_SIZE) {
                    covariance[i][j] = p15[i * STATE_SIZE + j]
                }
            }
        }
        estimates = DoubleArray(size)
    }

    /**
     * Propagates the joint covariance over one step.
     *
     * @param phi 15×15 transition matrix row-major (from `getTransition`).
     * @param halfQ diagonal of `Q/2`, 15 elements.
     * @param g `m × 15` rows of `G` (augmented state increments driven by the 15 states), or
     * `null` for none.
     */
    fun predict(phi: DoubleArray, halfQ: DoubleArray, g: Array<DoubleArray>? = null) {
        val phiA = Array(size) { DoubleArray(size) }
        for (i in 0 until STATE_SIZE) {
            for (j in 0 until STATE_SIZE) {
                phiA[i][j] = phi[i * STATE_SIZE + j]
            }
        }
        for (i in 0 until augmentedCount) {
            phiA[STATE_SIZE + i][STATE_SIZE + i] = 1.0
            if (g != null) {
                for (j in 0 until STATE_SIZE) {
                    phiA[STATE_SIZE + i][j] = g[i][j]
                }
            }
        }
        val plusHalfQ = Array(size) { covariance[it].copyOf() }
        for (i in 0 until STATE_SIZE) {
            plusHalfQ[i][i] += halfQ[i]
        }
        val result = multiply(multiply(phiA, plusHalfQ), transpose(phiA))
        for (i in 0 until STATE_SIZE) {
            result[i][i] += halfQ[i]
        }
        covariance = symmetrise(result)
    }

    /**
     * Joseph measurement update with `H = −I` on the 3-element block at [offset].
     *
     * @param offset first state of the measured block.
     * @param innovation innovation `δz`, 3 elements.
     * @param noiseSd measurement noise standard deviation per axis.
     * @param zeroHeadingGain whether the gain row of the heading state is zeroed.
     * @return the corrections `K δz` of the `15 + m` states.
     */
    fun update(
        offset: Int,
        innovation: DoubleArray,
        noiseSd: Double,
        zeroHeadingGain: Boolean = true
    ): DoubleArray {
        val r = noiseSd * noiseSd
        val s = Array(3) { i ->
            DoubleArray(3) { j -> covariance[offset + i][offset + j] + if (i == j) r else 0.0 }
        }
        val sInverse = invert3(s)
        val k = Array(size) { i ->
            DoubleArray(3) { m ->
                var sum = 0.0
                for (c in 0 until 3) {
                    sum += covariance[i][offset + c] * sInverse[c][m]
                }
                -sum
            }
        }
        if (zeroHeadingGain) {
            k[PoseErrorStateKalmanFilter.HEADING_INDEX].fill(0.0)
        }
        val corrections = DoubleArray(size)
        for (i in 0 until size) {
            for (m in 0 until 3) {
                corrections[i] += k[i][m] * innovation[m]
            }
            estimates[i] += corrections[i]
        }
        // M = I − K H_a, with −K H_a = K on the columns of the block
        val mMatrix = Array(size) { i -> DoubleArray(size) { j -> if (i == j) 1.0 else 0.0 } }
        for (i in 0 until size) {
            for (m in 0 until 3) {
                mMatrix[i][offset + m] += k[i][m]
            }
        }
        val joseph = multiply(multiply(mMatrix, covariance), transpose(mMatrix))
        for (i in 0 until size) {
            for (j in 0 until size) {
                for (m in 0 until 3) {
                    joseph[i][j] += r * k[i][m] * k[j][m]
                }
            }
        }
        covariance = symmetrise(joseph)
        return corrections
    }

    /**
     * Makes a copy of the three position error states `δp` (states 6 to 8) into the three
     * augmented states that start at [slot] (augmented index, not state index): covariance rows
     * and columns (including the cross terms with every other state) and estimates.
     *
     * @param slot first augmented index of the 3 cloned states.
     */
    fun clone(slot: Int) {
        copyState(STATE_SIZE + slot, PoseErrorStateKalmanFilter.POSITION_INDEX, 3)
    }

    /**
     * Copies `count` states starting at [source] into the states starting at [target] (full
     * state indexes), with all their covariance relations.
     *
     * @param target first full state index to overwrite.
     * @param source first full state index to copy.
     * @param count number of states.
     */
    fun copyState(target: Int, source: Int, count: Int) {
        for (i in 0 until count) {
            for (j in 0 until size) {
                covariance[target + i][j] = covariance[source + i][j]
            }
        }
        for (i in 0 until size) {
            for (c in 0 until count) {
                covariance[i][target + c] = covariance[i][source + c]
            }
        }
        // the block among copies is the source block (rows and columns both replaced above)
        for (i in 0 until count) {
            for (c in 0 until count) {
                covariance[target + i][target + c] = covariance[source + i][source + c]
            }
            estimates[target + i] = estimates[source + i]
        }
    }

    /**
     * Clears the rows and columns of the augmented states from [slot] on [count] states.
     *
     * @param slot first augmented index.
     * @param count number of augmented states.
     */
    fun release(slot: Int, count: Int) {
        for (i in 0 until count) {
            val index = STATE_SIZE + slot + i
            for (j in 0 until size) {
                covariance[index][j] = 0.0
                covariance[j][index] = 0.0
            }
            estimates[index] = 0.0
        }
    }

    /**
     * Copies the full joint covariance.
     *
     * @return `(15 + m)²` elements row-major.
     */
    fun getCovariance(): DoubleArray {
        val result = DoubleArray(size * size)
        for (i in 0 until size) {
            for (j in 0 until size) {
                result[i * size + j] = covariance[i][j]
            }
        }
        return result
    }

    /**
     * Gets the 3×3 covariance `Σ_Δ = Σ_EE + Σ_SS − Σ_SE − Σ_ES` of the difference of two 3-state
     * blocks of the joint state, for example an end and a start clone, or the current position
     * (state index 6) and a start clone.
     *
     * @param endState first full state index of the end block.
     * @param startState first full state index of the start block.
     * @return 9 elements row-major.
     */
    fun getDisplacementCovariance(endState: Int, startState: Int): DoubleArray {
        val result = DoubleArray(9)
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                result[i * 3 + j] = covariance[endState + i][endState + j] +
                        covariance[startState + i][startState + j] -
                        covariance[startState + i][endState + j] -
                        covariance[endState + i][startState + j]
            }
        }
        return result
    }

    /**
     * Gets the variance `σ_s²` of one augmented state (for example the path length).
     *
     * @param slot augmented index.
     * @return the variance.
     */
    fun getAugmentedVariance(slot: Int): Double = covariance[STATE_SIZE + slot][STATE_SIZE + slot]

    /**
     * Gets the estimates of the `15 + m` states accumulated by [update] (and copied by [clone]).
     *
     * @return a copy of the estimates.
     */
    fun getEstimates(): DoubleArray = estimates.copyOf()

    private fun multiply(a: Array<DoubleArray>, b: Array<DoubleArray>): Array<DoubleArray> {
        val n = a.size
        return Array(n) { i ->
            DoubleArray(n) { j ->
                var sum = 0.0
                for (k in 0 until n) {
                    sum += a[i][k] * b[k][j]
                }
                sum
            }
        }
    }

    private fun transpose(a: Array<DoubleArray>): Array<DoubleArray> {
        val n = a.size
        return Array(n) { i -> DoubleArray(n) { j -> a[j][i] } }
    }

    private fun symmetrise(a: Array<DoubleArray>): Array<DoubleArray> {
        val n = a.size
        return Array(n) { i -> DoubleArray(n) { j -> 0.5 * (a[i][j] + a[j][i]) } }
    }

    private fun invert3(s: Array<DoubleArray>): Array<DoubleArray> {
        val c00 = s[1][1] * s[2][2] - s[1][2] * s[2][1]
        val c01 = s[1][2] * s[2][0] - s[1][0] * s[2][2]
        val c02 = s[1][0] * s[2][1] - s[1][1] * s[2][0]
        val det = s[0][0] * c00 + s[0][1] * c01 + s[0][2] * c02
        check(det > 0.0) { "innovation covariance is not invertible" }
        val c10 = s[0][2] * s[2][1] - s[0][1] * s[2][2]
        val c11 = s[0][0] * s[2][2] - s[0][2] * s[2][0]
        val c12 = s[0][1] * s[2][0] - s[0][0] * s[2][1]
        val c20 = s[0][1] * s[1][2] - s[0][2] * s[1][1]
        val c21 = s[0][2] * s[1][0] - s[0][0] * s[1][2]
        val c22 = s[0][0] * s[1][1] - s[0][1] * s[1][0]
        // inverse = adjugate / det = cofactor matrix transposed / det
        return arrayOf(
            doubleArrayOf(c00 / det, c10 / det, c20 / det),
            doubleArrayOf(c01 / det, c11 / det, c21 / det),
            doubleArrayOf(c02 / det, c12 / det, c22 / det)
        )
    }

    companion object {
        /**
         * Number of error states of the filter.
         */
        const val STATE_SIZE = PoseErrorStateKalmanFilter.STATE_SIZE
    }
}
