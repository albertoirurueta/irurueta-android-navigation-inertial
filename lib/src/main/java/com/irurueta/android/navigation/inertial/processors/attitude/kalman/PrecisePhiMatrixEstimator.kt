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

package com.irurueta.android.navigation.inertial.processors.attitude.kalman

import com.irurueta.algebra.Matrix
import com.irurueta.android.navigation.inertial.processors.attitude.PhiMatrixMethod
import com.irurueta.numerical.ExponentialMatrixEstimator

/**
 * Computes the state transition matrix of the Kalman attitude filter as the matrix exponential
 * `Phi = exp(A * dt)`, evaluated by the `ExponentialMatrixEstimator` of irurueta-numerical.
 *
 * The result is exact for a system matrix `A` that is constant over the interval, that is, for a
 * constant angular rate between two samples, at the cost of one 9x9 matrix exponential per call.
 * The instance reuses its working matrices, so it does not allocate per call and it is not
 * thread-safe.
 *
 * Exact state transition matrix, Suh (2010) eq. post-15; it replaces the approximation of eq. 16a.
 * Equation numbers as cited by L. Bisogni's open implementation
 * (github.com/liviobisogni/quaternion-kalman-filter) and the model as restated by Dang and Suh,
 * Sensors 21(10), 2021 (PMC8156317).
 *
 * @param a continuous-time system matrix `A` (9x9, units per second) of the error state
 * `[q_e; b_g; b_a]`, or `null` to set it later through the property. The instance is kept, not
 * copied, so the owner can update it in place before each call.
 * @throws IllegalArgumentException if provided matrix is not 9x9.
 * @see "Kalman attitude filter" page (kalman-attitude.adoc, section "1. Prediction") of the
 * documentation site.
 */
class PrecisePhiMatrixEstimator(a: Matrix? = null) : PhiMatrixEstimator(a) {
    /**
     * Computes matrix exponentials.
     */
    private val exponentialMatrixEstimator: ExponentialMatrixEstimator =
        ExponentialMatrixEstimator()

    /**
     * Method implemented by this estimator: always [PhiMatrixMethod.PRECISE].
     */
    override val method: PhiMatrixMethod
        get() = PhiMatrixMethod.PRECISE

    /**
     * Contains scaled [a].
     */
    private val at = Matrix(N_ROWS, N_COLUMNS)

    /**
     * Computes the state transition matrix as the matrix exponential `Phi = exp(A·dt)` of the
     * current [a] scaled by the time interval.
     *
     * @param timeIntervalSeconds time interval `dt` between the current and the previous sample,
     * in seconds. Zero gives the identity.
     * @param result 9x9 instance where the state transition matrix is stored.
     * @throws IllegalArgumentException if provided time interval is negative or result matrix is
     * not 9x9.
     * @throws IllegalStateException if [a] matrix was not provided.
     */
    override fun estimate(timeIntervalSeconds: Double, result: Matrix) {
        val a = this.a
        check(a != null)
        require(result.rows == N_ROWS)
        require(result.columns == N_COLUMNS)
        require(timeIntervalSeconds >= 0.0)

        // Phi = exp(A * dt);
        at.copyFrom(a)
        at.multiplyByScalar(timeIntervalSeconds)
        exponentialMatrixEstimator.exponential(at, result)
    }
}