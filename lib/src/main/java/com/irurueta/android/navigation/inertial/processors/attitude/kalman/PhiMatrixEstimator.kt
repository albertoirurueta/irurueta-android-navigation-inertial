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

/**
 * Computes the state transition matrix `Phi` that relates the previous and the predicted error
 * state of the Kalman attitude filter (`x⁻ = Phi·x`, `P⁻ = Phi·P·Phi' + Qd`).
 *
 * The state transition matrix is `Phi = exp(A * dt)` for the 9x9 continuous process equation
 * matrix `A` of the error state `[q_e; b_g; b_a]` (attitude error, gyroscope bias in rad/s and
 * accelerometer bias in m/s^2) and the interval `dt` between samples in seconds. `A` depends on
 * the angular rate, so the owner updates it before each call.
 *
 * `Phi = exp(A * dt)` is the exact transition matrix of Suh (2010) eq. post-15, computed by
 * [PrecisePhiMatrixEstimator], the only method offered ([PhiMatrixMethod.PRECISE]). The second
 * order approximation `Phi ~ I + A * dt + A^2 * dt^2 / 2` of eq. 16a is not implemented: the
 * exponential of a 9x9 matrix is cheap enough per sample and exact for a constant angular rate.
 * Equation numbers as cited by L. Bisogni's open implementation
 * (github.com/liviobisogni/quaternion-kalman-filter) and the model as restated by Dang and Suh,
 * Sensors 21(10), 2021 (PMC8156317).
 *
 * @param a continuous-time system matrix `A` (9x9, units per second) of the error state
 * `[q_e; b_g; b_a]`, or `null` to set it later through the property. The instance is kept, not
 * copied, so the owner can update it in place before each call.
 * @throws IllegalArgumentException if provided matrix is not 9x9.
 * @see PrecisePhiMatrixEstimator
 * @see "Kalman attitude filter" page (kalman-attitude.adoc, section "1. Prediction") of the
 * documentation site.
 */
abstract class PhiMatrixEstimator(a: Matrix?) {
    /**
     * Continuous-time system matrix `A` (9x9, units per second) such that `dx/dt = A·x` for the
     * error state `[q_e; b_g; b_a]`. `null` until it is provided. The instance is kept, not
     * copied.
     *
     * @throws IllegalArgumentException if provided matrix is not 9x9.
     */
    var a: Matrix? = a
        set(value) {
            if (value != null) {
                require(value.rows == ProcessNoiseCovarianceIntegrator.N_ROWS)
                require(value.columns == ProcessNoiseCovarianceIntegrator.N_COLUMNS)
            }

            field = value
        }

    /**
     * Method this estimator implements to compute the state transition matrix.
     */
    abstract val method: PhiMatrixMethod

    init {
        this.a = a
    }

    /**
     * Computes the state transition matrix `Phi = exp(A·dt)` for the current [a].
     *
     * @param timeIntervalSeconds time interval `dt` between the current and the previous sample,
     * in seconds. Zero gives the identity.
     * @param result 9x9 instance where the state transition matrix is stored.
     * @throws IllegalArgumentException if provided time interval is negative or result matrix is
     * not 9x9.
     * @throws IllegalStateException if [a] matrix was not provided.
     */
    abstract fun estimate(timeIntervalSeconds: Double, result: Matrix)

    /**
     * Constants shared by the transition matrix estimators: the size of the error state and the
     * method used when none is requested.
     */
    companion object {

        /**
         * Number of rows of `A` and `Phi`: the size of the error state (3 attitude error, 3
         * gyroscope bias and 3 accelerometer bias components).
         */
        const val N_ROWS = 9

        /**
         * Number of columns of `A` and `Phi`: the size of the error state.
         */
        const val N_COLUMNS = 9

        /**
         * Method used by [create] when none is requested: [PhiMatrixMethod.PRECISE].
         */
        val DEFAULT_METHOD = PhiMatrixMethod.PRECISE

        /**
         * Creates the estimator that implements the requested method.
         *
         * @param a continuous-time system matrix `A` (9x9), or `null` to set it later. The
         * instance is kept, not copied.
         * @param method method to be used (currently only [PhiMatrixMethod.PRECISE]).
         * @return a new estimator.
         * @throws IllegalArgumentException if provided matrix is not 9x9.
         */
        fun create(a: Matrix? = null, method: PhiMatrixMethod = DEFAULT_METHOD): PhiMatrixEstimator {
            return when(method) {
                PhiMatrixMethod.PRECISE -> PrecisePhiMatrixEstimator(a)
            }
        }
    }
}