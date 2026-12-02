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
import com.irurueta.android.navigation.inertial.processors.attitude.ProcessNoiseCovarianceMethod

/**
 * Integrates continuous time process noise covariance matrix.
 *
 * Computes the discrete process noise `Qd = integral(0..dt) e^(A*t) * Q * (e^(A*t))' dt` from the
 * continuous covariance `Q` (a power spectral density, never divided by `dt`) and the process
 * equation matrix `A`. For `A = 0`, `Qd = Q * dt`. Implementations: precise (exact, default) and
 * better (second order approximation).
 *
 * @property q Continuous time process noise covariance matrix.
 * @property a Process equation matrix relating previous and predicted state in a time continuous
 * space.
 * @throws IllegalArgumentException if provided q and a matrices are not 9x9.
 */
abstract class ProcessNoiseCovarianceIntegrator(q: Matrix?, a: Matrix?) {

    /**
     * Gets method use to estimate process noise covariance.
     */
    abstract val method: ProcessNoiseCovarianceMethod

    /**
     * Gets or sets continuous time process noise covariance matrix.
     *
     * @throws IllegalArgumentException if provided matrix is not 9x9.
     */
    var q: Matrix? = q
        @Throws(IllegalArgumentException::class)
        set(value) {
            if (value != null) {
                require(value.rows == N_ROWS)
                require(value.columns == N_COLUMNS)
            }

            field = value
        }

    /**
     * Gets or sets process equation matrix relating previous and predicted state in a time
     * continuous space.
     *
     * @throws IllegalArgumentException if provided matrix is not 9x9.
     */
    var a: Matrix? = a
        @Throws(IllegalArgumentException::class)
        set(value) {
            if (value != null) {
                require(value.rows == N_ROWS)
                require(value.columns == N_COLUMNS)
            }

            field = value
        }

    /**
     * Computes process noise covariance as the integration of [a] and [q] during provided time
     * interval.
     *
     * @param timeIntervalSeconds time interval between current and last sample expressed in
     * seconds.
     * @param result instance where result of integration will be stored.
     */
    abstract fun integrate(timeIntervalSeconds: Double, result: Matrix)

    init {
        this.q = q
        this.a = a
    }

    companion object {
        /**
         * Number of rows of A (Process equation matrix) and Q (Continuous time process noise
         * covariance matrix) matrices to be integrated.
         */
        const val N_ROWS = 9

        /**
         * Number of columns of A (Process equation matrix) and Q (Continuous time process noise
         * covariance matrix) matrices to be integrated.
         */
        const val N_COLUMNS = 9

        /**
         * Default method used to instantiate integrators.
         */
        val DEFAULT_METHOD = ProcessNoiseCovarianceMethod.PRECISE

        /**
         * Creates a new instance of [ProcessNoiseCovarianceIntegrator] using provided method.
         *
         * @param q Continuous time process noise covariance matrix.
         * @param a Process equation matrix relating previous and predicted state in a time
         * continuous space.
         * @param method method to be used (either better or precise).
         * @return created instance.
         */
        fun create(
            q: Matrix? = null,
            a: Matrix? = null,
            method: ProcessNoiseCovarianceMethod = DEFAULT_METHOD
        ): ProcessNoiseCovarianceIntegrator {
            return when (method) {
                ProcessNoiseCovarianceMethod.BETTER -> BetterProcessNoiseCovarianceIntegrator(q, a)
                ProcessNoiseCovarianceMethod.PRECISE -> PreciseProcessNoiseCovarianceIntegrator(
                    q,
                    a
                )
            }
        }
    }
}