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
 * Discretises the continuous time process noise of the Kalman attitude filter over one sample
 * interval.
 *
 * Computes the discrete process noise `Qd = integral(0..dt) e^(A*t) * Q * (e^(A*t))' dt` from the
 * continuous covariance `Q` (a power spectral density, never divided by `dt`) and the process
 * equation matrix `A`. For `A = 0`, `Qd = Q * dt`. Implementations: precise (exact, default) and
 * better (second order approximation).
 *
 * The state is the 9 element error state `[q_e; b_g; b_a]`, so `Q` holds, per unit of time, the
 * attitude error noise (a quarter of the gyroscope noise density, because `q_e` is half the angle
 * error), the gyroscope bias random walk in (rad/s)^2/s and the accelerometer bias random walk in
 * (m/s^2)^2/s. Integrating a density over the measured interval, instead of using a fixed
 * covariance per sample, makes the prediction behave the same at any sample rate.
 *
 * @param q continuous time process noise covariance matrix `Q` (9x9, a power spectral density),
 * or `null` to set it later through the property. The instance is kept, not copied.
 * @param a continuous-time system matrix `A` (9x9, units per second), or `null` to set it later
 * through the property. The instance is kept, not copied, so the owner can update it in place
 * before each call.
 * @throws IllegalArgumentException if provided q and a matrices are not 9x9.
 * @see PreciseProcessNoiseCovarianceIntegrator
 * @see BetterProcessNoiseCovarianceIntegrator
 * @see "Kalman attitude filter" page (kalman-attitude.adoc, section "Process noise discretisation")
 * of the documentation site.
 */
abstract class ProcessNoiseCovarianceIntegrator(q: Matrix?, a: Matrix?) {
    /**
     * Method this integrator implements to discretise the process noise.
     */
    abstract val method: ProcessNoiseCovarianceMethod

    /**
     * Continuous time process noise covariance matrix `Q` (9x9): a power spectral density, in
     * squared state units per second. `null` until it is provided. The instance is kept, not
     * copied.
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
     * Continuous-time system matrix `A` (9x9, units per second) such that `dx/dt = A·x` for the
     * error state. `null` until it is provided. The instance is kept, not copied.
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

    init {
        this.q = q
        this.a = a
    }

    /**
     * Computes the discrete process noise covariance
     * `Qd = integral(0..dt) e^(A*t) * Q * (e^(A*t))' dt` for the current [a] and [q].
     *
     * @param timeIntervalSeconds time interval `dt` between the current and the previous sample,
     * in seconds. Zero gives a zero matrix.
     * @param result 9x9 instance where the discrete covariance is stored, in squared state units.
     * @throws IllegalArgumentException if provided time interval is negative or result matrix is
     * not 9x9.
     * @throws IllegalStateException if [a] or [q] was not provided.
     */
    abstract fun integrate(timeIntervalSeconds: Double, result: Matrix)

    /**
     * Constants shared by the process noise covariance integrators: the size of the matrices to
     * integrate and the method used when none is requested.
     */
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
         * Method used by [create] when none is requested:
         * [ProcessNoiseCovarianceMethod.PRECISE].
         */
        val DEFAULT_METHOD = ProcessNoiseCovarianceMethod.PRECISE

        /**
         * Creates the integrator that implements the requested method.
         *
         * @param q continuous time process noise covariance matrix `Q` (9x9), or `null` to set
         * it later. The instance is kept, not copied.
         * @param a continuous-time system matrix `A` (9x9), or `null` to set it later. The
         * instance is kept, not copied.
         * @param method method to be used (either better or precise).
         * @return a new integrator.
         * @throws IllegalArgumentException if a provided matrix is not 9x9.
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