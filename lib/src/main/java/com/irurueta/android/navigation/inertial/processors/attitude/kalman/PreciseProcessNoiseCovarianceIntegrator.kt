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
import com.irurueta.numerical.ExponentialMatrixEstimator

/**
 * Integrates continuous time process noise covariance matrix exactly.
 *
 * The discrete process noise covariance is:
 * `Qd = integral(0..dt) e^(A*t) * Q * (e^(A*t))' dt`
 *
 * It is computed with Van Loan's method (C. F. Van Loan, "Computing integrals involving the
 * matrix exponential", IEEE Trans. Automatic Control, 1978): the exponential of the block matrix
 * `M = [-A, Q; 0, A'] * dt` is `[F1, G; 0, F2]`, where `F2' = e^(A*dt)` and `Qd = F2' * G`.
 * This needs a single matrix exponential per call and, unlike a numerical quadrature with a
 * relative convergence criterion, it is exact and well conditioned for the very small time
 * intervals (1 ms to 10 ms) of 100 - 1000 Hz sensors, where most entries of the integrand are
 * close to zero.
 *
 * The instance reuses its working matrices, so it does not allocate per call and it is not
 * thread-safe.
 *
 * Exact discrete process noise, Suh (2010) eq. post-15 (the default,
 * [ProcessNoiseCovarianceMethod.PRECISE]); it replaces the approximation of eq. 16b
 * ([BetterProcessNoiseCovarianceIntegrator]).
 * Equation numbers as cited by L. Bisogni's open implementation
 * (github.com/liviobisogni/quaternion-kalman-filter) and the model as restated by Dang and Suh,
 * Sensors 21(10), 2021 (PMC8156317).
 *
 * @param q continuous time process noise covariance matrix `Q` (9x9, a power spectral density),
 * or `null` to set it later through the property. The instance is kept, not copied.
 * @param a continuous-time system matrix `A` (9x9, units per second), or `null` to set it later
 * through the property. The instance is kept, not copied.
 * @throws IllegalArgumentException if provided q and a matrices are not 9x9.
 * @see "Kalman attitude filter" page (kalman-attitude.adoc, section "Process noise discretisation")
 * of the documentation site.
 */
class PreciseProcessNoiseCovarianceIntegrator(
    q: Matrix? = null,
    a: Matrix? = null
) : ProcessNoiseCovarianceIntegrator(q, a) {

    /**
     * Computes matrix exponential.
     */
    private val exponentialMatrixEstimator: ExponentialMatrixEstimator =
        ExponentialMatrixEstimator()

    /**
     * Van Loan block matrix, being reused for efficiency purposes.
     */
    private val vanLoan: Matrix = Matrix(BLOCK_SIZE, BLOCK_SIZE)

    /**
     * Exponential of [vanLoan], being reused for efficiency purposes.
     */
    private val expVanLoan: Matrix = Matrix(BLOCK_SIZE, BLOCK_SIZE)

    /**
     * Upper right block of the exponential (G).
     */
    private val g: Matrix = Matrix(N_ROWS, N_COLUMNS)

    /**
     * Lower right block of the exponential (F2), being the transposed of the state transition
     * matrix.
     */
    private val f2: Matrix = Matrix(N_ROWS, N_COLUMNS)

    /**
     * Transposed of [f2].
     */
    private val f2Transposed: Matrix = Matrix(N_ROWS, N_COLUMNS)

    /**
     * Integrated matrix before symmetrization.
     */
    private val qd: Matrix = Matrix(N_ROWS, N_COLUMNS)

    /**
     * Transposed of [a], being reused for efficiency purposes.
     */
    private val aTransposed: Matrix = Matrix(N_ROWS, N_COLUMNS)

    /**
     * Method implemented by this integrator: always [ProcessNoiseCovarianceMethod.PRECISE].
     */
    override val method: ProcessNoiseCovarianceMethod
        get() = ProcessNoiseCovarianceMethod.PRECISE

    /**
     * Computes the discrete process noise covariance exactly with Van Loan's method, for the
     * current [a] and [q], and symmetrises it to remove round-off asymmetry.
     *
     * @param timeIntervalSeconds time interval `dt` between the current and the previous sample,
     * in seconds. Zero gives a zero matrix.
     * @param result 9x9 instance where the discrete covariance is stored. The result is
     * symmetric.
     * @throws IllegalArgumentException if provided time interval is negative or result matrix is
     * not 9x9.
     * @throws IllegalStateException if [a] or [q] was not provided.
     */
    override fun integrate(timeIntervalSeconds: Double, result: Matrix) {
        val a = this.a
        val q = this.q
        check(a != null)
        check(q != null)
        require(result.rows == N_ROWS)
        require(result.columns == N_COLUMNS)
        require(timeIntervalSeconds >= 0.0)

        a.transpose(aTransposed)

        // M = [-A, Q; 0, A'] * dt
        vanLoan.initialize(0.0)
        for (i in 0 until N_ROWS) {
            for (j in 0 until N_COLUMNS) {
                vanLoan.setElementAt(i, j, -a.getElementAt(i, j) * timeIntervalSeconds)
                vanLoan.setElementAt(i, j + N_COLUMNS, q.getElementAt(i, j) * timeIntervalSeconds)
                vanLoan.setElementAt(
                    i + N_ROWS,
                    j + N_COLUMNS,
                    aTransposed.getElementAt(i, j) * timeIntervalSeconds
                )
            }
        }

        exponentialMatrixEstimator.exponential(vanLoan, expVanLoan)

        expVanLoan.getSubmatrix(0, N_COLUMNS, N_ROWS - 1, BLOCK_SIZE - 1, g)
        expVanLoan.getSubmatrix(N_ROWS, N_COLUMNS, BLOCK_SIZE - 1, BLOCK_SIZE - 1, f2)
        f2.transpose(f2Transposed)

        // Qd = F2' * G
        f2Transposed.multiply(g, qd)

        // remove round-off asymmetry: Qd = (Qd + Qd') / 2
        for (i in 0 until N_ROWS) {
            for (j in 0 until N_COLUMNS) {
                result.setElementAt(i, j, 0.5 * (qd.getElementAt(i, j) + qd.getElementAt(j, i)))
            }
        }
    }

    /**
     * Constants of the precise process noise covariance integrator, such as the size of the Van
     * Loan block matrix.
     */
    private companion object {
        /**
         * Size of Van Loan block matrix.
         */
        const val BLOCK_SIZE = 2 * N_ROWS
    }
}
