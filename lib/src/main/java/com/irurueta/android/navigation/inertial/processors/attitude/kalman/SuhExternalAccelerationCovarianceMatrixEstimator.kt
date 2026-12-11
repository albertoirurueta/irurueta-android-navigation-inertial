/*
 * Copyright (C) 2025 Alberto Irurueta Carro (alberto@irurueta.com)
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

import com.irurueta.algebra.AlgebraException
import com.irurueta.algebra.Matrix
import com.irurueta.algebra.SingularValueDecomposer
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import kotlin.math.max

/**
 * Estimates external acceleration covariance matrix using Suh's method.
 *
 * Suh's method keeps the last [SUH_M1] accelerometer residuals and their covariance, and
 * decomposes that covariance in singular values. Each singular value is compared with the
 * projection of the partial residual covariance on its singular vector, over the last
 * [SUH_M2] + 1 samples. When the difference exceeds [SUH_GAMMA] for any sample, external
 * acceleration is assumed to be present and the external acceleration covariance matrix [qab] is
 * built from the singular vectors weighted by the positive differences. Otherwise [qab] is zero.
 *
 * The windows are counted in samples, so they are shorter in time at higher sample rates (60 ms at
 * 50 Hz, 6 ms at 500 Hz). They only decide how quickly an external acceleration is detected; the
 * rate at which the accelerometer corrects the attitude does not depend on them, because
 * [KalmanAccelerometerCorrector] scales the whole measurement covariance (this estimate included)
 * with the sample rate. The slow translation scenario of the simulation tests asserts the same
 * error bound at 50, 200 and 500 Hz. Bisogni's implementation runs its synthetic data at 200 Hz,
 * where the windows last 15 ms ([SUH_M1]) and 10 ms ([SUH_M2]); that is the reference rate of the
 * implementation, since the rate used in the paper itself is not known.
 *
 * Suh (2010) eqs. 30, post-32, pre-34, 34 and 35 (residual covariance `U`, predicted variance
 * `μ_i`, mode test and `Qab`), with `M_1 = 3`, `M_2 = 2` and `γ = 0.1` of eq. 36. The structure is
 * the same as Bisogni's `estimateExtAccCov_Suh.m` / `computeAccMode.m`, with one equivalent
 * difference: this class takes the singular value decomposition of `U`, while Bisogni uses an
 * eigen-decomposition (`eig`). `U` is symmetric positive semidefinite, so its singular values are
 * its eigenvalues and its singular vectors are eigenvectors; only their order differs, and each
 * `λ_i` stays paired with its own `u_i`, so `Qab` and the mode test are the same.
 *
 * Reference: Y. S. Suh, "Orientation estimation using a quaternion-based indirect Kalman filter
 * with adaptive estimation of external acceleration", IEEE Trans. Instrum. Meas., 59(12), 2010.
 * Equation numbers as cited by L. Bisogni's open implementation
 * (github.com/liviobisogni/quaternion-kalman-filter) and the model as restated by Dang and Suh,
 * Sensors 21(10), 2021 (PMC8156317).
 *
 * @param accelerometerNoiseStandardDeviation standard deviation of the accelerometer noise of
 * one sample, in m/s^2. Defaults to 0.015 m/s^2.
 * @see "Kalman attitude filter" page (kalman-attitude.adoc, section "2. Accelerometer correction")
 * of the documentation site.
 */
class SuhExternalAccelerationCovarianceMatrixEstimator(
    accelerometerNoiseStandardDeviation: Double = DEFAULT_ACCELEROMETER_NOISE_STANDARD_DEVIATION
) : ExternalAccelerationCovarianceMatrixEstimator(accelerometerNoiseStandardDeviation) {
    // ra
    /**
     * Last [SUH_M1] accelerometer residuals (3x3, input), one per column with the most recent in
     * the first column: body frame with NED axes, m/s^2. The owner shifts the columns and writes
     * the new residual before calling [estimate]. Setting it copies the values of the provided
     * matrix into the internal one.
     *
     * @throws IllegalArgumentException if provided matrix is not 3x3.
     */
    var accelerometerResiduals = Matrix(AccelerationTriad.COMPONENTS, SUH_M1)
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value.rows == AccelerationTriad.COMPONENTS)
            require(value.columns == SUH_M1)
            field.copyFrom(value)
        }

    // ra'
    /**
     * Transposed of [accelerometerResiduals].
     */
    private val accelerometerResidualsTransposed = Matrix(SUH_M1, AccelerationTriad.COMPONENTS)

    // temp
    /**
     * Temporary value containing scaled product of ra * ra', which is equivalent to the
     * covariance matrix of [accelerometerResiduals].
     */
    private val accelerometerU = Matrix(AccelerationTriad.COMPONENTS, AccelerationTriad.COMPONENTS)

    // lambda
    /**
     * Singular values of [accelerometerU] (one row per axis) of the current and the [SUH_M2]
     * previous calls, most recent in the first column.
     */
    private val accelerometerLambda = Matrix(AccelerationTriad.COMPONENTS, SUH_M2 + 1)

    /**
     * Predicted residual variances `μ_i` along each singular vector (one row per axis) of the
     * current and the [SUH_M2] previous calls, most recent in the first column.
     */
    private val accelerometerMu = Matrix(AccelerationTriad.COMPONENTS, SUH_M2 + 1)

    /**
     * Decomposes [accelerometerU] in singular values.
     */
    private val singularValueDecomposer = SingularValueDecomposer()

    /**
     * Transposed right singular vectors.
     */
    private val vTransposed = Matrix(AccelerationTriad.COMPONENTS, AccelerationTriad.COMPONENTS)

    /**
     * Contains one right singular vector of [accelerometerMu].
     */
    private val u = Matrix(AccelerationTriad.COMPONENTS, 1)

    /**
     * Transposed of [u].
     */
    private val uTransposed = Matrix(1, AccelerationTriad.COMPONENTS)

    /**
     * Temporary value to compute [accelerometerMu].
     */
    private val accelerometerMuTmp3 = Matrix(1, AccelerationTriad.COMPONENTS)

    /**
     * Temporary value to compute [accelerometerMu].
     */
    private val accelerometerMuTmp4 = Matrix(1, 1)

    /**
     * Temporary value to estimate [qab].
     */
    private val qabTemp = Matrix(AccelerationTriad.COMPONENTS, AccelerationTriad.COMPONENTS)

    /**
     * Clears the stored accelerometer residuals, so that the residuals of a previous motion do
     * not trigger a detection after the filter is reset. The stored history of singular values
     * and predicted variances is overwritten by the following calls to [estimate].
     */
    fun reset() {
        accelerometerResiduals.initialize(0.0)
    }

    /**
     * Estimates [qab] with Suh's method from [accelerometerResiduals] and the predicted residual
     * covariance: computes the covariance `U` of the stored residuals and its singular values
     * `λ_i` and vectors `u_i`, compares each `λ_i` with the predicted variance
     * `μ_i = u_i'·(H_a·P⁻·H_a' + R_a)·u_i`, and, when `λ_i - μ_i` reaches the threshold for any
     * axis in the current or the two previous calls, sets
     * `Qab = Σ max(λ_i - μ_i, 0)·u_i·u_i'`. Otherwise `Qab` is zero. Suh (2010) eqs. 30, post-32,
     * pre-34, 34 and 35 (as cited by Bisogni's implementation).
     *
     * @throws com.irurueta.algebra.AlgebraException if there are numerical errors or instabilities.
     */
    @Throws(AlgebraException::class)
    override fun estimate() {
        // ra
        accelerometerResiduals.transpose(accelerometerResidualsTransposed)

        // ra * ra'
        accelerometerResiduals.multiply(accelerometerResidualsTransposed, accelerometerU)
        // U = 1 / M1 * (ra * ra')
        accelerometerU.multiplyByScalar(1.0 / SUH_M1)

        circularShiftByOneColumn(
            accelerometerLambda
        )
        circularShiftByOneColumn(
            accelerometerMu
        )

        singularValueDecomposer.inputMatrix = accelerometerU
        singularValueDecomposer.decompose()

        val singularValues = singularValueDecomposer.singularValues
        accelerometerLambda.setSubmatrix(0, 0, 2, 0, singularValues)

        // u = v
        val v = singularValueDecomposer.v
        v.transpose(vTransposed)

        /*
            for i = 1:3 % NB: k = 1 is the most recent sample, whereas k = (M_2 + 1) is the oldest one
                mu(i,1) = u(:,i)' * (H_a * P__next_prev * H_a' + R_a) * u(:,i);
            end
         */
        computePartialAccelerometerResidualCovarianceMatrix()

        // one predicted variance per axis (singular vector), written in the first column; the
        // loop runs over the axes, not over the SUH_M2 + 1 columns of the history
        for (i in 0 until AccelerationTriad.COMPONENTS) {
            v.getSubmatrix(0, i, AccelerationTriad.COMPONENTS - 1, i, u)
            u.transpose(uTransposed)

            //first column (k = 0) of accelerometerMu contains most recent sample, whereas
            // k = SUH_M2 is the oldest one
            uTransposed.multiply(partialAccelerometerResidualCovarianceMatrix, accelerometerMuTmp3)
            // accelerometerMuTmp4 is 1x1
            accelerometerMuTmp3.multiply(u, accelerometerMuTmp4)

            accelerometerMu.setElementAt(i, 0, accelerometerMuTmp4.getElementAtIndex(0))
        }

        // Compute acceleration mode (it is able to detect external acceleration)
        when (computeAccelerationMode()) {
            AccelerationMode.EXTERNAL_ACCELERATION_MODE -> {
                qab.initialize(0.0)
                for (i in 0 until AccelerationTriad.COMPONENTS) {
                    val scale = max(
                        accelerometerLambda.getElementAt(i, 0) - accelerometerMu.getElementAt(i, 0),
                        0.0
                    )

                    v.getSubmatrix(0, i, AccelerationTriad.COMPONENTS - 1, i, u)
                    u.transpose(uTransposed)

                    u.multiply(uTransposed, qabTemp)

                    qabTemp.multiplyByScalar(scale)

                    qab.add(qabTemp)
                }
            }

            AccelerationMode.NO_EXTERNAL_ACCELERATION_MODE -> {
                qab.initialize(0.0)
            }
        }
    }

    /**
     * Computes acceleration mode depending on whether external acceleration is detected or not.
     *
     * @return acceleration mode.
     */
    private fun computeAccelerationMode(): AccelerationMode {
        for (j in SUH_M2 downTo 0) {
            var maxTemp = -Double.MAX_VALUE
            for (i in 0 until AccelerationTriad.COMPONENTS) {
                maxTemp = max(
                    accelerometerLambda.getElementAt(i, j) - accelerometerMu.getElementAt(i, j),
                    maxTemp
                )
            }
            if (maxTemp >= SUH_GAMMA) {
                // external acceleration detected
                return AccelerationMode.EXTERNAL_ACCELERATION_MODE
            }
        }

        // no external acceleration detected
        return AccelerationMode.NO_EXTERNAL_ACCELERATION_MODE
    }

    /**
     * Indicates acceleration mode.
     */
    private enum class AccelerationMode {
        /**
         * No external acceleration is detected.
         */
        NO_EXTERNAL_ACCELERATION_MODE,

        /**
         * External acceleration is detected.
         */
        EXTERNAL_ACCELERATION_MODE
    }

    /**
     * Constants of the Suh external acceleration covariance estimator: the default accelerometer
     * noise standard deviation and the parameters of Suh's adaptive method.
     */
    companion object {

        /**
         * Default standard deviation of the accelerometer noise of one sample, in m/s^2
         * (0.015 m/s^2).
         */
        const val DEFAULT_ACCELEROMETER_NOISE_STANDARD_DEVIATION = 0.015

        /**
         * Number of previous residuals being kept (`M_1` of Suh (2010) eq. 36).
         */
        private const val SUH_M1 = 3

        /**
         * Number of previous residuals being kept minus one (`M_2` of Suh (2010) eq. 36).
         */
        private const val SUH_M2 = 2

        /**
         * Threshold, in (m/s^2)^2, on the excess of a residual singular value over its predicted
         * variance above which external acceleration is detected (`γ` of Suh (2010) eq. 36).
         */
        private const val SUH_GAMMA = 0.1
    }
}