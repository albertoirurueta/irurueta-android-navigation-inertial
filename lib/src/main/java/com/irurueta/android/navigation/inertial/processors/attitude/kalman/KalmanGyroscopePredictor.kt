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
import com.irurueta.algebra.Utils
import com.irurueta.android.navigation.inertial.processors.attitude.PhiMatrixMethod
import com.irurueta.android.navigation.inertial.processors.attitude.ProcessNoiseCovarianceMethod
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import com.irurueta.navigation.inertial.calibration.AngularSpeedTriad
import com.irurueta.navigation.inertial.calibration.gyroscope.QuaternionStepIntegrator
import com.irurueta.navigation.inertial.calibration.gyroscope.QuaternionStepIntegratorType
import com.irurueta.navigation.inertial.calibration.gyroscope.SuhQuaternionStepIntegrator
import com.irurueta.navigation.inertial.calibration.gyroscope.TrawnyQuaternionStepIntegrator
import com.irurueta.navigation.inertial.calibration.gyroscope.YuanQuaternionStepIntegrator

/**
 * Predicts next Kalman filter state based on current gyroscope measurement.
 *
 * This is the time update of the error-state filter. The nominal attitude `q` (body to local NED,
 * Hamilton) is propagated with a quaternion step integrator (Runge-Kutta by default), which for a
 * body-frame angular speed multiplies on the right, `q_new = q * dq_body` (Groves, eq. 5.7). The
 * 9 element error state `x = [q_e; b_g; b_a]` (attitude error vector, gyroscope bias and
 * accelerometer bias) and its covariance are propagated with
 * `x <- Phi * x`, `P <- Phi * P * Phi' + Qd`, where `Phi = exp(A * dt)` and
 * `A = [-[w]x, -I/2, 0; 0, 0, 0; 0, 0, 0]` (`w` being the angular speed in NED, [nedBodyAngularSpeedTriad]).
 *
 * The continuous process noise is `Qc = diag(psd / 4 * I3, qbg * I3, qba * I3)` where `psd` is
 * [gyroscopeNoisePsd] in (rad/s)^2/Hz, and `qbg` ([gyroscopeBiasNoisePsd], (rad/s)^2/s) and `qba`
 * ([accelerometerBiasNoisePsd], (m/s^2)^2/s) are the random walks of the biases, which keep the
 * bias states from freezing. They have different units, so they are separate settings. It is a
 * power spectral density, so it is never divided by `dt`: the
 * discrete covariance `Qd` is obtained by integrating it over the interval ([timeIntervalSeconds]),
 * which is `Qc * dt` for small intervals, so the filter behaves the same at 50 Hz and at 500 Hz.
 * A zero, negative or non finite interval makes the prediction a no-op.
 *
 * Time update of Suh (2010): system matrix `A` eq. post-9, continuous process noise `Qc` eq.
 * post-10 / pre-11, exact `Phi` and `Qd` eq. post-15 (the defaults, [PhiMatrixMethod.PRECISE] and
 * [ProcessNoiseCovarianceMethod.PRECISE]; the approximate `Qd` of eq. 16b is used only with
 * [ProcessNoiseCovarianceMethod.BETTER]), state and covariance prediction eqs. 17a, 17b, and the
 * third-order quaternion integration of eq. 18 when [quaternionStepIntegratorType] is `SUH`.
 * Equation numbers as cited by L. Bisogni's open implementation
 * (github.com/liviobisogni/quaternion-kalman-filter) and the model as restated by Dang and Suh,
 * Sensors 21(10), 2021 (PMC8156317). The default noise values are library choices validated by
 * the simulation scenarios; neither reference gives device-independent values.
 *
 * Usage, on every sample: the owner sets the inputs ([nedBodyAngularSpeedTriad],
 * [timeIntervalSeconds], [previousBodyQ], [kalmanStatePrePredicted] and
 * [kalmanErrorCovPrePredicted]), calls [predict] and reads [predictedBodyQ],
 * [kalmanStatePostPredicted] and [kalmanErrorCovPostPredicted]. The matrices are reused, so no
 * allocation is done per sample and instances are not thread-safe.
 *
 * @param phiMatrixMethod method to compute the state transition matrix `Phi`. Defaults to
 * [PhiMatrixMethod.PRECISE] (matrix exponential).
 * @param processNoiseCovarianceMethod method to discretise the process noise into `Qd`.
 * Defaults to [ProcessNoiseCovarianceMethod.PRECISE] (Van Loan).
 * @param quaternionStepIntegratorType upstream integrator used to propagate the nominal
 * attitude. Defaults to Runge-Kutta; `SUH` is not recommended (it makes the attitude drift at
 * low sample rates).
 * @property gyroscopeNoisePsd power spectral density of the gyroscope white noise, in
 * (rad/s)^2/Hz (equivalently rad^2/s). A larger value makes the attitude uncertainty grow
 * faster between corrections, so the filter follows the accelerometer and the magnetometer
 * more. Defaults to [DEFAULT_GYROSCOPE_NOISE_PSD]. It is not validated.
 * @property gyroscopeBiasNoisePsd PSD of the gyroscope bias random walk expressed in
 * (rad/s)^2/s. The standard deviation of the bias change after `t` seconds is `sqrt(psd * t)`.
 * Defaults to [DEFAULT_GYROSCOPE_BIAS_NOISE_PSD].
 * @property accelerometerBiasNoisePsd PSD of the accelerometer bias random walk expressed in
 * (m/s^2)^2/s. Defaults to [DEFAULT_ACCELEROMETER_BIAS_NOISE_PSD].
 * @throws IllegalArgumentException if the gyroscope or accelerometer bias PSD is negative or not
 * finite.
 * @see "Kalman attitude filter" page (kalman-attitude.adoc, section "1. Prediction") of the
 * documentation site.
 */
class KalmanGyroscopePredictor(
    phiMatrixMethod: PhiMatrixMethod = PhiMatrixMethod.PRECISE,
    processNoiseCovarianceMethod: ProcessNoiseCovarianceMethod = ProcessNoiseCovarianceMethod.PRECISE,
    quaternionStepIntegratorType: QuaternionStepIntegratorType = QuaternionStepIntegratorType.RUNGE_KUTTA,
    val gyroscopeNoisePsd: Double = DEFAULT_GYROSCOPE_NOISE_PSD,
    val gyroscopeBiasNoisePsd: Double = DEFAULT_GYROSCOPE_BIAS_NOISE_PSD,
    val accelerometerBiasNoisePsd: Double = DEFAULT_ACCELEROMETER_BIAS_NOISE_PSD
) {
    /**
     * Angular speed of the current sample (input): body frame with NED axes, radians per second
     * (rad/s), already compensated for bias. Setting it copies the values of the provided triad
     * into the internal one.
     */
    var nedBodyAngularSpeedTriad: AngularSpeedTriad = AngularSpeedTriad()
        set(value) {
            field.copyFrom(value)
        }

    /**
     * Time elapsed between the previous and the current sample (input), in seconds. It is the
     * step of the attitude integration and of the discretisation of the process noise. Zero
     * (default) or a non finite value makes [predict] a no-op.
     *
     * @throws IllegalArgumentException if provided value is negative or NaN.
     */
    var timeIntervalSeconds: Double = 0.0
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value >= 0.0)
            field = value
        }

    /**
     * Nominal attitude before the prediction (input): body-to-navigation (local NED) Hamilton
     * quaternion, so that a vector in body coordinates is rotated to NED as
     * `pn = previousBodyQ * pb`. Setting it copies the values of the provided quaternion into the
     * internal one.
     */
    var previousBodyQ : Quaternion = Quaternion()
        set(value) {
            field.fromQuaternion(value)
        }

    /**
     * Nominal attitude after the prediction (output of [predict]): body-to-navigation (local
     * NED) Hamilton quaternion, `predictedBodyQ = previousBodyQ * dq_body`, so that
     * `pn = predictedBodyQ * pb`. Updated in place.
     */
    val predictedBodyQ: Quaternion = Quaternion()

    /**
     * Continuous-time power spectral density (PSD) matrix of the gyroscope white noise,
     * expressed in (rad/s)^2 / Hz (rad^2/s). It is a diagonal matrix with [gyroscopeNoisePsd] on
     * its diagonal.
     * It is a continuous-time quantity: it is not divided by the time interval. The
     * discrete-time covariance is obtained by integrating the continuous-time process noise
     * over the time interval, which yields Q_d = Q_c * dt for small intervals.
     * The matrix is rebuilt by every effective [predict]; until then, and after [reset], it is
     * the identity.
     */
    val rg: Matrix =
        Matrix.identity(AngularSpeedTriad.COMPONENTS, AngularSpeedTriad.COMPONENTS)

    /**
     * Continuous time process noise covariance matrix (9x9)
     * `Qc = diag(gyroscopeNoisePsd / 4 * I3, qbg, qba)` of the error state. It is rebuilt by
     * every effective [predict]; until then, and after [reset], it is zero.
     */
    val q: Matrix =
        Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, KALMAN_FILTER_DYNAMIC_PARAMETERS)

    /**
     * Continuous time noise matrix (3x3) of the gyroscope bias random walk:
     * [gyroscopeBiasNoisePsd] on the diagonal, in (rad/s)^2/s. It keeps the gyroscope bias state
     * from freezing.
     */
    val qbg: Matrix =
        Matrix.identity(AngularSpeedTriad.COMPONENTS, AngularSpeedTriad.COMPONENTS)

    /**
     * Continuous time noise matrix (3x3) of the accelerometer bias random walk:
     * [accelerometerBiasNoisePsd] on the diagonal, in (m/s^2)^2/s. It keeps the accelerometer
     * bias state from freezing.
     */
    val qba: Matrix =
        Matrix.identity(AccelerationTriad.COMPONENTS, AccelerationTriad.COMPONENTS)

    // x_hat__prev_prev
    /**
     * Error state before the prediction (9x1, input) `x = [q_e; b_g; b_a]`: attitude error (half
     * the rotation angle error, dimensionless), gyroscope bias (rad/s) and accelerometer bias
     * (m/s^2). Setting it copies the values of the provided matrix into the internal one.
     *
     * @throws IllegalArgumentException if provided matrix is not 9x1.
     */
    var kalmanStatePrePredicted = Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, 1)
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value.rows == KALMAN_FILTER_DYNAMIC_PARAMETERS)
            require(value.columns == 1)
            field.copyFrom(value)
        }

    // x_hat__next_prev
    /**
     * Error state after the prediction (9x1, output of [predict]): `Phi * x`. Updated in place.
     */
    val kalmanStatePostPredicted = Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, 1)

    /**
     * Error covariance `P` of the error state before the prediction (9x9, input). Setting it
     * copies the values of the provided matrix into the internal one.
     *
     * @throws IllegalArgumentException if provided matrix is not 9x9.
     */
    var kalmanErrorCovPrePredicted =
        Matrix(
            KALMAN_FILTER_DYNAMIC_PARAMETERS,
            KALMAN_FILTER_DYNAMIC_PARAMETERS
        )
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value.rows == KALMAN_FILTER_DYNAMIC_PARAMETERS)
            require(value.columns == KALMAN_FILTER_DYNAMIC_PARAMETERS)
            field.copyFrom(value)
        }

    /**
     * Error covariance after the prediction (9x9, output of [predict]):
     * `Phi * P * Phi' + Qd`. Updated in place.
     */
    val kalmanErrorCovPostPredicted =
        Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, KALMAN_FILTER_DYNAMIC_PARAMETERS)

    /**
     * Contains previous gyroscope data expressed in NED coordinates respect to body.
     */
    private val previousNedBoyAngularSpeedTriad: AngularSpeedTriad = AngularSpeedTriad()

    /**
     * Integrates angular speed measurements to compute predicted quaternion variation.
     */
    private val quaternionStepIntegrator: QuaternionStepIntegrator by lazy {
        createQuaternionStepIntegratorType(quaternionStepIntegratorType)
    }

    /**
     * NED angular speed represented as a matrix.
     */
    private val angularSpeedMatrix: Matrix = Matrix(AngularSpeedTriad.COMPONENTS, 1)

    /**
     * Skew matrix of angular speed.
     */
    private val angularSpeedSkewMatrix: Matrix =
        Matrix(AngularSpeedTriad.COMPONENTS, AngularSpeedTriad.COMPONENTS)

    /**
     * Process equation matrix relating previous and predicted state in a time continuous space.
     */
    private val a: Matrix =
        Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, KALMAN_FILTER_DYNAMIC_PARAMETERS)

    /**
     * 3x3 identity matrix.
     */
    private val identity3: Matrix =
        Matrix.identity(AngularSpeedTriad.COMPONENTS, AngularSpeedTriad.COMPONENTS)

    /**
     * Computes matrix that relates previous and predicted Kalman filter state.
     */
    private val phiMatrixEstimator: PhiMatrixEstimator =
        PhiMatrixEstimator.create(method = phiMatrixMethod)

    /**
     * Matrix relating previous and predicted state when time sampling.
     */
    private val phi: Matrix =
        Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, KALMAN_FILTER_DYNAMIC_PARAMETERS)

    /**
     * Integrates continuous time process noise covariance matrix.
     */
    private val processNoiseCovarianceIntegrator: ProcessNoiseCovarianceIntegrator =
        ProcessNoiseCovarianceIntegrator.create(method = processNoiseCovarianceMethod)

    /**
     * Discrete-time process Noise covariance matrix.
     */
    private val qd: Matrix =
        Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, KALMAN_FILTER_DYNAMIC_PARAMETERS)

    /**
     * Transposed of [phi].
     */
    private val phiTransposed =
        Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, KALMAN_FILTER_DYNAMIC_PARAMETERS)

    init {
        require(gyroscopeBiasNoisePsd >= 0.0 && gyroscopeBiasNoisePsd.isFinite())
        require(accelerometerBiasNoisePsd >= 0.0 && accelerometerBiasNoisePsd.isFinite())
        qbg.multiplyByScalar(gyroscopeBiasNoisePsd)
        qba.multiplyByScalar(accelerometerBiasNoisePsd)
    }

    /**
     * Resets the predictor to its initial state: zero time interval, error state and
     * covariances, identity attitudes, zero previous angular speed and the noise matrices of the
     * construction settings. The current angular speed input is kept.
     */
    fun reset() {
        timeIntervalSeconds = 0.0

        Matrix.identity(rg)
        q.initialize(0.0)
        qbg.initialize(0.0)
        qba.initialize(0.0)

        // set small values for bias matrices in continuous time process noise covariance matrix
        // to avoid bias components being stuck at a given value
        Matrix.identity(qbg)
        qbg.multiplyByScalar(gyroscopeBiasNoisePsd)
        Matrix.identity(qba)
        qba.multiplyByScalar(accelerometerBiasNoisePsd)

        // reset Kalman filter matrices
        kalmanStatePrePredicted.initialize(0.0)
        kalmanStatePostPredicted.initialize(0.0)

        kalmanErrorCovPrePredicted.initialize(0.0)
        kalmanErrorCovPostPredicted.initialize(0.0)

        // reset previous attitude estimation
        previousBodyQ.a = 1.0
        previousBodyQ.b = 0.0
        previousBodyQ.c = 0.0
        previousBodyQ.d = 0.0

        predictedBodyQ.fromQuaternion(previousBodyQ)

        // reset previous gyroscope measurement
        previousNedBoyAngularSpeedTriad.setValueCoordinates(0.0, 0.0, 0.0)
    }

    /**
     * Predicts expected orientation, orientation error, gyroscope and accelerometer biases using
     * current gyroscope measurements and current orientation estimation.
     *
     * State and covariance prediction, Suh (2010) eqs. 17a, 17b: `x <- Phi * x`,
     * `P <- Phi * P * Phi' + Qd`.
     *
     * The discrete-time process noise is obtained by integrating the continuous-time process
     * noise over [timeIntervalSeconds] (Q_d = Q_c * dt for the gyroscope noise PSD, so that the
     * orientation error covariance grows by 1/4 * [gyroscopeNoisePsd] * dt on each step).
     *
     * If [timeIntervalSeconds] is not strictly positive (or not finite), no time has elapsed and
     * the prediction is a no-op: predicted attitude, state and covariance are copies of their
     * previous values. The current gyroscope measurement is still stored as the previous one of
     * the next step.
     *
     * @throws com.irurueta.geometry.RotationException if the quaternion step integrator fails
     * numerically.
     * @throws com.irurueta.algebra.AlgebraException if the matrix exponential of the state
     * transition matrix or of the process noise integration fails numerically.
     */
    fun predict() {
        if (!(timeIntervalSeconds > 0.0) || !timeIntervalSeconds.isFinite()) {
            predictedBodyQ.fromQuaternion(previousBodyQ)
            kalmanStatePostPredicted.copyFrom(kalmanStatePrePredicted)
            kalmanErrorCovPostPredicted.copyFrom(kalmanErrorCovPrePredicted)
            previousNedBoyAngularSpeedTriad.copyFrom(nedBodyAngularSpeedTriad)
            return
        }

        // Propagate quaternion using a step integrator
        val previousWx = previousNedBoyAngularSpeedTriad.valueX
        val previousWy = previousNedBoyAngularSpeedTriad.valueY
        val previousWz = previousNedBoyAngularSpeedTriad.valueZ
        val currentWx = nedBodyAngularSpeedTriad.valueX
        val currentWy = nedBodyAngularSpeedTriad.valueY
        val currentWz = nedBodyAngularSpeedTriad.valueZ
        quaternionStepIntegrator.integrate(
            previousBodyQ,
            previousWx,
            previousWy,
            previousWz,
            currentWx,
            currentWy,
            currentWz,
            timeIntervalSeconds,
            predictedBodyQ
        )

        // Compute the state transition matrix Φ and the discrete-time process noise covariance
        computePhiAndNoiseCovarianceMatrices()

        // project the state ahead
        phi.multiply(kalmanStatePrePredicted, kalmanStatePostPredicted)

        // Project the state covariance matrix ahead (P__next_prev)
        // kalmanTemp1 = Phi * P(k)
        phi.multiply(kalmanErrorCovPrePredicted, kalmanErrorCovPostPredicted)
        // P'(k) =  kalmanTemp1 * Phi' + Qd
        phi.transpose(phiTransposed)
        kalmanErrorCovPostPredicted.multiply(phiTransposed)
        kalmanErrorCovPostPredicted.add(qd)

        previousNedBoyAngularSpeedTriad.copyFrom(nedBodyAngularSpeedTriad)
    }

    /**
     * Compute the state transition matrix Φ and the discrete-time process noise covariance.
     */
    private fun computePhiAndNoiseCovarianceMatrices() {
        computeProcessEquationMatrix()
        computePhiMatrix()
        computeProcessNoiseCovarianceMatrix()
    }

    /**
     * Computes process equation matrix defining the differential equation system:
     * d(x(f))/dt = A*x(t) + w, with `A = [-[w]x, -I/2, 0; 0, 0, 0; 0, 0, 0]` (Suh (2010) eq.
     * post-9).
     */
    private fun computeProcessEquationMatrix() {
        nedBodyAngularSpeedTriad.getValuesAsMatrix(angularSpeedMatrix)
        Utils.skewMatrix(angularSpeedMatrix, angularSpeedSkewMatrix)
        angularSpeedSkewMatrix.multiplyByScalar(-1.0)

        a.initialize(0.0)
        a.setSubmatrix(0, 0, 2, 2, angularSpeedSkewMatrix)

        Matrix.identity(identity3)
        identity3.multiplyByScalar(-0.5)
        a.setSubmatrix(0, 3, 2, 5, identity3)
    }

    /**
     * Computes the state transition matrix Φ that relates previous and predicted Kalman filter
     * state over [timeIntervalSeconds], by estimating it from the continuous-time process
     * equation matrix [a] with the configured [phiMatrixEstimator].
     * Kalman filter state contains:
     * - error of orientation quaternion respect to Earth (in local navigation system expressed in
     * NED coordinates), 3x1 vector.
     * - bias of gyroscope respect to body expressed in NED coordinates. 3x1 vector.
     * - bias of accelerometer respect to body expressed in NED coordinates. 3x1 vector.
     */
    private fun computePhiMatrix() {
        phiMatrixEstimator.a = a
        phiMatrixEstimator.estimate(timeIntervalSeconds, phi)
    }

    /**
     * Computes the discrete-time process noise covariance matrix by integrating the
     * continuous-time process noise covariance [q] over the time interval.
     * `Qc = diag(psd / 4 * I3, qbg * I3, qba * I3)` is Suh (2010) eq. post-10 / pre-11; the
     * integration is eq. post-15 (exact, default) or eq. 16b (approximate).
     */
    private fun computeProcessNoiseCovarianceMatrix() {
        updateCovarianceMeasurementMatrix()

        q.initialize(0.0)
        q.setSubmatrix(0, 0, 2, 2, rg)
        q.multiplyByScalar(0.25)
        q.setSubmatrix(3, 3, 5, 5, qbg)
        q.setSubmatrix(6, 6, 8, 8, qba)

        processNoiseCovarianceIntegrator.a = a
        processNoiseCovarianceIntegrator.q = q
        processNoiseCovarianceIntegrator.integrate(timeIntervalSeconds, qd)
    }

    /**
     * Updates [rg] as a continuous-time PSD matrix. It must not be divided by the time interval,
     * since the integrator already scales it by dt.
     */
    private fun updateCovarianceMeasurementMatrix() {
        Matrix.identity(rg)
        rg.multiplyByScalar(gyroscopeNoisePsd)
    }

    /**
     * Creates a quaternion step integrator to integrate angular speed measurements to predict
     * a new orientation when new gyroscope measurements arrive.
     *
     * @param type type of step integrator to create.
     * @return created quaternion step integrator.
     */
    private fun createQuaternionStepIntegratorType(type: QuaternionStepIntegratorType): QuaternionStepIntegrator {
        return when (type) {
            QuaternionStepIntegratorType.SUH -> SuhQuaternionStepIntegrator()
            QuaternionStepIntegratorType.TRAWNY -> TrawnyQuaternionStepIntegrator()
            QuaternionStepIntegratorType.YUAN -> YuanQuaternionStepIntegrator()
            QuaternionStepIntegratorType.EULER_METHOD -> QuaternionStepIntegrator.create(
                QuaternionStepIntegratorType.EULER_METHOD
            )
            QuaternionStepIntegratorType.MID_POINT -> QuaternionStepIntegrator.create(
                QuaternionStepIntegratorType.MID_POINT
            )
            QuaternionStepIntegratorType.RUNGE_KUTTA -> QuaternionStepIntegrator.create(
                QuaternionStepIntegratorType.RUNGE_KUTTA
            )
        }
    }

    /**
     * Constants of the gyroscope predictor: the dynamic parameters of the Kalman filter state and
     * the default gyroscope and bias noise levels.
     */
    companion object {
        /**
         * Kalman filter's number of dynamic parameters.
         * Filter state contains:
         * - error of orientation quaternion respect to Earth (in local navigation system expressed
         * in NED coordinates). Because error is small, real value is assumed to be 1, and only 3
         * axis components are store.
         * - bias of gyroscope respect to body expressed in NED coordinates. 3x1 vector
         * - bias of accelerometer respect to body expressed in NED coordinates. 3x1 vector.
         */
        private const val KALMAN_FILTER_DYNAMIC_PARAMETERS = 9

        /**
         * Default variance of the gyroscope output per Hz (or variance at 1 Hz).
         * This is equivalent to the gyroscope PSD (Power Spectral Density) that can be
         * obtained during calibration or with noise estimators.
         * This is a typical value that can be used for non-calibrated devices.
         * This is expressed as (rad/s)^2 / Hz or rad^2/s (1e-7, a noise density of about
         * 3.2e-4 rad/s/√Hz).
         */
        const val DEFAULT_GYROSCOPE_NOISE_PSD = 1e-7

        /**
         * Default PSD of the gyroscope bias random walk expressed in (rad/s)^2/s: the bias is
         * allowed to change 1e-4 rad/s (0.006 degrees/s) in one second and 1e-3 rad/s in 100
         * seconds, which follows the thermal drift of a phone gyroscope without letting the
         * bias follow the accelerometer noise.
         */
        const val DEFAULT_GYROSCOPE_BIAS_NOISE_PSD = 1e-8

        /**
         * Default PSD of the accelerometer bias random walk expressed in (m/s^2)^2/s: the bias
         * is allowed to change 1e-4 m/s^2 in one second.
         */
        const val DEFAULT_ACCELEROMETER_BIAS_NOISE_PSD = 1e-8
    }
}