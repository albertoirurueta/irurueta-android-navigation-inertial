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

import android.hardware.SensorManager
import com.irurueta.algebra.Matrix
import com.irurueta.algebra.Utils
import com.irurueta.android.navigation.inertial.processors.attitude.ExternalAccelerationCovarianceMatrixEstimationMethod
import com.irurueta.android.navigation.inertial.processors.attitude.kalman.SabatiniExternalAccelerationCovarianceMatrixEstimator
import com.irurueta.android.navigation.inertial.processors.attitude.kalman.SuhExternalAccelerationCovarianceMatrixEstimator
import com.irurueta.geometry.Quaternion
import com.irurueta.geometry.Rotation3D
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import com.irurueta.navigation.inertial.calibration.AngularSpeedTriad
import kotlin.math.max
import kotlin.math.pow
import kotlin.math.sqrt

/**
 * Corrects Kalman state from accelerometer measurement.
 *
 * The accelerometer measures specific force. At rest the sensor reads the reaction to gravity,
 * which in local NED coordinates is `[0, 0, -g]` (Groves, eq. 5.100). The measurement model is
 * therefore `y_a = C * [0, 0, -g] + b_a + n_a + a_b`, where `C` converts from leveled NED
 * coordinates to body coordinates. The measurement is not negated, instead the reference vector
 * used to predict it is `[0, 0, -g]`.
 * The accelerometer noise standard deviation ([accelerometerNoiseStandardDeviation]) is used
 * both for this corrector's measurement covariance and for the external acceleration covariance
 * estimators (Suh and Sabatini), so a smaller value gives a larger Kalman gain.
 *
 * The error state is `x = [q_e; b_g; b_a]` and the observation matrix is
 * `H_a = [2 * [C * [0, 0, -g]']x, 0, I]`. The innovation is `z_a = y_a - C * [0, 0, -g]'`, with
 * covariance `S = H P H' + Ra + Qab` where `Ra = sigma_a^2 * I` and `Qab` is the estimated
 * external acceleration covariance. When the squared Mahalanobis distance `z_a' S^-1 z_a` exceeds
 * 11.34 (chi squared, 3 degrees of freedom, 99%) the measurement noise is inflated by
 * `distance / 11.34` (see [isAccelerometerNoiseMeasured] for measured noise), so slow external
 * accelerations that do not change the specific force norm are not learned as gyroscope bias.
 * Without a magnetometer set [restrictHeadingCorrection] so that the unobservable heading is never corrected. After the update the error quaternion is
 * injected in the nominal attitude and reset to zero (the covariance is updated in Joseph form).
 * The norm gate on the specific force (0.3 g by default) is applied by the caller
 * ([com.irurueta.android.navigation.inertial.processors.attitude.KalmanAbsoluteAttitudeProcessor]).
 *
 * Accelerometer measurement update, Suh (2010) eqs. 19a–19e (gain, residual, state, Joseph
 * covariance, `H_a` and `z_a`), with `C` of eq. 1 and the gravity reference of eq. post-3. The
 * injection that follows is eqs. 20a–20d. Equation numbers as cited by L. Bisogni's open
 * implementation (github.com/liviobisogni/quaternion-kalman-filter) and the model as restated by
 * Dang and Suh, Sensors 21(10), 2021 (PMC8156317). Deliberate difference: Suh (and Bisogni) use
 * the reference `[0, 0, +g]` with a measurement of the opposite sign; negating both the
 * measurement and the reference negates `z_a` and the attitude block of `H_a`, so the attitude
 * correction is identical and only the accelerometer-bias state changes sign. The noise defaults
 * are library choices validated by the simulation scenarios, not values of the paper; the gates,
 * the innovation inflation, the rate scaling (not below 1 when the gate inflates) and the
 * heading restriction are library additions.
 *
 * Usage, on every sample: the owner sets the inputs ([predictedBodyQ],
 * [nedBodyAccelerationTriad], [kalmanStatePostPredicted], [kalmanErrorCovPostPredicted],
 * [timeIntervalSeconds] and [gravityNorm]), calls [correct] and reads [bodyQ],
 * [kalmanStateAccelerometerCorrected], [kalmanErrorCovAccelerometerCorrected], [bg], [ba] and
 * [externalAcceleration]. The matrices are reused, so no allocation is done per sample and
 * instances are not thread-safe.
 *
 * @property externalAccelerationCovarianceMatrixEstimationMethod method used to estimate the
 * external acceleration covariance `Qab` (Suh by default, Sabatini, or none). It is fixed at
 * construction.
 * @see "Kalman attitude filter" page (kalman-attitude.adoc, section "2. Accelerometer correction")
 * of the documentation site.
 */
class KalmanAccelerometerCorrector(
    val externalAccelerationCovarianceMatrixEstimationMethod: ExternalAccelerationCovarianceMatrixEstimationMethod = DEFAULT_EXTERNAL_ACCELERATION_COVARIANCE_MATRIX_ESTIMATION_METHOD
) {
    /**
     * Standard deviation of the accelerometer noise, per axis, in m/s^2: that of one sample at
     * the reference rate of 50 Hz, since the measurement covariance `Ra = σ²·I` is scaled with
     * the sample rate (see [timeIntervalSeconds]). A smaller value gives a larger accelerometer
     * gain. Setting a different value rebuilds the external acceleration estimators, which
     * discards their history. Defaults to [DEFAULT_ACCELEROMETER_NOISE_STANDARD_DEVIATION].
     *
     * @throws IllegalArgumentException if provided value is negative or NaN.
     */
    var accelerometerNoiseStandardDeviation: Double = DEFAULT_ACCELEROMETER_NOISE_STANDARD_DEVIATION
        @Throws(IllegalArgumentException::class)
        set(value) {
            if (field != value) {
                require(value >= 0.0)
                Matrix.identity(ra)
                ra.multiplyByScalar(value.pow(2.0))
                suhQabEstimator = SuhExternalAccelerationCovarianceMatrixEstimator(value)
                sabatiniQabEstimator = SabatiniExternalAccelerationCovarianceMatrixEstimator(value)
            }
            field = value
        }

    /**
     * Time interval between this accelerometer sample and the previous one, expressed in
     * seconds. The measurement covariance is multiplied by
     * [REFERENCE_TIME_INTERVAL_SECONDS] / [timeIntervalSeconds], see [correct]; a factor below 1
     * (an interval longer than 20 ms) is not applied when the innovation gate inflates the
     * covariance of an inconsistent sample, so a gap does not give it more weight. Zero
     * (default) or a non finite value disables the scaling.
     *
     * @throws IllegalArgumentException if provided value is negative.
     */
    var timeIntervalSeconds: Double = 0.0
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(!(value < 0.0))
            field = value
        }

    /**
     * Indicates whether [accelerometerNoiseStandardDeviation] is the measured white noise of the
     * sensor, expressed for one sample at 50 Hz, and not a tuning value.
     *
     * White noise has a larger deviation per sample at higher rates (`σ = sqrt(S / Δt)`), so above
     * 50 Hz ordinary noise exceeds an innovation gate that uses the deviation at 50 Hz (about 76%
     * of the samples at 500 Hz). When true, a sample above 50 Hz is only taken as inconsistent if
     * its residual is not explained by the covariance scaled with the rate either. The inflation
     * of an inconsistent sample does not change, so a disturbance does not pull the attitude more
     * at higher rates.
     *
     * Keep it false (default) for a tuning value such as the default one: that second test would
     * let external accelerations below the scaled noise be read as tilt at high rates.
     */
    var isAccelerometerNoiseMeasured: Boolean = false

    /**
     * Indicates whether the correction must leave the heading untouched.
     *
     * The accelerometer measures the direction of gravity, so a rotation about that direction
     * (heading) and the gyroscope bias component along it are not observable. When no other sensor
     * (magnetometer) observes them, small residuals (prediction errors, tilt of the specific force
     * with respect to the body axes) leak into those directions through the covariance, which
     * produces spurious heading corrections and a drifting gyroscope bias estimate. When true, the
     * Kalman gain rows of the attitude error and of the gyroscope bias are projected onto the plane
     * perpendicular to the predicted specific force direction `u`, `K <- (I - u u^T) K`, so the
     * accelerometer only corrects roll, pitch and the gyroscope bias perpendicular to gravity. The
     * covariance is still updated in Joseph form, which is valid for any gain. Before the update
     * the uncertainty of those two unobservable directions is also removed from the predicted
     * covariance, so the reported heading variance is not meaningful in this mode.
     *
     * Defaults to `false`; the owner sets it to `true` when no magnetometer is used.
     */
    var restrictHeadingCorrection: Boolean = false

    /**
     * Expected norm of gravity (input), in m/s^2. The owner sets the norm at the device
     * location; it defaults to standard gravity ([EARTH_GRAVITY]).
     * Internally the reference vector used to predict the specific force is `[0, 0, -norm]`
     * in leveled NED coordinates.
     *
     * @throws IllegalArgumentException if provided value is negative.
     */
    var gravityNorm: Double = EARTH_GRAVITY
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value >= 0.0)
            field = value
            nedGravityMatrix.initialize(0.0)
            nedGravityMatrix.setElementAtIndex(2, -value)
        }

    /**
     * Contains predicted leveled local NED attitude respect to Earth for next step.
     * Converts from leveled NED local coordinates to body NED coordinates.
     */
    private val predictedNedQ : Quaternion = Quaternion()

    /**
     * Nominal attitude after the prediction (input): body-to-navigation (local NED) Hamilton
     * quaternion, so that a vector in body coordinates is rotated to NED as
     * `pn = predictedBodyQ * pb`.
     */
    var predictedBodyQ: Quaternion = Quaternion()
        set(value) {
            field.fromQuaternion(value)
        }

    // y_a = C*g  b_a + n_a + a_b
    /**
     * Measured specific force (input): body frame with NED axes, m/s^2, already compensated for
     * the bias Android reports or corrected with a calibration.
     */
    var nedBodyAccelerationTriad: AccelerationTriad = AccelerationTriad()
        set(value) {
            field.copyFrom(value)
        }

    /**
     * Error covariance `P⁻` after the prediction (9x9, input).
     *
     * @throws IllegalArgumentException if provided matrix is not 9x9.
     */
    var kalmanErrorCovPostPredicted =
        Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, KALMAN_FILTER_DYNAMIC_PARAMETERS)
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value.rows == KALMAN_FILTER_DYNAMIC_PARAMETERS)
            require(value.columns == KALMAN_FILTER_DYNAMIC_PARAMETERS)
            field.copyFrom(value)
        }

    // x_hat__next_prev
    /**
     * Error state after the prediction (9x1, input) `x = [q_e; b_g; b_a]`: attitude error (half
     * the rotation angle error, dimensionless), gyroscope bias (rad/s) and accelerometer bias
     * (m/s^2).
     *
     * @throws IllegalArgumentException if provided matrix is not 9x1.
     */
    var kalmanStatePostPredicted = Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, 1)
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value.rows == KALMAN_FILTER_DYNAMIC_PARAMETERS)
            require(value.columns == 1)
            field.copyFrom(value)
        }

    /**
     * Nominal attitude after the correction (output of [correct]): body-to-navigation (local
     * NED) Hamilton quaternion obtained by injecting the estimated attitude error into
     * [predictedBodyQ], `bodyQ = predictedBodyQ * [1, q_e]`, normalised. Updated in place.
     */
    val bodyQ: Quaternion = Quaternion()

    /**
     * Error covariance after the accelerometer correction (9x9, output of [correct]), updated
     * in Joseph form. Updated in place.
     */
    val kalmanErrorCovAccelerometerCorrected =
        Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, KALMAN_FILTER_DYNAMIC_PARAMETERS)

    // x_hat_a__next_next
    /**
     * Error state after the accelerometer correction (9x1, output of [correct]). Updated in
     * place.
     */
    val kalmanStateAccelerometerCorrected = Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, 1)

    /**
     * Estimated gyroscope bias (3x1, output of [correct]): body frame with NED axes, radians
     * per second (rad/s). It is the gyroscope bias block of the corrected error state.
     */
    val bg = Matrix(AngularSpeedTriad.COMPONENTS, 1)

    /**
     * Estimated accelerometer bias (3x1, output of [correct]): body frame with NED axes,
     * meters per squared second (m/s^2). It is the accelerometer bias block of the corrected
     * error state.
     */
    val ba = Matrix(AccelerationTriad.COMPONENTS, 1)

    /**
     * Estimated external (non gravitational) acceleration (output of [correct]): the measured
     * specific force minus the predicted reaction to gravity and the accelerometer bias,
     * `a_b = y_a - C * [0, 0, -g] - b_a`, in the body frame with NED axes and in m/s^2. The
     * accelerometer noise is included in it.
     */
    val externalAcceleration = AccelerationTriad()

    /**
     * Jacobian of [predictedNedQ] respect to estimated [errorQ].
     */
    val predictedNedQJacobian: Matrix = Matrix(Quaternion.N_PARAMS, Quaternion.N_PARAMS)

    /**
     * Column vector representing the specific force reference at rest in local leveled NED
     * coordinates: `[0, 0, -g]`.
     */
    private val nedGravityMatrix: Matrix = Matrix(AccelerationTriad.COMPONENTS, 1)

    /**
     * Contains external acceleration in body coordinates expressed in meters per squared second
     * (m/s^2) as a column matrix.
     */
    private val externalAccelerationMatrix = Matrix(AccelerationTriad.COMPONENTS, 1)

    /**
     * Contains predicted NED attitude for next step in matrix form.
     * Converts from leveled NED local coordinates to body NED coordinates.
     * pb = predictedNedRotationMatrix * pn
     */
    private val predictedNedRotationMatrix: Matrix =
        Matrix(Rotation3D.INHOM_COORDS, Rotation3D.INHOM_COORDS)

    /**
     * Column vector representing gravity in body coordinates taking into account current
     * orientation.
     */
    private val bodyGravityMatrix: Matrix = Matrix(AccelerationTriad.COMPONENTS, 1)

    /**
     * Skew matrix representation of gravity expressed in body coordinates.
     */
    private val skewBodyGravityMatrix: Matrix =
        Matrix(AccelerationTriad.COMPONENTS, AccelerationTriad.COMPONENTS)

    /**
     * Accelerometer measurement matrix.
     */
    private val ha = Matrix(AccelerationTriad.COMPONENTS, KALMAN_FILTER_DYNAMIC_PARAMETERS)

    /**
     * Transpose of [ha].
     */
    private val haTransposed =
        Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, AccelerationTriad.COMPONENTS)

    /**
     * 3x3 identity matrix.
     */
    private val identity3: Matrix =
        Matrix.identity(AngularSpeedTriad.COMPONENTS, AngularSpeedTriad.COMPONENTS)

    /**
     * Contains [nedBodyAccelerationTriad] in matrix form.
     */
    private val bodyAccelerationMatrix = Matrix(AccelerationTriad.COMPONENTS, 1)

    //za
    /**
     * Contains accelerometer measurement error.
     */
    private val accelerometerMeasurementError = Matrix(AccelerationTriad.COMPONENTS, 1)

    /**
     * Accelerometer residual covariance matrix.
     */
    private val sa = Matrix(AccelerationTriad.COMPONENTS, AccelerationTriad.COMPONENTS)

    /**
     * Inverse of [sa].
     */
    private val invSa = Matrix(AccelerationTriad.COMPONENTS, AccelerationTriad.COMPONENTS)

    /**
     * Accelerometer Kalman gain.
     */
    private val ka = Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, AccelerationTriad.COMPONENTS)

    /**
     * Transpose of [ka]
     */
    private val kaTransposed =
        Matrix(AccelerationTriad.COMPONENTS, KALMAN_FILTER_DYNAMIC_PARAMETERS)

    // ra
    /**
     * Matrix containing last [SUH_M1] accelerometer residuals.
     */
    private val accelerometerResiduals = Matrix(AccelerationTriad.COMPONENTS, SUH_M1)

    /**
     * Contains the most recent residual in the accelerometer measurement update.
     */
    private val accelerometerResidual = Matrix(AccelerationTriad.COMPONENTS, 1)

    // temp = eye(9) - K_a * H_a;
    /**
     * Temporary value to update accelerometer error covariance matrix.
     */
    private val aTemp = Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, KALMAN_FILTER_DYNAMIC_PARAMETERS)

    /**
     * 9x9 identity matrix.
     */
    private val identity9 =
        Matrix.identity(KALMAN_FILTER_DYNAMIC_PARAMETERS, KALMAN_FILTER_DYNAMIC_PARAMETERS)

    /**
     * Transposed of [aTemp].
     */
    private val aTempTransposed =
        Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, KALMAN_FILTER_DYNAMIC_PARAMETERS)

    /**
     * External acceleration covariance matrix
     */
    private val qab = Matrix(AccelerationTriad.COMPONENTS, AccelerationTriad.COMPONENTS)

    /**
     * Covariance measurement matrix of accelerometer measurements expressed in (m/s^2)^2.
     */
    private val ra =
        Matrix.identity(AccelerationTriad.COMPONENTS, AccelerationTriad.COMPONENTS)
            .multiplyByScalarAndReturnNew(accelerometerNoiseStandardDeviation.pow(2.0))

    /**
     * Temporary value to compute accelerometer corrected error covariance.
     */
    private val errorCovAccelerometerCorrectedTmp1 =
        Matrix(AccelerationTriad.COMPONENTS, AccelerationTriad.COMPONENTS)

    /**
     * Temporary value to compute accelerometer corrected error covariance.
     */
    private val errorCovAccelerometerCorrectedTmp2 =
        Matrix(AccelerationTriad.COMPONENTS, KALMAN_FILTER_DYNAMIC_PARAMETERS)

    /**
     * Temporary value to compute accelerometer corrected error covariance.
     */
    private val errorCovAccelerometerCorrectedTmp3 =
        Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, KALMAN_FILTER_DYNAMIC_PARAMETERS)

    /**
     * Temporary value to compute accelerometer corrected error covariance.
     */
    private val errorCovAccelerometerCorrectedTmp4 =
        Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, KALMAN_FILTER_DYNAMIC_PARAMETERS)

    /**
     * Quaternion containing error component of estimation.
     */
    private val errorQ: Quaternion = Quaternion()

    /**
     * Factor applied to the measurement noise (`R_a + Q_a_b`) in the current correction.
     */
    private var noiseScale = 1.0

    /**
     * External acceleration covariance matrix estimator using Suh's method.
     */
    private var suhQabEstimator =
        SuhExternalAccelerationCovarianceMatrixEstimator(accelerometerNoiseStandardDeviation)

    /**
     * External acceleration covariance matrix estimator using Sabatini's method.
     */
    private var sabatiniQabEstimator =
        SabatiniExternalAccelerationCovarianceMatrixEstimator(accelerometerNoiseStandardDeviation)

    init {
        nedGravityMatrix.initialize(0.0)
        nedGravityMatrix.setElementAtIndex(2, -gravityNorm)
    }

    /**
     * Clears the history used to estimate the external acceleration (the stored accelerometer
     * residuals and the last `Qab`), so that a previous motion does not affect the samples that
     * follow a reset of the filter. The settings and the inputs are kept.
     */
    fun reset() {
        accelerometerResiduals.initialize(0.0)
        qab.initialize(0.0)
    }

    /**
     * Computes the accelerometer measurement correction from the current inputs: builds `H_a`,
     * optionally removes the unobservable heading directions ([restrictHeadingCorrection]),
     * estimates the external acceleration covariance, applies the rate scaling and the
     * innovation gate (see [timeIntervalSeconds] and [isAccelerometerNoiseMeasured]) to the
     * measurement covariance, computes the gain, updates the error state
     * and its covariance (Joseph form) and injects the attitude error into [bodyQ].
     * Suh (2010) eqs. 19a–19e, then 20a–20d for the injection (as cited by Bisogni's
     * implementation).
     * The residual is `y_a - C * [0, 0, -g] - H_a * x`, which is zero when the predicted attitude
     * matches the true one and the reading is pure specific force.
     *
     * @throws com.irurueta.algebra.AlgebraException if there are numerical errors or instabilities
     * when estimating the external acceleration covariance or inverting the residual covariance.
     */
    fun correct() {
        // compute accelerometer measurement matrix
        predictedBodyQ.normalize()
        predictedBodyQ.inverse(predictedNedQ)
        predictedNedQ.normalize()
        predictedNedQ.toMatrixRotation(predictedNedRotationMatrix)

        predictedNedRotationMatrix.multiply(nedGravityMatrix, bodyGravityMatrix)
        Utils.skewMatrix(bodyGravityMatrix, skewBodyGravityMatrix)
        skewBodyGravityMatrix.multiplyByScalar(2.0)

        ha.initialize(0.0)
        ha.setSubmatrix(0, 0, 2, 2, skewBodyGravityMatrix)
        ha.setSubmatrix(0, 6, 2, 8, identity3)

        if (restrictHeadingCorrection) {
            projectCovarianceOutOfHeadingDirection()
        }

        // compute accelerometer measurement error (za)
        nedBodyAccelerationTriad.getValuesAsMatrix(bodyAccelerationMatrix)
        bodyAccelerationMatrix.subtract(bodyGravityMatrix, accelerometerMeasurementError)

        // Estimate external acceleration covariance matrix
        // Compute accelerometer residual covariance matrix
        estimateExternalAccelerationCovarianceMatrixAndAccelerometerResidualCovarianceMatrix()

        // Compute accelerometer Kalman gain
        /*
        % K_a: Accelerometer Kalman gain
        K_a = P__next_prev * H_a' / S_a;
         */
        // residual z_a - H_a * x_hat__next_prev, needed to detect inconsistent measurements
        ha.multiply(kalmanStatePostPredicted, accelerometerResidual)
        accelerometerResidual.multiplyByScalar(-1.0)
        accelerometerResidual.add(accelerometerMeasurementError)

        Utils.inverse(sa, invSa)
        // inflation of an inconsistent sample, relative to the noise of one sample at 50 Hz
        var gateScale = computeNoiseScale()
        val rateScale = rateFactor()
        // scale of the measurement covariance already included in sa
        var appliedScale = 1.0
        if (isAccelerometerNoiseMeasured && gateScale > 1.0 && rateScale > 1.0) {
            // one sample at a rate above 50 Hz has more white noise than one at 50 Hz, so the sample
            // is only inconsistent if the noise at its own rate does not explain the residual
            addScaledMeasurementCovariance(rateScale - appliedScale)
            appliedScale = rateScale
            if (computeNoiseScale() <= 1.0) {
                gateScale = 1.0
            }
        }
        // the rate factor is applied on top of the inflation, but it must not cancel the inflation
        // of an inconsistent sample that follows a long interval
        noiseScale = if (gateScale > 1.0) gateScale * max(rateScale, 1.0) else rateScale
        if (noiseScale != appliedScale) {
            // the residual is not explained by the covariances (e.g. slow external acceleration,
            // which is not visible in the norm of the specific force): the measurement noise is
            // inflated in proportion so that the gain, and hence the pull on the attitude and the
            // gyroscope bias, decreases
            addScaledMeasurementCovariance(noiseScale - appliedScale)
        }
        kalmanErrorCovPostPredicted.multiply(haTransposed, ka)
        ka.multiply(invSa)
        if (restrictHeadingCorrection) {
            projectGainOutOfHeadingDirection()
        }

        /*
        % shift each row of r_a 1 position to the right (i.e., age r_a's of 1 sample)
        r_a = circshift(r_a,1,2);
        */
        ExternalAccelerationCovarianceMatrixEstimator.circularShiftByOneColumn(
            accelerometerResiduals
        )

        /*
        %% 6. Compute residual in the accelerometer measurement update:
        % r_a: Residual in the accelerometer measurement update
        r_a(:,1) = z_a - H_a * x_hat__next_prev;     % r_a(:,1) = the most recent r_a
         */
        accelerometerResiduals.setSubmatrix(0, 0, 2, 0, accelerometerResidual)

        /*
        %% 7. Update the state vector:
        % x_hat_a__next_next: Updated state
        x_hat_a__next_next = x_hat__next_prev + K_a * (r_a(:,1));
        */
        ka.multiply(accelerometerResidual, kalmanStateAccelerometerCorrected)
        kalmanStateAccelerometerCorrected.add(kalmanStatePostPredicted)

        // Kalman state contains: [q_e; b_g; b_a]

        // obtain gyroscope bias
        kalmanStateAccelerometerCorrected.getSubmatrix(3, 0, 5, 0, bg)

        // obtain accelerometer bias
        kalmanStateAccelerometerCorrected.getSubmatrix(6, 0, 8, 0, ba)

        // obtain external acceleration (a_b)
        // y_a = C*g + b_a + n_a + a_b
        // y_a = measured body acceleration (nedBodyAccelerationTriad)
        // C = predicted NED attitude (predictedNedQ)
        // g = gravity in NED coordinates (nedGravityMatrix)
        // b_a = accelerometer bias (ba)
        // n_a = accelerometer noise
        // a_b = external acceleration (externalAccelerationMatrix)

        // C*g -> bodyGravityMatrix

        // a_b = y_a - C*g - b_a - n_a
        bodyAccelerationMatrix.subtract(bodyGravityMatrix, externalAccelerationMatrix)
        externalAccelerationMatrix.subtract(ba)
        externalAcceleration.setValueCoordinates(externalAccelerationMatrix)

        /*
        %% 8. Update the covariance matrix:
        % P_a__next_next: State covariance matrix
        temp = eye(9) - K_a * H_a;
        */
        ka.multiply(ha, aTemp)
        aTemp.multiplyByScalar(-1.0)
        aTemp.add(identity9)

        /*
        P_a__next_next = temp * P__next_prev * temp' + K_a * (R_a + Q_hat_a_b) * K_a';
        */
        aTemp.transpose(aTempTransposed)
        ka.transpose(kaTransposed)

        // R_a + Q_hat_a_b
        qab.add(ra, errorCovAccelerometerCorrectedTmp1)
        errorCovAccelerometerCorrectedTmp1.multiplyByScalar(noiseScale)

        //  K_a * (R_a + Q_hat_a_b) * K_a'
        errorCovAccelerometerCorrectedTmp1.multiply(
            kaTransposed,
            errorCovAccelerometerCorrectedTmp2
        )
        ka.multiply(errorCovAccelerometerCorrectedTmp2, errorCovAccelerometerCorrectedTmp3)

        // temp * P__next_prev * temp'
        kalmanErrorCovPostPredicted.multiply(
            aTempTransposed,
            errorCovAccelerometerCorrectedTmp4
        )

        aTemp.multiply(errorCovAccelerometerCorrectedTmp4, kalmanErrorCovAccelerometerCorrected)
        kalmanErrorCovAccelerometerCorrected.add(errorCovAccelerometerCorrectedTmp3)

        /*
        %% 9. Update the attitude quaternion

        % Extract the imaginary part of the attitude error quaternion from the state vector
        % q_e : Orientation error (3x1) vector (i.e, the vector part of the error quaternion)
        q_e = x_hat_a__next_next(1:3);
        */
        /*
        % Create the attitude error quaternion
        % q_tilde_e: Orientation error (4x1) quaternion
        q_tilde_e = [1; q_e];
        */
        errorQ.a = 1.0
        errorQ.b = kalmanStateAccelerometerCorrected.getElementAtIndex(0)
        errorQ.c = kalmanStateAccelerometerCorrected.getElementAtIndex(1)
        errorQ.d = kalmanStateAccelerometerCorrected.getElementAtIndex(2)

        /*
        % Compute the new attitude quaternion
        q_hat__next_next = quatMultiplication(q_hat__next_prev, q_tilde_e);
        */
        Quaternion.product(predictedBodyQ, errorQ, bodyQ, predictedNedQJacobian, null)

        /*
        % Normalize the quaternion
        q_hat__next_next = q_hat__next_next / norm(q_hat__next_next);
        */
        bodyQ.normalize()

        /*
        % Ensure quaternion scalar part is non-negative:
        if (q_hat__next_next(1) < 0)
            q_hat__next_next = -q_hat__next_next;
        end
        */
        if (bodyQ.a < 0.0) {
            bodyQ.a *= -1.0
            bodyQ.b *= -1.0
            bodyQ.c *= -1.0
            bodyQ.d *= -1.0
        }

        /*
        % Set q_e to zero (i.e., set the first 3 elements of the state array to 0)
        x_hat_a__next_next(1:3) = zeros(3,1);
        */
        for (i in 0 until AccelerationTriad.COMPONENTS) {
            kalmanStateAccelerometerCorrected.setElementAtIndex(i, 0.0)
        }
    }

    /**
     * Computes external acceleration covariance matrix and accelerometer residual covariance
     * matrix.
     */
    /**
     * Computes the factor by which the measurement noise covariance is inflated: the squared
     * Mahalanobis distance `r^T S^-1 r` of the residual `r` divided by [INNOVATION_GATE] (chi
     * squared, 3 degrees of freedom, 99%) when the residual is not explained by the covariances,
     * or 1 otherwise. Slow external accelerations are not visible in the norm of the specific
     * force, and without this the filter learns them as gyroscope bias.
     *
     * @return factor greater than or equal to 1.
     */
    /**
     * Factor that makes the correction independent of the sample rate.
     *
     * The error of the accelerometer as a tilt reference is dominated by errors that are
     * correlated in time (external acceleration, vibration, bias), not by white noise, so
     * sampling faster does not add information. With a covariance fixed per sample, a filter fed
     * at 500 Hz would follow the accelerometer 10 times faster than at 50 Hz. Multiplying the
     * measurement covariance by the sample rate relative to
     * 1 / [REFERENCE_TIME_INTERVAL_SECONDS] keeps the information per second, and hence the
     * time constant of the correction, the same at any rate. A factor below 1 (a long interval)
     * is not applied when the innovation gate inflates the noise, see [correct].
     *
     * @return factor to apply to the measurement covariance, 1.0 when the time interval is not
     * known.
     */
    private fun rateFactor(): Double {
        val dt = timeIntervalSeconds
        return if (dt > 0.0 && dt.isFinite()) {
            REFERENCE_TIME_INTERVAL_SECONDS / dt
        } else {
            1.0
        }
    }

    /**
     * Adds `scale * (R_a + Q_ab)` to the residual covariance [sa] and updates its inverse [invSa].
     *
     * @param scale factor of the measurement covariance to add; a negative value removes it.
     */
    private fun addScaledMeasurementCovariance(scale: Double) {
        qab.add(ra, errorCovAccelerometerCorrectedTmp1)
        errorCovAccelerometerCorrectedTmp1.multiplyByScalar(scale)
        sa.add(errorCovAccelerometerCorrectedTmp1)
        Utils.inverse(sa, invSa)
    }

    /**
     * Computes the factor by which the accelerometer measurement noise must be inflated so that
     * the Mahalanobis distance of the residual `r_a' * S_a^-1 * r_a` does not exceed
     * [INNOVATION_GATE].
     *
     * @return 1.0 when the residual is consistent with its covariance, a larger value otherwise.
     */
    private fun computeNoiseScale(): Double {
        var mahalanobis = 0.0
        for (i in 0 until AccelerationTriad.COMPONENTS) {
            for (j in 0 until AccelerationTriad.COMPONENTS) {
                mahalanobis += accelerometerResidual.getElementAtIndex(i) *
                        invSa.getElementAt(i, j) * accelerometerResidual.getElementAtIndex(j)
            }
        }
        return if (mahalanobis.isFinite() && mahalanobis > INNOVATION_GATE) {
            mahalanobis / INNOVATION_GATE
        } else {
            1.0
        }
    }

    /**
     * Removes from the attitude error and gyroscope bias rows of the Kalman gain the component
     * along the predicted specific force direction (see [restrictHeadingCorrection]).
     */
    private fun projectGainOutOfHeadingDirection() {
        val fx = bodyGravityMatrix.getElementAtIndex(0)
        val fy = bodyGravityMatrix.getElementAtIndex(1)
        val fz = bodyGravityMatrix.getElementAtIndex(2)
        val norm = sqrt(fx * fx + fy * fy + fz * fz)
        if (!(norm > 0.0)) {
            return
        }
        val u = doubleArrayOf(fx / norm, fy / norm, fz / norm)
        for (block in 0 until 2) {
            val offset = block * AngularSpeedTriad.COMPONENTS
            for (column in 0 until AccelerationTriad.COMPONENTS) {
                var dot = 0.0
                for (i in 0 until AngularSpeedTriad.COMPONENTS) {
                    dot += u[i] * ka.getElementAt(offset + i, column)
                }
                for (i in 0 until AngularSpeedTriad.COMPONENTS) {
                    ka.setElementAt(
                        offset + i,
                        column,
                        ka.getElementAt(offset + i, column) - u[i] * dot
                    )
                }
            }
        }
    }

    /**
     * Removes from the predicted covariance the uncertainty of the states that gravity cannot
     * observe: the attitude error about the vertical (heading) and the gyroscope bias along the
     * vertical, `P <- T * P * T'` with `T = diag(I - u * u', I - u * u', I)` and `u` the vertical
     * in body coordinates.
     *
     * Without a heading reference those two variances grow without bound (the heading one with
     * the cube of time). As the estimated vertical moves slightly from sample to sample, that
     * uncertainty leaks into roll and pitch, the gain grows and the attitude and the gyroscope
     * bias follow the accelerometer noise. In relative mode the heading is arbitrary, so its
     * error is defined as zero instead of being tracked.
     */
    private fun projectCovarianceOutOfHeadingDirection() {
        val fx = bodyGravityMatrix.getElementAtIndex(0)
        val fy = bodyGravityMatrix.getElementAtIndex(1)
        val fz = bodyGravityMatrix.getElementAtIndex(2)
        val norm = sqrt(fx * fx + fy * fy + fz * fz)
        if (!(norm > 0.0)) {
            return
        }
        val u = doubleArrayOf(fx / norm, fy / norm, fz / norm)
        val p = kalmanErrorCovPostPredicted
        for (block in 0 until 2) {
            val offset = block * AngularSpeedTriad.COMPONENTS
            // rows: P <- T * P
            for (column in 0 until KALMAN_FILTER_DYNAMIC_PARAMETERS) {
                var dot = 0.0
                for (i in 0 until AngularSpeedTriad.COMPONENTS) {
                    dot += u[i] * p.getElementAt(offset + i, column)
                }
                for (i in 0 until AngularSpeedTriad.COMPONENTS) {
                    p.setElementAt(offset + i, column, p.getElementAt(offset + i, column) - u[i] * dot)
                }
            }
            // columns: P <- P * T'
            for (row in 0 until KALMAN_FILTER_DYNAMIC_PARAMETERS) {
                var dot = 0.0
                for (i in 0 until AngularSpeedTriad.COMPONENTS) {
                    dot += u[i] * p.getElementAt(row, offset + i)
                }
                for (i in 0 until AngularSpeedTriad.COMPONENTS) {
                    p.setElementAt(row, offset + i, p.getElementAt(row, offset + i) - u[i] * dot)
                }
            }
        }
    }

    /**
     * Estimates the covariance `Qab` of the external acceleration with the method selected by
     * [externalAccelerationCovarianceMatrixEstimationMethod] and, from it, the accelerometer
     * residual covariance `S_a = H_a * P * H_a' + R_a + Qab`.
     *
     * Suh's and Sabatini's methods estimate `Qab`, while [ExternalAccelerationCovarianceMatrixEstimationMethod.ZEROES]
     * runs the Sabatini estimator only to obtain the residual covariance and forces `Qab` to zero.
     * The results are copied to [qab], [sa] and [haTransposed].
     */
    private fun estimateExternalAccelerationCovarianceMatrixAndAccelerometerResidualCovarianceMatrix() {
        when (externalAccelerationCovarianceMatrixEstimationMethod) {
            ExternalAccelerationCovarianceMatrixEstimationMethod.SUH -> {
                suhQabEstimator.ha = ha
                suhQabEstimator.kalmanErrorCovPostPredicted = kalmanErrorCovPostPredicted
                suhQabEstimator.accelerometerResiduals = accelerometerResiduals

                suhQabEstimator.estimate()

                qab.copyFrom(suhQabEstimator.qab)

                sa.copyFrom(suhQabEstimator.partialAccelerometerResidualCovarianceMatrix)
                haTransposed.copyFrom(suhQabEstimator.haTransposed)
            }

            ExternalAccelerationCovarianceMatrixEstimationMethod.SABATINI -> {
                sabatiniQabEstimator.bodyAccelerationMatrix = bodyAccelerationMatrix
                sabatiniQabEstimator.gravity = gravityNorm

                sabatiniQabEstimator.ha = ha
                sabatiniQabEstimator.kalmanErrorCovPostPredicted = kalmanErrorCovPostPredicted

                sabatiniQabEstimator.estimate()

                qab.copyFrom(sabatiniQabEstimator.qab)

                sa.copyFrom(sabatiniQabEstimator.partialAccelerometerResidualCovarianceMatrix)
                haTransposed.copyFrom(sabatiniQabEstimator.haTransposed)
            }

            ExternalAccelerationCovarianceMatrixEstimationMethod.ZEROES -> {
                sabatiniQabEstimator.ha = ha
                sabatiniQabEstimator.kalmanErrorCovPostPredicted = kalmanErrorCovPostPredicted

                sabatiniQabEstimator.estimate()

                // always assume no external acceleration
                qab.initialize(0.0)

                sa.copyFrom(sabatiniQabEstimator.partialAccelerometerResidualCovarianceMatrix)
                haTransposed.copyFrom(sabatiniQabEstimator.haTransposed)
            }
        }

        // Compute accelerometer residual covariance matrix
        /*
        % S_a: Accelerometer residual covariance matrix
        S_a = H_a * P__next_prev * H_a' + R_a + Q_hat_a_b;
        */
        sa.add(qab)
    }

    /**
     * Constants of the accelerometer corrector: default accelerometer noise, Earth gravity, the
     * dynamic parameters of the Kalman filter state, the innovation gate and the reference sample
     * interval used to scale the measurement covariance with the sample rate.
     */
    companion object {
        /**
         * Average gravity at Earth's sea level expressed in m/s^2.
         */
        const val EARTH_GRAVITY = SensorManager.GRAVITY_EARTH.toDouble()

        /**
         * Default standard deviation for accelerometer noise expressed in m/s^2.
         */
        const val DEFAULT_ACCELEROMETER_NOISE_STANDARD_DEVIATION = 0.015

        /**
         * Default external acceleration covariance matrix estimation method.
         */
        val DEFAULT_EXTERNAL_ACCELERATION_COVARIANCE_MATRIX_ESTIMATION_METHOD =
            ExternalAccelerationCovarianceMatrixEstimationMethod.SUH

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
         * Number of previous residuals being kept.
         */
        private const val SUH_M1 = 3

        /**
         * Squared Mahalanobis distance of the accelerometer residual above which the measurement
         * noise is inflated (chi squared, 3 degrees of freedom, 99%).
         */
        private const val INNOVATION_GATE = 11.34

        /**
         * Sampling interval, expressed in seconds, at which the measurement covariance is used
         * unscaled (50 Hz, the rate at which the noise defaults were tuned).
         */
        const val REFERENCE_TIME_INTERVAL_SECONDS = 0.02
    }
}