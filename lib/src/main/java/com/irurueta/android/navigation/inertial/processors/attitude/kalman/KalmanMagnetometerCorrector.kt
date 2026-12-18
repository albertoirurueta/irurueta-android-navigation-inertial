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
import com.irurueta.geometry.Quaternion
import com.irurueta.geometry.Rotation3D
import com.irurueta.navigation.inertial.calibration.MagneticFluxDensityTriad
import kotlin.math.abs
import kotlin.math.max
import kotlin.math.pow

/**
 * Corrects Kalman state from magnetometer measurement.
 *
 * The correction follows the magnetometer update of Suh's error-state Kalman filter. The
 * measurement model is the body-frame magnetic flux density predicted from the current attitude:
 * `z_m = y_m - C_n_b * m_n`, where `y_m` is the measured magnetic flux density, `m_n` is the
 * Earth's magnetic flux density in local NED coordinates and `C_n_b` is the navigation to body
 * rotation of the current attitude estimate. For a small attitude error vector `q_e` the
 * measurement matrix is `H_m = [2 * skew(C_n_b * m_n), 0, 0]`.
 *
 * Units: **all magnetic flux densities handled by this class (measurement, reference and noise
 * standard deviation) must be expressed in Teslas (T)**. Android magnetometers report
 * microteslas, so callers must convert the measurement (multiply by 1e-6) before providing it.
 * A measurement with the wrong scale is not silently used: it is rejected by a norm gate, see
 * [maxRelativeNormDeviation] and [isLastUpdateAccepted].
 *
 * By default ([yawOnlyGain]) the gain is restricted to the heading component, so a magnetic
 * disturbance can never tilt the attitude (Suh (2010) eqs. 22a–22c, implemented with a restricted
 * observation model instead of Suh's projected gain, see [yawOnlyGain]).
 * A measurement is also rejected when its
 * norm differs from the reference by more than [maxRelativeNormDeviation] (default 50%).
 * A measurement that passes the norm gate but whose residual is larger than its covariance
 * explains (chi-squared test, 3 degrees of freedom, 99%) is fused with its noise inflated in
 * proportion, see [noiseScale].
 * The measurement covariance `R_m = σ²·I` is multiplied by `Δt_ref / Δt` (reference 50 Hz, as the
 * accelerometer one), so the information per second and the time constant of the heading
 * correction do not depend on the sample rate; the innovation gate tests the residual against the
 * unscaled covariance, see [timeIntervalSeconds], and [isMagnetometerNoiseMeasured] for measured
 * noise.
 * The magnetic dip gate is applied by the caller
 * ([com.irurueta.android.navigation.inertial.processors.attitude.KalmanAbsoluteAttitudeProcessor.magneticDipTolerance]).
 *
 * Usage, on every sample with a magnetometer measurement: the owner sets the inputs
 * ([correctedBodyQ], [nedBodyMagneticFluxDensityTriad], [magneticFluxDensity],
 * [kalmanStateAccelerometerCorrected] and [kalmanErrorCovAccelerometerCorrected]), calls
 * [correct] and reads [kalmanStateMagnetometerCorrected],
 * [kalmanErrorCovMagnetometerCorrected], [isLastUpdateAccepted] and [noiseScale]. The gain is
 * computed from the attitude block of the covariance only, so the magnetometer corrects the
 * attitude error and not the biases; the covariance is updated in Joseph form. The matrices are
 * reused, so no allocation is done per sample and instances are not thread-safe.
 *
 * Magnetometer measurement update, Suh (2010) eqs. 21a–21d (attitude block `P_m` of the
 * covariance, gain `K_m`, residual and Joseph covariance) and 22a–22c (yaw-only `r_3`, `H_m` and
 * `z_m`), with `C_n_b` of eq. 1 and the magnetic reference of eq. post-3. With
 * [yawOnlyGain] false the update matches eq. 21 exactly. The norm gate and the innovation
 * inflation are library additions.
 *
 * References: Y. S. Suh, "Orientation estimation using a quaternion-based indirect Kalman filter
 * with adaptive estimation of external acceleration", IEEE Trans. Instrum. Meas., 59(12), 2010.
 * Equation numbers as cited by L. Bisogni's open implementation
 * (github.com/liviobisogni/quaternion-kalman-filter) and the model as restated by Dang and Suh,
 * Sensors 21(10), 2021 (PMC8156317).
 *
 * @see "Kalman attitude filter" page (kalman-attitude.adoc, section "3. Magnetometer correction
 * (`useMagnetometer` only)") of the documentation site.
 */
class KalmanMagnetometerCorrector {
    /**
     * Standard deviation of the magnetometer noise of one sample at the reference rate of 50 Hz,
     * per axis, in Teslas (T). It defines the measurement covariance `R_m = σ²·I`: a smaller
     * value gives a larger heading gain. Like the accelerometer covariance, `R_m` is scaled with
     * the sample rate by `Δt_ref / Δt` (see [timeIntervalSeconds]). Defaults
     * to [DEFAULT_MAGNETOMETER_NOISE_STANDARD_DEVIATION] (0.5 µT).
     *
     * @throws IllegalArgumentException if provided value is negative or NaN.
     */
    var magnetometerNoiseStandardDeviation: Double = DEFAULT_MAGNETOMETER_NOISE_STANDARD_DEVIATION
        @Throws(IllegalArgumentException::class)
        set(value) {
            if (field != value) {
                require(value >= 0.0)
                Matrix.identity(rm)
                rm.multiplyByScalar(value.pow(2.0))
            }
            field = value
        }

    /**
     * Time interval between this magnetometer sample and the previous one, expressed in seconds.
     * The measurement covariance is multiplied by [KalmanAccelerometerCorrector.REFERENCE_TIME_INTERVAL_SECONDS]
     * / [timeIntervalSeconds], see [correct]. A long interval gives a factor below 1, which is
     * only applied to a measurement that the innovation gate finds consistent: a single disturbed
     * sample after a gap does not get more weight because of the gap. Zero (default), a negative
     * or a non finite value disables the scaling.
     */
    var timeIntervalSeconds: Double = 0.0

    /**
     * Indicates whether [magnetometerNoiseStandardDeviation] is the measured white noise of the
     * sensor, expressed for one sample at 50 Hz, and not a tuning value.
     *
     * White noise has a larger deviation per sample at higher rates (`σ = sqrt(S / Δt)`), so above
     * 50 Hz ordinary noise exceeds an innovation gate that uses the deviation at 50 Hz. When true,
     * a sample above 50 Hz is only taken as inconsistent if its residual is not explained by the
     * covariance scaled with the rate either. The inflation of an inconsistent sample does not
     * change, so a disturbance does not pull the heading more at higher rates.
     *
     * Keep it false (default) for a tuning value such as the default one: that second test would
     * let magnetic disturbances below the scaled noise be read as heading at high rates.
     */
    var isMagnetometerNoiseMeasured: Boolean = false

    /**
     * Indicates whether the Kalman gain is restricted to the yaw component of the attitude error
     * (true, default) or the full 3-axis attitude error is corrected (false).
     *
     * When true, Suh's restriction is applied: the measurement matrix is multiplied by
     * `r_3 * r_3'`, where `r_3 = C_n_b * [0, 0, 1]'` is the vertical (NED down) axis expressed in
     * body coordinates, so the magnetometer can only rotate the attitude around the vertical axis
     * and cannot disturb roll and pitch, which are observable from gravity. This is recommended
     * because magnetic disturbances then cannot tilt the attitude.
     * When false, the magnetometer residual may also correct roll and pitch, and the update
     * matches Suh (2010) eq. 21 exactly.
     *
     * Deliberate difference from Suh (2010) eqs. 21b and 22a (as cited by Bisogni's
     * implementation): Suh projects the gain, `K_m = (r_3 * r_3' ⊕ 0) * P_m * H_m' * S_m^-1`,
     * while keeping the unrestricted `H_m` in the residual covariance `S_m` and in the Joseph
     * update. This class restricts the observation model instead,
     * `H_m <- [2 * skew(C_n_b * m_n) * r_3 * r_3', 0, 0]`, and uses that same `H_m` consistently in
     * `S_m`, the residual and the Joseph update. The reasons: `K_m` is the optimal gain for the
     * model it is used with, while Suh's projected gain is suboptimal for its model (its Joseph
     * covariance is still correct, the Joseph form being valid for any gain); and Suh's projected
     * gain is shrunk by the tilt terms of `S_m`, more so at high magnetic dip, while the restricted
     * model is not, so its yaw gain does not fall with the dip as Suh's does (in a single update at
     * 70° dip it corrects about 98% of a heading error against 12% for Suh's form; in the running
     * filter the heading recovers less than 1% faster, because a smaller gain leaves a larger
     * covariance for the following updates). Near a 90° dip
     * the horizontal field vanishes and neither form can observe the heading. In both forms the
     * gain uses only the attitude block of the covariance (`P_m = [P_aa, 0; 0, 0]`).
     */
    var yawOnlyGain: Boolean = true

    /**
     * Maximum relative deviation allowed between the norm of the measured magnetic flux density
     * and the norm of the reference [magneticFluxDensity], that is
     * `| |y_m| - |m_n| | / |m_n|`. Measurements exceeding it (magnetic disturbances or a
     * measurement expressed in a wrong unit, such as microteslas instead of Teslas) are rejected
     * and the accelerometer corrected state and covariance are returned unchanged. Dimensionless;
     * defaults to [DEFAULT_MAX_RELATIVE_NORM_DEVIATION] (0.5, that is 50 %).
     *
     * @throws IllegalArgumentException if provided value is negative or not a number.
     */
    var maxRelativeNormDeviation: Double = DEFAULT_MAX_RELATIVE_NORM_DEVIATION
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value >= 0.0)
            field = value
        }

    /**
     * Indicates whether the most recent call to [correct] used the magnetometer measurement
     * (true) or rejected it because of the norm gate (false). It is true before any call.
     */
    var isLastUpdateAccepted: Boolean = true
        private set

    /**
     * Factor applied to the measurement noise covariance in the last update: the product of the
     * sample rate factor `Δt_ref / Δt` (1.0 at 50 Hz, 10.0 at 500 Hz, see [timeIntervalSeconds])
     * and the inflation of the innovation gate (1.0 when the residual was consistent with its
     * covariance, larger in proportion when it was not, chi-squared test with 3 degrees of
     * freedom at 99%). When the gate inflates the noise, a rate factor below 1.0 is not applied.
     * It is 1.0 when the measurement was rejected by the norm gate.
     */
    var noiseScale: Double = 1.0
        private set

    /**
     * Measurement noise covariance used in the last update, `noiseScale * R_m`.
     */
    private val scaledRm =
        Matrix(MagneticFluxDensityTriad.COMPONENTS, MagneticFluxDensityTriad.COMPONENTS)

    /**
     * Corrected leveled local NED attitude respect to Earth.
     */
    private val correctedNedQ: Quaternion = Quaternion()

    /**
     * Current nominal attitude (input), after the accelerometer correction: body-to-navigation
     * (local NED) Hamilton quaternion. It is used to rotate the reference field to the body
     * frame. Setting it copies the values of the provided quaternion into the internal one,
     * which [correct] normalises. This corrector does not inject the attitude error: the owner
     * does it from [kalmanStateMagnetometerCorrected].
     */
    var correctedBodyQ: Quaternion = Quaternion()
        set(value) {
            field.fromQuaternion(value)
        }

    /**
     * Measured magnetic flux density (input): body frame with NED axes, in Teslas (T), already
     * compensated for hard and soft iron. Setting it copies the values of the provided triad
     * into the internal one.
     */
    var nedBodyMagneticFluxDensityTriad: MagneticFluxDensityTriad = MagneticFluxDensityTriad()
        set(value) {
            field.copyFrom(value)
        }

    /**
     * Error covariance after the accelerometer correction (9x9, input). Setting it copies the
     * values of the provided matrix into the internal one.
     *
     * @throws IllegalArgumentException if provided matrix is not 9x9
     */
    var kalmanErrorCovAccelerometerCorrected =
        Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, KALMAN_FILTER_DYNAMIC_PARAMETERS)
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value.rows == KALMAN_FILTER_DYNAMIC_PARAMETERS)
            require(value.columns == KALMAN_FILTER_DYNAMIC_PARAMETERS)
            field.copyFrom(value)
        }

    // x_hat_a__next_next
    /**
     * Error state after the accelerometer correction (9x1, input) `x = [q_e; b_g; b_a]`: attitude
     * error (half the rotation angle error, dimensionless), gyroscope bias (rad/s) and
     * accelerometer bias (m/s^2). Setting it copies the values of the provided matrix into the internal one.
     *
     * @throws IllegalArgumentException if provided matrix is not 9x1
     */
    var kalmanStateAccelerometerCorrected = Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, 1)
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value.rows == KALMAN_FILTER_DYNAMIC_PARAMETERS)
            require(value.columns == 1)
            field.copyFrom(value)
        }

    /**
     * Error state after the magnetometer correction (9x1, output of [correct]). It is a copy of
     * [kalmanStateAccelerometerCorrected] when the measurement is rejected. Updated in place.
     */
    val kalmanStateMagnetometerCorrected = Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, 1)

    /**
     * Error covariance after the magnetometer correction (9x9, output of [correct]). It is a
     * copy of [kalmanErrorCovAccelerometerCorrected] when the measurement is rejected. Updated
     * in place.
     */
    val kalmanErrorCovMagnetometerCorrected =
        Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, KALMAN_FILTER_DYNAMIC_PARAMETERS)

    /**
     * Contains corrected leveled local NED attitude respect to Earth in matrix form.
     * Converts from leveled NED local coordinates to body NED coordinates.
     */
    private val correctedNedRotationMatrix: Matrix =
        Matrix(Rotation3D.INHOM_COORDS, Rotation3D.INHOM_COORDS)

    /**
     * Magnetometer measurement matrix.
     */
    private val hm = Matrix(MagneticFluxDensityTriad.COMPONENTS, KALMAN_FILTER_DYNAMIC_PARAMETERS)

    /**
     * Transposed of [hm].
     */
    private val hmTransposed =
        Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, MagneticFluxDensityTriad.COMPONENTS)

    /**
     * Contains [nedBodyMagneticFluxDensityTriad] in matrix form obtained from magnetometer sensor.
     */
    private val measuredBodyMagneticFluxDensityMatrix =
        Matrix(MagneticFluxDensityTriad.COMPONENTS, 1)

    /**
     * Expected magnetic flux density based on current location and orientation.
     */
    private val expectedBodyMagneticFluxDensityMatrix =
        Matrix(MagneticFluxDensityTriad.COMPONENTS, 1)

    /**
     * Skew matrix representation of magnetic flux density expressed in body coordinates.
     */
    private val skewBodyMagneticFluxDensityMatrix: Matrix =
        Matrix(MagneticFluxDensityTriad.COMPONENTS, MagneticFluxDensityTriad.COMPONENTS)

    /**
     * Reference magnetic flux density `m_n` (input): Earth field at the current location in the
     * local NED navigation frame, in Teslas (T), for example from the World Magnetic Model. A
     * zero or non finite reference rejects every measurement. Setting it copies the values of
     * the provided triad into the internal one.
     */
    var magneticFluxDensity = MagneticFluxDensityTriad()
        set(value) {
            field.copyFrom(value)
        }

    /**
     * [magneticFluxDensity] expressed in column matrix form.
     */
    private val magneticFluxDensityMatrix = Matrix(MagneticFluxDensityTriad.COMPONENTS, 1)

    //zm
    /**
     * Contains magnetometer measurement error.
     */
    private val magnetometerMeasurementError = Matrix(MagneticFluxDensityTriad.COMPONENTS, 1)

    /**
     * Contains the most recent residual in the magnetometer measurement update.
     */
    private val magnetometerResidual = Matrix(MagneticFluxDensityTriad.COMPONENTS, 1)

    /**
     * Temporary value to compute [sm].
     */
    private val smTmp1 =
        Matrix(MagneticFluxDensityTriad.COMPONENTS, KALMAN_FILTER_DYNAMIC_PARAMETERS)

    /**
     * Magnetometer residual covariance matrix
     */
    private val sm =
        Matrix(MagneticFluxDensityTriad.COMPONENTS, MagneticFluxDensityTriad.COMPONENTS)

    /**
     * Inverse of [sm].
     */
    private val invSm =
        Matrix(MagneticFluxDensityTriad.COMPONENTS, MagneticFluxDensityTriad.COMPONENTS)

    /**
     * Covariance measurement matrix of magnetometer measurements expressed in (T)^2.
     */
    private val rm =
        Matrix.identity(MagneticFluxDensityTriad.COMPONENTS, MagneticFluxDensityTriad.COMPONENTS)
            .multiplyByScalarAndReturnNew(magnetometerNoiseStandardDeviation.pow(2.0))

    /**
     * Matrix containing [0, 0, 1].
     */
    private val one = Matrix(MagneticFluxDensityTriad.COMPONENTS, 1)

    /**
     * Third column of rotation matrix.
     */
    private val r3 = Matrix(MagneticFluxDensityTriad.COMPONENTS, 1)

    /**
     * Transposed of [r3].
     */
    private val r3Transposed = Matrix(1, MagneticFluxDensityTriad.COMPONENTS)

    /**
     * Projector `r_3 * r_3'` onto the vertical axis, used to restrict the correction to yaw.
     */
    private val suhTmp =
        Matrix(MagneticFluxDensityTriad.COMPONENTS, MagneticFluxDensityTriad.COMPONENTS)

    /**
     * Magnetometer Kalman gain.
     */
    private val km = Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, MagneticFluxDensityTriad.COMPONENTS)

    /**
     * Transpose of [km]
     */
    private val kmTransposed =
        Matrix(MagneticFluxDensityTriad.COMPONENTS, KALMAN_FILTER_DYNAMIC_PARAMETERS)

    // temp = eye(9) - K_m * H_m;
    /**
     * Temporary value to update accelerometer error covariance matrix.
     */
    private val mTemp = Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, KALMAN_FILTER_DYNAMIC_PARAMETERS)

    /**
     * 9x9 identity matrix.
     */
    private val identity9 =
        Matrix.identity(KALMAN_FILTER_DYNAMIC_PARAMETERS, KALMAN_FILTER_DYNAMIC_PARAMETERS)

    /**
     * Transposed of [mTemp].
     */
    private val mTempTransposed =
        Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, KALMAN_FILTER_DYNAMIC_PARAMETERS)

    /**
     * Temporary value to compute magnetometer corrected error covariance.
     */
    private val errorCovMagnetometerCorrectedTmp1 =
        Matrix(MagneticFluxDensityTriad.COMPONENTS, KALMAN_FILTER_DYNAMIC_PARAMETERS)

    /**
     * Temporary value to compute magnetometer corrected error covariance.
     */
    private val errorCovMagnetometerCorrectedTmp2 =
        Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, KALMAN_FILTER_DYNAMIC_PARAMETERS)

    /**
     * Temporary value to compute magnetometer corrected error covariance.
     */
    private val errorCovMagnetometerCorrectedTmp3 =
        Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, KALMAN_FILTER_DYNAMIC_PARAMETERS)

    init {
        one.setElementAtIndex(2, 1.0)
    }

    /**
     * Computes magnetometer measurement correction, Suh (2010) eqs. 21a–21d and 22a–22c (as cited
     * by Bisogni's implementation; see [yawOnlyGain] for the deliberate difference).
     *
     * Results are available at [kalmanStateMagnetometerCorrected] and
     * [kalmanErrorCovMagnetometerCorrected]. If the measurement is rejected by the norm gate
     * (see [maxRelativeNormDeviation]), results are copies of the accelerometer corrected state
     * and covariance and [isLastUpdateAccepted] is false.
     *
     * @throws com.irurueta.algebra.AlgebraException if there are numerical errors or instabilities
     * when inverting the magnetometer residual covariance.
     */
    fun correct() {
        // compute magnetometer measurement matrix
        correctedBodyQ.normalize()
        correctedBodyQ.inverse(correctedNedQ)
        correctedNedQ.toMatrixRotation(correctedNedRotationMatrix)

        magneticFluxDensity.getValuesAsMatrix(magneticFluxDensityMatrix)
        correctedNedRotationMatrix.multiply(
            magneticFluxDensityMatrix,
            expectedBodyMagneticFluxDensityMatrix
        )

        // norm gate: rejects disturbed measurements and measurements with wrong units
        val referenceNorm = magneticFluxDensity.norm
        val measuredNorm = nedBodyMagneticFluxDensityTriad.norm
        val deviation = abs(measuredNorm - referenceNorm)
        isLastUpdateAccepted = referenceNorm > 0.0 && referenceNorm.isFinite() &&
                measuredNorm.isFinite() &&
                deviation <= maxRelativeNormDeviation * referenceNorm
        if (!isLastUpdateAccepted) {
            noiseScale = 1.0
            kalmanStateMagnetometerCorrected.copyFrom(kalmanStateAccelerometerCorrected)
            kalmanErrorCovMagnetometerCorrected.copyFrom(kalmanErrorCovAccelerometerCorrected)
            return
        }

        Utils.skewMatrix(expectedBodyMagneticFluxDensityMatrix, skewBodyMagneticFluxDensityMatrix)
        skewBodyMagneticFluxDensityMatrix.multiplyByScalar(2.0)

        // H_m = [2 * skewSymmetric(C_hat_n_b * m_tilde), zeros(3), zeros(3)];
        hm.initialize(0.0)
        if (yawOnlyGain) {
            // Yaw-only restriction: only the component of the attitude error along the
            // vertical axis r_3 = C_n_b * [0, 0, 1]' is observed by the magnetometer, so that
            // H_m is replaced by H_m * (r_3 * r_3'). Restricting the observation model (instead
            // of projecting the gain as Suh does) keeps the yaw gain from being shrunk by the
            // tilt terms of S_m at high magnetic dip (see yawOnlyGain).
            correctedNedRotationMatrix.multiply(one, r3)
            r3.transpose(r3Transposed)
            r3.multiply(r3Transposed, suhTmp)
            skewBodyMagneticFluxDensityMatrix.multiply(suhTmp)
        }
        hm.setSubmatrix(0, 0, 2, 2, skewBodyMagneticFluxDensityMatrix)

        // compute magnetometer measurement error (zm)
        // z_m = y_m__next - C_hat_n_b * m_tilde;
        nedBodyMagneticFluxDensityTriad.getValuesAsMatrix(measuredBodyMagneticFluxDensityMatrix)
        measuredBodyMagneticFluxDensityMatrix.subtract(
            expectedBodyMagneticFluxDensityMatrix,
            magnetometerMeasurementError
        )

        // update the covariance matrix
        // Suh proposes to apply this update only to the quaternion and not to the
        // gyroscope bias by simplifying the state covariance matrix:
        // P_m__next_prev = [P_a__next_next(1:3,1:3),  zeros(3,6)]
        //                  [zeros(6,3),               zeros(6,6)];
        kalmanErrorCovMagnetometerCorrected.initialize(0.0)
        kalmanErrorCovMagnetometerCorrected.setSubmatrix(
            0,
            0,
            2,
            2,
            kalmanErrorCovAccelerometerCorrected,
            0,
            0,
            2,
            2
        )

        // compute magnetometer residual covariance matrix:
        // S_m = H_m * P_m__next_prev * H_m' + R_m;
        hm.transpose(hmTransposed)

        // H_m * P_m__next_prev
        hm.multiply(kalmanErrorCovMagnetometerCorrected, smTmp1)
        // H_m * P_m__next_prev * H_m'
        smTmp1.multiply(hmTransposed, sm)
        // H_m * P_m__next_prev * H_m' + R_m
        sm.add(rm)

        // Compute the magnetometer Kalman gain:
        // K_m = P_m__next_prev * H_m' / S_m, where H_m already contains the yaw restriction
        // when yawOnlyGain is enabled.
        kalmanErrorCovMagnetometerCorrected.multiply(hmTransposed, km)

        // Compute residual in the magnetometer measurement update
        // r_m = z_m - H_m * x_hat_a__next_next;
        hm.multiply(kalmanStateAccelerometerCorrected, magnetometerResidual)
        magnetometerResidual.multiplyByScalar(-1.0)
        magnetometerResidual.add(magnetometerMeasurementError)

        // innovation gate: when the residual is not explained by the covariances (a disturbance
        // that keeps the norm and the dip of the field but rotates it), the measurement noise
        // is inflated in proportion, so that the gain decreases
        Utils.inverse(sm, invSm)
        // inflation of an inconsistent sample, relative to the noise of one sample at 50 Hz
        var gateScale = computeNoiseScale()
        val rateScale = rateFactor()
        // measurement covariance already included in sm, and its scale
        rm.copyTo(scaledRm)
        var appliedScale = 1.0
        if (isMagnetometerNoiseMeasured && gateScale > 1.0 && rateScale > 1.0) {
            // one sample at a rate above 50 Hz has more white noise than one at 50 Hz, so the sample
            // is only inconsistent if the noise at its own rate does not explain the residual
            replaceMeasurementCovariance(rateScale)
            appliedScale = rateScale
            if (computeNoiseScale() <= 1.0) {
                gateScale = 1.0
            }
        }
        // the rate factor is applied on top of the inflation, but it must not cancel the inflation
        // of an inconsistent sample that follows a long interval
        noiseScale = if (gateScale > 1.0) gateScale * max(rateScale, 1.0) else rateScale
        if (noiseScale != appliedScale) {
            replaceMeasurementCovariance(noiseScale)
        }
        km.multiply(invSm)

        // Update the state vector
        // x_hat__next_next: Updated state
        // x_hat__next_next = x_hat_a__next_next + K_m * (r_m);
        km.multiply(magnetometerResidual, kalmanStateMagnetometerCorrected)
        kalmanStateMagnetometerCorrected.add(kalmanStateAccelerometerCorrected)

        /*
        %% 8. Update the covariance matrix:
        % P__next_next: State covariance matrix
        temp = eye(9) - K_m * H_m;
        */
        km.multiply(hm, mTemp)
        mTemp.multiplyByScalar(-1.0)
        mTemp.add(identity9)

        /*
        P__next_next = temp * P_a__next_next * temp' + K_m * R_m * K_m';
         */
        mTemp.transpose(mTempTransposed)
        km.transpose(kmTransposed)

        // K_m * R_m * K_m'
        scaledRm.multiply(kmTransposed, errorCovMagnetometerCorrectedTmp1)
        km.multiply(errorCovMagnetometerCorrectedTmp1, errorCovMagnetometerCorrectedTmp2)

        // temp * P_a__next_next * temp'
        kalmanErrorCovAccelerometerCorrected.multiply(
            mTempTransposed,
            errorCovMagnetometerCorrectedTmp3
        )

        mTemp.multiply(errorCovMagnetometerCorrectedTmp3, kalmanErrorCovMagnetometerCorrected)
        kalmanErrorCovMagnetometerCorrected.add(errorCovMagnetometerCorrectedTmp2)
    }

    /**
     * Replaces the measurement covariance [scaledRm] included in the residual covariance [sm] by
     * `scale * R_m`, and updates [scaledRm] and the inverse [invSm].
     *
     * @param scale factor to apply to `R_m`.
     */
    private fun replaceMeasurementCovariance(scale: Double) {
        sm.subtract(scaledRm)
        rm.copyTo(scaledRm)
        scaledRm.multiplyByScalar(scale)
        sm.add(scaledRm)
        Utils.inverse(sm, invSm)
    }

    /**
     * Computes the factor by which the measurement noise must be inflated so that the
     * Mahalanobis distance of the residual `r_m' * S_m^-1 * r_m` does not exceed
     * [INNOVATION_GATE].
     *
     * @return 1.0 when the residual is consistent with its covariance, a larger value otherwise.
     */
    private fun computeNoiseScale(): Double {
        var mahalanobis = 0.0
        for (i in 0 until MagneticFluxDensityTriad.COMPONENTS) {
            for (j in 0 until MagneticFluxDensityTriad.COMPONENTS) {
                mahalanobis += magnetometerResidual.getElementAtIndex(i) *
                        invSm.getElementAt(i, j) * magnetometerResidual.getElementAtIndex(j)
            }
        }
        return if (mahalanobis.isFinite() && mahalanobis > INNOVATION_GATE) {
            mahalanobis / INNOVATION_GATE
        } else {
            1.0
        }
    }

    /**
     * Computes the factor by which the measurement covariance is multiplied to keep the
     * information per second constant at any sample rate: [KalmanAccelerometerCorrector.REFERENCE_TIME_INTERVAL_SECONDS]
     * / [timeIntervalSeconds]. Magnetic disturbances are correlated in time, so sampling faster
     * adds no information and, with a covariance fixed per sample, the heading correction at
     * 500 Hz would be ten times faster than at 50 Hz.
     *
     * @return factor to apply to the measurement covariance, 1.0 when the time interval is not
     * known.
     */
    private fun rateFactor(): Double {
        val dt = timeIntervalSeconds
        return if (dt > 0.0 && dt.isFinite()) {
            KalmanAccelerometerCorrector.REFERENCE_TIME_INTERVAL_SECONDS / dt
        } else {
            1.0
        }
    }

    /**
     * Constants of the magnetometer corrector: the size of the Kalman filter state and the default
     * magnetometer noise.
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
         * Default standard deviation for magnetometer noise expressed in Teslas (T).
         */
        const val DEFAULT_MAGNETOMETER_NOISE_STANDARD_DEVIATION = 0.5e-6

        /**
         * Default maximum relative deviation between measured and reference magnetic flux density
         * norms (50%). Earth's field is 25-65 uT, so measurements in the wrong unit deviate by
         * several orders of magnitude.
         */
        const val DEFAULT_MAX_RELATIVE_NORM_DEVIATION = 0.5

        /**
         * Chi-squared threshold (3 degrees of freedom, 99%) for the Mahalanobis distance of the
         * residual. Above it the measurement noise is inflated.
         */
        private const val INNOVATION_GATE = 11.34
    }
}