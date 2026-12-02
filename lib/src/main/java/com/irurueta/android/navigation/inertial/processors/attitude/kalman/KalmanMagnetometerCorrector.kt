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
 * disturbance can never tilt the attitude; the restriction follows Dang and Suh, Sensors 21(10),
 * 2021 (PMC8156317). Suh's original paper was not consulted: the equation numbers below were
 * taken from secondary sources and have not been verified. A measurement is also rejected when its
 * norm differs from the reference by more than [maxRelativeNormDeviation] (default 50%).
 * The magnetic dip gate is applied by the caller
 * ([com.irurueta.android.navigation.inertial.processors.attitude.KalmanAbsoluteAttitudeProcessor.magneticDipTolerance]).
 *
 * References: Y. S. Suh, "Orientation estimation using a quaternion-based indirect Kalman filter
 * with adaptive estimation of external acceleration", IEEE Trans. Instrum. Meas., 2010, eq. 21-22.
 */
class KalmanMagnetometerCorrector {
    /**
     * Standard deviation for magnetometer noise expressed in Teslas (T).
     *
     * @throws IllegalArgumentException if provided value is negative.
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
     * Indicates whether the Kalman gain is restricted to the yaw component of the attitude error
     * (true, default) or the full 3-axis attitude error is corrected (false).
     *
     * When true, Suh's restriction is applied (eq. 22a): the measurement matrix is multiplied by
     * `r_3 * r_3'`, where `r_3 = C_n_b * [0, 0, 1]'` is the vertical (NED down) axis expressed in
     * body coordinates, so the magnetometer can only rotate the attitude around the vertical axis
     * and cannot disturb roll and pitch, which are observable from gravity. This is recommended
     * because magnetic disturbances then cannot tilt the attitude.
     * When false, the magnetometer residual may also correct roll and pitch.
     */
    var yawOnlyGain: Boolean = true

    /**
     * Maximum relative deviation allowed between the norm of the measured magnetic flux density
     * and the norm of the reference [magneticFluxDensity], that is
     * `| |y_m| - |m_n| | / |m_n|`. Measurements exceeding it (magnetic disturbances or a
     * measurement expressed in a wrong unit, such as microteslas instead of Teslas) are rejected
     * and the accelerometer corrected state and covariance are returned unchanged.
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
     * Corrected leveled local NED attitude respect to Earth.
     */
    private val correctedNedQ: Quaternion = Quaternion()

    /**
     * Gets or sets corrected body attitude.
     */
    var correctedBodyQ: Quaternion = Quaternion()
        set(value) {
            field.fromQuaternion(value)
        }

    /**
     * Gets or sets magnetometer data expressed in NED coordinates respect to body, in Teslas (T).
     */
    var nedBodyMagneticFluxDensityTriad: MagneticFluxDensityTriad = MagneticFluxDensityTriad()
        set(value) {
            field.copyFrom(value)
        }

    /**
     * Accelerometer corrected Kalman error covariance.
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
     * Corrected Kalman state after processing accelerometer measurement.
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
     * Corrected Kalman state after processing magnetometer measurement.
     */
    val kalmanStateMagnetometerCorrected = Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, 1)

    /**
     * Magnetometer corrected Kalman error covariance.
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
     * Magnetic flux density at current location expressed in local NED reference system, in
     * Teslas (T).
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

    /**
     * Computes magnetometer measurement correction.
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
            kalmanStateMagnetometerCorrected.copyFrom(kalmanStateAccelerometerCorrected)
            kalmanErrorCovMagnetometerCorrected.copyFrom(kalmanErrorCovAccelerometerCorrected)
            return
        }

        Utils.skewMatrix(expectedBodyMagneticFluxDensityMatrix, skewBodyMagneticFluxDensityMatrix)
        skewBodyMagneticFluxDensityMatrix.multiplyByScalar(2.0)

        // H_m = [2 * skewSymmetric(C_hat_n_b * m_tilde), zeros(3), zeros(3)];
        hm.initialize(0.0)
        if (yawOnlyGain) {
            // Suh's restriction (eq. 22a): only the component of the attitude error along the
            // vertical axis r_3 = C_n_b * [0, 0, 1]' is observed by the magnetometer, so that
            // H_m is replaced by H_m * (r_3 * r_3'). Restricting the observation model (instead
            // of only post-multiplying the gain) keeps the full yaw gain for any magnetic dip.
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

        Utils.inverse(sm, invSm)
        km.multiply(invSm)

        // Compute residual in the magnetometer measurement update
        // r_m = z_m - H_m * x_hat_a__next_next;
        hm.multiply(kalmanStateAccelerometerCorrected, magnetometerResidual)
        magnetometerResidual.multiplyByScalar(-1.0)
        magnetometerResidual.add(magnetometerMeasurementError)

        // Update the state vector
        // x_hat__next_next: Updated state
        // x_hat__next_next = x_hat_a__next_next + K_m * (r_m);
        km.multiply(magnetometerResidual, kalmanStateMagnetometerCorrected)
        kalmanStateMagnetometerCorrected.add(kalmanStateAccelerometerCorrected)

        /*
        %% 8. Update the covariance matrix:
        % [Eq. 21d Suh]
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
        rm.multiply(kmTransposed, errorCovMagnetometerCorrectedTmp1)
        km.multiply(errorCovMagnetometerCorrectedTmp1, errorCovMagnetometerCorrectedTmp2)

        // temp * P_a__next_next * temp'
        kalmanErrorCovAccelerometerCorrected.multiply(
            mTempTransposed,
            errorCovMagnetometerCorrectedTmp3
        )

        mTemp.multiply(errorCovMagnetometerCorrectedTmp3, kalmanErrorCovMagnetometerCorrected)
        kalmanErrorCovMagnetometerCorrected.add(errorCovMagnetometerCorrectedTmp2)
    }

    init {
        one.setElementAtIndex(2, 1.0)
    }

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
    }
}