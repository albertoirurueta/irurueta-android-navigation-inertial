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

package com.irurueta.android.navigation.inertial.processors.attitude

import android.hardware.SensorManager
import android.location.Location
import com.irurueta.algebra.Matrix
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerAndGyroscopeSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerGyroscopeAndMagnetometerSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorMeasurement
import com.irurueta.android.navigation.inertial.processors.attitude.kalman.KalmanAccelerometerCorrector
import com.irurueta.android.navigation.inertial.processors.attitude.kalman.KalmanGyroscopePredictor
import com.irurueta.android.navigation.inertial.processors.attitude.kalman.KalmanMagnetometerCorrector
import com.irurueta.android.navigation.inertial.processors.correction.MeasurementCorrector
import com.irurueta.android.navigation.inertial.processors.uncertainty.AttitudeCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.AttitudeErrorFrame
import com.irurueta.android.navigation.inertial.toNEDPosition
import com.irurueta.geometry.Quaternion
import com.irurueta.geometry.Rotation3D
import com.irurueta.navigation.frames.CoordinateTransformation
import com.irurueta.navigation.frames.NEDPosition
import com.irurueta.navigation.inertial.NEDGravity
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import com.irurueta.navigation.inertial.calibration.AngularSpeedTriad
import com.irurueta.navigation.inertial.calibration.MagneticFluxDensityTriad
import com.irurueta.navigation.inertial.calibration.gyroscope.QuaternionStepIntegratorType
import com.irurueta.navigation.inertial.estimators.NEDGravityEstimator
import com.irurueta.navigation.inertial.wmm.NEDMagneticFluxDensity
import com.irurueta.navigation.inertial.wmm.WMMEarthMagneticFluxDensityEstimator
import com.irurueta.navigation.inertial.wmm.WorldMagneticModel
import com.irurueta.units.MagneticFluxDensityConverter
import com.irurueta.units.MagneticFluxDensityUnit
import com.irurueta.units.TimeConverter
import java.util.Date
import java.util.GregorianCalendar
import kotlin.math.abs
import kotlin.math.asin
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Estimates attitude using an error-state (indirect) Kalman filter after Suh, with adaptive
 * estimation of external acceleration.
 *
 * Both the absolute and the relative case are served by this single filter: when
 * [useMagnetometer] is true the magnetometer is used to initialize and correct the heading
 * (absolute attitude), otherwise the heading is arbitrary (zero at start) and only drifts as
 * allowed by the gyroscope (relative attitude).
 *
 * # Algorithm
 * The filter keeps a nominal attitude quaternion `q` (body to local NED, Hamilton, so a body frame
 * rotation multiplies on the right: `q_new = q * dq_body`) and a 9 element error state
 * `x = [q_e; b_g; b_a]` with the vector part of the attitude error quaternion (half the rotation
 * angle error), the gyroscope bias and the accelerometer bias. Its 9x9 covariance is `P`.
 *
 * Every call to `process` runs:
 * 1. **Prediction** ([KalmanGyroscopePredictor]): `q` is propagated with a quaternion step
 * integrator, `x <- Phi * x` and `P <- Phi * P * Phi' + Qd`, where `Phi = exp(A * dt)` and
 * `Qd` is the discrete process noise obtained by integrating the continuous noise `Q` (gyroscope
 * noise PSD for the attitude block, small random walks for the biases).
 * 2. **Accelerometer correction** ([KalmanAccelerometerCorrector]): the accelerometer measures
 * specific force, which at rest is `-g` along the NED down axis. The innovation is
 * `z_a = y_a - C_n_b * [0, 0, -g]'`, the observation matrix is
 * `H_a = [2 * [C_n_b * [0, 0, -g]']x, 0, I]`, and the covariance of the external acceleration is
 * adaptively estimated (Suh or Sabatini method) and added to the measurement noise. The error
 * quaternion is injected in `q` (`q <- q * [1; q_e] / |.|`) and `q_e` is reset to zero. The
 * update is skipped (and the external acceleration estimate frozen) when `| |a| - g |` exceeds
 * [accelerationGate], as happens in free fall or under large dynamic acceleration.
 * 3. **Magnetometer correction** ([KalmanMagnetometerCorrector], only if [useMagnetometer]): the
 * magnetometer, converted from microtesla to tesla, is compared with the world magnetic model
 * reference rotated to body coordinates. The update is gated on the field norm and on the
 * magnetic dip angle and, by default, restricted to the heading (yaw) component of the attitude
 * error.
 * 4. **Covariance conditioning**: after every update `P <- (P + P') / 2` and the diagonal is
 * clamped to be non negative so that round-off cannot make the covariance lose symmetry or
 * positive semi-definiteness.
 *
 * The first sample initializes the attitude by leveling the accelerometer (roll and pitch from
 * the specific force direction, as [LevelingProcessor] does) plus, if [useMagnetometer], a
 * tilt-compensated heading that is aligned with the magnetic reference. The covariance is then
 * initialized with [initKalmanErrorCov].
 *
 * # Assumptions and limits
 * - Sensor rates vary between devices; process noise is expressed as PSD and scaled by the time
 * interval between samples, so no fixed per-sample gain exists.
 * - A sample with the same timestamp as the previous one is ignored; an older one, or one more
 * than [maxTimeIntervalSeconds] newer, resets the filter, which starts again from that sample.
 * - The accelerometer measurement covariance is scaled with the sample rate (reference 50 Hz),
 * so the correction has the same time constant at any rate (see [KalmanAccelerometerCorrector]).
 * The magnetometer measurement covariance is scaled the same way (`Δt_ref / Δt`, reference
 * 50 Hz, with `Δt` the interval between magnetometer measurements, which can be slower than the
 * filter), so the heading correction does not get stronger as the rate rises (see
 * [KalmanMagnetometerCorrector]).
 * - Without magnetometer the uncertainty of the heading and of the gyroscope bias about gravity
 * is not tracked, so the reported yaw variance is not meaningful in that mode.
 * - If no location is available the magnetic reference is derived from the first magnetometer
 * sample (declination is then zero and the heading is relative to magnetic north).
 * - Biases are only observable with enough rotation; the accelerometer bias is weakly observable.
 * - Without magnetometer the heading and the gyroscope bias about gravity are not observable by the
 * accelerometer: its correction is restricted to the plane perpendicular to gravity so the heading
 * is only given by gyroscope integration (see
 * [KalmanAccelerometerCorrector.restrictHeadingCorrection]).
 * - Slow external accelerations (horizontal, below 1 Hz) cannot be told apart from tilt by a
 * gravity reference: an innovation test inflates the accelerometer noise when the residual is
 * not explained by the covariances, so the filter coasts on the gyroscope instead of learning a
 * gyroscope bias, but the attitude can still be disturbed by up to the apparent tilt `asin(a / g)`.
 *
 * # Equations of Suh (2010)
 * Each step maps to the equations of Suh (2010): system matrix `A` eq. post-9, continuous process
 * noise `Qc` eq. post-10 / pre-11, exact `Phi` and `Qd` eq. post-15 (the default
 * [PhiMatrixMethod.PRECISE] and [ProcessNoiseCovarianceMethod.PRECISE]; the approximate `Qd` of
 * eq. 16b is used only with [ProcessNoiseCovarianceMethod.BETTER]), state and covariance prediction
 * eqs. 17a, 17b, accelerometer update eqs. 19a–19e, attitude injection eqs. 20a–20d (and the error
 * quaternion of eqs. 5, 6), magnetometer update eqs. 21a–21d and 22a–22c, and the external
 * acceleration estimators eqs. 30–36 (Suh) and 37 (Sabatini). The process noise is a PSD
 * integrated over the sampling interval, never divided by `dt`.
 * Equation numbers as cited by L. Bisogni's open implementation
 * (github.com/liviobisogni/quaternion-kalman-filter) and the model as restated by Dang and Suh,
 * Sensors 21(10), 2021 (PMC8156317).
 *
 * Deliberate differences from those references: the magnetometer restriction to the heading
 * restricts the observation model instead of projecting the gain (see
 * [KalmanMagnetometerCorrector.yawOnlyGain]); the accelerometer uses the specific force with
 * reference `[0, 0, -g]` instead of Suh's `+g` model, which gives the same attitude correction and
 * an accelerometer-bias state of opposite sign; and the quaternion scalar part is not forced to be
 * non negative after injection (the rotation is the same). The default noise values are library
 * choices validated by the simulation scenarios, not values of the paper.
 *
 * # Default tuning
 * The initial covariance is `diag(0.2 x3, 1e-7 x3, 1e-3 x3)` (attitude error, gyroscope bias
 * in (rad/s)^2, accelerometer bias in (m/s^2)^2, see [initKalmanErrorCov]). The continuous process
 * noise is `Qc = diag(psd / 4 x3, qbg x3, qba x3)` with [gyroscopeBiasNoisePsd] and
 * [accelerometerBiasNoisePsd] (1e-8 each by default). The accelerometer innovation is gated at
 * [DEFAULT_ACCELERATION_GATE] (0.3 g) and, when its Mahalanobis distance exceeds the chi squared
 * 99% threshold for 3 degrees of freedom (11.34), the measurement noise is inflated by
 * `distance / 11.34`. The default step integrator is Runge-Kutta.
 *
 * # References
 * - Young Soo Suh. Orientation estimation using a quaternion-based indirect Kalman filter with
 * adaptive estimation of external acceleration. IEEE Trans. Instrumentation and Measurement,
 * 59(12), 2010.
 * - Dang and Suh. Sensors 21(10), 2021 (PMC8156317).
 * - https://github.com/liviobisogni/quaternion-kalman-filter
 * - P. D. Groves, Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems,
 * 2nd ed. Eq. 5.7 (attitude update) and 5.100 (specific force).
 *
 * Instances are not thread-safe: `process` and the setters must be called from one thread (the
 * collector thread when an estimator owns the processor). Only [measurementCorrector] may be
 * replaced from another thread.
 *
 * @param location current device location or null if location is not known. With a location the
 * gravity norm and, when the World Magnetic Model is used, the magnetic reference (field,
 * declination and dip) are those of the location; without it standard gravity and a reference
 * derived from the first magnetometer sample are used.
 * @param currentDate date at which the World Magnetic Model is evaluated at the provided
 * location. If null, current date is assumed.
 * @param useMagnetometer true to use the magnetometer (absolute attitude), false to ignore it
 * (relative attitude).
 * @property computeExternalAcceleration whether the estimated external acceleration is published
 * ([nedExternalAcceleration], [bodyExternalAcceleration], [ecefExternalAcceleration]). It does
 * not change the attitude. Can be changed at any time; it applies from the next sample.
 * @property computeEulerAngles whether the Euler angles of the estimated attitude are published
 * ([eulerAngles]). It does not change the attitude.
 * @property computeCovariances whether the covariance of the attitude quaternion is published
 * ([nedAttitudeCovariance]). It does not change the attitude.
 * @property computeEulerAnglesCovariance whether the covariance of the Euler angles is published
 * ([eulerAnglesCovariance]); it also requires [computeCovariances].
 * @param phiMatrixMethod method to compute the state transition matrix `Phi = exp(A * dt)` that
 * propagates the error state and its covariance.
 * @param processNoiseCovarianceMethod method to discretise the continuous process noise into
 * `Qd` (exact Van Loan integration by default, or a second order approximation).
 * @param quaternionStepIntegrator type of integrator to use to compute quaternions. The default
 * Runge-Kutta integrator is exact to the fourth order. `SUH` is not recommended: the library
 * implementation of its second order term fills the whole matrix instead of its diagonal, which
 * makes the attitude (and, without magnetometer, the heading) drift at low sample rates (174
 * degrees in 3 s of rotation at 50 Hz).
 * @property gyroscopeNoisePsd gyroscope noise PSD (Power Spectral Density) expressed in
 * (rad/s)^2/Hz, which is the same as rad^2/s. A larger value trusts the gyroscope less, so the
 * attitude follows gravity and the magnetic field faster. Defaults to
 * [DEFAULT_GYROSCOPE_NOISE_PSD] (1e-7).
 * @property accelerometerNoiseStandardDeviation accelerometer noise standard deviation expressed in
 * meters per squared second (m/s^2), for one sample at 50 Hz (the measurement covariance is
 * scaled with the sample rate). A smaller value gives a larger accelerometer gain. Defaults to
 * [DEFAULT_ACCELEROMETER_NOISE_STANDARD_DEVIATION] (0.015 m/s^2).
 * @property magnetometerNoiseStandardDeviation magnetometer noise standard deviation expressed in
 * Teslas (T), for one sample at 50 Hz (the measurement covariance is scaled with the sample
 * rate). A smaller value gives a larger heading gain. Defaults to
 * [DEFAULT_MAGNETOMETER_NOISE_STANDARD_DEVIATION] (0.5e-6 T).
 * @property gyroscopeBiasNoisePsd PSD of the gyroscope bias random walk expressed in (rad/s)^2/s:
 * the standard deviation of the bias change after `t` seconds is `sqrt(psd * t)`.
 * @property accelerometerBiasNoisePsd PSD of the accelerometer bias random walk expressed in
 * (m/s^2)^2/s.
 * @param externalAccelerationCovarianceMatrixEstimationMethod method to estimate the covariance
 * of the external acceleration that is added to the accelerometer noise (Suh by default,
 * Sabatini, or none).
 * @property processorListener listener notified, on the thread that calls `process`, of each new
 * attitude, or `null` for none.
 * @throws IllegalArgumentException if the gyroscope or accelerometer bias PSD is negative or not
 * finite, or a noise standard deviation is negative.
 * @see "Kalman attitude filter" page (kalman-attitude.adoc) of the documentation site.
 * @see "Uncertainty of attitude and position" page (uncertainty.adoc) of the documentation site.
 */
class KalmanAbsoluteAttitudeProcessor(
    location: Location? = null,
    currentDate: Date? = null,
    useMagnetometer: Boolean = true,
    var computeExternalAcceleration: Boolean = true,
    var computeEulerAngles: Boolean = true,
    var computeCovariances: Boolean = true,
    var computeEulerAnglesCovariance: Boolean = true,
    phiMatrixMethod: PhiMatrixMethod = PhiMatrixMethod.PRECISE,
    processNoiseCovarianceMethod: ProcessNoiseCovarianceMethod = ProcessNoiseCovarianceMethod.PRECISE,
    quaternionStepIntegrator: QuaternionStepIntegratorType = QuaternionStepIntegratorType.RUNGE_KUTTA,
    val gyroscopeNoisePsd: Double = DEFAULT_GYROSCOPE_NOISE_PSD,
    val accelerometerNoiseStandardDeviation: Double = DEFAULT_ACCELEROMETER_NOISE_STANDARD_DEVIATION,
    val magnetometerNoiseStandardDeviation: Double = DEFAULT_MAGNETOMETER_NOISE_STANDARD_DEVIATION,
    val gyroscopeBiasNoisePsd: Double = DEFAULT_GYROSCOPE_BIAS_NOISE_PSD,
    val accelerometerBiasNoisePsd: Double = DEFAULT_ACCELEROMETER_BIAS_NOISE_PSD,
    externalAccelerationCovarianceMatrixEstimationMethod: ExternalAccelerationCovarianceMatrixEstimationMethod =
        DEFAULT_EXTERNAL_ACCELERATION_COVARIANCE_MATRIX_ESTIMATION_METHOD,
    val processorListener: OnProcessedListener? = null,
) {
    /**
     * Optional corrector removing systematic accelerometer, gyroscope and magnetometer errors (see
     * [MeasurementCorrector]) from each sample.
     * When set, raw samples (without the Android-reported bias compensation) are corrected with
     * the corrector parameters (the gyroscope with the corrected accelerometer sample of the same
     * measurement); when null (default) samples are compensated with the Android-reported bias
     * only. The reference is volatile, so it can be replaced from another thread; a corrector
     * must not be modified while it is in use.
     */
    @Volatile
    var measurementCorrector: MeasurementCorrector? = null

    /**
     * Current date. This is used to estimate magnetic field dip and declination angles at the
     * provided location. If null, current date is assumed and the magnetic reference is refreshed
     * once a day.
     */
    var currentDate: Date? = currentDate
        set(value) {
            field = value
            estimatePropertiesDependingOnLocation()
        }

    /**
     * Indicates whether the magnetometer is used (absolute attitude) or not (relative attitude).
     * Changing this value resets the filter. Without the magnetometer the World Magnetic Model is
     * not loaded (see [useWorldMagneticModel]).
     */
    var useMagnetometer: Boolean = useMagnetometer
        set(value) {
            field = value
            reset()
            buildWMMEstimator()
        }

    /**
     * Indicates whether the accelerometer corrects the attitude (`true` by default). When `false`
     * the accelerometer update is skipped, as with [accelerationGate], and the tilt is given by
     * the gyroscope, compensated with the bias estimated so far. It can be changed between
     * samples, for instance to ignore the accelerometer while the device is known to be moving.
     * The first sample still initialises the attitude with the accelerometer.
     */
    var isAccelerometerCorrectionEnabled: Boolean = true

    /**
     * Maximum allowed difference between the norm of the measured specific force and the expected
     * gravity norm, expressed in m/s^2. When exceeded (free fall, large dynamic acceleration) the
     * accelerometer update is skipped and the external acceleration estimate is frozen. The
     * same gate decides whether a sample can initialise the attitude. Defaults to
     * [DEFAULT_ACCELERATION_GATE] (0.3 g, about 2.94 m/s^2).
     *
     * @throws IllegalArgumentException if provided value is not positive and finite.
     */
    var accelerationGate: Double = DEFAULT_ACCELERATION_GATE
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value > 0.0 && value.isFinite())
            field = value
        }

    /**
     * Variance of the gyroscope bias, expressed in (rad/s)^2, assumed when the filter is
     * initialized. A larger value lets the filter explain attitude errors as gyroscope bias
     * sooner. It takes effect the next time the filter is initialized. Defaults to
     * [DEFAULT_INITIAL_GYROSCOPE_BIAS_VARIANCE] (1e-7, a standard deviation of about 3e-4 rad/s).
     *
     * @throws IllegalArgumentException if provided value is negative or not finite.
     */
    var initialGyroscopeBiasVariance: Double = DEFAULT_INITIAL_GYROSCOPE_BIAS_VARIANCE
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value >= 0.0 && value.isFinite())
            field = value
        }

    /**
     * Variance of the accelerometer bias, expressed in (m/s^2)^2, assumed when the filter is
     * initialized. It takes effect the next time the filter is initialized. Defaults to
     * [DEFAULT_INITIAL_ACCELEROMETER_BIAS_VARIANCE] (1e-3, a standard deviation of about
     * 0.03 m/s^2).
     *
     * @throws IllegalArgumentException if provided value is negative or not finite.
     */
    var initialAccelerometerBiasVariance: Double = DEFAULT_INITIAL_ACCELEROMETER_BIAS_VARIANCE
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value >= 0.0 && value.isFinite())
            field = value
        }

    /**
     * Longest time interval between consecutive samples, expressed in seconds, that is
     * integrated. When the interval is longer (samples were lost, the collector was paused) or
     * negative (timestamps restarted), the filter is reset and initialized again from the new
     * sample, because a single gyroscope sample cannot describe the motion during the gap.
     * Defaults to [DEFAULT_MAX_TIME_INTERVAL_SECONDS] (1 s).
     *
     * @throws IllegalArgumentException if provided value is not positive and finite.
     */
    var maxTimeIntervalSeconds: Double = DEFAULT_MAX_TIME_INTERVAL_SECONDS
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value > 0.0 && value.isFinite())
            field = value
        }

    /**
     * Maximum relative deviation allowed between the norm of the measured magnetic flux density and
     * the norm of the expected magnetic field, that is `| |y_m| - |m_n| | / |m_n|`. Magnetometer
     * measurements exceeding it (magnetic disturbances or a wrong unit) are rejected and only the
     * accelerometer correction is applied. It is forwarded to [KalmanMagnetometerCorrector] and
     * defaults to 50%.
     *
     * @throws IllegalArgumentException if provided value is negative or not finite.
     */
    var magnetometerNormTolerance: Double = KalmanMagnetometerCorrector.DEFAULT_MAX_RELATIVE_NORM_DEVIATION
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value >= 0.0 && value.isFinite())
            field = value
            magnetometerCorrector.maxRelativeNormDeviation = value
        }

    /**
     * Maximum allowed difference, expressed in radians, between the magnetic dip angle of the
     * measured field (using the current attitude estimate) and the reference dip angle.
     * Measurements beyond it are not used. Defaults to [DEFAULT_MAGNETIC_DIP_TOLERANCE]
     * (0.35 rad, about 20 degrees).
     *
     * @throws IllegalArgumentException if provided value is not positive and finite.
     */
    var magneticDipTolerance: Double = DEFAULT_MAGNETIC_DIP_TOLERANCE
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value > 0.0 && value.isFinite())
            field = value
        }

    /**
     * True (default) to restrict the magnetometer correction to the heading (yaw) component of
     * the attitude error, as proposed by Suh, so that a magnetic disturbance can never tilt the
     * attitude. If false the full attitude error is corrected.
     */
    var useYawOnlyMagnetometerGain: Boolean = true
        set(value) {
            field = value
            magnetometerCorrector.yawOnlyGain = value
        }

    /**
     * Current device location (latitude, longitude and height are used), or null when it is
     * not known. With a location, [gravityNorm] is the gravity at that position and, when
     * [useWorldMagneticModel] is true, the magnetic reference ([magneticFluxDensity],
     * [magneticDeclination], [magneticDip]) is the World Magnetic Model at that position and at
     * [currentDate], so the heading is referred to true north. Without it, standard gravity and
     * a reference derived from the first magnetometer sample (magnetic north) are used. Setting
     * it recomputes those values.
     */
    var location: Location? = location
        set(value) {
            field = value
            estimatePropertiesDependingOnLocation()
        }

    /**
     * Earth's magnetic model. If null (default), the default model of the upstream
     * `WMMEarthMagneticFluxDensityEstimator` is used if [useWorldMagneticModel] is true. If
     * [useWorldMagneticModel] is false, this is ignored.
     */
    var worldMagneticModel: WorldMagneticModel? = null
        set(value) {
            field = value
            buildWMMEstimator()
        }

    /**
     * Indicates whether the World Magnetic Model is used (default true) to obtain the magnetic
     * reference (field, dip and declination angles) at [location], so that the attitude is
     * referred to true north. It has no effect without a location, and none while
     * [useMagnetometer] is false: there is no north reference to correct then, so the model (whose
     * coefficients are read from a file) is not loaded until the magnetometer is enabled.
     */
    var useWorldMagneticModel: Boolean = true
        set(value) {
            field = value
            buildWMMEstimator()
        }

    /**
     * Obtains magnetic field declination of local NED reference system expressed in radians if
     * World Magnetic Model is used, otherwise zero is returned.
     * Magnetic field declination indicates how much deviation the heading angle has between
     * the magnetic north pole and the true geographic north pole.
     */
    var magneticDeclination: Double = 0.0
        private set

    /**
     * Returns magnetic field dip angle of local NED reference system expressed in radians if World
     * Magnetic Model is used, otherwise zero is returned.
     * Magnetic field dip angle indicates how much the magnetic field points towards Earth's center.
     * At magnetic equator dip angle is zero, at Norm magnetic pole is +90º, and at South magnetic
     * pole is -90º.
     * At the north hemisphere dip angle is positive (magnetic field points downwards), indicating
     * the vertical deviation of magnetic field respect local Earth surface at a given position
     * (latitude, longitude and height).
     * At the south hemisphere dip angle is negative (magnetic field points upwards), indicating
     * the vertical deviation of magnetic field respect local Earth surface at a given position
     * (latitude, longitude and height).
     */
    var magneticDip: Double = 0.0
        private set

    /**
     * Indicates whether [accelerometerNoiseStandardDeviation] is the measured white noise of the
     * sensor (for one sample at 50 Hz) and not a tuning value, so that the innovation gate of the
     * accelerometer takes into account that one sample has more noise at higher rates. Defaults to
     * false. See [KalmanAccelerometerCorrector.isAccelerometerNoiseMeasured].
     */
    var isAccelerometerNoiseMeasured: Boolean
        get() = accelerometerCorrector.isAccelerometerNoiseMeasured
        set(value) {
            accelerometerCorrector.isAccelerometerNoiseMeasured = value
        }

    /**
     * Indicates whether [magnetometerNoiseStandardDeviation] is the measured white noise of the
     * sensor (for one sample at 50 Hz) and not a tuning value, so that the innovation gate of the
     * magnetometer takes into account that one sample has more noise at higher rates. Defaults to
     * false. See [KalmanMagnetometerCorrector.isMagnetometerNoiseMeasured].
     */
    var isMagnetometerNoiseMeasured: Boolean
        get() = magnetometerCorrector.isMagnetometerNoiseMeasured
        set(value) {
            magnetometerCorrector.isMagnetometerNoiseMeasured = value
        }

    /**
     * Returns magnetic flux density reference expressed in local NED reference system and in
     * Teslas (T).
     * This is estimated with the World Magnetic Model if a location is available, otherwise it is
     * derived from the first magnetometer measurement (or it is a zero triad if the magnetometer
     * is not used or there is no measurement yet).
     */
    var magneticFluxDensity: MagneticFluxDensityTriad = MagneticFluxDensityTriad()
        private set

    /**
     * Expected gravity norm at the current location, in meters per squared second (m/s^2).
     * If no location is available, average gravity at sea level ([EARTH_GRAVITY]) is used
     * instead. It is the reference of the accelerometer correction and of [accelerationGate].
     */
    var gravityNorm: Double = EARTH_GRAVITY
        private set

    /**
     * Time elapsed between the last two processed samples, in seconds, derived from their
     * timestamps. Zero until two samples have been processed and after a reset.
     */
    var timeIntervalSeconds: Double = 0.0
        private set

    /**
     * Indicates whether the attitude has been initialized (a first valid sample was processed).
     */
    var isInitialized: Boolean = false
        private set

    /**
     * Indicates whether the accelerometer was used to correct the attitude in the last processed
     * sample. It is false when the sample was gated (free fall or large dynamic acceleration).
     */
    var isLastAccelerometerUpdateAccepted: Boolean = false
        private set

    /**
     * Indicates whether the magnetometer was used to correct the attitude in the last processed
     * sample. It is false when the magnetometer is not used or the sample was gated.
     */
    var isLastMagnetometerUpdateAccepted: Boolean = false
        private set

    /**
     * Estimated external (non gravitational) acceleration of the device in the local NED
     * navigation frame, in m/s^2: the measured specific force minus the reaction to gravity and
     * the estimated accelerometer bias, rotated with the estimated attitude. It is only updated
     * on samples where the accelerometer correction runs. Null if [computeExternalAcceleration]
     * is false. The returned instance is reused; use [getNedExternalAcceleration] to copy it.
     */
    val nedExternalAcceleration: AccelerationTriad?
        get() = if (computeExternalAcceleration) {
            nedA
        } else {
            null
        }

    /**
     * Estimated external (non gravitational) acceleration of the device in ECEF axes, in m/s^2
     * (see [nedExternalAcceleration]). Null if [computeExternalAcceleration] is false. The
     * returned instance is reused; use [getEcefExternalAcceleration] to copy it.
     */
    val ecefExternalAcceleration: AccelerationTriad?
        get() = if (computeExternalAcceleration) {
            ecefA
        } else {
            null
        }

    /**
     * Estimated external (non gravitational) acceleration of the device in the body frame with
     * NED axes, in m/s^2 (see [nedExternalAcceleration]). Null if [computeExternalAcceleration]
     * is false. The returned instance is reused; use [getBodyExternalAcceleration] to copy it.
     */
    val bodyExternalAcceleration: AccelerationTriad?
        get() = if (computeExternalAcceleration) {
            bodyA
        } else {
            null
        }

    /**
     * Estimated device attitude as a body-to-ECEF Hamilton quaternion: [bodyAttitude] composed
     * with the rotation from the local NED frame at [location] to ECEF (the identity when no
     * location is set). Updated in place on every sample.
     */
    val ecefAttitude = Quaternion()

    /**
     * Estimated device attitude as a navigation-to-body quaternion: it converts from local NED
     * coordinates to body coordinates (inverse of [bodyAttitude]). Updated in place on every
     * sample.
     */
    val nedAttitude = Quaternion()

    /**
     * Estimated device attitude as a body-to-navigation (local NED) Hamilton quaternion, the
     * convention of the library: it converts from body coordinates to local NED coordinates.
     * This is the attitude of the device respect to the local navigation frame, and the one
     * notified to the listener. Updated in place on every sample, so it must be copied to keep a
     * value across samples.
     */
    val bodyAttitude = Quaternion()

    /**
     * Euler angles associated to estimated body to NED attitude.
     * Array contains roll, pitch and yaw angles expressed in radians (rad) and following order
     * indicated here.
     * This is only available if [computeEulerAngles] is true.
     */
    val eulerAngles: DoubleArray?
        get() = if (computeEulerAngles) {
            internalEulerAngles
        } else {
            null
        }

    /**
     * Error covariance of estimated quaternion attitude (body to NED).
     * This is only available if [computeCovariances] is true.
     */
    val nedAttitudeCovariance: Matrix?
        get() = if (computeCovariances) {
            internalNedQCovariance
        } else {
            null
        }

    /**
     * Error covariance of estimated Euler angles for NED attitude.
     * This is only available if [computeCovariances] and [computeEulerAnglesCovariance] are true.
     */
    val eulerAnglesCovariance: Matrix?
        get() = if (computeCovariances && computeEulerAnglesCovariance) {
            internalEulerCovariance
        } else {
            null
        }

    /**
     * Estimated gyroscope bias (3x1): body frame with NED axes, radians per second (rad/s). It
     * is the residual bias left after the compensation applied to the samples. Without
     * magnetometer its component along gravity is not observable. Updated in place.
     */
    val bg = Matrix(AngularSpeedTriad.COMPONENTS, 1)

    /**
     * Estimated accelerometer bias (3x1): body frame with NED axes, meters per squared second
     * (m/s^2). It is weakly observable (only with enough rotation). Updated in place.
     */
    val ba = Matrix(AccelerationTriad.COMPONENTS, 1)

    /**
     * Continuous time noise matrix (3x3) of the gyroscope bias random walk used by the
     * prediction: [gyroscopeBiasNoisePsd] on the diagonal, in (rad/s)^2/s.
     */
    val qbg: Matrix =
        Matrix.identity(AngularSpeedTriad.COMPONENTS, AngularSpeedTriad.COMPONENTS)

    /**
     * Continuous time noise matrix (3x3) of the accelerometer bias random walk used by the
     * prediction: [accelerometerBiasNoisePsd] on the diagonal, in (m/s^2)^2/s.
     */
    val qba: Matrix =
        Matrix.identity(AccelerationTriad.COMPONENTS, AccelerationTriad.COMPONENTS)

    /**
     * Gets the state error covariance matrix (9x9) of the filter after the last update, for the
     * error state `[q_e; b_g; b_a]`: attitude error (dimensionless, half the angle error),
     * gyroscope bias ((rad/s)^2) and accelerometer bias ((m/s^2)^2).
     * The covariance is symmetric and positive semi-definite. The internal instance is returned.
     */
    val kalmanErrorCovariance: Matrix
        get() = kalmanErrorCovCorrected

    /**
     * Contains magnetic flux density at current location expressed in local NED reference system
     * used internally.
     * This is only available if World Magnetic Model is used, otherwise a zero triad is returned.
     */
    private val nedMagneticFluxDensity = NEDMagneticFluxDensity()

    /**
     * Indicates whether the magnetic reference comes from the World Magnetic Model.
     */
    private var hasWmmReference = false

    /**
     * Time (milliseconds) used to estimate the World Magnetic Model reference.
     */
    private var referenceTimeMillis = 0L

    /**
     * Instance to be reused to compute year with fractional part when World Magnetic Model is
     * taken into account for magnetic dip and declination estimation purposes.
     */
    private val calendar = GregorianCalendar()

    /**
     * Estimator of magnetic dip an declination angles if world magnetic model is taken into
     * account.
     */
    private var wmmEstimator: WMMEarthMagneticFluxDensityEstimator? = null

    /**
     * Position expressed in NED coordinates being reused.
     */
    private val nedPosition = NEDPosition()

    /**
     * Gravity expressed in NED coordinates.
     */
    private val nedGravity = NEDGravity()

    /**
     * Rotation matrix to convert local NED coordinates to ECEF ones.
     */
    private val nedToEcefMatrix = Matrix(Rotation3D.INHOM_COORDS, Rotation3D.INHOM_COORDS)

    /**
     * Internal estimated external acceleration applied on the device expressed in NED coordinates
     * respect to device body.
     */
    private val bodyA = AccelerationTriad()

    /**
     * Internal estimated external acceleration applied on the device expressed in leveled local NED
     * coordinates respect to Earth.
     */
    private val nedA = AccelerationTriad()

    /**
     * Internal estimated external acceleration applied on device expressed in ECEF coordinates
     * respect to Earth.
     */
    private val ecefA = AccelerationTriad()

    /**
     * [bodyA] expressed in matrix form.
     */
    private val bodyAMatrix = Matrix(AccelerationTriad.COMPONENTS, 1)

    /**
     * [nedA] expressed in matrix form.
     */
    private val nedAMatrix = Matrix(AccelerationTriad.COMPONENTS, 1)

    /**
     * [ecefA] expressed in matrix form.
     */
    private val ecefAMatrix = Matrix(AccelerationTriad.COMPONENTS, 1)

    /**
     * Estimated covariance of the body to NED attitude quaternion.
     */
    private val internalNedQCovariance: Matrix = Matrix(Quaternion.N_PARAMS, Quaternion.N_PARAMS)

    /**
     * Euler angles of estimated attitude.
     * This is used internally and reused for performance reasons.
     */
    private val internalEulerAngles = DoubleArray(Quaternion.N_ANGLES)

    /**
     * Covariance of estimated Euler angles.
     */
    private val internalEulerCovariance: Matrix = Matrix(Quaternion.N_ANGLES, Quaternion.N_ANGLES)

    /**
     * Contains gyroscope data expressed in NED coordinates respect to body.
     */
    private val nedBodyAngularSpeedTriad: AngularSpeedTriad = AngularSpeedTriad()

    /**
     * Contains accelerometer data expressed in NED coordinates respect to body.
     * This is reused for performance reasons.
     */
    private val nedBodyAccelerationTriad: AccelerationTriad = AccelerationTriad()

    /**
     * Contains magnetometer data expressed in NED coordinates respect to body and in Teslas.
     */
    private val nedBodyMagneticFluxDensityTriad: MagneticFluxDensityTriad =
        MagneticFluxDensityTriad()

    /**
     * Contains magnetometer data in NED coordinates as provided (microteslas, hard iron removed).
     */
    private val rawNedBodyMagneticFluxDensityTriad: MagneticFluxDensityTriad =
        MagneticFluxDensityTriad()

    /**
     * Timestamp of previous sample expressed in nanoseconds.
     */
    private var previousTimestamp: Long = -1L

    /**
     * Timestamp of the last sample that carried a valid magnetometer measurement, in nanoseconds,
     * or -1 if there is none since the last reset. The magnetometer can be slower than the
     * filter, so its interval is not [timeIntervalSeconds].
     */
    private var previousMagnetometerTimestamp: Long = -1L

    /**
     * Interval between the last two valid magnetometer measurements, in seconds, limited to
     * [maxTimeIntervalSeconds]. Zero if there is no previous one. It scales the magnetometer
     * measurement covariance. Measurements rejected by a gate count as measurements.
     */
    private var magnetometerTimeIntervalSeconds: Double = 0.0

    /**
     * Contains attitude respect to body.
     * Because rotation is defined respect to body, rotation converts from body coordinates
     * to leveled local NED coordinates respect to Earth:
     * pn = bodyQ * pb
     */
    private val bodyQ: Quaternion = Quaternion()

    /**
     * Contains leveled local NED attitude respect to Earth (inverse of [bodyQ]).
     */
    private val nedQ: Quaternion = Quaternion()

    /**
     * Continuous time process noise covariance matrix.
     */
    private val q: Matrix =
        Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, KALMAN_FILTER_DYNAMIC_PARAMETERS)

    /**
     * Covariance measurement matrix of the gyroscope measurements.
     */
    private val rg: Matrix =
        Matrix.identity(AngularSpeedTriad.COMPONENTS, AngularSpeedTriad.COMPONENTS)

    /**
     * Predicts Kalman filter state using gyroscope measurements.
     */
    private val gyroscopePredictor = KalmanGyroscopePredictor(
        phiMatrixMethod,
        processNoiseCovarianceMethod,
        quaternionStepIntegrator,
        gyroscopeNoisePsd,
        gyroscopeBiasNoisePsd,
        accelerometerBiasNoisePsd
    )

    /**
     * Corrects Kalman filter state using accelerometer measurements.
     */
    private val accelerometerCorrector = KalmanAccelerometerCorrector(
        externalAccelerationCovarianceMatrixEstimationMethod
    )

    /**
     * Corrects Kalman filter state using magnetometer measurements.
     */
    private val magnetometerCorrector = KalmanMagnetometerCorrector()

    /**
     * Leveling processor used to initialize roll and pitch from the first accelerometer sample.
     */
    private val levelingProcessor = LevelingProcessor()

    /**
     * Kalman state before prediction step.
     */
    private val kalmanStatePrePredicted = Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, 1)

    /**
     * Kalman filter state error covariance matrix before prediction step.
     */
    private val kalmanErrorCovPrePredicted =
        Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, KALMAN_FILTER_DYNAMIC_PARAMETERS)

    /**
     * Kalman state after prediction step.
     */
    private val kalmanStatePostPredicted = Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, 1)

    /**
     * Kalman filter state error covariance matrix after prediction step.
     */
    private val kalmanErrorCovPostPredicted =
        Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, KALMAN_FILTER_DYNAMIC_PARAMETERS)

    /**
     * Corrected Kalman filter state after processing accelerometer measurement.
     */
    private val kalmanStateAccelerometerCorrected = Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, 1)

    /**
     * Kalman filter state error covariance matrix after accelerometer correction.
     */
    private val kalmanErrorCovAccelerometerCorrected =
        Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, KALMAN_FILTER_DYNAMIC_PARAMETERS)

    /**
     * Corrected Kalman filter state after processing magnetometer measurement.
     */
    private val kalmanStateCorrected = Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, 1)

    /**
     * Kalman filter state error covariance matrix after magnetometer correction.
     */
    private val kalmanErrorCovCorrected =
        Matrix(KALMAN_FILTER_DYNAMIC_PARAMETERS, KALMAN_FILTER_DYNAMIC_PARAMETERS)

    /**
     * Rotation matrix of [bodyQ] (converts from body to local NED coordinates).
     */
    private val bodyRotationMatrix: Matrix = Matrix(Rotation3D.INHOM_COORDS, Rotation3D.INHOM_COORDS)

    /**
     * Small-angle attitude covariance (body frame, full angle) used to derive the quaternion and
     * Euler angles covariances with the same code as [getAttitudeErrorCovariance]. Reused.
     */
    private val internalAttitudeCovariance = AttitudeCovariance()

    /**
     * Rotation quaternion to convert local NED coordinates to ECEF coordinates.
     */
    private val nedToEcefQ = Quaternion()

    /**
     * Temporary quaternions used internally.
     */
    private val tmpQ = Quaternion()

    /**
     * Attitude error quaternion built from the error state injected into the body attitude.
     */
    private val errorQ = Quaternion()

    /**
     * Quaternion of the rotation about the local NED down axis applied by [rotateAboutDown].
     */
    private val yawQ = Quaternion()

    /**
     * Temporary vectors used internally.
     */
    private val bodyMagneticMatrix = Matrix(MagneticFluxDensityTriad.COMPONENTS, 1)

    /**
     * Magnetic flux density expressed in local NED coordinates, obtained by rotating the body
     * measurement with the current attitude.
     */
    private val nedMagneticMatrix = Matrix(MagneticFluxDensityTriad.COMPONENTS, 1)

    /**
     * Accelerometer sensor measurement expressed in local NED coordinates.
     * This instance is being reused for performance reasons.
     */
    private val nedAccelerometerMeasurement = AccelerometerSensorMeasurement()

    /**
     * Gyroscope sensor measurement expressed in local NED coordinates.
     * This instance is being reused for performance reasons.
     */
    private val nedGyroscopeMeasurement = GyroscopeSensorMeasurement()

    /**
     * Magnetometer sensor measurement expressed in local NED coordinates.
     * This instance is being reused for performance reasons.
     */
    private val nedMagnetometerMeasurement = MagnetometerSensorMeasurement()

    init {
        // set small values for bias matrices in continuous time process noise covariance matrix
        // to avoid bias components being stuck at a given value
        qbg.multiplyByScalar(gyroscopeBiasNoisePsd)
        qba.multiplyByScalar(accelerometerBiasNoisePsd)

        accelerometerCorrector.accelerometerNoiseStandardDeviation =
            accelerometerNoiseStandardDeviation
        magnetometerCorrector.magnetometerNoiseStandardDeviation =
            magnetometerNoiseStandardDeviation
        magnetometerCorrector.maxRelativeNormDeviation = magnetometerNormTolerance
        magnetometerCorrector.yawOnlyGain = useYawOnlyMagnetometerGain

        buildWMMEstimator()
        reset()
    }

    /**
     * Gets estimated external acceleration applied on the device and expressed in leveled local NED
     * coordinates respect to Earth.
     *
     * @param result instance where result will be stored.
     * @return true if result was stored, false otherwise.
     */
    fun getNedExternalAcceleration(result: AccelerationTriad): Boolean {
        return if (computeExternalAcceleration) {
            result.copyFrom(nedA)
            true
        } else {
            false
        }
    }

    /**
     * Gets estimated external acceleration applied on the device end expressed in ECEF coordinates
     * respect to Earth.
     *
     * @param result instance where result will be stored.
     * @return true if result was stored, false otherwise.
     */
    fun getEcefExternalAcceleration(result: AccelerationTriad): Boolean {
        return if (computeExternalAcceleration) {
            result.copyFrom(ecefA)
            true
        } else {
            false
        }
    }

    /**
     * Gets estimated external acceleration applied on the device expressed in NED coordinates
     * respect to device body.
     *
     * @param result instance where result will be stored.
     * @return true if result was stored, false otherwise.
     */
    fun getBodyExternalAcceleration(result: AccelerationTriad): Boolean {
        return if (computeExternalAcceleration) {
            result.copyFrom(bodyA)
            true
        } else {
            false
        }
    }

    /**
     * Gets Euler angles associated to estimated body to NED attitude.
     * Array contains roll, pitch and yaw angles expressed in radians (rad) and following order
     * indicated here.
     * This is only available if [computeEulerAngles] is true.
     *
     * @param result instance where result will be stored.
     * @return true if result was stored, false otherwise.
     */
    fun getEulerAngles(result: DoubleArray): Boolean {
        return if (computeEulerAngles) {
            internalEulerAngles.copyInto(result)
            true
        } else {
            false
        }
    }

    /**
     * Gets error covariance of estimated quaternion attitude (body to NED).
     * This is only available if [computeCovariances] is true.
     *
     * @param result instance where result will be stored.
     * @return true if result was stored, false otherwise.
     */
    fun getAttitudeCovariance(result: Matrix): Boolean {
        return if (computeCovariances) {
            result.copyFrom(internalNedQCovariance)
            true
        } else {
            false
        }
    }

    /**
     * Gets the covariance of the small rotation error of the attitude, as a full angle in rad^2
     * (4 times the 3x3 attitude block of [kalmanErrorCovariance], because the error quaternion
     * `q_e` is half the angle), resolved in the body frame, together with a copy of
     * [bodyAttitude]. Nothing is allocated.
     * Quaternion, Euler angles and rotation vector covariances can be derived from the result.
     * It is available as soon as an attitude has been estimated, whatever [computeCovariances]
     * (which only controls the per-sample quaternion and Euler angles covariances), because the
     * filter keeps its error covariance anyway.
     *
     * @param result instance where result will be stored (frame is set to
     * [AttitudeErrorFrame.BODY]).
     * @return true if result was stored, false otherwise.
     */
    fun getAttitudeErrorCovariance(result: AttitudeCovariance): Boolean {
        if (!isInitialized) {
            return false
        }

        result.setAttitude(bodyAttitude)
        result.setCovariance(kalmanErrorCovCorrected, 4.0)
        result.frame = AttitudeErrorFrame.BODY
        return true
    }

    /**
     * Gets error covariance of estimated Euler angles for NED attitude.
     * This is only available if [computeCovariances] and [computeEulerAnglesCovariance] are true.
     *
     * @param result instance where result will be stored.
     * @return true if result was stored, false otherwise.
     */
    fun getEulerAnglesCovariance(result: Matrix): Boolean {
        return if (computeCovariances && computeEulerAnglesCovariance) {
            result.copyFrom(internalEulerCovariance)
            true
        } else {
            false
        }
    }

    /**
     * Processes provided synced accelerometer, gyroscope and magnetometer measurement to obtain
     * an attitude.
     *
     * @param syncedMeasurement measurement to be processed, in ENU (as collected) or NED
     * coordinates: accelerometer in m/s^2, gyroscope in rad/s and magnetometer in microteslas.
     * Its timestamp (nanoseconds) is the time of the sample.
     * @return true if a new attitude is estimated; false if the accelerometer or the gyroscope
     * sample is missing, the magnetometer sample is missing while [useMagnetometer] is true, or
     * the sample was ignored (see the overload with single measurements).
     */
    fun process(syncedMeasurement: AccelerometerGyroscopeAndMagnetometerSyncedSensorMeasurement):
            Boolean {
        val accelerometerMeasurement = syncedMeasurement.accelerometerMeasurement
        val gyroscopeMeasurement = syncedMeasurement.gyroscopeMeasurement
        val magnetometerMeasurement = syncedMeasurement.magnetometerMeasurement
        return if (accelerometerMeasurement != null
            && gyroscopeMeasurement != null
            && (magnetometerMeasurement != null || !useMagnetometer)
        ) {
            process(
                accelerometerMeasurement,
                gyroscopeMeasurement,
                magnetometerMeasurement,
                syncedMeasurement.timestamp
            )
        } else {
            false
        }
    }

    /**
     * Processes provided synced accelerometer and gyroscope measurement to obtain a relative
     * attitude (the magnetometer is not used).
     *
     * @param syncedMeasurement measurement to be processed, in ENU (as collected) or NED
     * coordinates: accelerometer in m/s^2 and gyroscope in rad/s. Its timestamp (nanoseconds) is
     * the time of the sample.
     * @return true if a new attitude is estimated; false if either sample is missing or the
     * sample was ignored (see the overload with single measurements).
     */
    fun process(syncedMeasurement: AccelerometerAndGyroscopeSyncedSensorMeasurement): Boolean {
        val accelerometerMeasurement = syncedMeasurement.accelerometerMeasurement
        val gyroscopeMeasurement = syncedMeasurement.gyroscopeMeasurement
        return if (accelerometerMeasurement != null && gyroscopeMeasurement != null) {
            process(accelerometerMeasurement, gyroscopeMeasurement, syncedMeasurement.timestamp)
        } else {
            false
        }
    }

    /**
     * Processes provided accelerometer and gyroscope measurements at provided timestamp to obtain
     * an attitude, without using the magnetometer.
     * If [useMagnetometer] is true the first sample cannot be used to initialize the attitude, so
     * false is returned until a magnetometer measurement is provided.
     *
     * @param accelerometerMeasurement accelerometer measurement to be processed.
     * @param gyroscopeMeasurement gyroscope measurement to be processed.
     * @param timestamp timestamp when both measurements are assumed to occur. If not provided,
     * this is assumed to be gyroscope timestamp.
     * @return true if a new attitude is estimated, false otherwise.
     */
    fun process(
        accelerometerMeasurement: AccelerometerSensorMeasurement,
        gyroscopeMeasurement: GyroscopeSensorMeasurement,
        timestamp: Long = gyroscopeMeasurement.timestamp
    ): Boolean {
        return process(accelerometerMeasurement, gyroscopeMeasurement, null, timestamp)
    }

    /**
     * Processes provided accelerometer, gyroscope and magnetometer measurements at provided
     * timestamp to obtain an attitude.
     * The first valid sample initializes the attitude: its specific force must be within
     * [accelerationGate] of gravity and, when there is no World Magnetic Model reference (no
     * location), its magnetic field must have the magnitude of the Earth field (10 to 100
     * microteslas), because it becomes the magnetic reference until the next [reset]. Samples
     * with the same timestamp as the previous one, or that contain non finite values, are
     * ignored. A sample older than the previous one, or more than [maxTimeIntervalSeconds] newer,
     * resets the filter, which is initialized again from that sample.
     *
     * @param accelerometerMeasurement accelerometer measurement to be processed.
     * @param gyroscopeMeasurement gyroscope measurement to be processed.
     * @param magnetometerMeasurement magnetometer measurement to be processed (expressed in
     * microteslas, as provided by Android). It can be null, in which case no magnetometer
     * correction is done on this sample (but it is required to initialize the attitude if
     * [useMagnetometer] is true).
     * @param timestamp timestamp when both measurements are assumed to occur. If not provided,
     * this is assumed to be gyroscope timestamp.
     * @return true if a new attitude is estimated, false otherwise.
     */
    fun process(
        accelerometerMeasurement: AccelerometerSensorMeasurement,
        gyroscopeMeasurement: GyroscopeSensorMeasurement,
        magnetometerMeasurement: MagnetometerSensorMeasurement?,
        timestamp: Long = gyroscopeMeasurement.timestamp
    ): Boolean {
        val corrector = measurementCorrector
        processMeasurement(
            accelerometerMeasurement,
            nedAccelerometerMeasurement,
            nedBodyAccelerationTriad,
            corrector
        )
        processMeasurement(
            gyroscopeMeasurement,
            nedGyroscopeMeasurement,
            nedBodyAngularSpeedTriad,
            nedBodyAccelerationTriad,
            corrector
        )
        val hasMagnetometer = useMagnetometer && magnetometerMeasurement != null
        if (hasMagnetometer && magnetometerMeasurement != null) {
            processMeasurement(
                magnetometerMeasurement,
                nedMagnetometerMeasurement,
                rawNedBodyMagneticFluxDensityTriad,
                corrector
            )
            convertToTeslas(rawNedBodyMagneticFluxDensityTriad, nedBodyMagneticFluxDensityTriad)
        }

        if (!areFinite(nedBodyAngularSpeedTriad) || !areFinite(nedBodyAccelerationTriad)) {
            return false
        }
        val magnetometerValid = hasMagnetometer && areFinite(nedBodyMagneticFluxDensityTriad)

        if (isInitialized) {
            val elapsed =
                TimeConverter.nanosecondToSecond((timestamp - previousTimestamp).toDouble())
            if (elapsed < 0.0 || elapsed > maxTimeIntervalSeconds) {
                // timestamps restarted (e.g. a new recording) or samples were lost for too
                // long: the state is no longer valid, start again from this sample
                reset()
            }
        }

        if (!isInitialized) {
            if (useMagnetometer && !magnetometerValid) {
                return false
            }
            if (!initializeAttitude(magnetometerValid)) {
                return false
            }
            previousTimestamp = timestamp
            if (magnetometerValid) {
                previousMagnetometerTimestamp = timestamp
            }
            timeIntervalSeconds = 0.0
            isInitialized = true
            publish()
            return true
        }

        val dt = TimeConverter.nanosecondToSecond((timestamp - previousTimestamp).toDouble())
        if (!(dt > 0.0) || !dt.isFinite()) {
            return false
        }
        timeIntervalSeconds = dt
        previousTimestamp = timestamp
        if (magnetometerValid) {
            updateMagnetometerTimeInterval(timestamp)
        }

        refreshMagneticReferenceIfStale()

        predict()
        symmetrize(kalmanErrorCovCorrected)

        if (isAccelerometerCorrectionEnabled &&
            abs(accelerationNorm() - gravityNorm) <= accelerationGate
        ) {
            correctAccelerometer()
            isLastAccelerometerUpdateAccepted = true
        } else {
            skipAccelerometer()
            isLastAccelerometerUpdateAccepted = false
        }
        symmetrize(kalmanErrorCovAccelerometerCorrected)

        isLastMagnetometerUpdateAccepted = false
        if (magnetometerValid && isMagnetometerDipAccepted()) {
            correctMagnetometer()
            isLastMagnetometerUpdateAccepted = magnetometerCorrector.isLastUpdateAccepted
        } else {
            kalmanStateCorrected.copyFrom(kalmanStateAccelerometerCorrected)
            kalmanErrorCovCorrected.copyFrom(kalmanErrorCovAccelerometerCorrected)
        }
        symmetrize(kalmanErrorCovCorrected)

        publish()
        return true
    }

    /**
     * Resets internal parameters so that the filter returns to its initial state: attitude,
     * biases, predictor state, history of residuals used to estimate external acceleration and
     * covariance are cleared. The next sample initializes the attitude again.
     */
    fun reset() {
        isInitialized = false
        isLastAccelerometerUpdateAccepted = false
        isLastMagnetometerUpdateAccepted = false
        previousTimestamp = -1L
        previousMagnetometerTimestamp = -1L
        timeIntervalSeconds = 0.0
        magnetometerTimeIntervalSeconds = 0.0

        // attitude
        bodyQ.setFromEulerAngles(0.0, 0.0, 0.0)
        bodyQ.inverse(nedQ)
        bodyAttitude.fromQuaternion(bodyQ)
        nedAttitude.fromQuaternion(nedQ)
        ecefAttitude.fromQuaternion(nedToEcefQ)

        // reset Kalman filter matrices
        kalmanStatePrePredicted.initialize(0.0)
        kalmanStatePostPredicted.initialize(0.0)
        kalmanStateAccelerometerCorrected.initialize(0.0)
        kalmanStateCorrected.initialize(0.0)

        kalmanErrorCovPostPredicted.initialize(0.0)
        kalmanErrorCovAccelerometerCorrected.initialize(0.0)

        initKalmanErrorCov()

        // biases
        bg.initialize(0.0)
        ba.initialize(0.0)

        // predictor and correctors (including Suh's history of residuals)
        gyroscopePredictor.reset()
        accelerometerCorrector.reset()
        rg.copyFrom(gyroscopePredictor.rg)
        q.copyFrom(gyroscopePredictor.q)
        qbg.copyFrom(gyroscopePredictor.qbg)
        qba.copyFrom(gyroscopePredictor.qba)

        // external acceleration
        bodyA.setValueCoordinates(0.0, 0.0, 0.0)
        nedA.setValueCoordinates(0.0, 0.0, 0.0)
        ecefA.setValueCoordinates(0.0, 0.0, 0.0)

        // outputs
        internalEulerAngles.fill(0.0)
        internalNedQCovariance.initialize(0.0)
        internalEulerCovariance.initialize(0.0)

        // magnetic reference derived from measurements is discarded
        estimatePropertiesDependingOnLocation()
    }

    /**
     * Initializes the state error covariance matrix with non-zero values: variance of the
     * attitude error (0.2, uncertain), gyroscope bias (1e-7 (rad/s)^2, i.e. 3e-4 rad/s, the
     * residual after Android's own calibration; the process noise lets it grow) and accelerometer
     * bias (1e-3 (m/s^2)^2, i.e. 0.03 m/s^2). Large bias priors let the filter explain tilt
     * prediction errors and slow external accelerations as bias, which made the attitude drift.
     */
    fun initKalmanErrorCov() {
        val qErrorVar = 0.2
        Matrix.identity(kalmanErrorCovCorrected)
        for (i in 0 until 3) {
            kalmanErrorCovCorrected.setElementAt(i, i, qErrorVar)
        }

        val bgVar = initialGyroscopeBiasVariance
        for (i in 3 until 6) {
            kalmanErrorCovCorrected.setElementAt(i, i, bgVar)
        }

        val baVar = initialAccelerometerBiasVariance
        for (i in 6 until 9) {
            kalmanErrorCovCorrected.setElementAt(i, i, baVar)
        }

        kalmanErrorCovPrePredicted.copyFrom(kalmanErrorCovCorrected)
        kalmanErrorCovPostPredicted.copyFrom(kalmanErrorCovCorrected)
    }

    /**
     * Initializes the attitude by leveling the first accelerometer sample and, if the magnetometer
     * is used, by aligning the heading with the magnetic reference.
     *
     * @param magnetometerValid true if a valid magnetometer measurement is available.
     * @return true if attitude was initialized, false if the sample cannot be used (specific
     * force not dominated by gravity, or implausible magnetic field when it is the reference).
     */
    private fun initializeAttitude(magnetometerValid: Boolean): Boolean {
        val fx = nedBodyAccelerationTriad.valueX
        val fy = nedBodyAccelerationTriad.valueY
        val fz = nedBodyAccelerationTriad.valueZ
        val forceNorm = sqrt(fx * fx + fy * fy + fz * fz)
        if (forceNorm < MIN_NORM || abs(forceNorm - gravityNorm) > accelerationGate) {
            // the specific force is not dominated by gravity (free fall, shaking): leveling
            // would be wrong, wait for a better sample
            return false
        }
        if (magnetometerValid && !hasWmmReference) {
            // the first sample becomes the magnetic reference of the whole run, so it must at
            // least have the magnitude of the Earth field
            val fieldNorm = nedBodyMagneticFluxDensityTriad.norm
            if (fieldNorm < MIN_EARTH_FIELD_NORM || fieldNorm > MAX_EARTH_FIELD_NORM) {
                return false
            }
        }

        // roll and pitch (yaw = 0)
        levelingProcessor.process(fx, fy, fz)
        bodyQ.fromQuaternion(levelingProcessor.attitude)

        if (magnetometerValid) {
            nedBodyMagneticFluxDensityTriad.getValuesAsMatrix(bodyMagneticMatrix)
            val norm = sqrt(
                bodyMagneticMatrix.getElementAtIndex(0).let { it * it } +
                        bodyMagneticMatrix.getElementAtIndex(1).let { it * it } +
                        bodyMagneticMatrix.getElementAtIndex(2).let { it * it }
            )
            // tilt-compensated heading
            bodyQ.toMatrixRotation(bodyRotationMatrix)
            bodyRotationMatrix.multiply(bodyMagneticMatrix, nedMagneticMatrix)
            val mn = nedMagneticMatrix.getElementAtIndex(0)
            val me = nedMagneticMatrix.getElementAtIndex(1)
            if (norm > MIN_NORM && sqrt(mn * mn + me * me) / norm >= MIN_HORIZONTAL_RATIO) {
                val measuredHeading = atan2(me, mn)
                val referenceHeading = if (hasWmmReference) {
                    atan2(magneticFluxDensity.valueY, magneticFluxDensity.valueX)
                } else {
                    0.0
                }
                rotateAboutDown(referenceHeading - measuredHeading)
            }

            if (!hasWmmReference) {
                // reference field derived from the measurement, with zero declination
                bodyQ.toMatrixRotation(bodyRotationMatrix)
                bodyRotationMatrix.multiply(bodyMagneticMatrix, nedMagneticMatrix)
                magneticFluxDensity.setValueCoordinatesAndUnit(
                    nedMagneticMatrix.getElementAtIndex(0),
                    nedMagneticMatrix.getElementAtIndex(1),
                    nedMagneticMatrix.getElementAtIndex(2),
                    MagneticFluxDensityUnit.TESLA
                )
            }
        }

        bodyQ.normalize()
        applyAttitude()

        // filter state
        kalmanStatePrePredicted.initialize(0.0)
        kalmanStatePostPredicted.initialize(0.0)
        kalmanStateAccelerometerCorrected.initialize(0.0)
        kalmanStateCorrected.initialize(0.0)
        initKalmanErrorCov()
        kalmanErrorCovAccelerometerCorrected.copyFrom(kalmanErrorCovCorrected)

        // seed the predictor with the current angular speed (zero time interval, no prediction)
        gyroscopePredictor.nedBodyAngularSpeedTriad = nedBodyAngularSpeedTriad
        gyroscopePredictor.timeIntervalSeconds = 0.0
        gyroscopePredictor.kalmanStatePrePredicted = kalmanStateCorrected
        gyroscopePredictor.kalmanErrorCovPrePredicted = kalmanErrorCovCorrected
        gyroscopePredictor.previousBodyQ = bodyQ
        gyroscopePredictor.predict()

        isLastAccelerometerUpdateAccepted = false
        isLastMagnetometerUpdateAccepted = false
        return true
    }

    /**
     * Rotates the attitude an angle about the local NED down axis (world frame rotation).
     *
     * @param angle angle to rotate expressed in radians.
     */
    private fun rotateAboutDown(angle: Double) {
        yawQ.a = cos(angle / 2.0)
        yawQ.b = 0.0
        yawQ.c = 0.0
        yawQ.d = sin(angle / 2.0)
        Quaternion.product(yawQ, bodyQ, tmpQ)
        bodyQ.fromQuaternion(tmpQ)
    }

    /**
     * Gets the norm of the measured specific force.
     *
     * @return norm of the measured specific force expressed in m/s^2.
     */
    private fun accelerationNorm(): Double {
        val fx = nedBodyAccelerationTriad.valueX
        val fy = nedBodyAccelerationTriad.valueY
        val fz = nedBodyAccelerationTriad.valueZ
        return sqrt(fx * fx + fy * fy + fz * fz)
    }

    /**
     * Refreshes the World Magnetic Model reference if current date is not provided and the last
     * reference is stale.
     */
    private fun refreshMagneticReferenceIfStale() {
        if (currentDate == null && wmmEstimator != null && this.location != null &&
            abs(System.currentTimeMillis() - referenceTimeMillis) > WMM_UPDATE_INTERVAL_MILLIS
        ) {
            estimatePropertiesDependingOnLocation()
        }
    }

    /**
     * Predicts expected orientation, orientation error, gyroscope and accelerometer biases using
     * current gyroscope measurements and current orientation estimation.
     */
    private fun predict() {
        kalmanStatePrePredicted.copyFrom(kalmanStateCorrected)
        kalmanErrorCovPrePredicted.copyFrom(kalmanErrorCovCorrected)

        gyroscopePredictor.kalmanStatePrePredicted = kalmanStatePrePredicted
        gyroscopePredictor.kalmanErrorCovPrePredicted = kalmanErrorCovPrePredicted
        gyroscopePredictor.previousBodyQ = bodyQ
        gyroscopePredictor.nedBodyAngularSpeedTriad = nedBodyAngularSpeedTriad
        gyroscopePredictor.timeIntervalSeconds = timeIntervalSeconds

        gyroscopePredictor.predict()

        rg.copyFrom(gyroscopePredictor.rg)
        q.copyFrom(gyroscopePredictor.q)
        qbg.copyFrom(gyroscopePredictor.qbg)
        qba.copyFrom(gyroscopePredictor.qba)
        kalmanStatePostPredicted.copyFrom(gyroscopePredictor.kalmanStatePostPredicted)
        kalmanErrorCovPostPredicted.copyFrom(gyroscopePredictor.kalmanErrorCovPostPredicted)

        kalmanStateCorrected.copyFrom(kalmanStatePostPredicted)
        kalmanErrorCovCorrected.copyFrom(kalmanErrorCovPostPredicted)
        bodyQ.fromQuaternion(gyroscopePredictor.predictedBodyQ)
        bodyQ.normalize()
        applyAttitude()
    }

    /**
     * Corrects Kalman filter state using accelerometer measurements.
     */
    private fun correctAccelerometer() {
        accelerometerCorrector.restrictHeadingCorrection = !useMagnetometer
        accelerometerCorrector.timeIntervalSeconds = timeIntervalSeconds
        accelerometerCorrector.predictedBodyQ = bodyQ
        accelerometerCorrector.nedBodyAccelerationTriad = nedBodyAccelerationTriad
        accelerometerCorrector.kalmanErrorCovPostPredicted = kalmanErrorCovCorrected
        accelerometerCorrector.kalmanStatePostPredicted = kalmanStateCorrected

        accelerometerCorrector.correct()

        // Kalman filter state error covariance
        kalmanErrorCovAccelerometerCorrected.copyFrom(
            accelerometerCorrector.kalmanErrorCovAccelerometerCorrected
        )

        // Kalman filter state (error quaternion already injected and reset by the corrector)
        kalmanStateAccelerometerCorrected.copyFrom(
            accelerometerCorrector.kalmanStateAccelerometerCorrected
        )

        // attitude
        bodyQ.fromQuaternion(accelerometerCorrector.bodyQ)
        bodyQ.normalize()
        applyAttitude()

        if (computeExternalAcceleration) {
            // external acceleration in body coordinates
            bodyA.copyFrom(accelerometerCorrector.externalAcceleration)
            bodyA.getValuesAsMatrix(bodyAMatrix)

            // convert body external acceleration to leveled local NED coordinates respect to Earth
            bodyQ.toMatrixRotation(bodyRotationMatrix)
            bodyRotationMatrix.multiply(bodyAMatrix, nedAMatrix)
            nedA.setValueCoordinates(nedAMatrix)

            // convert leveled local NED coordinates to ECEF coordinates respect to Earth
            nedToEcefMatrix.multiply(nedAMatrix, ecefAMatrix)
            ecefA.setValueCoordinates(ecefAMatrix)
        }
    }

    /**
     * Skips the accelerometer update (the external acceleration estimate is kept frozen), only
     * injecting the predicted attitude error into the attitude.
     */
    private fun skipAccelerometer() {
        kalmanStateAccelerometerCorrected.copyFrom(kalmanStateCorrected)
        kalmanErrorCovAccelerometerCorrected.copyFrom(kalmanErrorCovCorrected)
        injectErrorState(kalmanStateAccelerometerCorrected)
    }

    /**
     * Updates [magnetometerTimeIntervalSeconds] with a sample that carries a valid magnetometer
     * measurement.
     *
     * @param timestamp timestamp of the sample, in nanoseconds.
     */
    private fun updateMagnetometerTimeInterval(timestamp: Long) {
        magnetometerTimeIntervalSeconds = if (previousMagnetometerTimestamp >= 0L) {
            min(
                TimeConverter.nanosecondToSecond(
                    (timestamp - previousMagnetometerTimestamp).toDouble()
                ),
                maxTimeIntervalSeconds
            )
        } else {
            0.0
        }
        previousMagnetometerTimestamp = timestamp
    }

    /**
     * Corrects Kalman filter state using magnetometer measurements.
     */
    private fun correctMagnetometer() {
        magnetometerCorrector.magnetometerNoiseStandardDeviation =
            magnetometerNoiseStandardDeviation
        magnetometerCorrector.timeIntervalSeconds = magnetometerTimeIntervalSeconds
        magnetometerCorrector.correctedBodyQ = bodyQ
        magnetometerCorrector.nedBodyMagneticFluxDensityTriad = nedBodyMagneticFluxDensityTriad
        magnetometerCorrector.magneticFluxDensity = magneticFluxDensity
        magnetometerCorrector.kalmanErrorCovAccelerometerCorrected =
            kalmanErrorCovAccelerometerCorrected
        magnetometerCorrector.kalmanStateAccelerometerCorrected = kalmanStateAccelerometerCorrected

        magnetometerCorrector.correct()

        // get results
        kalmanStateCorrected.copyFrom(magnetometerCorrector.kalmanStateMagnetometerCorrected)
        kalmanErrorCovCorrected.copyFrom(magnetometerCorrector.kalmanErrorCovMagnetometerCorrected)

        // inject attitude error into the attitude and reset it
        injectErrorState(kalmanStateCorrected)
    }

    /**
     * Injects the attitude error (first 3 elements of the state) into the attitude quaternion
     * `q <- q * [1; q_e] / |.|` and sets it to zero.
     *
     * Attitude injection, normalisation and reset of `q_e`, Suh (2010) eqs. 20a–20d, with the
     * multiplicative error quaternion `[1; q_e]` of eqs. 5, 6 (as cited by Bisogni's
     * implementation). Unlike Bisogni's implementation, the scalar part is not forced to be non
     * negative; `q` and `-q` are the same rotation.
     *
     * @param state Kalman state containing the attitude error, which is reset to zero.
     */
    private fun injectErrorState(state: Matrix) {
        errorQ.a = 1.0
        errorQ.b = state.getElementAtIndex(0)
        errorQ.c = state.getElementAtIndex(1)
        errorQ.d = state.getElementAtIndex(2)
        Quaternion.product(bodyQ, errorQ, tmpQ)
        bodyQ.fromQuaternion(tmpQ)
        bodyQ.normalize()
        for (i in 0 until Quaternion.N_ANGLES) {
            state.setElementAtIndex(i, 0.0)
        }
        applyAttitude()
    }

    /**
     * Checks whether the dip angle of the measured field, using current attitude, is close to the
     * reference one.
     *
     * @return true if the magnetometer can be used, false otherwise.
     */
    private fun isMagnetometerDipAccepted(): Boolean {
        val referenceNorm = magneticFluxDensity.norm
        val measuredNorm = nedBodyMagneticFluxDensityTriad.norm
        if (!(referenceNorm > 0.0) || !(measuredNorm > 0.0)) {
            // reference or measurement not usable, let the corrector decide
            return true
        }

        nedBodyMagneticFluxDensityTriad.getValuesAsMatrix(bodyMagneticMatrix)
        bodyQ.toMatrixRotation(bodyRotationMatrix)
        bodyRotationMatrix.multiply(bodyMagneticMatrix, nedMagneticMatrix)
        val measuredDip = asin((nedMagneticMatrix.getElementAtIndex(2) / measuredNorm).coerceIn(-1.0, 1.0))
        val referenceDip = asin((magneticFluxDensity.valueZ / referenceNorm).coerceIn(-1.0, 1.0))
        return abs(measuredDip - referenceDip) <= magneticDipTolerance
    }

    /**
     * Updates attitude outputs from [bodyQ].
     */
    private fun applyAttitude() {
        bodyQ.inverse(nedQ)
        nedQ.normalize()
        bodyAttitude.fromQuaternion(bodyQ)
        nedAttitude.fromQuaternion(nedQ)

        // q_b_e = q_n_e * q_b_n
        Quaternion.product(nedToEcefQ, bodyQ, tmpQ)
        tmpQ.normalize()
        ecefAttitude.fromQuaternion(tmpQ)
    }

    /**
     * Publishes the results: biases, covariances, Euler angles and notifies the listener.
     */
    private fun publish() {
        for (i in 0 until AngularSpeedTriad.COMPONENTS) {
            bg.setElementAtIndex(i, kalmanStateCorrected.getElementAtIndex(3 + i))
            ba.setElementAtIndex(i, kalmanStateCorrected.getElementAtIndex(6 + i))
        }

        processCovariance()

        processorListener?.onProcessed(
            this,
            bodyAttitude,
            eulerAngles,
            nedAttitudeCovariance,
            eulerAnglesCovariance,
            bg,
            ba
        )
    }

    /**
     * Processes covariances and Euler angles of estimated results.
     */
    private fun processCovariance() {
        val computeEulerCovariance = computeCovariances && computeEulerAnglesCovariance
        if (computeCovariances) {
            // q_e is half the rotation error, so the full angle covariance is 4 times its block
            internalAttitudeCovariance.setAttitude(bodyQ)
            internalAttitudeCovariance.setCovariance(kalmanErrorCovCorrected, 4.0)
            internalAttitudeCovariance.frame = AttitudeErrorFrame.BODY
            if (computeEulerCovariance) {
                internalAttitudeCovariance.getQuaternionAndEulerAnglesCovariance(
                    internalNedQCovariance,
                    internalEulerCovariance
                )
                symmetrize(internalEulerCovariance)
            } else {
                internalAttitudeCovariance.getQuaternionCovariance(internalNedQCovariance)
            }
            symmetrize(internalNedQCovariance)
        }

        if (computeEulerAngles || computeEulerCovariance) {
            bodyQ.toEulerAngles(internalEulerAngles)
        }
    }

    /**
     * Estimates properties that depend on current location, such as magnetic field dip angle,
     * gravity norm, magnetic reference or ECEF-NED conversion matrix.
     */
    private fun estimatePropertiesDependingOnLocation() {
        val wmmEstimator = this.wmmEstimator
        val location = this.location

        hasWmmReference = false
        if (location != null) {
            location.toNEDPosition(nedPosition)
            if (wmmEstimator != null) {
                referenceTimeMillis = currentDate?.time ?: System.currentTimeMillis()
                val year = year(calendar, referenceTimeMillis)
                magneticDip = wmmEstimator.getDip(nedPosition, year)
                magneticDeclination = wmmEstimator.getDeclination(nedPosition, year)

                // World Magnetic Model provides the field in Teslas
                wmmEstimator.estimate(nedPosition, year, nedMagneticFluxDensity)
                nedMagneticFluxDensity.getCoordinatesAsTriad(magneticFluxDensity)
                hasWmmReference = true
            }

            NEDGravityEstimator.estimateGravity(nedPosition, nedGravity)
            gravityNorm = nedGravity.norm

            CoordinateTransformation.nedToEcefMatrix(
                nedPosition.latitude,
                nedPosition.longitude,
                nedToEcefMatrix
            )
        } else {
            gravityNorm = EARTH_GRAVITY

            Matrix.identity(nedToEcefMatrix)
        }

        nedToEcefQ.fromInhomogeneousMatrix(nedToEcefMatrix)
        nedToEcefQ.normalize()

        // once initialized, the reference in use (derived from the first measurement when there
        // is no World Magnetic Model reference) is kept: clearing it would make the magnetometer
        // corrector reject every sample until the next reset
        if (!hasWmmReference && !isInitialized) {
            magneticDip = 0.0
            magneticDeclination = 0.0
            magneticFluxDensity.setValueCoordinatesAndUnit(
                0.0,
                0.0,
                0.0,
                MagneticFluxDensityUnit.TESLA
            )
        }

        accelerometerCorrector.gravityNorm = gravityNorm
    }

    /**
     * Builds the World Magnetic Model estimator if it is used: [useWorldMagneticModel] and
     * [useMagnetometer] are both true. Otherwise it is released.
     */
    private fun buildWMMEstimator() {
        wmmEstimator = if (useWorldMagneticModel && useMagnetometer) {
            val model = worldMagneticModel
            if (model != null) {
                WMMEarthMagneticFluxDensityEstimator(model)
            } else {
                WMMEarthMagneticFluxDensityEstimator()
            }
        } else {
            null
        }
        estimatePropertiesDependingOnLocation()
    }

    /**
     * Constants of the attitude processor: default noise levels of the sensors, default bias
     * priors and gates, and the parameters of the Kalman filter and of the World Magnetic Model
     * update.
     */
    companion object {
        /**
         * Default variance of the gyroscope output per Hz (or variance at 1 Hz).
         * This is equivalent to the gyroscope PSD (Power Spectral Density) that can be
         * obtained during calibration or with noise estimators.
         * This is a typical value that can be used for non-calibrated devices.
         * This is expressed as (rad/s)^2 / Hz or rad^2/s.
         */
        const val DEFAULT_GYROSCOPE_NOISE_PSD = 1e-7

        /**
         * Default standard deviation for accelerometer noise expressed in m/s^2.
         */
        const val DEFAULT_ACCELEROMETER_NOISE_STANDARD_DEVIATION = 0.015

        /**
         * Default standard deviation for magnetometer noise expressed in Teslas (T).
         */
        const val DEFAULT_MAGNETOMETER_NOISE_STANDARD_DEVIATION = 0.5e-6

        /**
         * Average gravity at Earth's sea level expressed in m/s^2.
         */
        const val EARTH_GRAVITY = SensorManager.GRAVITY_EARTH.toDouble()

        /**
         * Default maximum difference between the measured specific force norm and gravity
         * expressed in m/s^2 (30% of gravity).
         */
        const val DEFAULT_ACCELERATION_GATE = 0.3 * EARTH_GRAVITY

        /**
         * Default maximum difference between measured and reference magnetic dip angles expressed
         * in radians (20 degrees).
         */
        const val DEFAULT_MAGNETIC_DIP_TOLERANCE = 0.35

        /**
         * Default longest time interval between consecutive samples that is integrated,
         * expressed in seconds.
         */
        const val DEFAULT_MAX_TIME_INTERVAL_SECONDS = 1.0

        /**
         * Default external acceleration covariance matrix estimation method (Suh).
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
         * Default PSD of the gyroscope bias random walk expressed in (rad/s)^2/s.
         */
        const val DEFAULT_GYROSCOPE_BIAS_NOISE_PSD =
            KalmanGyroscopePredictor.DEFAULT_GYROSCOPE_BIAS_NOISE_PSD

        /**
         * Default PSD of the accelerometer bias random walk expressed in (m/s^2)^2/s.
         */
        const val DEFAULT_ACCELEROMETER_BIAS_NOISE_PSD =
            KalmanGyroscopePredictor.DEFAULT_ACCELEROMETER_BIAS_NOISE_PSD

        /**
         * Default initial variance of the gyroscope bias expressed in (rad/s)^2.
         */
        const val DEFAULT_INITIAL_GYROSCOPE_BIAS_VARIANCE = 1e-7

        /**
         * Default initial variance of the accelerometer bias expressed in (m/s^2)^2.
         */
        const val DEFAULT_INITIAL_ACCELEROMETER_BIAS_VARIANCE = 1e-3

        /**
         * Minimum norm of a vector to be considered valid.
         */
        private const val MIN_NORM = 1e-12

        /**
         * Minimum ratio between horizontal component and norm of the magnetic field to compute
         * a heading.
         */
        private const val MIN_HORIZONTAL_RATIO = 1e-3

        /**
         * Smallest norm of the magnetic field, expressed in Teslas, accepted to derive the
         * magnetic reference from a measurement. The Earth field is between 22 and 67
         * microteslas at the surface.
         */
        private const val MIN_EARTH_FIELD_NORM = 1e-5

        /**
         * Largest norm of the magnetic field, expressed in Teslas, accepted to derive the
         * magnetic reference from a measurement.
         */
        private const val MAX_EARTH_FIELD_NORM = 1e-4

        /**
         * Interval to refresh the World Magnetic Model reference (one day) in milliseconds.
         */
        private const val WMM_UPDATE_INTERVAL_MILLIS = 24L * 60L * 60L * 1000L

        /**
         * Processes an accelerometer measurement, taking into account their biases (if available).
         * Results will contain accelerometer data expressed in NED body coordinates.
         *
         * @param measurement measurement to be processed.
         * @param nedMeasurement measurement data will be stored in NED coordinates.
         * @param result triad where measurement data will be stored in NED coordinates.
         * @param corrector optional corrector. When not null the raw measurement is corrected
         * instead of only compensating the Android-reported bias.
         */
        private fun processMeasurement(
            measurement: AccelerometerSensorMeasurement,
            nedMeasurement: AccelerometerSensorMeasurement,
            result: AccelerationTriad,
            corrector: MeasurementCorrector?
        ) {
            measurement.toNed(nedMeasurement)
            if (corrector != null) {
                corrector.correct(nedMeasurement, result)
            } else {
                nedMeasurement.toTriad(result)
            }
        }

        /**
         * Processes a gyroscope measurement, taking into account their biases (if available).
         * Result will contain gyroscope data expressed in NED body coordinates.
         *
         * @param measurement measurement to be processed.
         * @param nedMeasurement measurement data will be stored in NED coordinates.
         * @param result triad where measurement data will be stored in NED coordinates.
         * @param specificForce corrected specific force of the same sample, used by the corrector.
         * @param corrector optional corrector. When not null the raw measurement is corrected
         * instead of only compensating the Android-reported bias.
         */
        private fun processMeasurement(
            measurement: GyroscopeSensorMeasurement,
            nedMeasurement: GyroscopeSensorMeasurement,
            result: AngularSpeedTriad,
            specificForce: AccelerationTriad,
            corrector: MeasurementCorrector?
        ) {
            measurement.toNed(nedMeasurement)
            if (corrector != null) {
                corrector.correct(nedMeasurement, specificForce, result)
            } else {
                nedMeasurement.toTriad(result)
            }
        }

        /**
         * Processes a magnetometer measurement, taking into account their hard iron (if available).
         * Measurement will contain magnetometer data expressed in NED body coordinates.
         *
         * @param measurement measurement to be processed.
         * @param nedMeasurement measurement data will be stored in NED coordinates.
         * @param result triad where measurement data will be stored in NED coordinates.
         * @param corrector optional corrector. When not null the raw measurement is corrected
         * instead of only compensating the Android-reported hard iron.
         */
        private fun processMeasurement(
            measurement: MagnetometerSensorMeasurement,
            nedMeasurement: MagnetometerSensorMeasurement,
            result: MagneticFluxDensityTriad,
            corrector: MeasurementCorrector?
        ) {
            measurement.toNed(nedMeasurement)
            if (corrector != null) {
                corrector.correct(nedMeasurement, result)
            } else {
                nedMeasurement.toTriad(result)
            }
        }

        /**
         * Converts a magnetic flux density triad into Teslas.
         * Android provides magnetometer measurements in microteslas while the World Magnetic
         * Model reference and the magnetometer noise are expressed in Teslas.
         *
         * @param input triad with any magnetic flux density unit.
         * @param result triad where values expressed in Teslas will be stored.
         */
        private fun convertToTeslas(input: MagneticFluxDensityTriad, result: MagneticFluxDensityTriad) {
            val factor = MagneticFluxDensityConverter.convert(
                1.0,
                input.unit,
                MagneticFluxDensityUnit.TESLA
            )
            result.setValueCoordinatesAndUnit(
                input.valueX * factor,
                input.valueY * factor,
                input.valueZ * factor,
                MagneticFluxDensityUnit.TESLA
            )
        }

        /**
         * Indicates whether all coordinates of an acceleration triad are finite.
         *
         * @param triad acceleration triad to be checked.
         * @return true if all coordinates are finite, false otherwise.
         */
        private fun areFinite(triad: AccelerationTriad): Boolean {
            return triad.valueX.isFinite() && triad.valueY.isFinite() && triad.valueZ.isFinite()
        }

        /**
         * Indicates whether all coordinates of an angular speed triad are finite.
         *
         * @param triad angular speed triad to be checked.
         * @return true if all coordinates are finite, false otherwise.
         */
        private fun areFinite(triad: AngularSpeedTriad): Boolean {
            return triad.valueX.isFinite() && triad.valueY.isFinite() && triad.valueZ.isFinite()
        }

        /**
         * Indicates whether all coordinates of a magnetic flux density triad are finite.
         *
         * @param triad magnetic flux density triad to be checked.
         * @return true if all coordinates are finite, false otherwise.
         */
        private fun areFinite(triad: MagneticFluxDensityTriad): Boolean {
            return triad.valueX.isFinite() && triad.valueY.isFinite() && triad.valueZ.isFinite()
        }

        /**
         * Makes a square matrix symmetric, as (P + P') / 2, and clamps its diagonal to be non
         * negative, so that round-off does not make a covariance matrix lose its properties.
         *
         * @param matrix square matrix to be conditioned.
         */
        private fun symmetrize(matrix: Matrix) {
            val n = matrix.rows
            for (i in 0 until n) {
                for (j in i + 1 until n) {
                    val value = 0.5 * (matrix.getElementAt(i, j) + matrix.getElementAt(j, i))
                    matrix.setElementAt(i, j, value)
                    matrix.setElementAt(j, i, value)
                }
                matrix.setElementAt(i, i, max(matrix.getElementAt(i, i), 0.0))
            }
        }

        /**
         * Gets year value with fractional part to be used for estimation using World Magnetic
         * Model.
         *
         * @param calendar containing current timestamp.
         * @param timeMillis timestamp when World Magnetic Model will be evaluated.
         * @return year with fractional part.
         */
        private fun year(calendar: GregorianCalendar, timeMillis: Long): Double {
            calendar.timeInMillis = timeMillis
            return WMMEarthMagneticFluxDensityEstimator.convertTime(calendar)
        }
    }

    /**
     * Listener notified each time a new attitude has been estimated. It is called on the thread
     * that calls `process`. The instances it receives are owned and reused by the processor, so
     * they must be copied to be kept after the call returns.
     */
    fun interface OnProcessedListener {

        /**
         * Called when a new attitude is processed.
         *
         * @param processor processor that raised this event.
         * @param attitude estimated attitude: body-to-navigation (local NED) Hamilton quaternion.
         * @param eulerAngles estimated Euler angles associated to estimated attitude (roll, pitch
         * and yaw in radians), or null if they are not computed.
         * @param quaternionCovariance error covariance (4x4) of the quaternion attitude, or null
         * if covariances are not computed.
         * @param eulerAnglesCovariance error covariance of Euler angles for NED attitude. Variance
         * is expressed in radians^2. Null if it is not computed.
         * @param gyroscopeBias estimated gyroscope bias expressed in radians per second (rad/s) as
         * a 3x1 column matrix.
         * @param accelerometerBias estimated accelerometer bias expressed in meters per squared
         * second (m/s^2) as a 3x1 column matrix.
         */
        fun onProcessed(
            processor: KalmanAbsoluteAttitudeProcessor,
            attitude: Quaternion,
            eulerAngles: DoubleArray?,
            quaternionCovariance: Matrix?,
            eulerAnglesCovariance: Matrix?,
            gyroscopeBias: Matrix,
            accelerometerBias: Matrix
        )
    }
}
