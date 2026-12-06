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

import android.location.Location
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerAndGyroscopeSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerGyroscopeAndMagnetometerSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GravityAndGyroscopeSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GravityGyroscopeAndMagnetometerSyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GravitySensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.processors.correction.MeasurementCorrector
import com.irurueta.android.navigation.inertial.toNEDPosition
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.NEDPosition
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import com.irurueta.navigation.inertial.calibration.AngularSpeedTriad
import com.irurueta.navigation.inertial.calibration.MagneticFluxDensityTriad
import com.irurueta.navigation.inertial.calibration.gyroscope.QuaternionStepIntegrator
import com.irurueta.navigation.inertial.calibration.gyroscope.QuaternionStepIntegratorType
import com.irurueta.navigation.inertial.wmm.WMMEarthMagneticFluxDensityEstimator
import com.irurueta.navigation.inertial.wmm.WorldMagneticModel
import java.util.Date
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.exp
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Estimates absolute attitude by fusing the gyroscope with the gravity direction (and optionally the
 * magnetic field) using a complementary filter expressed with time constants.
 *
 * Attitude is a body-to-NED Hamilton quaternion `q`. Each sample runs three steps:
 *
 * 1. **Prediction.** The gyroscope increment is a rotation of the body frame, so it multiplies on
 * the right, `q <- q ⊗ dq_body(ω, Δt)` (Groves, eq. 5.7). The increment is computed with
 * [stepType] (Euler, which uses the angular speed of the previous sample, or Runge-Kutta, which
 * uses the previous and the current angular speeds).
 * 2. **Tilt correction.** The specific force at rest is the reaction to gravity, so the predicted
 * direction of the accelerometer (or gravity sensor) in the body frame is
 * `f_pred = -Cᵀ [0, 0, 1]ᵀ`, where `C` is the rotation matrix of `q`, and `f_meas` is the measured
 * direction. The minimal body-frame rotation that moves the estimate towards the measurement is
 * `r = rot(f_pred × f_meas, -α_tilt ∠(f_pred, f_meas))` and `q <- q ⊗ r`. No Euler angle is
 * involved, so there are no singularities (for instance when the phone is upright). The correction
 * is skipped when `| |f| - g | > accelerationGate`, i.e. when linear acceleration or free fall make
 * the measured direction meaningless.
 * 3. **Heading correction** (only in [Mode.TILT_AND_HEADING]). The magnetometer is rotated to the
 * navigation frame with the predicted attitude, `m_n = C m_b`. If the estimate is ahead in yaw by
 * `ε`, the horizontal field points at azimuth `D + ε` instead of the magnetic declination `D`, so
 * `ε = atan2(m_e, m_n) - D` and the body-frame rotation about the down axis
 * `r = rot(Cᵀ [0, 0, 1]ᵀ, -α_heading ε)` is applied on the right. Samples whose norm differs from
 * the expected field norm by more than [magnetometerNormTolerance] (relative) are ignored, and so
 * are samples whose horizontal component is almost zero (field parallel to gravity).
 *
 * Gains are never per-sample constants: `α = 1 - exp(-Δt / τ)` with `τ` = [tiltTimeConstant] or
 * [headingTimeConstant], so the response is the same at 50 and 500 Hz. Larger time constants trust
 * the gyroscope longer (less noise, slower correction of gyroscope drift and of a wrong initial
 * attitude).
 *
 * The filter is initialised from the first sample: tilt from the accelerometer, and, in
 * [Mode.TILT_AND_HEADING], heading from the magnetometer (declination included). In
 * [Mode.TILT_ONLY] heading is arbitrary (the yaw reference is the projection of the body x axis on
 * the horizontal plane, or the body y axis when x is almost vertical). A gap between samples longer
 * than [MAX_TIME_INTERVAL_SECONDS] restarts the filter.
 *
 * Assumptions and limits: the accelerometer measures mostly gravity on average (sustained
 * acceleration biases the tilt after the gate), the magnetic field is the one of the Earth without
 * persistent disturbances, and sensor biases are the ones removed by the measurement bias fields.
 * Gain scheduling by angular speed and outlier counters are intentionally not used.
 *
 * References: Groves, P.D., "Principles of GNSS, Inertial, and Multisensor Integrated Navigation
 * Systems", 2nd ed., sections 5.2-5.6; Mahony, R., Hamel, T., Pflimlin, J.-M., "Nonlinear
 * Complementary Filters on the Special Orthogonal Group", IEEE TAC 53(5), 2008; Madgwick, S.,
 * "An efficient orientation filter for inertial and inertial/magnetic sensor arrays", 2010.
 *
 * Start-up: during the first seconds the time constants are limited to the time elapsed since the
 * initialisation (the filter then behaves like a running mean), so the noise of the single sample
 * that initialised the attitude is averaged out instead of decaying with the nominal time constant.
 *
 * Tuned defaults (one tuning for 50, 200 and 500 Hz): `tiltTimeConstant` 1.0 s,
 * `headingTimeConstant` 4.0 s, `accelerationGate` 10 % of standard gravity,
 * `magnetometerNormTolerance` 30 %, Runge-Kutta integration. No tuning change was required after the
 * design: the first values met every criterion.
 *
 * Evidence (simulation, maximum attitude error, gravity sensor input, both modes behave alike):
 *
 * | Scenario                                            | 50 Hz   | 200 Hz  | 500 Hz  |
 * |-----------------------------------------------------|---------|---------|---------|
 * | static flat / upright / yaw 90 deg / translation    | 0.000   | 0.000   | 0.000   |
 * | rotation about each body axis from a distinct start | 0.000   | 0.000   | 0.000   |
 * | hand tremor (0.02 rad, 8 Hz)                        | 0.18    | 0.012   | 0.002   |
 * | typical phone errors, static or tremor, heading mode | 3.9    | 3.8     | 3.8     |
 * | typical phone errors, static or tremor, tilt only   | 1.8     | 1.7     | 1.7     |
 *
 * (degrees; the typical phone figures are the floor set by the magnetometer bias, about 3.5 deg of
 * heading, and by the accelerometer and gyroscope biases). A step of 30 deg in 0.25 s is followed
 * with a lag of at most one sample, and a 63 to 150 deg disagreement between gyroscope and gravity is
 * corrected within 2 deg in 40 s.
 *
 * Instances are not thread-safe: `process` and the setters must be called from one thread (the
 * collector thread when an estimator owns the processor). Only [measurementCorrector] may be
 * replaced from another thread.
 *
 * @param mode filter mode: [Mode.TILT_ONLY] (gyroscope and gravity direction) or
 * [Mode.TILT_AND_HEADING] (plus magnetometer).
 * @property processorListener listener notified, on the thread that calls `process`, of each new
 * attitude, or `null` (default) for none.
 * @see "Complementary attitude filter" page (complementary-attitude.adoc) of the documentation
 * site.
 */
class ComplementaryAttitudeProcessor(
    mode: Mode = Mode.TILT_AND_HEADING,
    var processorListener: OnProcessedListener? = null
) {

    /**
     * Filter mode: whether only the tilt is corrected ([Mode.TILT_ONLY]) or also the heading
     * with the magnetometer ([Mode.TILT_AND_HEADING]). Changing it restarts the filter on the
     * next sample.
     */
    var mode: Mode = mode
        set(value) {
            field = value
            restartRequired = true
        }

    /**
     * Time constant of the tilt correction in seconds: the gain applied on each sample is
     * `1 - exp(-Δt / tiltTimeConstant)`. A larger value trusts the gyroscope longer, which
     * rejects more linear acceleration and noise but corrects gyroscope drift and a wrong
     * initial tilt more slowly. Default value is [DEFAULT_TILT_TIME_CONSTANT] (1 s).
     *
     * @throws IllegalArgumentException if value is not strictly positive and finite.
     */
    var tiltTimeConstant: Double = DEFAULT_TILT_TIME_CONSTANT
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value > 0.0 && value.isFinite())
            field = value
        }

    /**
     * Time constant of the heading correction in seconds: the gain applied on each sample is
     * `1 - exp(-Δt / headingTimeConstant)`. A larger value gives a steadier heading that is less
     * affected by magnetic disturbances but corrects the gyroscope heading drift more slowly.
     * Only used in [Mode.TILT_AND_HEADING]. Default value is [DEFAULT_HEADING_TIME_CONSTANT]
     * (4 s).
     *
     * @throws IllegalArgumentException if value is not strictly positive and finite.
     */
    var headingTimeConstant: Double = DEFAULT_HEADING_TIME_CONSTANT
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value > 0.0 && value.isFinite())
            field = value
        }

    /**
     * Integration scheme used to propagate attitude with the gyroscope. Default value is
     * [StepType.RUNGE_KUTTA], which is more accurate at low sample rates and under fast changing
     * rotation. A change takes effect on the next sample.
     */
    var stepType: StepType = StepType.RUNGE_KUTTA
        set(value) {
            field = value
            integrator = createIntegrator(value)
        }

    /**
     * Maximum difference in m/s² between the norm of the accelerometer (or gravity) sample and the
     * standard gravity ([GRAVITY_EARTH], whatever the location) for the tilt correction to be
     * applied. A smaller gate rejects more linear acceleration but also skips more samples, during
     * which the tilt is given by the gyroscope alone. Default value is
     * [DEFAULT_ACCELERATION_GATE] (10 % of standard gravity, about 0.98 m/s²).
     *
     * @throws IllegalArgumentException if value is not strictly positive and finite.
     */
    var accelerationGate: Double = DEFAULT_ACCELERATION_GATE
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value > 0.0 && value.isFinite())
            field = value
        }

    /**
     * Maximum relative difference between the norm of a magnetometer sample and the expected field
     * norm for the heading correction to be applied. Default value is
     * [DEFAULT_MAGNETOMETER_NORM_TOLERANCE] (30 %). The expected norm is the one of the World
     * Magnetic Model when it is used and a location is available, otherwise a running average of
     * the accepted samples.
     *
     * @throws IllegalArgumentException if value is not strictly positive and finite.
     */
    var magnetometerNormTolerance: Double = DEFAULT_MAGNETOMETER_NORM_TOLERANCE
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value > 0.0 && value.isFinite())
            field = value
        }

    /**
     * Device location (latitude, longitude and height are used), or `null` (default) when it is
     * unknown. It is only used by the World Magnetic Model: without a location, or when
     * [useWorldMagneticModel] is `false`, the magnetic declination is zero (the heading is
     * relative to magnetic north) and the expected field norm is a running average of the
     * accepted samples. Setting it invalidates the cached model values; a location modified in
     * place must be set again.
     */
    var location: Location? = null
        set(value) {
            field = value
            cacheValid = false
        }

    /**
     * Indicates whether the World Magnetic Model is used to obtain magnetic declination (so that
     * the heading is relative to true north) and expected field norm. It needs a [location] to
     * have any effect. Default value is `false` (heading relative to magnetic north).
     */
    var useWorldMagneticModel: Boolean = false
        set(value) {
            field = value
            buildWMMEstimator()
        }

    /**
     * World Magnetic Model. If `null` (default), the default model of the upstream
     * `WMMEarthMagneticFluxDensityEstimator` is used when [useWorldMagneticModel] is true. It is
     * ignored when [useWorldMagneticModel] is false.
     */
    var worldMagneticModel: WorldMagneticModel? = null
        set(value) {
            field = value
            buildWMMEstimator()
        }

    /**
     * Date used to evaluate the World Magnetic Model. If `null` (default), the current time of
     * the system clock is used. It is ignored when the model is not used.
     */
    var currentDate: Date? = null

    /**
     * Optional corrector removing systematic accelerometer, gyroscope and magnetometer errors (see
     * [MeasurementCorrector]) from each sample.
     * When set, the raw samples (without the Android-reported bias compensation) of the sensors
     * the corrector has parameters for are corrected with them; the other sensors, and every
     * sensor when null (default), are compensated with the Android-reported bias only. The
     * gyroscope g-dependent bias is evaluated with the corrected accelerometer sample of the same
     * synced measurement. When the input is a gravity sensor sample there is no specific force:
     * the gyroscope is then corrected only if its `Gg` is zero, and keeps the Android-reported
     * bias otherwise (see [MeasurementCorrector.correct]). Gravity sensor samples are never
     * corrected. The reference is volatile, so it can be replaced from another thread; a
     * corrector must not be modified while it is in use.
     */
    @Volatile
    var measurementCorrector: MeasurementCorrector? = null

    /**
     * Estimated attitude: body-to-navigation (NED) Hamilton quaternion. In [Mode.TILT_ONLY] its
     * heading is arbitrary. It is the identity until the first sample is processed and after
     * [reset]. The same instance is updated in place on every sample, so it must be copied to
     * keep a value across samples.
     */
    val fusedAttitude = Quaternion()

    /**
     * Indicates whether the filter has been initialised with a first sample. It is `false`
     * after construction and after [reset].
     */
    var isInitialized: Boolean = false
        private set

    /**
     * Indicates whether the last sample passed the acceleration gate, that is, the norm of its
     * specific force was within [accelerationGate] of standard gravity, so the tilt was
     * corrected with it. When `false` the last step relied on the gyroscope alone.
     */
    var isTiltReliable: Boolean = false
        private set

    /**
     * Indicates whether the last sample corrected the heading with the magnetometer. It is
     * always `false` in [Mode.TILT_ONLY], and in [Mode.TILT_AND_HEADING] when the magnetometer
     * sample was missing or rejected (norm gate, field almost parallel to gravity).
     */
    var isHeadingCorrected: Boolean = false
        private set

    private var integrator: QuaternionStepIntegrator = createIntegrator(stepType)

    private var restartRequired = false
    private var headingPending = false
    private var previousTimestamp = 0L
    private var elapsedSeconds = 0.0
    private var previousWx = 0.0
    private var previousWy = 0.0
    private var previousWz = 0.0

    private var averageNorm = Double.NaN
    private var rejectionStart = -1L

    private var wmmEstimator: WMMEarthMagneticFluxDensityEstimator? = null
    private val position = NEDPosition()
    private val wmmDate = Date()
    private var cacheValid = false
    private var cachedTimeMillis = 0L
    private var cachedDeclination = 0.0
    private var cachedExpectedNorm = Double.NaN

    private val nedAccelerometer = AccelerometerSensorMeasurement()
    private val nedGravity = GravitySensorMeasurement()
    private val nedGyroscope = GyroscopeSensorMeasurement()
    private val nedMagnetometer = MagnetometerSensorMeasurement()
    private val accelerationTriad = AccelerationTriad()
    private val angularSpeedTriad = AngularSpeedTriad()
    private val magneticTriad = MagneticFluxDensityTriad()

    /**
     * Whether [accelerationTriad] holds the specific force of the sample being processed (an
     * accelerometer sample) rather than a gravity sensor sample, so that it can be used for the
     * g-dependent term of the gyroscope correction.
     */
    private var specificForceAvailable = false

    private val workQuaternion = Quaternion()
    private val incrementQuaternion = Quaternion()

    /**
     * Processes accelerometer and gyroscope measurements (tilt only, no magnetometer is used),
     * updating [fusedAttitude] and notifying [processorListener].
     *
     * @param syncedMeasurement synced measurement to be processed, in ENU (as collected) or NED
     * coordinates: accelerometer in m/s² and gyroscope in rad/s. Its timestamp (nanoseconds)
     * gives the time step.
     * @return true if a new attitude is available; false if a required sample is missing, the
     * sample contains non finite values or a specific force with (almost) zero norm, or its
     * timestamp does not advance.
     */
    fun process(syncedMeasurement: AccelerometerAndGyroscopeSyncedSensorMeasurement): Boolean {
        val accelerometer = syncedMeasurement.accelerometerMeasurement
        val gyroscope = syncedMeasurement.gyroscopeMeasurement
        if (accelerometer == null || gyroscope == null) {
            return false
        }
        accelerometer.toNed(nedAccelerometer)
        convertAccelerometer()
        return processNed(
            gyroscope, null, syncedMeasurement.timestamp, accelerometer.accuracy, null
        )
    }

    /**
     * Processes gravity sensor and gyroscope measurements (tilt only, no magnetometer is used),
     * updating [fusedAttitude] and notifying [processorListener]. The gravity sample is used as
     * the specific force direction and it is never corrected with [measurementCorrector].
     *
     * @param syncedMeasurement synced measurement to be processed, in ENU (as collected) or NED
     * coordinates: gravity in m/s² and gyroscope in rad/s. Its timestamp (nanoseconds) gives the
     * time step.
     * @return true if a new attitude is available; false if a required sample is missing, the
     * sample contains non finite values or a specific force with (almost) zero norm, or its
     * timestamp does not advance.
     */
    fun process(syncedMeasurement: GravityAndGyroscopeSyncedSensorMeasurement): Boolean {
        val gravity = syncedMeasurement.gravityMeasurement
        val gyroscope = syncedMeasurement.gyroscopeMeasurement
        if (gravity == null || gyroscope == null) {
            return false
        }
        gravity.toNed(nedGravity)
        nedGravity.toTriad(accelerationTriad)
        specificForceAvailable = false
        return processNed(gyroscope, null, syncedMeasurement.timestamp, gravity.accuracy, null)
    }

    /**
     * Processes accelerometer, gyroscope and magnetometer measurements, updating [fusedAttitude]
     * and notifying [processorListener]. The magnetometer is only used in
     * [Mode.TILT_AND_HEADING].
     *
     * @param syncedMeasurement synced measurement to be processed, in ENU (as collected) or NED
     * coordinates: accelerometer in m/s², gyroscope in rad/s and magnetometer in microtesla. Its
     * timestamp (nanoseconds) gives the time step.
     * @return true if a new attitude is available; false if a required sample is missing, the
     * sample contains non finite values or a specific force with (almost) zero norm, or its
     * timestamp does not advance.
     */
    fun process(
        syncedMeasurement: AccelerometerGyroscopeAndMagnetometerSyncedSensorMeasurement
    ): Boolean {
        val accelerometer = syncedMeasurement.accelerometerMeasurement
        val gyroscope = syncedMeasurement.gyroscopeMeasurement
        if (accelerometer == null || gyroscope == null) {
            return false
        }
        accelerometer.toNed(nedAccelerometer)
        convertAccelerometer()
        val magnetometer = syncedMeasurement.magnetometerMeasurement
        return processNed(
            gyroscope,
            magnetometer,
            syncedMeasurement.timestamp,
            accelerometer.accuracy,
            magnetometer?.accuracy
        )
    }

    /**
     * Processes gravity sensor, gyroscope and magnetometer measurements, updating [fusedAttitude]
     * and notifying [processorListener]. The magnetometer is only used in
     * [Mode.TILT_AND_HEADING]. The gravity sample is used as the specific force direction and it
     * is never corrected with [measurementCorrector].
     *
     * @param syncedMeasurement synced measurement to be processed, in ENU (as collected) or NED
     * coordinates: gravity in m/s², gyroscope in rad/s and magnetometer in microtesla. Its
     * timestamp (nanoseconds) gives the time step.
     * @return true if a new attitude is available; false if a required sample is missing, the
     * sample contains non finite values or a specific force with (almost) zero norm, or its
     * timestamp does not advance.
     */
    fun process(
        syncedMeasurement: GravityGyroscopeAndMagnetometerSyncedSensorMeasurement
    ): Boolean {
        val gravity = syncedMeasurement.gravityMeasurement
        val gyroscope = syncedMeasurement.gyroscopeMeasurement
        if (gravity == null || gyroscope == null) {
            return false
        }
        gravity.toNed(nedGravity)
        nedGravity.toTriad(accelerationTriad)
        specificForceAvailable = false
        val magnetometer = syncedMeasurement.magnetometerMeasurement
        return processNed(
            gyroscope,
            magnetometer,
            syncedMeasurement.timestamp,
            gravity.accuracy,
            magnetometer?.accuracy
        )
    }

    /**
     * Resets this processor to its initial state: identity attitude, no previous sample, and
     * the running average of the magnetic field norm and the cached World Magnetic Model values
     * cleared. The settings and the listener are kept. The next sample initialises the filter
     * again.
     */
    fun reset() {
        isInitialized = false
        isTiltReliable = false
        isHeadingCorrected = false
        restartRequired = false
        headingPending = false
        previousTimestamp = 0L
        elapsedSeconds = 0.0
        previousWx = 0.0
        previousWy = 0.0
        previousWz = 0.0
        averageNorm = Double.NaN
        rejectionStart = -1L
        cacheValid = false
        fusedAttitude.a = 1.0
        fusedAttitude.b = 0.0
        fusedAttitude.c = 0.0
        fusedAttitude.d = 0.0
    }

    /**
     * Converts the NED accelerometer measurement into [accelerationTriad], correcting it when a
     * [measurementCorrector] is set.
     */
    private fun convertAccelerometer() {
        val corrector = measurementCorrector
        if (corrector != null) {
            corrector.correct(nedAccelerometer, accelerationTriad)
        } else {
            nedAccelerometer.toTriad(accelerationTriad)
        }
        specificForceAvailable = true
    }

    /**
     * Processes the accelerometer triad (already stored in [accelerationTriad], NED), a gyroscope
     * measurement and an optional magnetometer measurement.
     */
    private fun processNed(
        gyroscope: GyroscopeSensorMeasurement,
        magnetometer: MagnetometerSensorMeasurement?,
        timestamp: Long,
        accelerationAccuracy: SensorAccuracy?,
        magnetometerAccuracy: SensorAccuracy?
    ): Boolean {
        val fx = accelerationTriad.valueX
        val fy = accelerationTriad.valueY
        val fz = accelerationTriad.valueZ
        val fNorm = sqrt(fx * fx + fy * fy + fz * fz)
        if (!fNorm.isFinite() || fNorm < MIN_NORM) {
            return false
        }

        gyroscope.toNed(nedGyroscope)
        val corrector = measurementCorrector
        if (corrector != null) {
            corrector.correct(
                nedGyroscope,
                if (specificForceAvailable) accelerationTriad else null,
                angularSpeedTriad
            )
        } else {
            nedGyroscope.toTriad(angularSpeedTriad)
        }
        val wx = angularSpeedTriad.valueX
        val wy = angularSpeedTriad.valueY
        val wz = angularSpeedTriad.valueZ
        if (!wx.isFinite() || !wy.isFinite() || !wz.isFinite()) {
            return false
        }

        val useMagnetometer = mode == Mode.TILT_AND_HEADING && magnetometer != null
        var mx = 0.0
        var my = 0.0
        var mz = 0.0
        var magnetometerValid = false
        if (useMagnetometer && magnetometer != null) {
            magnetometer.toNed(nedMagnetometer)
            if (corrector != null) {
                corrector.correct(nedMagnetometer, magneticTriad)
            } else {
                nedMagnetometer.toTriad(magneticTriad)
            }
            mx = magneticTriad.valueX
            my = magneticTriad.valueY
            mz = magneticTriad.valueZ
            magnetometerValid = acceptMagnetometer(mx, my, mz, timestamp)
        }

        val dt = (timestamp - previousTimestamp) * NANOS_TO_SECONDS
        val needsInit = !isInitialized || restartRequired ||
                dt > MAX_TIME_INTERVAL_SECONDS
        if (!needsInit && dt <= 0.0) {
            return false
        }

        isTiltReliable = abs(fNorm - GRAVITY_EARTH) <= accelerationGate
        isHeadingCorrected = false
        if (needsInit) {
            initialize(fx, fy, fz, fNorm, mx, my, mz, magnetometerValid, useMagnetometer)
        } else {
            predict(wx, wy, wz, dt)
            elapsedSeconds += dt
            if (isTiltReliable) {
                correctTilt(
                    fx / fNorm, fy / fNorm, fz / fNorm, gain(dt, tiltTimeConstant)
                )
            }
            if (magnetometerValid) {
                if (headingPending) {
                    correctHeading(mx, my, mz, 1.0)
                    headingPending = false
                } else {
                    correctHeading(mx, my, mz, gain(dt, headingTimeConstant))
                }
            }
        }
        normalize(fusedAttitude)

        previousTimestamp = timestamp
        previousWx = wx
        previousWy = wy
        previousWz = wz

        processorListener?.onProcessed(
            this, fusedAttitude, accelerationAccuracy, magnetometerAccuracy
        )
        return true
    }

    /**
     * Initializes attitude from the first sample.
     */
    private fun initialize(
        fx: Double, fy: Double, fz: Double, fNorm: Double,
        mx: Double, my: Double, mz: Double,
        magnetometerValid: Boolean, useMagnetometer: Boolean
    ) {
        restartRequired = false
        isInitialized = true
        elapsedSeconds = 0.0

        // down axis expressed in body frame (specific force at rest is the reaction to gravity)
        val dx = -fx / fNorm
        val dy = -fy / fNorm
        val dz = -fz / fNorm

        var hasHeading = false
        var nx = 0.0
        var ny = 0.0
        var nz = 0.0
        var ex = 0.0
        var ey = 0.0
        var ez = 0.0
        if (magnetometerValid) {
            // east = down x m, north = east x down
            var cx = dy * mz - dz * my
            var cy = dz * mx - dx * mz
            var cz = dx * my - dy * mx
            val cNorm = sqrt(cx * cx + cy * cy + cz * cz)
            val mNorm = sqrt(mx * mx + my * my + mz * mz)
            if (cNorm / mNorm >= MIN_SIN_ANGLE) {
                cx /= cNorm
                cy /= cNorm
                cz /= cNorm
                ex = cx
                ey = cy
                ez = cz
                nx = ey * dz - ez * dy
                ny = ez * dx - ex * dz
                nz = ex * dy - ey * dx
                hasHeading = true
            }
        }
        if (!hasHeading) {
            // arbitrary yaw: project the body x axis (or y axis if x is almost vertical)
            var rx = 1.0
            var ry = 0.0
            var rz = 0.0
            if (abs(dx) > REFERENCE_AXIS_MAX_COMPONENT) {
                rx = 0.0
                ry = 1.0
            }
            val dot = rx * dx + ry * dy + rz * dz
            nx = rx - dot * dx
            ny = ry - dot * dy
            nz = rz - dot * dz
            val nNorm = sqrt(nx * nx + ny * ny + nz * nz)
            nx /= nNorm
            ny /= nNorm
            nz /= nNorm
            ex = dy * nz - dz * ny
            ey = dz * nx - dx * nz
            ez = dx * ny - dy * nx
        }

        setFromRows(nx, ny, nz, ex, ey, ez, dx, dy, dz, fusedAttitude)
        if (hasHeading) {
            val declination = getDeclination()
            if (declination != 0.0) {
                rotateAboutDownInNavigation(declination)
            }
        }
        headingPending = useMagnetometer && !hasHeading
        isHeadingCorrected = hasHeading
    }

    /**
     * Propagates attitude with the gyroscope (right multiplication, Groves eq. 5.7).
     */
    private fun predict(wx: Double, wy: Double, wz: Double, dt: Double) {
        integrator.integrate(
            fusedAttitude,
            previousWx, previousWy, previousWz,
            wx, wy, wz,
            dt,
            workQuaternion
        )
        workQuaternion.copyTo(fusedAttitude)
    }

    /**
     * Gain of a first order filter: `1 - exp(-dt / τ)`. During start-up the time constant is
     * limited to the time elapsed since the filter was initialised, so the first samples are
     * averaged (like a running mean) instead of trusting the single noisy sample that initialised the
     * filter; once the elapsed time exceeds [timeConstant] the gain is the nominal one. It is
     * independent from the sampling rate.
     */
    private fun gain(dt: Double, timeConstant: Double): Double {
        val effective = min(timeConstant, max(elapsedSeconds, dt))
        return 1.0 - exp(-dt / effective)
    }

    /**
     * Applies the tilt correction. Inputs are the unit measured specific force direction in the body
     * frame.
     */
    private fun correctTilt(ux: Double, uy: Double, uz: Double, alpha: Double) {
        val q = fusedAttitude
        val a = q.a
        val b = q.b
        val c = q.c
        val d = q.d
        // third row of the rotation matrix: down axis expressed in body frame
        val downX = 2.0 * (b * d - a * c)
        val downY = 2.0 * (c * d + a * b)
        val downZ = 1.0 - 2.0 * (b * b + c * c)
        // predicted specific force direction
        val px = -downX
        val py = -downY
        val pz = -downZ

        val ax = py * uz - pz * uy
        val ay = pz * ux - px * uz
        val az = px * uy - py * ux
        val axisNorm = sqrt(ax * ax + ay * ay + az * az)
        val dot = px * ux + py * uy + pz * uz
        val angle = atan2(axisNorm, dot)
        if (axisNorm < MIN_AXIS_NORM || angle == 0.0) {
            return
        }
        applyBodyRotation(ax / axisNorm, ay / axisNorm, az / axisNorm, -alpha * angle)
    }

    /**
     * Applies the heading correction with the given gain using the magnetometer sample in NED body
     * coordinates.
     */
    private fun correctHeading(mx: Double, my: Double, mz: Double, alpha: Double) {
        val q = fusedAttitude
        val a = q.a
        val b = q.b
        val c = q.c
        val d = q.d
        val r00 = 1.0 - 2.0 * (c * c + d * d)
        val r01 = 2.0 * (b * c - a * d)
        val r02 = 2.0 * (b * d + a * c)
        val r10 = 2.0 * (b * c + a * d)
        val r11 = 1.0 - 2.0 * (b * b + d * d)
        val r12 = 2.0 * (c * d - a * b)
        val mn = r00 * mx + r01 * my + r02 * mz
        val me = r10 * mx + r11 * my + r12 * mz
        val horizontal = sqrt(mn * mn + me * me)
        val mNorm = sqrt(mx * mx + my * my + mz * mz)
        if (horizontal / mNorm < MIN_SIN_ANGLE) {
            return
        }
        var error = atan2(me, mn) - getDeclination()
        // wrap to [-pi, pi]
        while (error > Math.PI) {
            error -= 2.0 * Math.PI
        }
        while (error < -Math.PI) {
            error += 2.0 * Math.PI
        }
        val downX = 2.0 * (b * d - a * c)
        val downY = 2.0 * (c * d + a * b)
        val downZ = 1.0 - 2.0 * (b * b + c * c)
        applyBodyRotation(downX, downY, downZ, -alpha * error)
        isHeadingCorrected = true
    }

    /**
     * Right-multiplies the attitude by a rotation of the body frame about a unit axis.
     */
    private fun applyBodyRotation(ux: Double, uy: Double, uz: Double, angle: Double) {
        val half = angle / 2.0
        val s = sin(half)
        incrementQuaternion.a = cos(half)
        incrementQuaternion.b = ux * s
        incrementQuaternion.c = uy * s
        incrementQuaternion.d = uz * s
        Quaternion.product(fusedAttitude, incrementQuaternion, workQuaternion)
        workQuaternion.copyTo(fusedAttitude)
    }

    /**
     * Left-multiplies the attitude by a rotation about the navigation down axis.
     */
    private fun rotateAboutDownInNavigation(angle: Double) {
        val half = angle / 2.0
        incrementQuaternion.a = cos(half)
        incrementQuaternion.b = 0.0
        incrementQuaternion.c = 0.0
        incrementQuaternion.d = sin(half)
        Quaternion.product(incrementQuaternion, fusedAttitude, workQuaternion)
        workQuaternion.copyTo(fusedAttitude)
    }

    /**
     * Checks whether a magnetometer sample must be used, updating the expected norm.
     */
    private fun acceptMagnetometer(mx: Double, my: Double, mz: Double, timestamp: Long): Boolean {
        val norm = sqrt(mx * mx + my * my + mz * mz)
        if (!norm.isFinite() || norm < MIN_NORM) {
            return false
        }
        val modelNorm = getExpectedNorm()
        val hasModel = !modelNorm.isNaN()
        val expected = if (hasModel) modelNorm else averageNorm
        var accepted = expected.isNaN() || abs(norm - expected) <= magnetometerNormTolerance * expected
        if (accepted) {
            rejectionStart = -1L
        } else {
            if (rejectionStart < 0L) {
                rejectionStart = timestamp
            }
            if (!hasModel && timestamp - rejectionStart >= REJECTION_RESET_NS) {
                accepted = true
                averageNorm = Double.NaN
                rejectionStart = -1L
            }
        }
        if (accepted) {
            averageNorm = if (averageNorm.isNaN()) {
                norm
            } else {
                averageNorm + (norm - averageNorm) * AVERAGE_NORM_GAIN
            }
        }
        return accepted
    }

    private fun getDeclination(): Double =
        if (refreshWorldMagneticModelCache()) cachedDeclination else 0.0

    private fun getExpectedNorm(): Double =
        if (refreshWorldMagneticModelCache()) cachedExpectedNorm else Double.NaN

    private fun refreshWorldMagneticModelCache(): Boolean {
        val estimator = wmmEstimator ?: return false
        val location = this.location ?: return false
        val timeMillis = currentDate?.time ?: System.currentTimeMillis()
        if (!cacheValid || abs(timeMillis - cachedTimeMillis) > WMM_UPDATE_INTERVAL_MILLIS) {
            location.toNEDPosition(position)
            wmmDate.time = timeMillis
            cachedDeclination = estimator.getDeclination(
                position.latitude, position.longitude, position.height, wmmDate
            )
            cachedExpectedNorm = estimator.getIntensity(
                position.latitude, position.longitude, position.height, wmmDate
            ) * TESLA_TO_MICRO_TESLA
            cachedTimeMillis = timeMillis
            cacheValid = true
        }
        return true
    }

    private fun buildWMMEstimator() {
        cacheValid = false
        wmmEstimator = if (useWorldMagneticModel) {
            val model = worldMagneticModel
            if (model != null) {
                WMMEarthMagneticFluxDensityEstimator(model)
            } else {
                WMMEarthMagneticFluxDensityEstimator()
            }
        } else {
            null
        }
    }

    /**
     * Filter mode: which references correct the attitude integrated from the gyroscope.
     */
    enum class Mode {
        /**
         * Gyroscope plus gravity direction. Roll and pitch are absolute, heading is arbitrary and
         * drifts with the gyroscope.
         */
        TILT_ONLY,

        /**
         * Gyroscope plus gravity direction plus magnetometer. Attitude is absolute: roll and
         * pitch from gravity and heading from the magnetic field (true north with the World
         * Magnetic Model and a location, magnetic north otherwise).
         */
        TILT_AND_HEADING
    }

    /**
     * Integration scheme used to propagate the attitude between two consecutive gyroscope
     * samples.
     */
    enum class StepType {
        /**
         * First order Euler integration. The upstream integrator
         * (`QuaternionStepIntegratorType.EULER_METHOD` of irurueta-navigation-inertial) holds the
         * angular speed measured at the start of the interval, that is, the one of the previous
         * sample, and ignores the current one. Its error is proportional to the sampling period.
         */
        EULER,

        /**
         * Fourth order Runge-Kutta integration (`QuaternionStepIntegratorType.RUNGE_KUTTA`) using
         * the angular speeds of the previous and the current samples.
         */
        RUNGE_KUTTA
    }

    /**
     * Listener notified each time a new attitude has been estimated. It is called on the thread
     * that calls `process`.
     */
    fun interface OnProcessedListener {
        /**
         * Called when a new attitude has been processed.
         *
         * @param processor the processor that processed the attitude.
         * @param fusedAttitude estimated body-to-navigation (NED) attitude. The instance is reused
         * by the processor, so it must be copied to be kept after this call returns.
         * @param accelerometerOrGravityAccuracy accuracy reported by Android for the accelerometer
         * or gravity sensor, or `null` when it is unknown.
         * @param magnetometerAccuracy accuracy reported by Android for the magnetometer, or `null`
         * when it is unknown or no magnetometer sample was provided.
         */
        fun onProcessed(
            processor: ComplementaryAttitudeProcessor,
            fusedAttitude: Quaternion,
            accelerometerOrGravityAccuracy: SensorAccuracy?,
            magnetometerAccuracy: SensorAccuracy?
        )
    }

    companion object {
        /**
         * Standard gravity norm in m/s^2, expected norm of the specific force at rest when no
         * location is known.
         */
        const val GRAVITY_EARTH = 9.80665

        /**
         * Default time constant of the tilt correction in seconds.
         */
        const val DEFAULT_TILT_TIME_CONSTANT = 1.0

        /**
         * Default time constant of the heading correction in seconds.
         */
        const val DEFAULT_HEADING_TIME_CONSTANT = 4.0

        /**
         * Default acceleration gate in m/s² (10 % of the standard gravity).
         */
        const val DEFAULT_ACCELERATION_GATE = 0.1 * GRAVITY_EARTH

        /**
         * Default relative tolerance of the magnetometer norm gate (0.3, that is 30 % of the
         * expected field norm).
         */
        const val DEFAULT_MAGNETOMETER_NORM_TOLERANCE = 0.3

        /**
         * Gap between samples, in seconds, above which the filter is restarted.
         */
        const val MAX_TIME_INTERVAL_SECONDS = 0.5

        private const val MIN_NORM = 1e-6
        private const val MIN_AXIS_NORM = 1e-12
        private const val MIN_SIN_ANGLE = 1e-3
        private const val REFERENCE_AXIS_MAX_COMPONENT = 0.9
        private const val NANOS_TO_SECONDS = 1e-9
        private const val REJECTION_RESET_NS = 2_000_000_000L
        private const val AVERAGE_NORM_GAIN = 0.01
        private const val WMM_UPDATE_INTERVAL_MILLIS = 24L * 60L * 60L * 1000L
        private const val TESLA_TO_MICRO_TESLA = 1e6

        private fun createIntegrator(type: StepType): QuaternionStepIntegrator =
            QuaternionStepIntegrator.create(
                when (type) {
                    StepType.EULER -> QuaternionStepIntegratorType.EULER_METHOD
                    StepType.RUNGE_KUTTA -> QuaternionStepIntegratorType.RUNGE_KUTTA
                }
            )

        private fun normalize(q: Quaternion) {
            val n = sqrt(q.a * q.a + q.b * q.b + q.c * q.c + q.d * q.d)
            if (n > 0.0) {
                q.a /= n
                q.b /= n
                q.c /= n
                q.d /= n
            }
        }

        /**
         * Builds the quaternion of the rotation matrix whose rows are the given vectors
         * (north, east and down axes expressed in body coordinates).
         */
        private fun setFromRows(
            nx: Double, ny: Double, nz: Double,
            ex: Double, ey: Double, ez: Double,
            dx: Double, dy: Double, dz: Double,
            result: Quaternion
        ) {
            val trace = nx + ey + dz
            if (trace > 0.0) {
                val s = 2.0 * sqrt(1.0 + trace)
                result.a = 0.25 * s
                result.b = (dy - ez) / s
                result.c = (nz - dx) / s
                result.d = (ex - ny) / s
            } else if (nx > ey && nx > dz) {
                val s = 2.0 * sqrt(1.0 + nx - ey - dz)
                result.a = (dy - ez) / s
                result.b = 0.25 * s
                result.c = (ex + ny) / s
                result.d = (dx + nz) / s
            } else if (ey > dz) {
                val s = 2.0 * sqrt(1.0 + ey - nx - dz)
                result.a = (nz - dx) / s
                result.b = (ex + ny) / s
                result.c = 0.25 * s
                result.d = (ez + dy) / s
            } else {
                val s = 2.0 * sqrt(1.0 + dz - nx - ey)
                result.a = (ex - ny) / s
                result.b = (dx + nz) / s
                result.c = (ez + dy) / s
                result.d = 0.25 * s
            }
            normalize(result)
        }
    }
}
