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
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.SyncedSensorMeasurement
import com.irurueta.android.navigation.inertial.processors.correction.MeasurementCorrector
import com.irurueta.android.navigation.inertial.toNEDPosition
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.NEDPosition
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import com.irurueta.navigation.inertial.calibration.MagneticFluxDensityTriad
import com.irurueta.navigation.inertial.estimators.AttitudeEstimator
import com.irurueta.navigation.inertial.wmm.WMMEarthMagneticFluxDensityEstimator
import com.irurueta.navigation.inertial.wmm.WorldMagneticModel
import java.util.Date
import kotlin.math.abs
import kotlin.math.exp
import kotlin.math.sqrt

/**
 * Base class to estimate the absolute attitude of the device from the accelerometer (or the
 * gravity sensor) and the magnetometer, without gyroscope.
 *
 * Each pair of samples goes through three steps: a [BaseGravityProcessor] gives the gravity
 * component of the specific force, a [LevelingProcessor] gives roll and pitch from it, and this
 * class adds the yaw angle from the magnetometer, tilt-compensated with that roll and pitch:
 *
 * ```
 * yaw = atan2(-my·cos(roll) + mz·sin(roll),
 *             mx·cos(pitch) + (my·sin(roll) + mz·cos(roll))·sin(pitch)) + declination
 * ```
 *
 * (`AttitudeEstimator.getYaw` of irurueta-navigation-inertial), where `m` is the filtered
 * magnetic field in the body frame with NED axes. The result, [fusedAttitude], is the
 * body-to-navigation (NED) Hamilton quaternion of `(roll, pitch, yaw)`. Yaw is referred to true
 * north when the World Magnetic Model and a location are available, and to magnetic north
 * (zero declination) otherwise.
 *
 * The magnetometer is conditioned before it is used to compute the yaw angle:
 * - It is low-pass filtered with a first order filter whose gain is derived from the time between
 * samples, `alpha = 1 - exp(-dt / magnetometerTimeConstant)`, so the response does not depend on
 * the sampling rate.
 * - Samples whose norm differs from the expected field norm by more than
 * [magnetometerNormTolerance] (relative) are discarded (a magnetic disturbance or a spike) and the
 * last filtered measurement keeps being used. The expected norm is the one of the World Magnetic
 * Model at [location] when [useWorldMagneticModel] is true and a location is available, otherwise
 * it is the running average of the accepted samples. When no model is available and samples are
 * rejected continuously for [REJECTION_RESET_NS] the running average and the filter are
 * restarted from the current sample, since the field has actually changed.
 * - When the filtered field is almost parallel to gravity (`|g x m| / (|g| |m|)` below
 * [MIN_SIN_ANGLE]) the heading is undefined, so the previous yaw is kept.
 *
 * Magnetic declination (and the expected field norm) is obtained from the World Magnetic Model only
 * when the location, the model or the date bucket (see [declinationUpdateIntervalMillis]) change,
 * and cached otherwise.
 *
 * Roll and pitch are the leveling of the gravity direction and yaw is the tilt-compensated
 * magnetic heading plus declination (Groves, sections 5.6.2 and 6.1.1, attitude from leveling and
 * magnetic heading). This class does not use the gyroscope, so its output is noisy and lags no
 * motion, which is why [ComplementaryAttitudeProcessor] combines it with the gyroscope (Mahony et
 * al. 2008, Madgwick 2010).
 *
 * Instances are not thread-safe.
 *
 * @param M type of accelerometer or gravity sensor measurement.
 * @param S type of synced sensor measurement.
 * @property processorListener listener notified, on the calling thread, of each new absolute
 * attitude, or `null` for none.
 * @see GeomagneticAttitudeProcessor
 * @see AccelerometerGeomagneticAttitudeProcessor
 * @see "Leveling and geomagnetic attitude" page (leveling.adoc, section "Heading from the
 * magnetometer") of the documentation site.
 */
abstract class BaseGeomagneticAttitudeProcessor<M : SensorMeasurement<M>, S: SyncedSensorMeasurement<S>>(
    var processorListener: OnProcessedListener<M, S>?
) {

    /**
     * Internal processor that estimates the gravity component of the specific force from the
     * accelerometer or gravity sensor measurements. A subclass provides it; this class forwards
     * [location], [adjustGravityNorm] and, for an [AccelerometerGravityProcessor],
     * [measurementCorrector] to it, and resets it in [reset].
     */
    protected abstract val gravityProcessor: BaseGravityProcessor<M>

    /**
     * Internal processor to estimate leveling attitude from estimated gravity.
     */
    private val levelingProcessor = LevelingProcessor()

    /**
     * Estimator of magnetic declination of attitude yaw angle if world magnetic model is taken
     * into account.
     */
    private var wmmEstimator: WMMEarthMagneticFluxDensityEstimator? = null

    /**
     * Position expressed in NED coordinates being reused.
     */
    private val position = NEDPosition()

    /**
     * Instance to be reused which contains attitude of internal leveling estimator.
     */
    private val levelingAttitude = Quaternion()

    /**
     * Instance to be reused containing magnetometer measurement converted to NED coordinates
     * system.
     */
    private val nedMagnetometerMeasurement = MagnetometerSensorMeasurement()

    /**
     * Triad to be reused for ENU to NED coordinates conversion.
     */
    private val triad = MagneticFluxDensityTriad()

    /**
     * Date instance reused to evaluate the World Magnetic Model.
     */
    private val declinationDate = Date()

    /**
     * Cached magnetic declination in radians.
     */
    private var cachedDeclination = 0.0

    /**
     * Cached expected magnetic field norm at current location, expressed in micro teslas. NaN when
     * unknown.
     */
    private var cachedExpectedNorm = Double.NaN

    /**
     * Time in milliseconds for which cached World Magnetic Model values were computed.
     */
    private var cachedTimeMillis = 0L

    /**
     * Indicates whether cached World Magnetic Model values are valid.
     */
    private var cacheValid = false

    /**
     * Number of times the World Magnetic Model has been evaluated since construction. Exposed to
     * tests to check that the model is cached and not evaluated on every sample.
     */
    internal var worldMagneticModelEvaluationCount = 0
        private set

    /**
     * Filtered magnetometer measurement in NED coordinates, expressed in micro teslas.
     */
    private var filteredX = 0.0

    /**
     * Y-coordinate of the filtered magnetometer measurement in NED coordinates, expressed in micro
     * teslas.
     */
    private var filteredY = 0.0

    /**
     * Z-coordinate of the filtered magnetometer measurement in NED coordinates, expressed in micro
     * teslas.
     */
    private var filteredZ = 0.0

    /**
     * Indicates whether the magnetometer filter has been initialized.
     */
    private var hasFilteredMagnetometer = false

    /**
     * Timestamp in nanoseconds of the last accepted magnetometer sample.
     */
    private var lastMagnetometerTimestamp = 0L

    /**
     * Timestamp in nanoseconds of the first sample of the current streak of rejected samples, or
     * -1 if there is no streak.
     */
    private var rejectionStartTimestamp = -1L

    /**
     * Running average of the norm of accepted magnetometer samples in micro teslas. NaN when
     * unknown.
     */
    private var averageNorm = Double.NaN

    /**
     * Number of samples used by the running average (saturates).
     */
    private var averageCount = 0

    /**
     * Last computed yaw angle in radians, kept when heading is undefined.
     */
    private var lastYaw = 0.0

    /**
     * Array to be reused containing euler angles of leveling attitude.
     */
    private val eulerAngles = DoubleArray(Quaternion.N_ANGLES)

    /**
     * Last estimated absolute attitude: body-to-navigation (NED) Hamilton quaternion with the roll
     * and pitch of the leveling and the yaw of the magnetometer. It is the identity until the
     * first sample pair is processed and after [reset]. The same instance is updated in place on
     * every sample, so it must be copied to keep a value across samples.
     */
    val fusedAttitude = Quaternion()

    /**
     * X-coordinate of the last estimated gravity component of the specific force, in the body
     * frame with NED axes and in meters per squared second (m/s^2), as given by the internal
     * gravity processor.
     */
    val gx: Double
        get() = gravityProcessor.gx

    /**
     * Y-coordinate of the last estimated gravity component of the specific force, in the body
     * frame with NED axes and in meters per squared second (m/s^2), as given by the internal
     * gravity processor.
     */
    val gy: Double
        get() = gravityProcessor.gy

    /**
     * Z-coordinate of the last estimated gravity component of the specific force, in the body
     * frame with NED axes and in meters per squared second (m/s^2), as given by the internal
     * gravity processor.
     */
    val gz: Double
        get() = gravityProcessor.gz

    /**
     * Last estimated gravity component of the specific force ([gx], [gy], [gz]) as a triad, in
     * the body frame with NED axes and in meters per squared second (m/s^2). A new instance is
     * allocated on every read; use [getGravity] on per-sample paths.
     */
    val gravity: AccelerationTriad
        get() = gravityProcessor.gravity

    /**
     * Copies the last estimated gravity component of the specific force ([gx], [gy], [gz]) into
     * the provided triad, in the body frame with NED axes, without allocating.
     *
     * @param result instance where the gravity is stored. Its unit is set to meters per squared
     * second (m/s^2).
     */
    fun getGravity(result: AccelerationTriad) {
        gravityProcessor.getGravity(result)
    }

    /**
     * Device location (latitude, longitude and height are used), or `null` (default) when it is
     * unknown. It gives the expected gravity norm and, when [useWorldMagneticModel] is `true`, the
     * magnetic declination and the expected field norm. Without a location the declination is
     * zero, so yaw is referred to magnetic north.
     *
     * Setting it also propagates the location to the gravity processor and invalidates cached
     * World Magnetic Model values, so that declination and expected field norm are recomputed for
     * the new location. A location modified in place must be set again.
     */
    var location: Location? = null
        set(value) {
            field = value
            gravityProcessor.location = value
            cacheValid = false
        }

    /**
     * Optional corrector removing systematic magnetometer errors (hard iron and soft iron, see
     * [MeasurementCorrector]) from each magnetometer sample before conditioning it.
     * When set, the raw sample (without the Android-reported hard iron compensation) is corrected
     * with the corrector parameters; when null (default) the sample is compensated with the
     * Android-reported hard iron only.
     * Setting it also propagates it to the internal gravity processor when that one is an
     * [AccelerometerGravityProcessor], so accelerometer errors are corrected too.
     */
    @Volatile
    var measurementCorrector: MeasurementCorrector? = null
        set(value) {
            field = value
            (gravityProcessor as? AccelerometerGravityProcessor)?.measurementCorrector = value
        }

    /**
     * Whether the estimated gravity vector is rescaled to the expected gravity norm (that of
     * [location], or standard gravity when there is none), keeping its direction. It only changes
     * the published gravity ([gx], [gy], [gz]), not the attitude. Without a location this should
     * only be enabled when the device is close to sea level. The value is held by the internal
     * gravity processor (default `true`).
     */
    var adjustGravityNorm: Boolean
        get() = gravityProcessor.adjustGravityNorm
        set(value) {
            gravityProcessor.adjustGravityNorm = value
        }

    /**
     * Date at which the World Magnetic Model is evaluated to obtain the magnetic declination and
     * the expected field norm. Only taken into account if [useWorldMagneticModel] is `true`.
     * When `null` (default) the system clock is used.
     */
    var currentDate: Date? = null

    /**
     * Maximum time, expressed in milliseconds, that a cached magnetic declination is reused when
     * the date moves: the World Magnetic Model is evaluated again when the date ([currentDate],
     * or the system clock when it is not set) differs from that of the cached values by more
     * than this interval. The field changes by a fraction of a degree per year, so the default
     * value of one day loses no accuracy. Setting it invalidates the cache.
     *
     * @throws IllegalArgumentException if value is not strictly positive.
     */
    var declinationUpdateIntervalMillis: Long = DEFAULT_DECLINATION_UPDATE_INTERVAL_MILLIS
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value > 0L)
            field = value
            cacheValid = false
        }

    /**
     * Time constant of the magnetometer low-pass filter, expressed in seconds (gain
     * `alpha = 1 - exp(-dt / magnetometerTimeConstant)`). A larger value gives a steadier
     * heading that lags a turn. It is independent from the time constant used for tilt. Default
     * value is 0.2 seconds.
     *
     * @throws IllegalArgumentException if value is not strictly positive and finite.
     */
    var magnetometerTimeConstant: Double = DEFAULT_MAGNETOMETER_TIME_CONSTANT
        @Throws(IllegalArgumentException::class)
        set(value) {
            require(value > 0.0 && value.isFinite())
            field = value
        }

    /**
     * Maximum relative difference between the norm of a magnetometer sample and the expected field
     * norm for the sample to be accepted: a sample is used when
     * `| |m| - expected | <= magnetometerNormTolerance · expected`. A smaller value rejects more
     * magnetic disturbances but also more valid samples of a poorly calibrated magnetometer.
     * Dimensionless; default value is 0.3 (30 %).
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
     * Earth's magnetic model. If `null` (default), the default model of the upstream
     * `WMMEarthMagneticFluxDensityEstimator` is used when [useWorldMagneticModel] is `true`. If
     * [useWorldMagneticModel] is `false`, this is ignored. Setting it invalidates the cached declination and field norm.
     */
    var worldMagneticModel: WorldMagneticModel? = null
        set(value) {
            field = value
            buildWMMEstimator()
        }

    /**
     * Whether the World Magnetic Model is used. When `true` and a [location] is set, the yaw angle
     * is corrected with the magnetic declination at the location and date (true north), and the
     * norm gate compares each sample with the field intensity of the model. When `false`
     * (default) or without a location, the declination is zero (magnetic north) and the norm
     * gate uses the running average of the accepted samples. Setting it invalidates the cached
     * values.
     */
    var useWorldMagneticModel: Boolean = false
        set(value) {
            field = value
            buildWMMEstimator()
        }

    /**
     * Processes a synced measurement to estimate the absolute attitude, updating [fusedAttitude]
     * and notifying [processorListener].
     *
     * @param syncedMeasurement synced measurement containing the accelerometer or gravity sample
     * (m/s^2) and the magnetometer sample (microtesla), in ENU (as collected) or NED coordinates.
     * @return `true` if a new attitude was estimated and notified; `false` if a sample is missing,
     * the gravity processor produced no estimate (its first sample, a degenerate norm) or no
     * magnetometer sample has been accepted yet.
     */
    abstract fun process(syncedMeasurement: S): Boolean

    /**
     * Resets the internal state: the gravity and leveling processors, the magnetometer filter,
     * the running average of the field norm, the last yaw and [fusedAttitude] (identity). The
     * settings, the location, the cached World Magnetic Model values and the listener are kept.
     */
    fun reset() {
        gravityProcessor.reset()
        levelingProcessor.reset()

        hasFilteredMagnetometer = false
        filteredX = 0.0
        filteredY = 0.0
        filteredZ = 0.0
        lastMagnetometerTimestamp = 0L
        rejectionStartTimestamp = -1L
        averageNorm = Double.NaN
        averageCount = 0
        lastYaw = 0.0

        fusedAttitude.setFromEulerAngles(0.0, 0.0, 0.0)
    }

    /**
     * Runs the three steps on a pair of samples: gravity, leveling and tilt-compensated heading
     * from the conditioned magnetometer. Updates [fusedAttitude] and notifies [processorListener].
     *
     * @param accelerometerOrGravityMeasurement accelerometer or gravity measurement in m/s^2, in
     * ENU or NED coordinates. Its timestamp drives the gravity filter.
     * @param magnetometerMeasurement magnetometer measurement in microtesla, in ENU or NED
     * coordinates. Its timestamp drives the magnetometer filter.
     * @return `true` if a new attitude was estimated and notified; `false` if the gravity
     * processor produced no estimate or no magnetometer sample has been accepted yet.
     */
    internal fun process(
        accelerometerOrGravityMeasurement: M,
        magnetometerMeasurement: MagnetometerSensorMeasurement,
    ): Boolean {
        return if (gravityProcessor.process(accelerometerOrGravityMeasurement)) {
            val gx = gravityProcessor.gx
            val gy = gravityProcessor.gy
            val gz = gravityProcessor.gz
            levelingProcessor.process(gx, gy, gz)

            // convert magnetometer measurement to NED coordinates, gate and filter it
            if (!processMagnetometerMeasurement(magnetometerMeasurement)) {
                return false
            }

            // process leveling with current leveling attitude and filtered magnetometer
            // measurement
            processLeveling(levelingProcessor.attitude, gx, gy, gz)

            // notify
            processorListener?.onProcessed(
                this,
                fusedAttitude,
                accelerometerOrGravityMeasurement.accuracy,
                magnetometerMeasurement.accuracy
            )

            true
        } else {
            false
        }
    }

    /**
     * Processes magnetometer measurement: converts it to NED coordinates, discards it if its norm
     * is not consistent with the expected one and otherwise low-pass filters it.
     *
     * @param measurement magnetometer measurement.
     * @return true if a filtered magnetometer measurement is available, false otherwise.
     */
    private fun processMagnetometerMeasurement(measurement: MagnetometerSensorMeasurement): Boolean {
        // convert to NED coordinates system
        measurement.toNed(nedMagnetometerMeasurement)

        // convert to triad preserving original measurement unit (micro teslas)
        val corrector = measurementCorrector
        if (corrector != null) {
            corrector.correct(nedMagnetometerMeasurement, triad)
        } else {
            nedMagnetometerMeasurement.toTriad(triad)
        }

        val x = triad.valueX
        val y = triad.valueY
        val z = triad.valueZ
        val norm = sqrt(x * x + y * y + z * z)
        if (!norm.isFinite() || norm < MIN_NORM) {
            return hasFilteredMagnetometer
        }

        val timestamp = measurement.timestamp
        val wmmNorm = getExpectedNorm()
        val hasModelNorm = !wmmNorm.isNaN()
        val expected = if (hasModelNorm) wmmNorm else averageNorm
        var accepted = expected.isNaN() ||
                abs(norm - expected) <= magnetometerNormTolerance * expected
        var restart = false
        if (accepted) {
            rejectionStartTimestamp = -1L
        } else {
            if (rejectionStartTimestamp < 0L) {
                rejectionStartTimestamp = timestamp
            }
            if (!hasModelNorm && timestamp - rejectionStartTimestamp >= REJECTION_RESET_NS) {
                // field has really changed, restart
                accepted = true
                restart = true
                rejectionStartTimestamp = -1L
            }
        }

        if (!accepted) {
            return hasFilteredMagnetometer
        }

        if (!hasFilteredMagnetometer || restart) {
            filteredX = x
            filteredY = y
            filteredZ = z
            hasFilteredMagnetometer = true
            averageNorm = norm
            averageCount = 1
        } else {
            val dt = (timestamp - lastMagnetometerTimestamp) * NANOS_TO_SECONDS
            val alpha = if (dt > 0.0) 1.0 - exp(-dt / magnetometerTimeConstant) else 0.0
            filteredX += alpha * (x - filteredX)
            filteredY += alpha * (y - filteredY)
            filteredZ += alpha * (z - filteredZ)

            if (averageCount < MAX_AVERAGE_COUNT) {
                averageCount++
            }
            averageNorm += (norm - averageNorm) / averageCount
        }
        lastMagnetometerTimestamp = timestamp

        return true
    }

    /**
     * Processes last received leveling attitude to obtain an updated absolute attitude taking
     * into account last magnetometer measurement.
     *
     * @param attitude estimated absolute attitude respect NED coordinate system.
     * @param gx x-coordinate of gravity in NED coordinates.
     * @param gy y-coordinate of gravity in NED coordinates.
     * @param gz z-coordinate of gravity in NED coordinates.
     */
    private fun processLeveling(attitude: Quaternion, gx: Double, gy: Double, gz: Double) {
        attitude.copyTo(levelingAttitude)

        // obtain roll and pitch euler angles from leveling
        levelingAttitude.toEulerAngles(eulerAngles)
        val roll = eulerAngles[0]
        val pitch = eulerAngles[1]
        val declination = getDeclination()

        // heading is undefined if the magnetic field is parallel to gravity (|g x m| ~ 0)
        val crossX = gy * filteredZ - gz * filteredY
        val crossY = gz * filteredX - gx * filteredZ
        val crossZ = gx * filteredY - gy * filteredX
        val crossNorm = sqrt(crossX * crossX + crossY * crossY + crossZ * crossZ)
        val gNorm = sqrt(gx * gx + gy * gy + gz * gz)
        val mNorm = sqrt(
            filteredX * filteredX + filteredY * filteredY + filteredZ * filteredZ
        )
        val denominator = gNorm * mNorm
        if (denominator > 0.0 && crossNorm / denominator >= MIN_SIN_ANGLE) {
            // NOTE: actually implementation of AttitudeEstimator.getYaw does not require
            // conversion to any specific magnetic flux density unit, since only takes into account
            // the relative scale values. So for performance reasons, original measurement unit
            // will be used (micro teslas).
            val computed = AttitudeEstimator.getYaw(
                filteredX,
                filteredY,
                filteredZ,
                declination,
                roll,
                pitch
            )
            if (computed.isFinite()) {
                lastYaw = computed
            }
        }
        val yaw = lastYaw

        fusedAttitude.setFromEulerAngles(roll, pitch, yaw)
    }

    /**
     * Obtains magnetic declination expressed in radians if World Magnetic Model is used,
     * otherwise zero is returned. The value is cached until location, model or date bucket change.
     *
     * @return magnetic declination expressed in radians.
     */
    private fun getDeclination(): Double {
        return if (refreshWorldMagneticModelCache()) cachedDeclination else 0.0
    }

    /**
     * Obtains expected magnetic field norm at current location expressed in micro teslas, or NaN
     * if it is unknown.
     *
     * @return expected magnetic field norm in micro teslas.
     */
    private fun getExpectedNorm(): Double {
        return if (refreshWorldMagneticModelCache()) cachedExpectedNorm else Double.NaN
    }

    /**
     * Evaluates the World Magnetic Model if cached values are not valid.
     *
     * @return true if World Magnetic Model values are available, false otherwise.
     */
    private fun refreshWorldMagneticModelCache(): Boolean {
        val wmmEstimator = this.wmmEstimator ?: return false
        val location = this.location ?: return false

        val timeMillis = currentDate?.time ?: System.currentTimeMillis()
        if (!cacheValid ||
            abs(timeMillis - cachedTimeMillis) > declinationUpdateIntervalMillis
        ) {
            location.toNEDPosition(position)
            declinationDate.time = timeMillis
            val latitude = position.latitude
            val longitude = position.longitude
            val height = position.height
            cachedDeclination =
                wmmEstimator.getDeclination(latitude, longitude, height, declinationDate)
            cachedExpectedNorm =
                wmmEstimator.getIntensity(latitude, longitude, height, declinationDate) *
                        TESLA_TO_MICRO_TESLA
            cachedTimeMillis = timeMillis
            cacheValid = true
            worldMagneticModelEvaluationCount++
        }
        return true
    }

    /**
     * Builds World Magnetic Model if needed.
     */
    private fun buildWMMEstimator() {
        cacheValid = false
        wmmEstimator = if (useWorldMagneticModel) {
            val model = worldMagneticModel
            if (model != null) {
                // use provided model
                WMMEarthMagneticFluxDensityEstimator(model)
            } else {
                // use default model
                WMMEarthMagneticFluxDensityEstimator()
            }
        } else {
            null
        }
    }

    /**
     * Listener notified each time a new absolute attitude has been estimated.
     *
     * @param M type of accelerometer or gravity sensor measurement.
     * @param S type of synced sensor measurement.
     */
    fun interface OnProcessedListener<M : SensorMeasurement<M>, S: SyncedSensorMeasurement<S>> {
        /**
         * Called, on the thread that called `process`, when a new absolute attitude has been
         * estimated.
         *
         * @param processor processor that raised this event.
         * @param fusedAttitude estimated body-to-navigation (NED) attitude. The instance is reused
         * by the processor, so it must be copied to be kept after this call returns.
         * @param accelerometerOrGravityAccuracy accuracy reported by Android for the accelerometer
         * or gravity sensor, or `null` when it is unknown.
         * @param magnetometerAccuracy accuracy reported by Android for the magnetometer, or `null`
         * when it is unknown.
         */
        fun onProcessed(
            processor: BaseGeomagneticAttitudeProcessor<M, S>,
            fusedAttitude: Quaternion,
            accelerometerOrGravityAccuracy: SensorAccuracy?,
            magnetometerAccuracy: SensorAccuracy?
        )
    }

    companion object {
        /**
         * Default time in milliseconds a cached magnetic declination is reused (one day).
         */
        const val DEFAULT_DECLINATION_UPDATE_INTERVAL_MILLIS = 24L * 60L * 60L * 1000L

        /**
         * Default time constant of the magnetometer low-pass filter in seconds (0.2 s).
         */
        const val DEFAULT_MAGNETOMETER_TIME_CONSTANT = 0.2

        /**
         * Default relative tolerance of the magnetometer norm gate (0.3, that is 30 % of the
         * expected field norm).
         */
        const val DEFAULT_MAGNETOMETER_NORM_TOLERANCE = 0.3

        /**
         * Minimum sine of the angle between gravity and magnetic field required to compute a
         * heading (about 0.06 degrees).
         */
        const val MIN_SIN_ANGLE = 1e-3

        /**
         * Time in nanoseconds (2 s) of continuous magnetometer rejections after which the running
         * average of the norm and the filter are restarted from the current sample, when no World
         * Magnetic Model is available.
         */
        const val REJECTION_RESET_NS = 2_000_000_000L

        /**
         * Minimum magnetometer norm in micro teslas to consider a sample valid.
         */
        private const val MIN_NORM = 1e-6

        /**
         * Maximum number of samples taken into account by the running average of the norm.
         */
        private const val MAX_AVERAGE_COUNT = 256

        /**
         * Conversion factor from nanoseconds to seconds.
         */
        private const val NANOS_TO_SECONDS = 1e-9

        /**
         * Conversion factor from teslas to micro teslas.
         */
        private const val TESLA_TO_MICRO_TESLA = 1e6
    }
}
