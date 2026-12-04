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
 * Base class to estimate leveled absolute attitude using accelerometer (or gravity) and
 * magnetometer sensors.
 * Roll and pitch Euler angles are leveled using accelerometer or gravity sensors.
 * Yaw angle is obtained from magnetometer once the leveling is estimated.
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
 * magnetic heading plus declination (Groves, sections 5.6.2 and 5.6.3, attitude from leveling and
 * magnetic heading). This class does not use the gyroscope, so its output is noisy and lags no
 * motion, which is why [ComplementaryAttitudeProcessor] combines it with the gyroscope (Mahony et
 * al. 2008, Madgwick 2010).
 *
 * @property processorListener listener to notify new leveled absolute attitudes.
 *
 * @param M type of accelerometer or gravity sensor measurement.
 * @param S type of synced sensor measurement.
 */
abstract class BaseGeomagneticAttitudeProcessor<M : SensorMeasurement<M>, S: SyncedSensorMeasurement<S>>(
    var processorListener: OnProcessedListener<M, S>?
) {

    /**
     * Internal processor to estimate gravity from accelerometer or gravity sensor measurements.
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
     * Number of times the World Magnetic Model has been evaluated.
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
     * Instance to be reused containing estimated attitude in NED coordinates by merging leveled
     * attitude with magnetometer measurements.
     */
    val fusedAttitude = Quaternion()

    /**
     * X-coordinates of last sensed gravity component of specific force expressed in NED coordinates
     * and in meters per squared second (m/s^2).
     */
    val gx: Double
        get() = gravityProcessor.gx

    /**
     * Y-coordinate of last sensed gravity component of specific force expressed in NED coordinates
     * and in meters per squared second (m/s^2).
     */
    val gy: Double
        get() = gravityProcessor.gy

    /**
     * Z-coordinate of last sensed gravity component of specific force expressed in NED coordinates
     * and in meters per squared second (m/s^2).
     */
    val gz: Double
        get() = gravityProcessor.gz

    /**
     * Gets a new triad containing gravity component of specific force expressed in NED coordinates
     * and in meters per squared second (m/s^2).
     */
    val gravity: AccelerationTriad
        get() = gravityProcessor.gravity

    /**
     * Updates provided triad to contain gravity component of specific force expressed in NED
     * coordinates and in meters per squared second (m/s^2).
     */
    fun getGravity(result: AccelerationTriad) {
        gravityProcessor.getGravity(result)
    }

    /**
     * Gets or sets device location. Setting it also propagates the location to the gravity
     * processor and invalidates cached World Magnetic Model values, so that declination and expected
     * field norm are recomputed for the new location.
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
     * Indicates whether gravity norm must be adjusted to either Earth
     * standard norm, or norm at provided location. If no location is provided, this should only be
     * enabled when device is close to sea level.
     */
    var adjustGravityNorm: Boolean
        get() = gravityProcessor.adjustGravityNorm
        set(value) {
            gravityProcessor.adjustGravityNorm = value
        }

    /**
     * Timestamp being used when World Magnetic Model is evaluated to obtain current magnetic
     * declination. This is only taken into account if [useWorldMagneticModel] is true.
     * If not defined, current date is assumed.
     */
    var currentDate: Date? = null

    /**
     * Maximum time, expressed in milliseconds, that a cached magnetic declination is reused when
     * the date moves. Default value is one day. If [currentDate] is not set, the system clock is
     * used.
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
     * Time constant of the magnetometer low-pass filter, expressed in seconds. It is independent
     * from the time constant used for tilt. Default value is 0.2 seconds.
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
     * norm for the sample to be accepted. Default value is 0.3 (30 %).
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
     * Earth's magnetic model. If null, the default model is used if [useWorldMagneticModel] is
     * true. If [useWorldMagneticModel] is false, this is ignored.
     */
    var worldMagneticModel: WorldMagneticModel? = null
        set(value) {
            field = value
            buildWMMEstimator()
        }

    /**
     * Indicates whether world magnetic model is taken into account to adjust attitude yaw angle by
     * current magnetic declination based on current World Magnetic Model, location and timestamp.
     */
    var useWorldMagneticModel: Boolean = false
        set(value) {
            field = value
            buildWMMEstimator()
        }

    /**
     * Processes provided synced measurement to estimate fused leveled absolute attitude.
     *
     * @param syncedMeasurement synced measurement to be processed.
     * @return true if a new leveled absolute attitude is processed, false otherwise.
     */
    abstract fun process(syncedMeasurement: S): Boolean

    /**
     * Resets internal parameters.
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
     * Processes provided measurements to estimate fused leveled absolute attitude.
     *
     * @param accelerometerOrGravityMeasurement accelerometer or gravity measurement.
     * @param magnetometerMeasurement magnetometer measurement.
     * @return true if new leveled absolute attitude is processed, false otherwise.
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
            nedMagnetometerMeasurement.toRawTriad(triad)
            corrector.correctMagneticFlux(triad, triad)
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
     * Interface to notify when a new leveled absolute attitude has been processed.
     *
     * @param M type of accelerometer or gravity sensor measurement.
     * @param S type of synced sensor measurement.
     */
    fun interface OnProcessedListener<M : SensorMeasurement<M>, S: SyncedSensorMeasurement<S>> {
        /**
         * Called when a new leveled absolute attitude has been processed.
         *
         * @param processor the processor that processed the attitude.
         * @param fusedAttitude the fused leveled absolute attitude.
         * @param accelerometerOrGravityAccuracy the accuracy of the accelerometer or gravity sensor.
         * @param magnetometerAccuracy the accuracy of the magnetometer sensor.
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
         * Default time constant of the magnetometer low-pass filter in seconds.
         */
        const val DEFAULT_MAGNETOMETER_TIME_CONSTANT = 0.2

        /**
         * Default relative tolerance of the magnetometer norm gate.
         */
        const val DEFAULT_MAGNETOMETER_NORM_TOLERANCE = 0.3

        /**
         * Minimum sine of the angle between gravity and magnetic field required to compute a
         * heading (about 0.06 degrees).
         */
        const val MIN_SIN_ANGLE = 1e-3

        /**
         * Time in nanoseconds of continuous magnetometer rejections after which the running
         * average of the norm is restarted when no World Magnetic Model is available.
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
