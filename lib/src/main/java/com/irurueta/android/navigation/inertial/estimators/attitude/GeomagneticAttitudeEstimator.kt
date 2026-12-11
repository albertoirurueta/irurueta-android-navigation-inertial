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

package com.irurueta.android.navigation.inertial.estimators.attitude

import android.content.Context
import android.location.Location
import android.os.SystemClock
import com.irurueta.android.navigation.inertial.calibration.CalibrationResult
import com.irurueta.android.navigation.inertial.collectors.AccelerometerAndMagnetometerSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.GravityAndMagnetometerSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.SensorDelay
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorType
import com.irurueta.android.navigation.inertial.processors.attitude.AccelerometerGeomagneticAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.attitude.GeomagneticAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.filters.AveragingFilter
import com.irurueta.android.navigation.inertial.processors.filters.LowPassAveragingFilter
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.CoordinateTransformation
import com.irurueta.navigation.frames.FrameType
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import com.irurueta.navigation.inertial.wmm.WorldMagneticModel
import com.irurueta.units.Acceleration
import com.irurueta.units.AccelerationUnit
import java.util.Date

/**
 * Estimates a leveled absolute attitude using accelerometer (or gravity) and magnetometer sensors.
 * Gyroscope is not used in this estimator.
 * Roll and pitch Euler angles are leveled using accelerometer or gravity sensors.
 * Yaw angle is obtained from magnetometer once the leveling is estimated.
 *
 * Threading: estimators are driven by sensor collectors, which deliver events on their own
 * background thread, so listeners are notified on that thread and not on the main thread. Marshal
 * to the UI thread when updating views. Listeners and the running flag are safe to replace from
 * other threads, but live-tunable setters of the underlying processors (gains, noise values,
 * filters, ...) are not synchronised against the processor and take effect on a best effort
 * basis.
 *
 * @property context Android context.
 * @param location Device location.
 * @property sensorDelay Delay of sensors between samples.
 * @property useAccelerometer true to use accelerometer sensor, false to use system gravity sensor
 * for leveling purposes.
 * @property accelerometerSensorType One of the supported accelerometer sensor types.
 * (Only used if [useAccelerometer] is true).
 * @property magnetometerSensorType One of the supported magnetometer sensor types.
 * @property accelerometerAveragingFilter an averaging filter for accelerometer samples to obtain
 * sensed gravity component of specific force. (Only used if [useAccelerometer] is true).
 * @param worldMagneticModel Earth's magnetic model. Null to use default model
 * when [useWorldMagneticModel] is true. If [useWorldMagneticModel] is false, this is ignored.
 * @param timestamp Timestamp when World Magnetic Model will be evaluated to obtain current magnetic
 * declination. Only taken into account if [useWorldMagneticModel] is true.
 * @param useWorldMagneticModel true so that world magnetic model is taken into account to
 * adjust attitude yaw angle by current magnetic declination based on current World Magnetic
 * Model, location and timestamp, false to ignore declination.
 * @property estimateCoordinateTransformation true to estimate coordinate transformation, false
 * otherwise. If not needed, it can be disabled to improve performance and decrease cpu load.
 * @property estimateEulerAngles true to estimate euler angles, false otherwise. If not
 * needed, it can be disabled to improve performance and decrease cpu load.
 * @property attitudeAvailableListener listener to notify when a new attitude measurement is
 * available.
 * @property accuracyChangedListener listener to notify changes in accuracy.
 * @param adjustGravityNorm indicates whether gravity norm must be adjusted to either Earth
 * standard norm, or norm at provided location. If no location is provided, this should only be
 * enabled when device is close to sea level.
 * @see "Attitude estimators" page (attitude-estimators.adoc) of the documentation site.
 * @see "Leveling and geomagnetic attitude" page (leveling.adoc) of the documentation site.
 * @see "Conventions" page (conventions.adoc) of the documentation site.
 */
class GeomagneticAttitudeEstimator(
    val context: Context,
    location: Location? = null,
    val sensorDelay: SensorDelay = SensorDelay.GAME,
    val useAccelerometer: Boolean = true,
    val accelerometerSensorType: AccelerometerSensorType =
        AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED,
    val magnetometerSensorType: MagnetometerSensorType =
        MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED,
    val accelerometerAveragingFilter: AveragingFilter<AccelerationUnit, Acceleration, AccelerationTriad> =
        LowPassAveragingFilter(),
    worldMagneticModel: WorldMagneticModel? = null,
    timestamp: Date? = null,
    useWorldMagneticModel: Boolean = false,
    val estimateCoordinateTransformation: Boolean = false,
    val estimateEulerAngles: Boolean = true,
    @Volatile var attitudeAvailableListener: OnAttitudeAvailableListener? = null,
    @Volatile var accuracyChangedListener: OnAccuracyChangedListener? = null,
    adjustGravityNorm: Boolean = true
) {
    /**
     * Processes accelerometer + magnetometer measurements.
     */
    private val accelerometerProcessor =
        AccelerometerGeomagneticAttitudeProcessor(
            accelerometerAveragingFilter = accelerometerAveragingFilter
        )

    /**
     * Processes gravity + magnetometer measurements.
     */
    private val gravityProcessor = GeomagneticAttitudeProcessor()

    /**
     * Instance being reused to externally notify attitudes so that it does not have additional
     * effects if it is modified.
     */
    private val fusedAttitude = Quaternion()

    /**
     * Array to be reused containing euler angles of leveling attitude.
     */
    private val eulerAngles = DoubleArray(Quaternion.N_ANGLES)

    /**
     * Instance to be reused containing coordinate transformation in NED coordinates.
     */
    private val coordinateTransformation =
        CoordinateTransformation(FrameType.BODY_FRAME, FrameType.LOCAL_NAVIGATION_FRAME)

    /**
     * Internal syncer to collect and sync gravity and magnetometer measurements.
     */
    private val gravityAndMagnetometerCollector = GravityAndMagnetometerSyncedSensorCollector(
        context,
        magnetometerSensorType = magnetometerSensorType,
        gravitySensorDelay = sensorDelay,
        magnetometerSensorDelay = sensorDelay,
        measurementListener = { _, measurement ->
            if (gravityProcessor.process(measurement)) {
                gravityProcessor.fusedAttitude.copyTo(fusedAttitude)
                postProcessAttitudeAndNotify(measurement.timestamp)
            }
        },
        accuracyChangedListener = { _, sensorType, accuracy ->
            notifyAccuracyChanged(sensorType, accuracy)
        }
    )

    /**
     * Internal syncer to collect and sync accelerometer and magnetometer measurements.
     */
    private val accelerometerAndMagnetometerCollector =
        AccelerometerAndMagnetometerSyncedSensorCollector(
            context,
            accelerometerSensorType = accelerometerSensorType,
            magnetometerSensorType = magnetometerSensorType,
            accelerometerSensorDelay = sensorDelay,
            magnetometerSensorDelay = sensorDelay,
            measurementListener = { _, measurement ->
                if (accelerometerProcessor.process(measurement)) {
                    accelerometerProcessor.fusedAttitude.copyTo(fusedAttitude)
                    postProcessAttitudeAndNotify(measurement.timestamp)
                }
            },
            accuracyChangedListener = { _, sensorType, accuracy ->
                notifyAccuracyChanged(sensorType, accuracy)
            }
        )

    /**
     * Gets or sets device location
     *
     * @throws IllegalStateException if estimator is running and a null value is set.
     */
    var location: Location? = location
        @Throws(IllegalStateException::class)
        set(value) {
            check(value != null || !running)

            accelerometerProcessor.location = value
            gravityProcessor.location = value
            field = value
        }

    /**
     * Indicates whether gravity norm must be adjusted to either Earth standard norm, or norm at
     * provided location. If no location is provided, this should only be enabled when device is
     * close to sea level.
     */
    var adjustGravityNorm: Boolean = adjustGravityNorm
        set(value) {
            field = value
            gravityProcessor.adjustGravityNorm = value
            accelerometerProcessor.adjustGravityNorm = value
        }

    /**
     * Gets or sets the calibration result used to correct raw sensor samples (bias, scale
     * factors and cross-couplings, see [CalibrationResult.toMeasurementCorrector]) before they
     * reach the internal processor. Null (default) restores the behaviour without any
     * calibration.
     *
     * It cannot be changed while the estimator is running: the processor keeps its state, and
     * switching the compensation of the measurements in the middle of a run would show as a
     * transient in the estimated attitude.
     *
     * Each sensor is corrected only when the result has a block for it; the others keep the
     * compensation Android reports. The result must have been solved with the sensor types this
     * estimator uses (see [CalibrationResult.requireSensorTypes]).
     *
     * @throws IllegalStateException if set while the estimator is running.
     * @throws IllegalArgumentException if a calibrated sensor was solved with another sensor type.
     */
    var calibration: CalibrationResult? = null
        @Throws(IllegalStateException::class, IllegalArgumentException::class)
        set(value) {
            check(!running) { "calibration cannot be changed while the estimator is running" }
            value?.requireSensorTypes(
                accelerometerSensorType = if (useAccelerometer) accelerometerSensorType else null,
                magnetometerSensorType = magnetometerSensorType
            )
            field = value
            val corrector = value?.toMeasurementCorrector()
            accelerometerProcessor.measurementCorrector = corrector
            gravityProcessor.measurementCorrector = corrector
        }

    /**
     * Earth's magnetic model. If null, the default model is used if [useWorldMagneticModel] is
     * true. If [useWorldMagneticModel] is false, this is ignored.
     *
     * @throws IllegalStateException if estimator is running.
     */
    var worldMagneticModel: WorldMagneticModel? = worldMagneticModel
        @Throws(IllegalStateException::class)
        set(value) {
            check(!running)

            accelerometerProcessor.worldMagneticModel = value
            gravityProcessor.worldMagneticModel = value
            field = value
        }

    /**
     * Gets or sets timestamp when World Magnetic Model will be evaluated to obtain current
     * magnetic declination. Only taken into account if [useWorldMagneticModel] is true.
     */
    var timestamp: Date? = timestamp
        set(value) {
            accelerometerProcessor.currentDate = value
            gravityProcessor.currentDate = value
            field = value
        }

    /**
     * Indicates whether world magnetic model is taken into account to adjust attitude yaw angle by
     * current magnetic declination based on current World Magnetic Model, location and timestamp.
     *
     * @throws IllegalStateException if estimator is running.
     */
    var useWorldMagneticModel: Boolean = useWorldMagneticModel
        @Throws(IllegalStateException::class)
        set(value) {
            check(!running)

            accelerometerProcessor.useWorldMagneticModel = value
            gravityProcessor.useWorldMagneticModel = value
            field = value
        }

    /**
     * Indicates whether this estimator is running or not.
     */
    @Volatile
    var running: Boolean = false
        private set

    /**
     * Starts this estimator.
     *
     * @param startTimestamp monotonically increasing timestamp when collector starts. If not
     * provided, system clock is used by default, otherwise, the value can be provided to sync
     * multiple sensor collector instances.
     * @return true if estimator successfully started, false otherwise.
     * @throws IllegalStateException if estimator is already running.
     */
    @Throws(IllegalStateException::class)
    fun start(startTimestamp: Long = SystemClock.elapsedRealtimeNanos()): Boolean {
        check(!running)

        running = if (useAccelerometer) {
            accelerometerProcessor.reset()
            accelerometerAndMagnetometerCollector.start(startTimestamp)
        } else {
            gravityProcessor.reset()
            gravityAndMagnetometerCollector.start(startTimestamp)
        }

        return running
    }

    /**
     * Stops this estimator.
     */
    fun stop() {
        accelerometerAndMagnetometerCollector.stop()
        gravityAndMagnetometerCollector.stop()
        running = false
    }

    /**
     * Notifies changes in sensor accuracy.
     *
     * @param sensorType sensor that has changed its accuracy.
     * @param accuracy new accuracy.
     */
    private fun notifyAccuracyChanged(
        sensorType: SensorType,
        accuracy: SensorAccuracy?
    ) {
        accuracyChangedListener?.onAccuracyChanged(this, sensorType, accuracy)
    }

    /**
     * Processes current attitude and computes (if needed) a coordinate transformation or
     * Euler angles.
     *
     * @param timestamp time in nanoseconds at which the measurement was made. Each measurement
     * will be monotonically increasing using the same time base as
     * [SystemClock.elapsedRealtimeNanos].
     */
    private fun postProcessAttitudeAndNotify(timestamp: Long) {
        val c: CoordinateTransformation? =
            if (estimateCoordinateTransformation) {
                coordinateTransformation.fromRotation(fusedAttitude)
                coordinateTransformation
            } else {
                null
            }

        val roll: Double?
        val pitch: Double?
        val yaw: Double?
        if (estimateEulerAngles) {
            fusedAttitude.toEulerAngles(eulerAngles)
            roll = eulerAngles[0]
            pitch = eulerAngles[1]
            yaw = eulerAngles[2]
        } else {
            roll = null
            pitch = null
            yaw = null
        }

        // notify
        attitudeAvailableListener?.onAttitudeAvailable(
            this,
            fusedAttitude,
            timestamp,
            roll,
            pitch,
            yaw,
            c
        )
    }

    init {
        this.location = location
        this.worldMagneticModel = worldMagneticModel
        this.timestamp = timestamp
        this.useWorldMagneticModel = useWorldMagneticModel

        accelerometerProcessor.adjustGravityNorm = adjustGravityNorm
        gravityProcessor.adjustGravityNorm = adjustGravityNorm
    }

    /**
     * Interface to notify when a new attitude measurement is available.
     * It is called on the background thread of the sensor collector that drives the estimator,
     * not on the main thread.
     *
     * @see "Attitude estimators" page (attitude-estimators.adoc) of the documentation site.
     */
    fun interface OnAttitudeAvailableListener {
        /**
         * Called when a new attitude measurement is available.
         *
         * @param estimator attitude estimator that raised this event.
         * @param attitude estimated attitude as a body-to-navigation quaternion expressed in NED
         * coordinates. The instance is reused by the estimator: copy it to keep it.
         * @param timestamp time in nanoseconds at which the measurement was made. Each measurement
         * will be monotonically increasing using the same time base as
         * [SystemClock.elapsedRealtimeNanos].
         * @param roll roll angle expressed in radians respect to NED coordinate system. Only
         * available if [estimateEulerAngles] is true.
         * @param pitch pitch angle expressed in radians respect to NED coordinate system. Only
         * available if [estimateEulerAngles] is true.
         * @param yaw yaw angle expressed in radians respect to NED coordinate system. Only
         * available if [estimateEulerAngles] is true.
         * @param coordinateTransformation the same attitude as a body-to-navigation (NED)
         * coordinate transformation. The instance is reused by the estimator. Only available if
         * [estimateCoordinateTransformation] is true.
         */
        fun onAttitudeAvailable(
            estimator: GeomagneticAttitudeEstimator,
            attitude: Quaternion,
            timestamp: Long,
            roll: Double?,
            pitch: Double?,
            yaw: Double?,
            coordinateTransformation: CoordinateTransformation?
        )
    }

    /**
     * Interface to notify when sensor (either accelerometer, gravity or magnetometer) accuracy
     * changes.
     * It is called on the background thread of the sensor collector that drives the estimator,
     * not on the main thread.
     *
     * @see "Attitude estimators" page (attitude-estimators.adoc) of the documentation site.
     */
    fun interface OnAccuracyChangedListener {
        /**
         * Called when accuracy changes.
         *
         * @param estimator leveled absolute attitude estimator that raised this event.
         * @param sensorType sensor that has changed its accuracy.
         * @param accuracy new accuracy.
         */
        fun onAccuracyChanged(
            estimator: GeomagneticAttitudeEstimator,
            sensorType: SensorType,
            accuracy: SensorAccuracy?
        )
    }
}