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
import android.os.SystemClock
import com.irurueta.android.navigation.inertial.calibration.CalibrationResult
import com.irurueta.android.navigation.inertial.collectors.AccelerometerSensorCollector
import com.irurueta.android.navigation.inertial.collectors.GravitySensorCollector
import com.irurueta.android.navigation.inertial.collectors.SensorDelay
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorType
import com.irurueta.android.navigation.inertial.processors.attitude.AccelerometerGravityProcessor
import com.irurueta.android.navigation.inertial.processors.attitude.BaseLevelingProcessor
import com.irurueta.android.navigation.inertial.processors.attitude.GravityProcessor
import com.irurueta.android.navigation.inertial.processors.filters.AveragingFilter
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.CoordinateTransformation
import com.irurueta.navigation.frames.FrameType
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import com.irurueta.units.Acceleration
import com.irurueta.units.AccelerationUnit

/**
 * Base class for estimators of device leveling (roll and pitch angles ignoring yaw angle) by
 * estimating gravity vector using accelerometer measurements only, or by using Android's gravity
 * sensor.
 * Implementations of this estimator do not estimate attitude yaw angle, as either a magnetometer
 * or very accurate gyroscope would be needed.
 *
 * How it works: the gravity direction in the body frame is taken either from the accelerometer,
 * low-pass filtered with [accelerometerAveragingFilter] to remove the linear acceleration of the
 * device, or from the Android gravity sensor, which is already filtered by the platform. Roll
 * and pitch then follow from the components of that vector `(gx, gy, gz)` in NED body axes
 * (Groves eq. 5.101):
 * ```
 * roll = atan2(-gy, -gz)
 * pitch = atan(gx / sqrt(gy² + gz²))
 * ```
 * and the attitude is the quaternion of the Euler angles (roll, pitch, 0): yaw is set to zero,
 * not estimated. Only the direction of the vector matters, not its norm.
 *
 * Limits: the equations hold at rest. A linear acceleration `a` is read as a tilt of about
 * `atan(a / g)` while it lasts, the accelerometer path lags a rotation by the time constant of
 * the filter, and a horizontal accelerometer bias is indistinguishable from tilt.
 *
 * Threading: estimators are driven by sensor collectors, which deliver events on their own
 * background thread, so listeners are notified on that thread and not on the main thread. Marshal
 * to the UI thread when updating views. Listeners and the running flag are safe to replace from
 * other threads, but live-tunable setters of the underlying processors (gains, noise values,
 * filters, ...) are not synchronised against the processor and take effect on a best effort
 * basis.
 *
 * @property context Android context.
 * @property sensorDelay Delay of accelerometer or gravity sensor between samples.
 * @property useAccelerometer true to use accelerometer sensor, false to use system gravity sensor.
 * @property accelerometerSensorType One of the supported accelerometer sensor types.
 * (Only used if [useAccelerometer] is true).
 * @property accelerometerAveragingFilter an averaging filter for accelerometer samples to obtain
 * sensed gravity component of specific force. (Only used if [useAccelerometer] is true).
 * @property estimateCoordinateTransformation true to estimate coordinate transformation, false
 * otherwise. If not needed, it can be disabled to improve performance and decrease cpu load.
 * @property estimateEulerAngles true to estimate euler angles, false otherwise. If not
 * needed, it can be disabled to improve performance and decrease cpu load.
 * @property levelingAvailableListener listener to notify when a new leveling measurement is
 * available.
 * @property accuracyChangedListener listener to notify changes in accuracy.
 * @param adjustGravityNorm indicates whether gravity norm must be adjusted to either Earth
 * standard norm, or norm at provided location. If no location is provided, this should only be
 * enabled when device is close to sea level.
 *
 * @param T type of the concrete estimator.
 * @see "Attitude estimators" page (attitude-estimators.adoc) of the documentation site.
 * @see "Leveling and geomagnetic attitude" page (leveling.adoc) of the documentation site.
 * @see "Conventions" page (conventions.adoc) of the documentation site.
 */
abstract class BaseLevelingEstimator<T : BaseLevelingEstimator<T>>(
    val context: Context,
    val sensorDelay: SensorDelay,
    val useAccelerometer: Boolean,
    val accelerometerSensorType: AccelerometerSensorType,
    val accelerometerAveragingFilter: AveragingFilter<AccelerationUnit, Acceleration, AccelerationTriad>,
    val estimateCoordinateTransformation: Boolean,
    val estimateEulerAngles: Boolean,
    var levelingAvailableListener: OnLevelingAvailableListener<T>?,
    var accuracyChangedListener: OnAccuracyChangedListener<T>?,
    adjustGravityNorm: Boolean
) {
    /**
     * Internal processor to estimate leveled attitude from accelerometer or gravity measurements.
     */
    protected abstract val levelingProcessor: BaseLevelingProcessor

    /**
     * Processor to estimate gravity expressed in NED coordinates from Android gravity sensor
     * measurements.
     */
    protected val gravityProcessor = GravityProcessor()

    /**
     * Processor to estimate gravity expressed in NED coordinates from Android accelerometer sensor
     * measurements.
     */
    protected val accelerometerGravityProcessor =
        AccelerometerGravityProcessor(accelerometerAveragingFilter)

    /**
     * Instance to be reused containing estimated leveling attitude (roll and pitch angles) in NED
     * coordinates.
     */
    private val attitude = Quaternion()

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
     * Internal gravity sensor collector.
     */
    private val gravitySensorCollector = GravitySensorCollector(
        context,
        sensorDelay,
        accuracyChangedListener = { _, accuracy ->
            notifyAccuracyChanged(accuracy)
        },
        measurementListener = { _, measurement ->
            if (gravityProcessor.process(measurement)) {
                val gx = gravityProcessor.gx
                val gy = gravityProcessor.gy
                val gz = gravityProcessor.gz
                levelingProcessor.process(gx, gy, gz)

                attitude.fromQuaternion(levelingProcessor.attitude)
                val timestamp = measurement.timestamp
                postProcessAttitudeAndNotify(timestamp)
            }
        }
    )

    /**
     * Internal accelerometer sensor collector
     */
    private val accelerometerSensorCollector = AccelerometerSensorCollector(
        context,
        accelerometerSensorType,
        sensorDelay,
        accuracyChangedListener = { _, accuracy ->
            notifyAccuracyChanged(accuracy)
        },
        measurementListener = { _, measurement ->
            if (accelerometerGravityProcessor.process(measurement)) {
                val gx = accelerometerGravityProcessor.gx
                val gy = accelerometerGravityProcessor.gy
                val gz = accelerometerGravityProcessor.gz
                levelingProcessor.process(gx, gy, gz)

                attitude.fromQuaternion(levelingProcessor.attitude)
                val timestamp = measurement.timestamp
                postProcessAttitudeAndNotify(timestamp)
            }
        }
    )

    /**
     * Indicates whether gravity norm must be adjusted to either Earth standard norm, or norm at
     * provided location. If no location is provided, this should only be enabled when device is
     * close to sea level.
     */
    var adjustGravityNorm: Boolean = adjustGravityNorm
        set(value) {
            field = value
            gravityProcessor.adjustGravityNorm = value
            accelerometerGravityProcessor.adjustGravityNorm = value
        }

    /**
     * Gets or sets the calibration result used to correct raw sensor samples (bias, scale
     * factors and cross-couplings, see [CalibrationResult.toMeasurementCorrector]) before they
     * reach the internal processor. Null (default) restores the behaviour without any
     * calibration. Only the accelerometer is corrected; the system gravity sensor is already
     * processed by Android.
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
                accelerometerSensorType = if (useAccelerometer) accelerometerSensorType else null
            )
            field = value
            val corrector = value?.toMeasurementCorrector()
            accelerometerGravityProcessor.measurementCorrector = corrector
        }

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

        return if (useAccelerometer) {
            accelerometerSensorCollector.start(startTimestamp)
        } else {
            gravitySensorCollector.start(startTimestamp)
        }
    }

    /**
     * Stops this estimator.
     */
    fun stop() {
        accelerometerSensorCollector.stop()
        gravitySensorCollector.stop()
    }

    /**
     * Indicates whether this estimator is running or not.
     */
    val running
        get() = accelerometerSensorCollector.running || gravitySensorCollector.running

    /**
     * Processes current attitude and computes (if needed) a coordinate transformation or display
     * Euler angles.
     *
     * @param timestamp time in nanoseconds at which the measurement was made. Each measurement
     * will be monotonically increasing using the same time base as
     * [SystemClock.elapsedRealtimeNanos].
     */
    private fun postProcessAttitudeAndNotify(timestamp: Long) {
        val c: CoordinateTransformation? =
            if (estimateCoordinateTransformation) {
                coordinateTransformation.fromRotation(attitude)
                coordinateTransformation
            } else {
                null
            }

        val roll: Double?
        val pitch: Double?
        if (estimateEulerAngles) {
            attitude.toEulerAngles(eulerAngles)
            roll = eulerAngles[0]
            pitch = eulerAngles[1]
        } else {
            roll = null
            pitch = null
        }

        // notify
        @Suppress("UNCHECKED_CAST")
        levelingAvailableListener?.onLevelingAvailable(
            this as T,
            attitude,
            timestamp,
            roll,
            pitch,
            c
        )
    }

    /**
     * Notifies accuracy change.
     *
     * @param accuracy new accuracy.
     */
    private fun notifyAccuracyChanged(accuracy: SensorAccuracy?) {
        val sensorType = if (useAccelerometer) {
            SensorType.from(accelerometerSensorType.value)
        } else {
            SensorType.GRAVITY
        }

        @Suppress("UNCHECKED_CAST")
        accuracyChangedListener?.onAccuracyChanged(this as T, sensorType, accuracy)
    }

    /**
     * Interface to notify when a new leveling measurement is available.
     * It is called on the background thread of the sensor collector that drives the estimator,
     * not on the main thread.
     *
     * @param T type of estimator.
     * @see "Attitude estimators" page (attitude-estimators.adoc) of the documentation site.
     */
    fun interface OnLevelingAvailableListener<T : BaseLevelingEstimator<T>> {
        /**
         * Called when a new leveling measurement is available.
         *
         * @param estimator leveling estimator that raised this event.
         * @param attitude leveling attitude (roll and pitch angles, with zero yaw) as a
         * body-to-navigation quaternion expressed in NED coordinates. The instance is reused by
         * the estimator: copy it to keep it.
         * @param timestamp time in nanoseconds at which the measurement was made. Each measurement
         * will be monotonically increasing using the same time base as
         * [SystemClock.elapsedRealtimeNanos].
         * @param roll roll angle expressed in radians respect to NED coordinate system. Only
         * available if [estimateEulerAngles].
         * @param pitch pitch angle expressed in radians respect to NED coordinate system. Only
         * available if [estimateEulerAngles].
         * @param coordinateTransformation the same attitude as a body-to-navigation (NED)
         * coordinate transformation. The instance is reused by the estimator. Only available if
         * [estimateCoordinateTransformation].
         */
        fun onLevelingAvailable(
            estimator: T,
            attitude: Quaternion,
            timestamp: Long,
            roll: Double?,
            pitch: Double?,
            coordinateTransformation: CoordinateTransformation?
        )
    }

    /**
     * Interface to notify when sensor (either accelerometer or gravity) accuracy changes.
     * It is called on the background thread of the sensor collector that drives the estimator,
     * not on the main thread.
     *
     * @param T type of estimator.
     * @see "Attitude estimators" page (attitude-estimators.adoc) of the documentation site.
     */
    fun interface OnAccuracyChangedListener<T : BaseLevelingEstimator<T>> {
        /**
         * Called when accuracy changes.
         *
         * @param estimator leveling estimator that raised this event.
         * @param sensorType sensor that has changed its accuracy
         * @param accuracy new accuracy.
         */
        fun onAccuracyChanged(
            estimator: T,
            sensorType: SensorType?,
            accuracy: SensorAccuracy?
        )
    }
}