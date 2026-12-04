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
import com.irurueta.android.navigation.inertial.collectors.GyroscopeSensorCollector
import com.irurueta.android.navigation.inertial.collectors.SensorDelay
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.processors.attitude.BaseRelativeGyroscopeAttitudeProcessor
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.CoordinateTransformation
import com.irurueta.navigation.frames.FrameType

/**
 * Base class for estimators of device relative attitude respect to start attitude by integrating
 * gyroscope sensor data without using any additional sensors.
 *
 * Threading: estimators are driven by sensor collectors, which deliver events on their own
 * background thread, so listeners are notified on that thread and not on the main thread. Marshal
 * to the UI thread when updating views. Listeners and the running flag are safe to replace from
 * other threads, but live-tunable setters of the underlying processors (gains, noise values,
 * filters, ...) are not synchronised against the processor and take effect on a best effort
 * basis.
 *
 * @param T type of the concrete estimator.
 * @property context Android context.
 * @property sensorType One of the supported gyroscope sensor types.
 * @property sensorDelay Delay of gyroscope between samples.
 * @property estimateCoordinateTransformation true to estimate coordinate transformation, false
 * otherwise. If not needed, it can be disabled to improve performance and decrease cpu load.
 * @property estimateEulerAngles true to estimate euler angles, false otherwise. If not
 * needed, it can be disabled to improve performance and decrease cpu load.
 * @property attitudeAvailableListener listener to notify when a new attitude measurement is
 * available.
 * @property accuracyChangedListener listener to notify changes in accuracy.
 */
abstract class BaseRelativeGyroscopeAttitudeEstimator<T : BaseRelativeGyroscopeAttitudeEstimator<T>>(
    val context: Context,
    val sensorType: GyroscopeSensorType,
    val sensorDelay: SensorDelay,
    val estimateCoordinateTransformation: Boolean,
    val estimateEulerAngles: Boolean,
    var attitudeAvailableListener: OnAttitudeAvailableListener<T>?,
    var accuracyChangedListener: OnAccuracyChangedListener<T>?
) {
    /**
     * Instance to be reused containing estimated relative attitude in NED coordinates.
     */
    private val attitude = Quaternion()

    /**
     * Internal gyroscope sensor collector.
     */
    private val gyroscopeSensorCollector = GyroscopeSensorCollector(
        context,
        sensorType,
        sensorDelay,
        accuracyChangedListener = { _, accuracy ->
            @Suppress("UNCHECKED_CAST")
            accuracyChangedListener?.onAccuracyChanged(this as T, accuracy)
        },
        measurementListener = { _, measurement ->
            if (processor.process(measurement)) {
                attitude.fromQuaternion(processor.attitude)
                val timestamp = measurement.timestamp
                postProcessAttitudeAndNotify(timestamp)
            }
        }
    )

    /**
     * Internal processor in charge of estimating attitude based on gyroscope measurements.
     */
    protected abstract val processor: BaseRelativeGyroscopeAttitudeProcessor

    /**
     * Array to be reused containing euler angles of leveling attitude.
     */
    protected val eulerAngles = DoubleArray(Quaternion.N_ANGLES)

    /**
     * Instance to be reused containing coordinate transformation in NED coordinates.
     */
    protected val coordinateTransformation =
        CoordinateTransformation(FrameType.BODY_FRAME, FrameType.LOCAL_NAVIGATION_FRAME)

    /**
     * Indicates whether this estimator is running or not.
     */
    val running
        get() = gyroscopeSensorCollector.running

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
            value?.requireSensorTypes(gyroscopeSensorType = sensorType)
            field = value
            val corrector = value?.toMeasurementCorrector()
            processor.measurementCorrector = corrector
        }

    /**
     * Time interval expressed in seconds between consecutive gyroscope measurements.
     */
    val timeIntervalSeconds
        get() = processor.timeIntervalSeconds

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

        processor.reset()
        return gyroscopeSensorCollector.start(startTimestamp)
    }

    /**
     * Stops this estimator.
     */
    fun stop() {
        gyroscopeSensorCollector.stop()
    }

    /**
     * Processes current attitude and computes (if needed) a coordinate transformation or display
     * Euler angles.
     *
     * @param timestamp time in nanoseconds at which the measurement was made. Each measurement
     * wil be monotonically increasing using the same time base as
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
        val yaw: Double?
        if (estimateEulerAngles) {
            attitude.toEulerAngles(eulerAngles)
            roll = eulerAngles[0]
            pitch = eulerAngles[1]
            yaw = eulerAngles[2]
        } else {
            roll = null
            pitch = null
            yaw = null
        }

        // notify
        @Suppress("UNCHECKED_CAST")
        attitudeAvailableListener?.onAttitudeAvailable(
            this as T,
            attitude,
            timestamp,
            roll,
            pitch,
            yaw,
            c
        )
    }

    /**
     * Interface to notify when a new relative attitude measurement is available.
     *
     * @param T type of estimator.
     */
    fun interface OnAttitudeAvailableListener<T : BaseRelativeGyroscopeAttitudeEstimator<T>> {

        /**
         * Called when a new attitude measurement is available.
         *
         * @param estimator attitude estimator that raised this event.
         * @param attitude attitude expressed in NED coordinates.
         * @param timestamp time in nanoseconds at which the measurement was made. Each measurement
         * wil be monotonically increasing using the same time base as
         * [SystemClock.elapsedRealtimeNanos].
         * @param roll roll angle expressed in radians respect to NED coordinate system. Only
         * available if [estimateEulerAngles].
         * @param pitch pitch angle expressed in radians respect to NED coordinate system. Only
         * available if [estimateEulerAngles].
         * @param yaw yaw angle expressed in radians respect to NED coordinate system. Only
         * available if [estimateEulerAngles].
         * @param coordinateTransformation coordinate transformation containing measured leveling
         * attitude. Only available if [estimateCoordinateTransformation].
         */
        fun onAttitudeAvailable(
            estimator: T,
            attitude: Quaternion,
            timestamp: Long,
            roll: Double?,
            pitch: Double?,
            yaw: Double?,
            coordinateTransformation: CoordinateTransformation?
        )
    }

    /**
     * Interface to notify when sensor accuracy changes.
     *
     * @param T type of estimator.
     */
    fun interface OnAccuracyChangedListener<T : BaseRelativeGyroscopeAttitudeEstimator<T>> {

        /**
         * Called when gyroscope accuracy changes.
         *
         * @param estimator estimator that raised this event.
         * @param accuracy new accuracy.
         */
        fun onAccuracyChanged(estimator: T, accuracy: SensorAccuracy?)
    }
}