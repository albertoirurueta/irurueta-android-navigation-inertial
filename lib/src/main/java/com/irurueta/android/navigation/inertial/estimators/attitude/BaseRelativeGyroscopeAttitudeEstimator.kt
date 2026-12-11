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
 * How it works: each gyroscope sample is converted to NED body axes, compensated with the bias
 * Android reports for the uncalibrated sensor type (or corrected with [calibration] when set),
 * and integrated into the attitude quaternion with the selected step type. A gyroscope increment
 * is a rotation of the body frame, so it multiplies on the right: `q_new = q ⊗ dq_body`
 * (Groves eq. 5.7). The time step is the difference between consecutive sample timestamps, never
 * a nominal rate. The attitude starts at the identity on every [start], and the first sample
 * only provides the initial timestamp, so it produces no output.
 *
 * Limits: nothing observes the attitude, so every error of the measured rate accumulates and is
 * never corrected. A residual bias `b` gives an attitude error that grows as `|b|·t`, and white
 * noise an angle random walk. The result is relative to the attitude at start: it is not
 * leveled and has no heading reference. Use a fused estimator to bound the drift.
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
 * @see "Attitude estimators" page (attitude-estimators.adoc) of the documentation site.
 * @see "Gyroscope integration" page (gyroscope-integration.adoc) of the documentation site.
 * @see "Conventions" page (conventions.adoc) of the documentation site.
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
     * It is called on the background thread of the sensor collector that drives the estimator,
     * not on the main thread.
     *
     * @param T type of estimator.
     * @see "Attitude estimators" page (attitude-estimators.adoc) of the documentation site.
     */
    fun interface OnAttitudeAvailableListener<T : BaseRelativeGyroscopeAttitudeEstimator<T>> {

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
         * available if [estimateEulerAngles].
         * @param pitch pitch angle expressed in radians respect to NED coordinate system. Only
         * available if [estimateEulerAngles].
         * @param yaw yaw angle expressed in radians respect to NED coordinate system. Only
         * available if [estimateEulerAngles].
         * @param coordinateTransformation the same attitude as a body-to-navigation (NED)
         * coordinate transformation. The instance is reused by the estimator. Only available if
         * [estimateCoordinateTransformation].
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
     * It is called on the background thread of the sensor collector that drives the estimator,
     * not on the main thread.
     *
     * @param T type of estimator.
     * @see "Attitude estimators" page (attitude-estimators.adoc) of the documentation site.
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