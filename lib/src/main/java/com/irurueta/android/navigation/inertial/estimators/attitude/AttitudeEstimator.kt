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
import com.irurueta.android.navigation.inertial.collectors.AttitudeSensorCollector
import com.irurueta.android.navigation.inertial.collectors.SensorDelay
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorType
import com.irurueta.android.navigation.inertial.processors.attitude.AttitudeProcessor
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.CoordinateTransformation
import com.irurueta.navigation.frames.FrameType

/**
 * Estimates absolute or relative attitude using Android rotation vector sensors.
 * When using an [AttitudeSensorType.ABSOLUTE_ATTITUDE], android combines accelerometer, gyroscope
 * and magnetometer measurements to obtain a leveled absolute attitude respect to Earth.
 * When using an [AttitudeSensorType.RELATIVE_ATTITUDE], android does not use a magnetometer
 * and a leveled attitude is obtained with an arbitrary yaw angle respect to Earth.
 *
 * This estimator does no fusion of its own: the attitude is the one fused by Android. Each
 * rotation vector sample is converted from the Android ENU convention to a body-to-navigation
 * quaternion in NED coordinates (`AttitudeProcessor`) and notified, optionally together with its
 * Euler angles and a coordinate transformation. It is the reference the other attitude
 * estimators are compared against, and the one with the least configuration.
 *
 * Threading: estimators are driven by sensor collectors, which deliver events on their own
 * background thread, so listeners are notified on that thread and not on the main thread. Marshal
 * to the UI thread when updating views. Listeners and the running flag are safe to replace from
 * other threads, but live-tunable setters of the underlying processors (gains, noise values,
 * filters, ...) are not synchronised against the processor and take effect on a best effort
 * basis.
 *
 * @property context Android context.
 * @property sensorDelay Delay of sensors between samples.
 * @property attitudeSensorType One of the supported attitude sensor types.
 * @property estimateCoordinateTransformation true to estimate coordinate transformation, false
 * otherwise. If not needed, it can be disabled to improve performance and decrease cpu load.
 * @property estimateEulerAngles true to estimate euler angles, false otherwise. If not
 * needed, it can be disabled to improve performance and decrease cpu load.
 * @property attitudeAvailableListener listener to notify when a new attitude measurement is
 * available.
 * @property accuracyChangedListener listener to notify changes in accuracy.
 * @see "Attitude estimators" page (attitude-estimators.adoc) of the documentation site.
 * @see "Conventions" page (conventions.adoc) of the documentation site.
 */
class AttitudeEstimator(
    val context: Context,
    val sensorDelay: SensorDelay = SensorDelay.FASTEST,
    val attitudeSensorType: AttitudeSensorType = AttitudeSensorType.ABSOLUTE_ATTITUDE,
    val estimateCoordinateTransformation: Boolean = false,
    val estimateEulerAngles: Boolean = true,
    var attitudeAvailableListener: OnAttitudeAvailableListener? = null,
    var accuracyChangedListener: OnAccuracyChangedListener? = null
) {
    /**
     * Processor to convert from Android ENU coordinates system to NED coordinates system.
     */
    private val attitudeProcessor = AttitudeProcessor()

    /**
     * Instance to be reused containing estimated attitude in NED coordinates.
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
     * Internal sensor type being reused.
     */
    private val sensorType = SensorType.from(attitudeSensorType)

    /**
     * Internal Android attitude sensor collector.
     */
    private val attitudeSensorCollector = AttitudeSensorCollector(
        context,
        attitudeSensorType,
        sensorDelay,
        accuracyChangedListener = { _, accuracy ->
            accuracyChangedListener?.onAccuracyChanged(
                this@AttitudeEstimator,
                sensorType,
                accuracy
            )
        },
        measurementListener = { _, measurement ->
            attitudeProcessor.process(measurement)
            attitude.fromQuaternion(attitudeProcessor.nedAttitude)
            val timestamp = measurement.timestamp
            val headingAccuracy = measurement.headingAccuracy
            postProcessAttitudeAndNotify(timestamp, headingAccuracy)
        }
    )

    /**
     * Indicates whether this estimator is running or not: true from a successful [start] until
     * [stop] is called.
     */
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

        running = attitudeSensorCollector.start(startTimestamp)
        return running
    }

    /**
     * Stops this estimator and its sensor collector. It can be called when not running, and the
     * estimator can be started again afterwards.
     */
    fun stop() {
        attitudeSensorCollector.stop()
        running = false
    }

    /**
     * Processes current attitude and computes (if needed) a coordinate transformation or display
     * Euler angles.
     *
     * @param timestamp time in nanoseconds at which the measurement was made. Each measurement
     * will be monotonically increasing using the same time base as
     * [SystemClock.elapsedRealtimeNanos].
     * @param headingAccuracy heading accuracy expressed in radians or null if not available.
     */
    private fun postProcessAttitudeAndNotify(timestamp: Long, headingAccuracy: Float?) {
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
        attitudeAvailableListener?.onAttitudeAvailable(
            this@AttitudeEstimator,
            attitude,
            timestamp,
            headingAccuracy,
            roll,
            pitch,
            yaw,
            c
        )
    }

    /**
     * Interface to notify when a new absolute or relative attitude measurement is available.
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
         * @param headingAccuracy estimated heading accuracy expressed in radians as reported by
         * Android (-1 when Android cannot estimate it), or null when the sensor does not report
         * it.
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
            estimator: AttitudeEstimator,
            attitude: Quaternion,
            timestamp: Long,
            headingAccuracy: Float?,
            roll: Double?,
            pitch: Double?,
            yaw: Double?,
            coordinateTransformation: CoordinateTransformation?
        )
    }

    /**
     * Interface to notify when the accuracy of the rotation vector sensor in use changes.
     * It is called on the background thread of the sensor collector that drives the estimator,
     * not on the main thread.
     *
     * @see "Attitude estimators" page (attitude-estimators.adoc) of the documentation site.
     */
    fun interface OnAccuracyChangedListener {
        /**
         * Called when accuracy changes.
         *
         * @param estimator attitude estimator that raised this event.
         * @param sensorType sensor that has changed its accuracy: the absolute or relative
         * attitude sensor selected by [attitudeSensorType].
         * @param accuracy new accuracy.
         */
        fun onAccuracyChanged(
            estimator: AttitudeEstimator,
            sensorType: SensorType,
            accuracy: SensorAccuracy?
        )
    }
}