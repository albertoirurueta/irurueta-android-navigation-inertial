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

package com.irurueta.android.navigation.inertial.estimators.pose

import android.content.Context
import android.location.Location
import android.os.SystemClock
import com.irurueta.android.navigation.inertial.collectors.AccelerometerAndGyroscopeSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.AccelerometerGravityAndGyroscopeSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.AttitudeAndAccelerometerSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.SensorDelay
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorType
import com.irurueta.android.navigation.inertial.processors.filters.AveragingFilter
import com.irurueta.android.navigation.inertial.processors.filters.LowPassAveragingFilter
import com.irurueta.android.navigation.inertial.processors.attitude.ComplementaryAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.pose.AttitudeRelativePoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.FusedRelativePoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.zupt.ZuptSettings
import com.irurueta.geometry.EuclideanTransformation3D
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import com.irurueta.navigation.inertial.calibration.SpeedTriad
import com.irurueta.units.Acceleration
import com.irurueta.units.AccelerationUnit

/**
 * Estimates relative pose with 6DOF (Degrees of Freedom) containing relative attitude and position.
 *
 * Threading: estimators are driven by sensor collectors, which deliver events on their own
 * background thread, so listeners are notified on that thread and not on the main thread. Marshal
 * to the UI thread when updating views. Listeners and the running flag are safe to replace from
 * other threads, but live-tunable setters of the underlying processors (gains, noise values,
 * filters, ...) are not synchronised against the processor and take effect on a best effort
 * basis.
 *
 * @property context Android context.
 * @param initialSpeed initial device speed in body coordinates.
 * @property sensorDelay Delay of sensors between samples.
 * @property useAttitudeSensor true to use Android system attitude sensor, false to fuse
 * accelerometer/gravity + gyroscope + magnetometer sensors to estimate attitude.
 * @property useAccelerometerForAttitudeEstimation true to use accelerometer sensor for attitude
 * estimation, false to use system gravity sensor for leveling purposes. Regardless of this
 * values, pose estimator always uses the accelerometer sensor, however, it can be used both for
 * leveling and device motion, or only for device motion. This is ignored if [useAttitudeSensor] is
 * true.
 * @property accelerometerSensorType One of the supported accelerometer sensor types. It is
 * suggested to avoid using non-calibrated accelerometers.
 * @property accelerometerAveragingFilter an averaging filter for accelerometer samples to obtain
 * sensed gravity component of specific force. This is ignored if [useAttitudeSensor] is
 * true.
 * @property gyroscopeSensorType One of the supported gyroscope sensor types. It is suggested to
 * avoid using non-calibrated gyroscopes.
 * @param tiltTimeConstant time constant in seconds of the gravity (tilt) correction of the fused
 * attitude.
 * @param stepType gyroscope integration scheme.
 * @param accelerationGate maximum difference in m/s^2 between measured specific force norm and
 * expected gravity for the tilt correction to be applied.
 * @property poseAvailableListener notifies when a new estimated pose is available.
 * @property accuracyChangedListener listener to notify changes in accuracy.
 * @param location initial device location, used to obtain the expected gravity norm. Null if
 * unknown.
 * @param adjustGravityNorm indicates whether gravity norm must be adjusted to either Earth
 * standard norm, or norm at provided location. If no location is provided, this should only be
 * enabled when device is close to sea level.
 * @property zuptSettings settings for ZUPT (Zero Velocity Update) evaluation.
 */
class RelativePoseEstimator(
    val context: Context,
    initialSpeed: SpeedTriad = SpeedTriad(),
    val sensorDelay: SensorDelay = SensorDelay.FASTEST,
    val useAttitudeSensor: Boolean = true,
    val useAccelerometerForAttitudeEstimation: Boolean = false,
    val accelerometerSensorType: AccelerometerSensorType =
        AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED,
    val accelerometerAveragingFilter: AveragingFilter<AccelerationUnit, Acceleration, AccelerationTriad> = LowPassAveragingFilter(),
    val gyroscopeSensorType: GyroscopeSensorType = GyroscopeSensorType.GYROSCOPE_UNCALIBRATED,
    tiltTimeConstant: Double = ComplementaryAttitudeProcessor.DEFAULT_TILT_TIME_CONSTANT,
    stepType: ComplementaryAttitudeProcessor.StepType =
        ComplementaryAttitudeProcessor.StepType.RUNGE_KUTTA,
    accelerationGate: Double = ComplementaryAttitudeProcessor.DEFAULT_ACCELERATION_GATE,
    @Volatile var poseAvailableListener: OnPoseAvailableListener? = null,
    @Volatile var accuracyChangedListener: OnAccuracyChangedListener? = null,
    location: Location? = null,
    adjustGravityNorm: Boolean = true,
    val zuptSettings: ZuptSettings = ZuptSettings()
) {
    /**
     * Internal processor using fused attitude estimation with gravity + pose estimation.
     */
    private val fusedProcessor =
        FusedRelativePoseProcessor(initialSpeed, zuptSettings = zuptSettings)

    /**
     * Internal processor using attitude sensor + pose estimation.
     */
    private val attitudeProcessor =
        AttitudeRelativePoseProcessor(
            initialSpeed,
            accelerometerAveragingFilter,
            zuptSettings = zuptSettings
        )

    /**
     * Measurement syncer for internal [fusedProcessor].
     */
    private val fusedCollector = AccelerometerGravityAndGyroscopeSyncedSensorCollector(
        context,
        accelerometerSensorType = accelerometerSensorType,
        gyroscopeSensorType = gyroscopeSensorType,
        accelerometerSensorDelay = sensorDelay,
        gravitySensorDelay = sensorDelay,
        gyroscopeSensorDelay = sensorDelay,
        accuracyChangedListener = { _, sensorType, accuracy ->
            notifyAccuracyChanged(sensorType, accuracy)
        },
        measurementListener = { _, measurement ->

            if (fusedProcessor.process(measurement)) {
                val poseTransformation = fusedProcessor.poseTransformation
                notifyPose(
                    measurement.timestamp,
                    poseTransformation
                )
            }
        }
    )

    /**
     * Measurement syncer for internal [fusedProcessor].
     */
    private val accelerometerFusedCollector = AccelerometerAndGyroscopeSyncedSensorCollector(
        context,
        accelerometerSensorType = accelerometerSensorType,
        gyroscopeSensorType = gyroscopeSensorType,
        accelerometerSensorDelay = sensorDelay,
        gyroscopeSensorDelay = sensorDelay,
        accuracyChangedListener = { _, sensorType, accuracy ->
            notifyAccuracyChanged(sensorType, accuracy)
        },
        measurementListener = { _, measurement ->

            if (fusedProcessor.process(measurement)) {
                val poseTransformation = fusedProcessor.poseTransformation
                notifyPose(
                    measurement.timestamp,
                    poseTransformation
                )
            }
        }
    )

    /**
     * Measurement syncer for internal [attitudeProcessor].
     */
    private val attitudeCollector = AttitudeAndAccelerometerSyncedSensorCollector(
        context,
        attitudeSensorType = AttitudeSensorType.ABSOLUTE_ATTITUDE,
        accelerometerSensorType = accelerometerSensorType,
        attitudeSensorDelay = sensorDelay,
        accelerometerSensorDelay = sensorDelay,
        accuracyChangedListener = { _, sensorType, accuracy ->
            notifyAccuracyChanged(sensorType, accuracy)
        },
        measurementListener = { _, measurement ->
            if (attitudeProcessor.process(measurement)) {
                val poseTransformation = attitudeProcessor.poseTransformation
                notifyPose(
                    measurement.timestamp,
                    poseTransformation
                )
            }
        }
    )

    /**
     * Gets initial device speed in body coordinates.
     */
    val initialSpeed: SpeedTriad
        get() = if (useAttitudeSensor) {
            attitudeProcessor.initialSpeed
        } else {
            fusedProcessor.initialSpeed
        }

    /**
     * Time interval expressed in seconds between consecutive measurements, or null if
     * [useAttitudeSensor] is true, since the time interval is not tracked by the attitude sensor
     * processor.
     */
    val timeIntervalSeconds: Double?
        get() = if (useAttitudeSensor) {
            null
        } else {
            fusedProcessor.timeIntervalSeconds
        }

    /**
     * Gets or sets device location, used to obtain the expected gravity norm when
     * [adjustGravityNorm] is true. Null if unknown.
     */
    var location: Location? = location
        set(value) {
            fusedProcessor.location = value
            attitudeProcessor.location = value
            field = value
        }

    /**
     * Indicates whether gravity norm must be adjusted to either Earth
     * standard norm, or norm at provided location. If no location is provided, this should only be
     * enabled when device is close to sea level.
     */
    var adjustGravityNorm: Boolean = adjustGravityNorm
        set(value) {
            check(!running)

            fusedProcessor.adjustGravityNorm = value
            attitudeProcessor.adjustGravityNorm = value
            field = value
        }

    /**
     * Time constant in seconds of the gravity (tilt) correction of the fused attitude.
     *
     * @throws IllegalArgumentException if value is zero or negative.
     */
    var tiltTimeConstant: Double = tiltTimeConstant
        @Throws(IllegalArgumentException::class)
        set(value) {
            fusedProcessor.tiltTimeConstant = value
            field = value
        }

    /**
     * Gyroscope integration scheme.
     */
    var stepType: ComplementaryAttitudeProcessor.StepType = stepType
        set(value) {
            fusedProcessor.stepType = value
            field = value
        }

    /**
     * Maximum difference in m/s^2 between measured specific force norm and expected gravity for
     * the tilt correction to be applied.
     *
     * @throws IllegalArgumentException if value is zero or negative.
     */
    var accelerationGate: Double = accelerationGate
        @Throws(IllegalArgumentException::class)
        set(value) {
            fusedProcessor.accelerationGate = value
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

        running = if (useAttitudeSensor) {
            attitudeProcessor.reset()
            attitudeCollector.start(startTimestamp)
        } else {
            if (useAccelerometerForAttitudeEstimation) {
                fusedProcessor.reset()
                accelerometerFusedCollector.start(startTimestamp)
            } else {
                fusedProcessor.reset()
                fusedCollector.start(startTimestamp)
            }
        }

        return running
    }

    /**
     * Stops this estimator.
     */
    fun stop() {
        fusedCollector.stop()
        accelerometerFusedCollector.stop()
        attitudeCollector.stop()
        running = false
    }

    /**
     * Notifies changes in sensor accuracy.
     */
    private fun notifyAccuracyChanged(
        sensorType: SensorType,
        accuracy: SensorAccuracy?
    ) {
        accuracyChangedListener?.onAccuracyChanged(this, sensorType, accuracy)
    }

    /**
     * Notifies pose.
     */
    private fun notifyPose(
        timestamp: Long,
        poseTransformation: EuclideanTransformation3D
    ) {
        poseAvailableListener?.onPoseAvailable(
            this,
            timestamp,
            poseTransformation
        )
    }

    init {
        this.tiltTimeConstant = tiltTimeConstant
        this.stepType = stepType
        this.accelerationGate = accelerationGate
        this.location = location
        this.adjustGravityNorm = adjustGravityNorm
    }

    /**
     * Interface to notify when a new pose is available.
     */
    fun interface OnPoseAvailableListener {
        /**
         * Called when a new pose is available.
         *
         * @param estimator pose estimator that raised this event.
         * @param timestamp time in nanoseconds at which the measurement was made. Each measurement
         * will be monotonically increasing using the same time base as
         * [SystemClock.elapsedRealtimeNanos].
         * @param poseTransformation 3D metric transformation containing leveled attitude and
         * translation variation since this estimator started expressed in ENU system of
         * coordinates.
         */
        fun onPoseAvailable(
            estimator: RelativePoseEstimator,
            timestamp: Long,
            poseTransformation: EuclideanTransformation3D
        )
    }

    /**
     * Interface to notify when sensor (either accelerometer, gravity or magnetometer) accuracy
     * changes.
     */
    fun interface OnAccuracyChangedListener {
        /**
         * Called when accuracy changes.
         *
         * @param estimator pose estimator that raised this event.
         * @param sensorType sensor that has changed its accuracy.
         * @param accuracy new accuracy.
         */
        fun onAccuracyChanged(
            estimator: RelativePoseEstimator,
            sensorType: SensorType,
            accuracy: SensorAccuracy?
        )
    }

}