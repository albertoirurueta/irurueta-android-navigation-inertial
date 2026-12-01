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
import com.irurueta.android.navigation.inertial.collectors.AccelerometerGravityGyroscopeAndMagnetometerSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.AttitudeAccelerometerAndGyroscopeSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.SensorDelay
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.AttitudeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorType
import com.irurueta.android.navigation.inertial.processors.filters.AveragingFilter
import com.irurueta.android.navigation.inertial.processors.filters.LowPassAveragingFilter
import com.irurueta.android.navigation.inertial.processors.attitude.ComplementaryAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.pose.AttitudeECEFAbsolutePoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.FusedECEFAbsolutePoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.zupt.ZuptSettings
import com.irurueta.geometry.EuclideanTransformation3D
import com.irurueta.navigation.frames.ECEFFrame
import com.irurueta.navigation.frames.NEDVelocity
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import com.irurueta.navigation.inertial.wmm.WorldMagneticModel
import com.irurueta.units.Acceleration
import com.irurueta.units.AccelerationUnit
import java.util.Date

/**
 * Estimates pose with 6DOF (Degrees of Freedom) containing absolute attitude and position using
 * ECEF navigation.
 *
 * Threading: estimators are driven by sensor collectors, which deliver events on their own
 * background thread, so listeners are notified on that thread and not on the main thread. Marshal
 * to the UI thread when updating views. Listeners and the running flag are safe to replace from
 * other threads, but live-tunable setters of the underlying processors (gains, noise values,
 * filters, ...) are not synchronised against the processor and take effect on a best effort
 * basis.
 *
 * @property context Android context.
 * @param initialLocation initial device location.
 * @param initialVelocity initial velocity of device expressed in NED coordinates.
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
 * @property magnetometerSensorType One of the supported magnetometer sensor types. This is ignored
 * if [useAttitudeSensor] is true.
 * @property accelerometerAveragingFilter an averaging filter for accelerometer samples to obtain
 * sensed gravity component of specific force. This is ignored if [useAttitudeSensor] is
 * true.
 * @property gyroscopeSensorType One of the supported gyroscope sensor types. It is suggested to
 * avoid using non-calibrated gyroscopes.
 * @param worldMagneticModel Earth's magnetic model. Null to use default model
 * when [useWorldMagneticModel] is true. If [useWorldMagneticModel] is false, this is ignored. This
 * is ignored if [useAttitudeSensor] is true.
 * @param timestamp Timestamp when World Magnetic Model will be evaluated to obtain current magnetic declination.
 * Only taken into account if [useWorldMagneticModel] is true. This is ignored if
 * [useAttitudeSensor] is true.
 * @param useWorldMagneticModel true so that world magnetic model is taken into account to
 * adjust attitude yaw angle by current magnetic declination based on current World Magnetic
 * Model, location and timestamp, false to ignore declination. This is ignored if
 * [useAttitudeSensor] is true.
 * @param tiltTimeConstant time constant in seconds of the gravity (tilt) correction of the
 * fused attitude. This is ignored if [useAttitudeSensor] is true.
 * @param headingTimeConstant time constant in seconds of the magnetic heading correction of the
 * fused attitude. This is ignored if [useAttitudeSensor] is true.
 * @param stepType gyroscope integration scheme. This is ignored if [useAttitudeSensor] is true.
 * @param accelerationGate maximum difference in m/s^2 between measured specific force norm and
 * expected gravity for the tilt correction to be applied. This is ignored if [useAttitudeSensor]
 * is true.
 * @param magnetometerNormTolerance relative tolerance of the magnetometer norm gate. This is
 * ignored if [useAttitudeSensor] is true.
 * @param estimatePoseTransformation true to estimate 3D metric pose transformation, false to
 * skip transformation computation.
 * @property poseAvailableListener notifies when a new estimated pose is available.
 * @property accuracyChangedListener listener to notify changes in accuracy.
 * @property zuptSettings settings for ZUPT (Zero Velocity Update) evaluation.
 */
class EcefAbsolutePoseEstimator(
    val context: Context,
    initialLocation: Location,
    initialVelocity: NEDVelocity = NEDVelocity(),
    val sensorDelay: SensorDelay = SensorDelay.FASTEST,
    val useAttitudeSensor: Boolean = true,
    val useAccelerometerForAttitudeEstimation: Boolean = false,
    val accelerometerSensorType: AccelerometerSensorType =
        AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED,
    val magnetometerSensorType: MagnetometerSensorType =
        MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED,
    val accelerometerAveragingFilter: AveragingFilter<AccelerationUnit, Acceleration, AccelerationTriad> = LowPassAveragingFilter(),
    val gyroscopeSensorType: GyroscopeSensorType = GyroscopeSensorType.GYROSCOPE_UNCALIBRATED,
    worldMagneticModel: WorldMagneticModel? = null,
    timestamp: Date? = null,
    useWorldMagneticModel: Boolean = false,
    tiltTimeConstant: Double = ComplementaryAttitudeProcessor.DEFAULT_TILT_TIME_CONSTANT,
    headingTimeConstant: Double = ComplementaryAttitudeProcessor.DEFAULT_HEADING_TIME_CONSTANT,
    stepType: ComplementaryAttitudeProcessor.StepType =
        ComplementaryAttitudeProcessor.StepType.RUNGE_KUTTA,
    accelerationGate: Double = ComplementaryAttitudeProcessor.DEFAULT_ACCELERATION_GATE,
    magnetometerNormTolerance: Double =
        ComplementaryAttitudeProcessor.DEFAULT_MAGNETOMETER_NORM_TOLERANCE,
    estimatePoseTransformation: Boolean = false,
    @Volatile var poseAvailableListener: OnPoseAvailableListener? = null,
    @Volatile var accuracyChangedListener: OnAccuracyChangedListener? = null,
    val zuptSettings: ZuptSettings = ZuptSettings()
) {
    /**
     * Internal processor using fused attitude estimation with gravity + pose estimation.
     */
    private val fusedProcessor =
        FusedECEFAbsolutePoseProcessor(
            initialLocation,
            initialVelocity,
            estimatePoseTransformation,
            zuptSettings = zuptSettings
        )

    /**
     * Internal processor using attitude sensor + pose estimation.
     */
    private val attitudeProcessor = AttitudeECEFAbsolutePoseProcessor(
        initialLocation,
        initialVelocity,
        estimatePoseTransformation,
        zuptSettings = zuptSettings
    )

    /**
     * Measurement syncer for internal [fusedProcessor].
     */
    private val fusedCollector = AccelerometerGravityGyroscopeAndMagnetometerSyncedSensorCollector(
        context,
        accelerometerSensorType = accelerometerSensorType,
        gyroscopeSensorType = gyroscopeSensorType,
        magnetometerSensorType = magnetometerSensorType,
        accelerometerSensorDelay = sensorDelay,
        gravitySensorDelay = sensorDelay,
        gyroscopeSensorDelay = sensorDelay,
        magnetometerSensorDelay = sensorDelay,
        accuracyChangedListener = { _, sensorType, accuracy ->
            notifyAccuracyChanged(sensorType, accuracy)
        },
        measurementListener = { _, measurement ->
            if (fusedProcessor.process(measurement)) {
                val poseTransformation = if (estimatePoseTransformation) {
                    fusedProcessor.poseTransformation
                } else {
                    null
                }
                notifyPose(
                    fusedProcessor.currentEcefFrame,
                    fusedProcessor.previousEcefFrame,
                    fusedProcessor.initialEcefFrame,
                    measurement.timestamp,
                    poseTransformation
                )
            }
        }
    )

    /**
     * Measurement syncer for internal [fusedProcessor].
     */
    private val accelerometerFusedCollector =
        AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector(
            context,
            accelerometerSensorType = accelerometerSensorType,
            gyroscopeSensorType = gyroscopeSensorType,
            magnetometerSensorType = magnetometerSensorType,
            accelerometerSensorDelay = sensorDelay,
            gyroscopeSensorDelay = sensorDelay,
            magnetometerSensorDelay = sensorDelay,
            accuracyChangedListener = { _, sensorType, accuracy ->
                notifyAccuracyChanged(sensorType, accuracy)
            },
            measurementListener = { _, measurement ->
                if (fusedProcessor.process(measurement)) {
                    val poseTransformation =
                        if (estimatePoseTransformation)
                            fusedProcessor.poseTransformation
                        else
                            null
                    notifyPose(
                        fusedProcessor.currentEcefFrame,
                        fusedProcessor.previousEcefFrame,
                        fusedProcessor.initialEcefFrame,
                        measurement.timestamp,
                        poseTransformation
                    )
                }
            }
        )

    /**
     * Measurement syncer for internal [attitudeProcessor].
     */
    private val attitudeCollector = AttitudeAccelerometerAndGyroscopeSyncedSensorCollector(
        context,
        attitudeSensorType = AttitudeSensorType.ABSOLUTE_ATTITUDE,
        accelerometerSensorType = accelerometerSensorType,
        gyroscopeSensorType = gyroscopeSensorType,
        attitudeSensorDelay = sensorDelay,
        accelerometerSensorDelay = sensorDelay,
        gyroscopeSensorDelay = sensorDelay,
        accuracyChangedListener = { _, sensorType, accuracy ->
            notifyAccuracyChanged(sensorType, accuracy)
        },
        measurementListener = { _, measurement ->
            if (attitudeProcessor.process(measurement)) {
                val poseTransformation = if (estimatePoseTransformation) {
                    attitudeProcessor.poseTransformation
                } else {
                    null
                }
                notifyPose(
                    attitudeProcessor.currentEcefFrame,
                    attitudeProcessor.previousEcefFrame,
                    attitudeProcessor.initialEcefFrame,
                    measurement.timestamp,
                    poseTransformation
                )
            }
        }
    )

    /**
     * Gets initial device location.
     */
    val initialLocation: Location
        get() = if (useAttitudeSensor) {
            attitudeProcessor.initialLocation
        } else {
            fusedProcessor.initialLocation
        }

    /**
     * Gets initial device velocity.
     */
    val initialVelocity: NEDVelocity
        get() = if (useAttitudeSensor) {
            attitudeProcessor.initialVelocity
        } else {
            fusedProcessor.initialVelocity
        }

    /**
     * True to estimate 3D metric pose transformation, false otherwise.
     */
    val estimatePoseTransformation: Boolean
        get() = if (useAttitudeSensor) {
            attitudeProcessor.estimatePoseTransformation
        } else {
            fusedProcessor.estimatePoseTransformation
        }

    /**
     * Indicates whether world magnetic model is taken into account to adjust attitude yaw angle by
     * current magnetic declination based on current World Magnetic Model, location and timestamp.
     * If null, the default model is used if [useWorldMagneticModel] is
     * true. If [useWorldMagneticModel] is false, this is ignored.
     */
    var worldMagneticModel: WorldMagneticModel? = worldMagneticModel
        private set(value) {
            fusedProcessor.worldMagneticModel = value
            field = value
        }

    /**
     * True to take the world magnetic model into account to adjust attitude yaw angle by current
     * magnetic declination based on current World Magnetic Model, location and timestamp, false to
     * ignore declination. This is ignored if [useAttitudeSensor] is true.
     */
    var useWorldMagneticModel: Boolean = useWorldMagneticModel
        private set(value) {
            fusedProcessor.useWorldMagneticModel = value
            field = value
        }

    /**
     * Timestamp being used when World Magnetic Model is evaluated to obtain current magnetic
     * declination. This is only taken into account if [useWorldMagneticModel] is true.
     * If not defined, current date is assumed.
     */
    var timestamp: Date? = timestamp
        set(value) {
            fusedProcessor.currentDate = value
            field = value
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
     * True indicates that attitude is leveled and expressed respect to estimator start.
     * False indicates that attitude is absolute.
     *
     * @throws IllegalStateException if estimator is running
     */
    var useLeveledRelativeAttitudeRespectStart = true
        @Throws(IllegalStateException::class)
        set(value) {
            check(!running)

            fusedProcessor.useLeveledRelativeAttitudeRespectStart = value
            attitudeProcessor.useLeveledRelativeAttitudeRespectStart = value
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
     * Time constant in seconds of the magnetic heading correction of the fused attitude.
     *
     * @throws IllegalArgumentException if value is zero or negative.
     */
    var headingTimeConstant: Double = headingTimeConstant
        @Throws(IllegalArgumentException::class)
        set(value) {
            fusedProcessor.headingTimeConstant = value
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
     * Relative tolerance of the magnetometer norm gate.
     *
     * @throws IllegalArgumentException if value is zero or negative.
     */
    var magnetometerNormTolerance: Double = magnetometerNormTolerance
        @Throws(IllegalArgumentException::class)
        set(value) {
            fusedProcessor.magnetometerNormTolerance = value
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
        currentEcefFrame: ECEFFrame,
        previousEcefFrame: ECEFFrame,
        initialEcefFrame: ECEFFrame,
        timestamp: Long,
        poseTransformation: EuclideanTransformation3D?
    ) {
        poseAvailableListener?.onPoseAvailable(
            this,
            currentEcefFrame,
            previousEcefFrame,
            initialEcefFrame,
            timestamp,
            poseTransformation
        )
    }

    init {
        this.worldMagneticModel = worldMagneticModel
        this.useWorldMagneticModel = useWorldMagneticModel
        this.timestamp = timestamp
        this.tiltTimeConstant = tiltTimeConstant
        this.headingTimeConstant = headingTimeConstant
        this.stepType = stepType
        this.accelerationGate = accelerationGate
        this.magnetometerNormTolerance = magnetometerNormTolerance
    }

    /**
     * Interface to notify when a new pose is available.
     */
    fun interface OnPoseAvailableListener {
        /**
         * Called when a new pose is available.
         *
         * @param estimator pose estimator that raised this event.
         * @param currentFrame current ECEF frame containing device position, velocity and attitude.
         * @param previousFrame ECEF frame of previous measurement.
         * @param initialFrame initial ECEF frame when estimator was started.
         * @param timestamp time in nanoseconds at which the measurement was made. Each measurement
         * will be monotonically increasing using the same time base as
         * [SystemClock.elapsedRealtimeNanos].
         * @param poseTransformation 3D metric transformation containing leveled attitude and
         * translation variation since this estimator started expressed in ENU system of
         * coordinates.
         */
        fun onPoseAvailable(
            estimator: EcefAbsolutePoseEstimator,
            currentFrame: ECEFFrame,
            previousFrame: ECEFFrame,
            initialFrame: ECEFFrame,
            timestamp: Long,
            poseTransformation: EuclideanTransformation3D?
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
            estimator: EcefAbsolutePoseEstimator,
            sensorType: SensorType,
            accuracy: SensorAccuracy?
        )
    }
}