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
import com.irurueta.android.navigation.inertial.collectors.AccelerometerAndGyroscopeSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.GravityAndGyroscopeSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.GravityGyroscopeAndMagnetometerSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.SensorDelay
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorType
import com.irurueta.android.navigation.inertial.processors.attitude.ComplementaryAttitudeProcessor
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.CoordinateTransformation
import com.irurueta.navigation.frames.FrameType
import com.irurueta.navigation.inertial.wmm.WorldMagneticModel
import java.util.Date

/**
 * Estimates absolute attitude (body-to-NED) by fusing the gyroscope with the gravity direction
 * (accelerometer or gravity sensor) and, optionally, the magnetometer, using a
 * [ComplementaryAttitudeProcessor] (a complementary filter expressed with time constants).
 *
 * In [ComplementaryAttitudeProcessor.Mode.TILT_ONLY] mode only accelerometer (or gravity) and
 * gyroscope sensors are used; roll and pitch are absolute and heading is arbitrary. In
 * [ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING] mode the magnetometer is also used and the
 * attitude is absolute.
 *
 * Accelerometer and gravity samples are not pre-filtered with an averaging filter: the tilt
 * correction of the processor is itself a first order low-pass filter whose bandwidth is set with
 * [tiltTimeConstant], so an additional filter would only add lag. For the same reason, there is no
 * gravity norm adjustment: the tilt correction only uses the direction of the sample and the
 * [accelerationGate] discards samples whose norm is not close to standard gravity.
 *
 * The filter equations, the effect of each parameter, assumptions and limits are described in
 * [ComplementaryAttitudeProcessor]. References: Groves, P.D., "Principles of GNSS, Inertial, and
 * Multisensor Integrated Navigation Systems", 2nd ed., sections 5.2-5.6; Mahony, R., Hamel, T.,
 * Pflimlin, J.-M., "Nonlinear Complementary Filters on the Special Orthogonal Group", IEEE TAC
 * 53(5), 2008; Madgwick, S., "An efficient orientation filter for inertial and inertial/magnetic
 * sensor arrays", 2010.
 *
 * Threading: estimators are driven by sensor collectors, which deliver events on their own
 * background thread, so listeners are notified on that thread and not on the main thread. Marshal
 * to the UI thread when updating views. Listeners and the running flag are safe to replace from
 * other threads, but live-tunable setters of the underlying processor (time constants, gates, ...)
 * are not synchronised against the processor and take effect on a best effort basis.
 *
 * @property context Android context.
 * @property mode filter mode. It cannot be changed because it decides which sensors are collected.
 * @param location Device location. Used to evaluate the World Magnetic Model.
 * @property sensorDelay Delay of sensors between samples.
 * @property useAccelerometer true to use accelerometer sensor, false to use system gravity sensor.
 * @property accelerometerSensorType One of the supported accelerometer sensor types. Uncalibrated
 * samples are compensated as `uncalibrated - bias`. (Only used if [useAccelerometer] is true).
 * @property magnetometerSensorType One of the supported magnetometer sensor types. (Only used in
 * [ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING] mode).
 * @property gyroscopeSensorType One of the supported gyroscope sensor types.
 * @param worldMagneticModel Earth's magnetic model. Null to use default model when
 * [useWorldMagneticModel] is true. If [useWorldMagneticModel] is false, this is ignored.
 * @param timestamp Timestamp when World Magnetic Model will be evaluated to obtain current
 * magnetic declination. Null to use current time. Only taken into account if
 * [useWorldMagneticModel] is true.
 * @param useWorldMagneticModel true so that world magnetic model is taken into account to obtain
 * magnetic declination and expected magnetic field norm, false to ignore declination.
 * @param tiltTimeConstant time constant in seconds of the tilt correction.
 * @param headingTimeConstant time constant in seconds of the heading correction.
 * @param stepType gyroscope integration scheme.
 * @param accelerationGate maximum difference in m/s² between the sample norm and standard gravity
 * for the tilt to be corrected.
 * @param magnetometerNormTolerance relative tolerance of the magnetometer norm gate.
 * @property estimateCoordinateTransformation true to estimate coordinate transformation, false
 * otherwise. If not needed, it can be disabled to improve performance and decrease cpu load.
 * @property estimateEulerAngles true to estimate euler angles, false otherwise. If not
 * needed, it can be disabled to improve performance and decrease cpu load.
 * @property attitudeAvailableListener listener to notify when a new attitude measurement is
 * available.
 * @property accuracyChangedListener listener to notify changes in accuracy.
 * @throws IllegalArgumentException if any time constant, gate or tolerance is not strictly
 * positive and finite.
 * @see "Attitude estimators" page (attitude-estimators.adoc) of the documentation site.
 * @see "Complementary attitude filter" page (complementary-attitude.adoc) of the documentation
 * site.
 * @see "Conventions" page (conventions.adoc) of the documentation site.
 */
class ComplementaryAttitudeEstimator(
    val context: Context,
    val mode: ComplementaryAttitudeProcessor.Mode =
        ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING,
    location: Location? = null,
    val sensorDelay: SensorDelay = SensorDelay.GAME,
    val useAccelerometer: Boolean = true,
    val accelerometerSensorType: AccelerometerSensorType =
        AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED,
    val magnetometerSensorType: MagnetometerSensorType =
        MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED,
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
    val estimateCoordinateTransformation: Boolean = false,
    val estimateEulerAngles: Boolean = true,
    @Volatile var attitudeAvailableListener: OnAttitudeAvailableListener? = null,
    @Volatile var accuracyChangedListener: OnAccuracyChangedListener? = null
) {
    /**
     * Internal processor fusing gyroscope with gravity direction and magnetometer.
     */
    internal val processor = ComplementaryAttitudeProcessor(mode)

    /**
     * Instance being reused to externally notify attitudes so that it does not have additional
     * effects if it is modified.
     */
    private val fusedAttitude = Quaternion()

    /**
     * Array to be reused containing euler angles of the attitude.
     */
    private val eulerAngles = DoubleArray(Quaternion.N_ANGLES)

    /**
     * Instance to be reused containing coordinate transformation in NED coordinates.
     */
    private val coordinateTransformation =
        CoordinateTransformation(FrameType.BODY_FRAME, FrameType.LOCAL_NAVIGATION_FRAME)

    /**
     * Internal collector of accelerometer and gyroscope measurements (tilt only mode).
     */
    private val accelerometerAndGyroscopeCollector =
        AccelerometerAndGyroscopeSyncedSensorCollector(
            context,
            accelerometerSensorType = accelerometerSensorType,
            gyroscopeSensorType = gyroscopeSensorType,
            accelerometerSensorDelay = sensorDelay,
            gyroscopeSensorDelay = sensorDelay,
            accuracyChangedListener = { _, sensorType, accuracy ->
                notifyAccuracyChanged(sensorType, accuracy)
            },
            measurementListener = { _, measurement ->
                if (processor.process(measurement)) {
                    postProcessAttitudeAndNotify(measurement.timestamp)
                }
            }
        )

    /**
     * Internal collector of gravity and gyroscope measurements (tilt only mode).
     */
    private val gravityAndGyroscopeCollector = GravityAndGyroscopeSyncedSensorCollector(
        context,
        gyroscopeSensorType = gyroscopeSensorType,
        gravitySensorDelay = sensorDelay,
        gyroscopeSensorDelay = sensorDelay,
        accuracyChangedListener = { _, sensorType, accuracy ->
            notifyAccuracyChanged(sensorType, accuracy)
        },
        measurementListener = { _, measurement ->
            if (processor.process(measurement)) {
                postProcessAttitudeAndNotify(measurement.timestamp)
            }
        }
    )

    /**
     * Internal collector of accelerometer, gyroscope and magnetometer measurements.
     */
    private val accelerometerGyroscopeAndMagnetometerCollector =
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
                if (processor.process(measurement)) {
                    postProcessAttitudeAndNotify(measurement.timestamp)
                }
            }
        )

    /**
     * Internal collector of gravity, gyroscope and magnetometer measurements.
     */
    private val gravityGyroscopeAndMagnetometerCollector =
        GravityGyroscopeAndMagnetometerSyncedSensorCollector(
            context,
            gyroscopeSensorType = gyroscopeSensorType,
            magnetometerSensorType = magnetometerSensorType,
            gravitySensorDelay = sensorDelay,
            gyroscopeSensorDelay = sensorDelay,
            magnetometerSensorDelay = sensorDelay,
            accuracyChangedListener = { _, sensorType, accuracy ->
                notifyAccuracyChanged(sensorType, accuracy)
            },
            measurementListener = { _, measurement ->
                if (processor.process(measurement)) {
                    postProcessAttitudeAndNotify(measurement.timestamp)
                }
            }
        )

    /**
     * Gets or sets device location. It can be updated while running.
     */
    var location: Location? = location
        set(value) {
            processor.location = value
            field = value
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
                if (useAccelerometer) accelerometerSensorType else null,
                gyroscopeSensorType,
                magnetometerSensorType
            )
            field = value
            val corrector = value?.toMeasurementCorrector()
            processor.measurementCorrector = corrector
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

            processor.worldMagneticModel = value
            field = value
        }

    /**
     * Gets or sets timestamp when World Magnetic Model will be evaluated to obtain current
     * magnetic declination. Null to use current time. Only taken into account if
     * [useWorldMagneticModel] is true.
     */
    var timestamp: Date? = timestamp
        set(value) {
            processor.currentDate = value
            field = value
        }

    /**
     * Indicates whether world magnetic model is taken into account to obtain magnetic declination
     * and expected magnetic field norm.
     *
     * @throws IllegalStateException if estimator is running.
     */
    var useWorldMagneticModel: Boolean = useWorldMagneticModel
        @Throws(IllegalStateException::class)
        set(value) {
            check(!running)

            processor.useWorldMagneticModel = value
            field = value
        }

    /**
     * Time constant in seconds of the tilt correction.
     *
     * @throws IllegalArgumentException if value is not strictly positive and finite.
     */
    var tiltTimeConstant: Double = tiltTimeConstant
        @Throws(IllegalArgumentException::class)
        set(value) {
            processor.tiltTimeConstant = value
            field = value
        }

    /**
     * Time constant in seconds of the heading correction.
     *
     * @throws IllegalArgumentException if value is not strictly positive and finite.
     */
    var headingTimeConstant: Double = headingTimeConstant
        @Throws(IllegalArgumentException::class)
        set(value) {
            processor.headingTimeConstant = value
            field = value
        }

    /**
     * Gyroscope integration scheme.
     */
    var stepType: ComplementaryAttitudeProcessor.StepType = stepType
        set(value) {
            processor.stepType = value
            field = value
        }

    /**
     * Maximum difference in m/s² between the sample norm and standard gravity for the tilt to be
     * corrected.
     *
     * @throws IllegalArgumentException if value is not strictly positive and finite.
     */
    var accelerationGate: Double = accelerationGate
        @Throws(IllegalArgumentException::class)
        set(value) {
            processor.accelerationGate = value
            field = value
        }

    /**
     * Relative tolerance of the magnetometer norm gate.
     *
     * @throws IllegalArgumentException if value is not strictly positive and finite.
     */
    var magnetometerNormTolerance: Double = magnetometerNormTolerance
        @Throws(IllegalArgumentException::class)
        set(value) {
            processor.magnetometerNormTolerance = value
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

        processor.reset()
        val withHeading = mode == ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING
        running = when {
            withHeading && useAccelerometer ->
                accelerometerGyroscopeAndMagnetometerCollector.start(startTimestamp)

            withHeading -> gravityGyroscopeAndMagnetometerCollector.start(startTimestamp)
            useAccelerometer -> accelerometerAndGyroscopeCollector.start(startTimestamp)
            else -> gravityAndGyroscopeCollector.start(startTimestamp)
        }

        return running
    }

    /**
     * Stops this estimator.
     */
    fun stop() {
        accelerometerAndGyroscopeCollector.stop()
        gravityAndGyroscopeCollector.stop()
        accelerometerGyroscopeAndMagnetometerCollector.stop()
        gravityGyroscopeAndMagnetometerCollector.stop()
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
     * Processes current attitude and computes (if needed) a coordinate transformation or display
     * Euler angles.
     *
     * @param timestamp time in nanoseconds at which the measurement was made. Each measurement
     * will be monotonically increasing using the same time base as
     * [SystemClock.elapsedRealtimeNanos].
     */
    private fun postProcessAttitudeAndNotify(timestamp: Long) {
        processor.fusedAttitude.copyTo(fusedAttitude)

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
        processor.location = location
        processor.worldMagneticModel = worldMagneticModel
        processor.currentDate = timestamp
        processor.useWorldMagneticModel = useWorldMagneticModel
        processor.tiltTimeConstant = tiltTimeConstant
        processor.headingTimeConstant = headingTimeConstant
        processor.stepType = stepType
        processor.accelerationGate = accelerationGate
        processor.magnetometerNormTolerance = magnetometerNormTolerance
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
            estimator: ComplementaryAttitudeEstimator,
            attitude: Quaternion,
            timestamp: Long,
            roll: Double?,
            pitch: Double?,
            yaw: Double?,
            coordinateTransformation: CoordinateTransformation?
        )
    }

    /**
     * Interface to notify when sensor (either accelerometer, gravity, gyroscope or magnetometer)
     * accuracy changes.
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
         * @param sensorType sensor that has changed its accuracy.
         * @param accuracy new accuracy.
         */
        fun onAccuracyChanged(
            estimator: ComplementaryAttitudeEstimator,
            sensorType: SensorType,
            accuracy: SensorAccuracy?
        )
    }
}
