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
import com.irurueta.algebra.Matrix
import com.irurueta.android.navigation.inertial.calibration.CalibrationResult
import com.irurueta.android.navigation.inertial.calibration.noise.SensorNoiseProfile
import com.irurueta.android.navigation.inertial.collectors.AccelerometerAndGyroscopeSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector
import com.irurueta.android.navigation.inertial.collectors.SensorDelay
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.MagnetometerSensorType
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorAccuracy
import com.irurueta.android.navigation.inertial.collectors.measurements.SensorType
import com.irurueta.android.navigation.inertial.processors.attitude.KalmanAbsoluteAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.uncertainty.AttitudeCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.ConfidenceFactor
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.CoordinateTransformation
import com.irurueta.navigation.frames.FrameType

/**
 * Estimates attitude using an error-state Kalman filter ([KalmanAbsoluteAttitudeProcessor]).
 *
 * When [useMagnetometer] is true the magnetometer is used to initialize and correct the heading,
 * so an absolute attitude (referred to true north when a location is provided, to magnetic
 * north otherwise) is estimated and
 * [attitudeSensorType] is [SensorType.ABSOLUTE_ATTITUDE]. When it is false the magnetometer is
 * neither requested from the system nor used, the heading is arbitrary (zero at start) and the
 * estimated attitude is relative ([SensorType.RELATIVE_ATTITUDE]).
 *
 * The estimator wires an accelerometer + gyroscope (+ magnetometer) synchronised collector to the
 * processor, converts the magnetometer from microtesla to tesla (done by the processor), and exposes
 * the processor tuning ([gyroscopeNoisePsd], [accelerometerNoiseStandardDeviation],
 * [magnetometerNoiseStandardDeviation]). The filter design (error state, gating, discretisation of
 * the process noise, magnetometer restriction, and the equations of Suh (2010) each step
 * implements) is described in [KalmanAbsoluteAttitudeProcessor]. Equation numbers as cited by
 * L. Bisogni's open implementation (github.com/liviobisogni/quaternion-kalman-filter) and the
 * model as restated by Dang and Suh, Sensors 21(10), 2021 (PMC8156317). Covariances are published
 * when [estimateCovariances] is true.
 *
 * Besides the attitude, the estimated gyroscope and accelerometer biases are published on every
 * notification.
 *
 * Threading: estimators are driven by sensor collectors, which deliver events on their own
 * background thread, so listeners are notified on that thread and not on the main thread. Marshal
 * to the UI thread when updating views. Listeners and the running flag are safe to replace from
 * other threads, but live-tunable setters of the underlying processors (gains, noise values,
 * filters, ...) are not synchronised against the processor and take effect on a best effort
 * basis.
 *
 * @property context Android context.
 * @param location Current device location.
 * @property sensorDelay Delay of sensors between samples.
 * @property useMagnetometer true to use the magnetometer (absolute attitude), false to ignore it
 * (relative attitude). In the latter case the magnetometer is not needed.
 * @property accelerometerSensorType One of the supported accelerometer sensor types.
 * @property gyroscopeSensorType One of the supported gyroscope sensor types.
 * @property magnetometerSensorType One of the supported magnetometer sensor types. Ignored if
 * [useMagnetometer] is false.
 * @property estimateCoordinateTransformation true to estimate coordinate transformation, false
 * otherwise. If not needed, it can be disabled to improve performance and decrease cpu load.
 * @property estimateEulerAngles true to estimate euler angles, false otherwise. If not
 * needed, it can be disabled to improve performance and decrease cpu load.
 * @property estimateCovariances true to estimate covariances, false otherwise. If not
 * needed, it can be disabled to improve performance and decrease cpu load.
 * @property gyroscopeNoisePsd Variance of the gyroscope output per Hz (or variance at 1Hz). This is
 * equivalent to the gyroscope PSD (Power Spectral Density) that can be obtained during calibration
 * or with noise estimators. If not provided
 * [KalmanAbsoluteAttitudeProcessor.DEFAULT_GYROSCOPE_NOISE_PSD] will be used.
 * @property accelerometerNoiseStandardDeviation Accelerometer standard deviation of one sample at
 * 50 Hz expressed in m/s^2 (derived from the PSD by a noise profile). If not provided
 * [KalmanAbsoluteAttitudeProcessor.DEFAULT_ACCELEROMETER_NOISE_STANDARD_DEVIATION] will be used.
 * @property magnetometerNoiseStandardDeviation Magnetometer standard deviation expressed in
 * Teslas (T), for one sample at 50 Hz (the filter scales it with the sample rate). If not provided
 * [KalmanAbsoluteAttitudeProcessor.DEFAULT_MAGNETOMETER_NOISE_STANDARD_DEVIATION] will be used
 * @property gyroscopeBiasNoisePsd PSD of the gyroscope bias random walk expressed in (rad/s)^2/s.
 * Larger values let the estimated bias change faster, and follow the sensor noise more.
 * @property accelerometerBiasNoisePsd PSD of the accelerometer bias random walk expressed in
 * (m/s^2)^2/s.
 * @property attitudeAvailableListener listener to notify when a new attitude measurement is
 * available.
 * @property accuracyChangedListener listener to notify changes in accuracy.
 * @see "Attitude estimators" page (attitude-estimators.adoc) of the documentation site.
 * @see "Kalman attitude filter" page (kalman-attitude.adoc) of the documentation site.
 * @see "Conventions" page (conventions.adoc) of the documentation site.
 * @see "Uncertainty of attitude and position" page (uncertainty.adoc) of the documentation site.
 */
class KalmanAbsoluteAttitudeEstimator(
    val context: Context,
    location: Location? = null,
    val sensorDelay: SensorDelay = SensorDelay.GAME,
    val useMagnetometer: Boolean = true,
    val accelerometerSensorType: AccelerometerSensorType =
        AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED,
    val gyroscopeSensorType: GyroscopeSensorType = GyroscopeSensorType.GYROSCOPE_UNCALIBRATED,
    val magnetometerSensorType: MagnetometerSensorType =
        MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED,
    val estimateCoordinateTransformation: Boolean = false,
    val estimateEulerAngles: Boolean = true,
    val estimateCovariances: Boolean = true,
    val gyroscopeNoisePsd: Double = KalmanAbsoluteAttitudeProcessor.DEFAULT_GYROSCOPE_NOISE_PSD,
    val accelerometerNoiseStandardDeviation: Double =
        KalmanAbsoluteAttitudeProcessor.DEFAULT_ACCELEROMETER_NOISE_STANDARD_DEVIATION,
    val magnetometerNoiseStandardDeviation: Double =
        KalmanAbsoluteAttitudeProcessor.DEFAULT_MAGNETOMETER_NOISE_STANDARD_DEVIATION,
    val gyroscopeBiasNoisePsd: Double =
        KalmanAbsoluteAttitudeProcessor.DEFAULT_GYROSCOPE_BIAS_NOISE_PSD,
    val accelerometerBiasNoisePsd: Double =
        KalmanAbsoluteAttitudeProcessor.DEFAULT_ACCELEROMETER_BIAS_NOISE_PSD,
    @Volatile var attitudeAvailableListener: OnAttitudeAvailableListener? = null,
    @Volatile var accuracyChangedListener: OnAccuracyChangedListener? = null
) {
    /**
     * Processor to estimate absolute attitude using a Kalman filter.
     */
    private val processor = KalmanAbsoluteAttitudeProcessor(
        location = location,
        useMagnetometer = useMagnetometer,
        computeExternalAcceleration = false,
        computeEulerAngles = estimateEulerAngles,
        computeCovariances = estimateCovariances,
        computeEulerAnglesCovariance = estimateEulerAngles && estimateCovariances,
        gyroscopeNoisePsd = gyroscopeNoisePsd,
        accelerometerNoiseStandardDeviation = accelerometerNoiseStandardDeviation,
        magnetometerNoiseStandardDeviation = magnetometerNoiseStandardDeviation,
        gyroscopeBiasNoisePsd = gyroscopeBiasNoisePsd,
        accelerometerBiasNoisePsd = accelerometerBiasNoisePsd,
    )

    /**
     * Instance being reused to externally notify attitudes so that it does not have additional
     * effects if it is modified.
     */
    private val attitude = Quaternion()

    /**
     * Instance to be reused containing coordinate transformation in NED coordinates.
     */
    private val coordinateTransformation =
        CoordinateTransformation(FrameType.BODY_FRAME, FrameType.LOCAL_NAVIGATION_FRAME)

    /**
     * Copy of quaternion covariance to be reused.
     */
    private val quaternionCovariance = Matrix(Quaternion.N_PARAMS, Quaternion.N_PARAMS)

    /**
     * Copy of Euler angles covariance to be reused.
     */
    private val eulerAnglesCovariance = Matrix(Quaternion.N_ANGLES, Quaternion.N_ANGLES)

    /**
     * Lock that protects the processor state, so that the getters of covariances and margins
     * (that can be called from any thread) never read it while a sample is being processed, the
     * processor is reset on [start] or its measurement corrector is replaced by [calibration].
     */
    private val lock = Any()

    /**
     * Scratch instance used to derive margins without allocating.
     */
    private val scratchCovariance = AttitudeCovariance()

    /**
     * Cached factor `k = Φ⁻¹((1 + c) / 2)` that multiplies a standard deviation to obtain the
     * error margin of a single angle at the confidence [errorMarginConfidence].
     */
    @Volatile
    private var cachedErrorMarginFactor = ConfidenceFactor.perAxis(ConfidenceFactor.DEFAULT_CONFIDENCE)

    /**
     * Collector used when the magnetometer is used (absolute attitude), null otherwise.
     */
    private val absoluteCollector: AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector? =
        if (useMagnetometer) {
            AccelerometerGyroscopeAndMagnetometerSyncedSensorCollector(
                context,
                accelerometerSensorType = accelerometerSensorType,
                gyroscopeSensorType = gyroscopeSensorType,
                magnetometerSensorType = magnetometerSensorType,
                accelerometerSensorDelay = sensorDelay,
                gyroscopeSensorDelay = sensorDelay,
                magnetometerSensorDelay = sensorDelay,
                accuracyChangedListener = { _, type, accuracy -> notifyAccuracy(type, accuracy) },
                measurementListener = { _, measurement ->
                    if (synchronized(lock) { processor.process(measurement) }) {
                        onProcessed(measurement.timestamp)
                    }
                }
            )
        } else {
            null
        }

    /**
     * Collector used when the magnetometer is not used (relative attitude), null otherwise.
     */
    private val relativeCollector: AccelerometerAndGyroscopeSyncedSensorCollector? =
        if (!useMagnetometer) {
            AccelerometerAndGyroscopeSyncedSensorCollector(
                context,
                accelerometerSensorType = accelerometerSensorType,
                gyroscopeSensorType = gyroscopeSensorType,
                accelerometerSensorDelay = sensorDelay,
                gyroscopeSensorDelay = sensorDelay,
                accuracyChangedListener = { _, type, accuracy -> notifyAccuracy(type, accuracy) },
                measurementListener = { _, measurement ->
                    if (synchronized(lock) { processor.process(measurement) }) {
                        onProcessed(measurement.timestamp)
                    }
                }
            )
        } else {
            null
        }

    /**
     * Type of attitude reported by this estimator: [SensorType.ABSOLUTE_ATTITUDE] if the
     * magnetometer is used, [SensorType.RELATIVE_ATTITUDE] otherwise.
     */
    val attitudeSensorType: SensorType
        get() = if (useMagnetometer) {
            SensorType.ABSOLUTE_ATTITUDE
        } else {
            SensorType.RELATIVE_ATTITUDE
        }

    /**
     * Indicates whether this estimator is running or not.
     */
    @Volatile
    var running: Boolean = false
        private set

    /**
     * Gets or sets current device location.
     */
    var location: Location? = location
        set(value) {
            field = value
            processor.location = value
        }

    /**
     * Gets or sets the calibration result used to correct raw sensor samples (bias, scale
     * factors and cross-couplings, see [CalibrationResult.toMeasurementCorrector]) before they
     * reach the internal processor. Null (default) restores the behaviour without any
     * calibration. Noise values are not changed by this property (they are constructor values);
     * use [fromCalibration] to also derive them from [CalibrationResult.noise].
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
                accelerometerSensorType,
                gyroscopeSensorType,
                if (useMagnetometer) magnetometerSensorType else null
            )
            field = value
            val corrector = value?.toMeasurementCorrector()
            synchronized(lock) { processor.measurementCorrector = corrector }
        }

    /**
     * Gets or sets the confidence level (probability, in the open range (0, 1)) of the error
     * margins returned by [getEulerAnglesErrorMargins] and [getRotationVectorErrorMargins]. The
     * margin of an angle is `errorMarginFactor · σ`. Default is
     * [ConfidenceFactor.DEFAULT_CONFIDENCE] (95%).
     *
     * The factor is computed when the value is set, never per sample.
     *
     * @throws IllegalArgumentException if the value is not in the open range (0, 1) (NaN
     * included).
     */
    var errorMarginConfidence: Double = ConfidenceFactor.DEFAULT_CONFIDENCE
        @Throws(IllegalArgumentException::class)
        set(value) {
            cachedErrorMarginFactor = ConfidenceFactor.perAxis(value)
            field = value
        }

    /**
     * Factor `k = Φ⁻¹((1 + c) / 2)` that multiplies a standard deviation to obtain the error
     * margin of a single angle at the confidence [errorMarginConfidence] (about 1.96 for 95%).
     */
    val errorMarginFactor: Double
        get() = cachedErrorMarginFactor

    /**
     * Gets the covariance of the small rotation error of the current attitude (full angle in
     * rad², resolved in the body frame, [com.irurueta.android.navigation.inertial.processors.uncertainty.AttitudeErrorFrame.BODY])
     * together with a copy of the attitude. Quaternion, Euler angles and rotation vector
     * covariances can be derived from the result.
     *
     * The attitude listener already receives the 4x4 quaternion and 3x3 Euler angles covariance
     * matrices; this getter adds the frame-aware object and, together with
     * [getEulerAnglesErrorMargins] and [getRotationVectorErrorMargins], the error margins. Nothing
     * is allocated.
     *
     * @param result instance where the covariance will be stored. It is left untouched when this
     * method returns false.
     * @return true if result was stored, false if [estimateCovariances] is false or no attitude
     * has been estimated yet.
     */
    fun getAttitudeCovariance(result: AttitudeCovariance): Boolean {
        if (!estimateCovariances) {
            return false
        }
        return synchronized(lock) {
            processor.getAttitudeErrorCovariance(result)
        }
    }

    /**
     * Gets the error margins of the roll, pitch and yaw angles (in radians), computed as
     * [errorMarginFactor] times the standard deviation of each angle, derived with a first order
     * Jacobian from the attitude covariance. The Euler angles Jacobian is computed by
     * irurueta-geometry `Quaternion.toEulerAngles(angles, jacobian)`, which allocates a few small
     * arrays per call, so call it at display rate rather than per sample.
     *
     * @param result array of at least 3 elements where roll, pitch and yaw margins will be
     * stored. It is left untouched when this method returns false.
     * @return true if result was stored, false if [estimateCovariances] is false or no attitude
     * has been estimated yet.
     * @throws IllegalArgumentException if result has less than 3 elements.
     */
    @Throws(IllegalArgumentException::class)
    fun getEulerAnglesErrorMargins(result: DoubleArray): Boolean {
        require(result.size >= 3)
        if (!estimateCovariances) {
            return false
        }
        return synchronized(lock) {
            if (processor.getAttitudeErrorCovariance(scratchCovariance)) {
                scratchCovariance.getEulerAnglesMargins(cachedErrorMarginFactor, result)
                true
            } else {
                false
            }
        }
    }

    /**
     * Gets the error margins of the components of the rotation vector (axis times angle, in
     * radians) of the current attitude, computed as [errorMarginFactor] times the standard
     * deviation of each component. The rotation vector Jacobian is computed by irurueta-geometry
     * `Quaternion.toRotationVector(result, jacobian)`, which allocates several small matrices per
     * call, so call it at display rate rather than per sample.
     *
     * @param result array of at least 3 elements where the margins will be stored. It is left
     * untouched when this method returns false.
     * @return true if result was stored, false if [estimateCovariances] is false or no attitude
     * has been estimated yet.
     * @throws IllegalArgumentException if result has less than 3 elements.
     */
    @Throws(IllegalArgumentException::class)
    fun getRotationVectorErrorMargins(result: DoubleArray): Boolean {
        require(result.size >= 3)
        if (!estimateCovariances) {
            return false
        }
        return synchronized(lock) {
            if (processor.getAttitudeErrorCovariance(scratchCovariance)) {
                scratchCovariance.getRotationVectorMargins(cachedErrorMarginFactor, result)
                true
            } else {
                false
            }
        }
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

        reset()
        running = absoluteCollector?.start(startTimestamp)
            ?: relativeCollector?.start(startTimestamp) ?: false
        return running
    }

    /**
     * Stops this estimator.
     */
    fun stop() {
        absoluteCollector?.stop()
        relativeCollector?.stop()
        reset()
        running = false
    }

    /**
     * Resets estimator state.
     */
    private fun reset() {
        synchronized(lock) { processor.reset() }
    }

    /**
     * Notifies the accuracy reported by a collector.
     *
     * @param type sensor that has changed its accuracy.
     * @param accuracy new accuracy.
     */
    private fun notifyAccuracy(type: SensorType, accuracy: SensorAccuracy?) {
        accuracyChangedListener?.onAccuracyChanged(this, type, accuracy)
    }

    /**
     * Copies the attitude estimated by the processor and notifies it.
     *
     * @param timestamp timestamp of the processed measurement.
     */
    private fun onProcessed(timestamp: Long) {
        processor.bodyAttitude.copyTo(attitude)
        postProcessAttitudeAndNotify(timestamp)
    }

    /**
     * Processes current attitude and computes (if needed) a coordinate transformation, Euler
     * angles or covariance.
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
        val eulerAngles = processor.eulerAngles
        if (eulerAngles != null) {
            roll = eulerAngles[0]
            pitch = eulerAngles[1]
            yaw = eulerAngles[2]
        } else {
            roll = null
            pitch = null
            yaw = null
        }

        val nedQuaternionCov = processor.nedAttitudeCovariance
        if (nedQuaternionCov != null) {
            quaternionCovariance.copyFrom(nedQuaternionCov)
        }

        val eulerAnglesCov = processor.eulerAnglesCovariance
        if (eulerAnglesCov != null) {
            eulerAnglesCovariance.copyFrom(eulerAnglesCov)
        }

        //notify
        attitudeAvailableListener?.onAttitudeAvailable(
            this,
            attitude,
            timestamp,
            roll,
            pitch,
            yaw,
            c,
            if (nedQuaternionCov != null) quaternionCovariance else null,
            if (eulerAnglesCov != null) eulerAnglesCovariance else null,
            processor.bg,
            processor.ba
        )
    }

    /** Factory that builds an estimator from a calibration result. */
    companion object {
        /**
         * Creates an estimator using a calibration result.
         *
         * The result is set as [calibration] (so raw samples are corrected) and, when it carries a
         * [CalibrationResult.noise] profile, the noise values of the filter are derived from it
         * ([com.irurueta.android.navigation.inertial.calibration.noise.SensorNoiseProfile.toKalmanNoiseParameters]).
         * A noise value that is given explicitly always wins over the one of the profile. When the
         * result has no noise profile, or a value of it is missing, the processor defaults are used.
         * When the accelerometer or magnetometer noise comes from the PSD of the profile, the
         * innovation gate of that sensor uses the white noise of one sample at the actual sample
         * rate ([KalmanAbsoluteAttitudeProcessor.isAccelerometerNoiseMeasured] and
         * [KalmanAbsoluteAttitudeProcessor.isMagnetometerNoiseMeasured]).
         *
         * @param context Android context.
         * @param calibration calibration result to apply.
         * @param location Current device location.
         * @param sensorDelay Delay of sensors between samples.
         * @param useMagnetometer true to use the magnetometer (absolute attitude).
         * @param accelerometerSensorType accelerometer sensor type.
         * @param gyroscopeSensorType gyroscope sensor type.
         * @param magnetometerSensorType magnetometer sensor type.
         * @param estimateCoordinateTransformation true to estimate coordinate transformation.
         * @param estimateEulerAngles true to estimate euler angles.
         * @param estimateCovariances true to estimate covariances.
         * @param gyroscopeNoisePsd explicit gyroscope noise PSD, or null to take it from the profile.
         * @param accelerometerNoiseStandardDeviation explicit accelerometer standard deviation in
         * m/s^2, or null to take it from the profile.
         * @param magnetometerNoiseStandardDeviation explicit magnetometer standard deviation in
         * Teslas for one sample at 50 Hz, or null to take it from the profile.
         * @param gyroscopeBiasNoisePsd PSD of the gyroscope bias random walk.
         * @param accelerometerBiasNoisePsd PSD of the accelerometer bias random walk.
         * @param attitudeAvailableListener listener to notify new attitudes.
         * @param accuracyChangedListener listener to notify accuracy changes.
         * @return a new estimator with the calibration applied.
         */
        fun fromCalibration(
            context: Context,
            calibration: CalibrationResult,
            location: Location? = null,
            sensorDelay: SensorDelay = SensorDelay.GAME,
            useMagnetometer: Boolean = true,
            accelerometerSensorType: AccelerometerSensorType =
                AccelerometerSensorType.ACCELEROMETER_UNCALIBRATED,
            gyroscopeSensorType: GyroscopeSensorType = GyroscopeSensorType.GYROSCOPE_UNCALIBRATED,
            magnetometerSensorType: MagnetometerSensorType =
                MagnetometerSensorType.MAGNETOMETER_UNCALIBRATED,
            estimateCoordinateTransformation: Boolean = false,
            estimateEulerAngles: Boolean = true,
            estimateCovariances: Boolean = true,
            gyroscopeNoisePsd: Double? = null,
            accelerometerNoiseStandardDeviation: Double? = null,
            magnetometerNoiseStandardDeviation: Double? = null,
            gyroscopeBiasNoisePsd: Double =
                KalmanAbsoluteAttitudeProcessor.DEFAULT_GYROSCOPE_BIAS_NOISE_PSD,
            accelerometerBiasNoisePsd: Double =
                KalmanAbsoluteAttitudeProcessor.DEFAULT_ACCELEROMETER_BIAS_NOISE_PSD,
            attitudeAvailableListener: OnAttitudeAvailableListener? = null,
            accuracyChangedListener: OnAccuracyChangedListener? = null
        ): KalmanAbsoluteAttitudeEstimator {
            val noise = (calibration.noise ?: SensorNoiseProfile()).toKalmanNoiseParameters()
            val estimator = KalmanAbsoluteAttitudeEstimator(
                context,
                location,
                sensorDelay,
                useMagnetometer,
                accelerometerSensorType,
                gyroscopeSensorType,
                magnetometerSensorType,
                estimateCoordinateTransformation,
                estimateEulerAngles,
                estimateCovariances,
                gyroscopeNoisePsd ?: noise.gyroscopeNoisePsd,
                accelerometerNoiseStandardDeviation ?: noise.accelerometerNoiseStandardDeviation,
                magnetometerNoiseStandardDeviation ?: noise.magnetometerNoiseStandardDeviation,
                gyroscopeBiasNoisePsd,
                accelerometerBiasNoisePsd,
                attitudeAvailableListener,
                accuracyChangedListener
            )
            // the noise of the filter is the measured white noise only if it comes from a PSD
            estimator.processor.isAccelerometerNoiseMeasured =
                accelerometerNoiseStandardDeviation == null &&
                        isValidPsd(calibration.noise?.accelerometerPsd)
            estimator.processor.isMagnetometerNoiseMeasured =
                magnetometerNoiseStandardDeviation == null &&
                        isValidPsd(calibration.noise?.magnetometerPsd)
            estimator.calibration = calibration
            return estimator
        }

        /**
         * Indicates whether a PSD of a noise profile was measured.
         *
         * @param psd PSD to check, or null.
         * @return true if it is finite and positive.
         */
        private fun isValidPsd(psd: Double?): Boolean =
            psd != null && psd.isFinite() && psd > 0.0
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
         * @param estimator estimator that raised this event.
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
         * @param quaternionCovariance covariance of estimated quaternion attitude expressed as a
         * 4x4 matrix. Only available if [estimateCovariances] is true.
         * @param eulerAnglesCovariance covariance of estimated Euler angles corresponding to
         * current attitude in NED coordinates, as a 3x3 matrix. Only available if
         * [estimateEulerAngles] and [estimateCovariances] are true.
         * @param gyroscopeBias estimated gyroscope bias expressed in radians per second (rad/s) as
         * a 3x1 column matrix. It is owned by the estimator, copy it to keep it.
         * @param accelerometerBias estimated accelerometer bias expressed in meters per squared
         * second (m/s^2) as a 3x1 column matrix. It is owned by the estimator, copy it to keep it.
         */
        fun onAttitudeAvailable(
            estimator: KalmanAbsoluteAttitudeEstimator,
            attitude: Quaternion,
            timestamp: Long,
            roll: Double?,
            pitch: Double?,
            yaw: Double?,
            coordinateTransformation: CoordinateTransformation?,
            quaternionCovariance: Matrix?,
            eulerAnglesCovariance: Matrix?,
            gyroscopeBias: Matrix,
            accelerometerBias: Matrix
        )
    }

    /**
     * Interface to notify when sensor (accelerometer, gyroscope or, when [useMagnetometer] is
     * true, magnetometer) accuracy changes.
     * It is called on the background thread of the sensor collector that drives the estimator,
     * not on the main thread.
     *
     * @see "Attitude estimators" page (attitude-estimators.adoc) of the documentation site.
     */
    fun interface OnAccuracyChangedListener {
        /**
         * Called when accuracy changes.
         *
         * @param estimator estimator that raised this event.
         * @param sensorType sensor that has changed its accuracy.
         * @param accuracy new accuracy.
         */
        fun onAccuracyChanged(
            estimator: KalmanAbsoluteAttitudeEstimator,
            sensorType: SensorType,
            accuracy: SensorAccuracy?
        )
    }
}