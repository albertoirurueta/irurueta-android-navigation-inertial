/*
 * Copyright (C) 2025 Alberto Irurueta Carro (alberto@irurueta.com)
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

package com.irurueta.android.navigation.inertial.calibration.noise

import com.irurueta.android.navigation.inertial.processors.attitude.KalmanAbsoluteAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.attitude.kalman.KalmanAccelerometerCorrector
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.processors.pose.zupt.StationarityDetectorSettings
import kotlin.math.sqrt

/**
 * Noise levels of the accelerometer, gyroscope and magnetometer measured with the device at rest,
 * ready to be applied to the filters that need them.
 *
 * Each sensor has two representations of the same measurement:
 * - the standard deviation `σ` of the noise of **one sample**, in SI units (m/s², rad/s, T). It
 *   depends on the sampling rate, so it must be measured at the sensor delay later used.
 * - the white-noise power spectral density `S = σ² τ_i` (Groves eq. 14.83, with `τ_i` the interval
 *   between samples), in unit² · s (m²/s³, rad²/s, T² · s), which does not depend on the rate.
 *
 * Every value is optional: a null, not finite or not positive value means "not measured" and the
 * conversions keep the default of the target. Noise measured at rest excludes vibration and hand
 * tremor, which can increase the effective noise (Groves §14.2.6); enlarge the converted settings
 * if the filter turns out to be overconfident.
 *
 * @property accelerometerStandardDeviation accelerometer noise standard deviation per sample, in
 * m/s², or null if not measured.
 * @property gyroscopeStandardDeviation gyroscope noise standard deviation per sample, in rad/s, or
 * null if not measured.
 * @property magnetometerStandardDeviation magnetometer noise standard deviation per sample, in
 * tesla, or null if not measured.
 * @property accelerometerPsd accelerometer noise PSD, in m²/s³, or null if not measured.
 * @property gyroscopePsd gyroscope noise PSD, in rad²/s, or null if not measured.
 * @property magnetometerPsd magnetometer noise PSD, in T² · s, or null if not measured.
 * @see "Noise estimation" page (noise-estimation.adoc, section "SensorNoiseProfile") of the
 * documentation site.
 * @see "Applying a calibration" page (calibration-application.adoc, section "Noise profile") of the
 * documentation site.
 */
data class SensorNoiseProfile(
    val accelerometerStandardDeviation: Double? = null,
    val gyroscopeStandardDeviation: Double? = null,
    val magnetometerStandardDeviation: Double? = null,
    val accelerometerPsd: Double? = null,
    val gyroscopePsd: Double? = null,
    val magnetometerPsd: Double? = null
) {

    /**
     * Builds [PoseFilterSettings] whose white-noise PSDs are the measured ones.
     *
     * [PoseFilterSettings.accelerometerNoisePsd] and [PoseFilterSettings.gyroscopeNoisePsd] use
     * `S = σ² τ_i`, which is what [accelerometerPsd] and [gyroscopePsd] hold, so they are copied
     * without conversion. A missing or invalid PSD keeps the value of [base].
     *
     * @param base settings that provide every other value. Defaults to the consumer-grade defaults.
     * @return a copy of [base] with the measured noise PSDs.
     */
    fun toPoseFilterSettings(base: PoseFilterSettings = PoseFilterSettings()): PoseFilterSettings =
        base.copy(
            accelerometerNoisePsd = validOrNull(accelerometerPsd) ?: base.accelerometerNoisePsd,
            gyroscopeNoisePsd = validOrNull(gyroscopePsd) ?: base.gyroscopeNoisePsd
        )

    /**
     * Builds [StationarityDetectorSettings] whose per-axis noise is the measured one.
     *
     * The detector thresholds use the noise standard deviation of **one sample**
     * ([accelerometerStandardDeviation], [gyroscopeStandardDeviation]); PSDs are not converted
     * because that would need the sampling interval. A missing or invalid value keeps the value of
     * [base]. See [StationarityDetectorSettings.fromNoise].
     *
     * @param base settings that provide every other value. Defaults to the consumer-grade defaults.
     * @return settings with the measured noise.
     */
    fun toStationarityDetectorSettings(
        base: StationarityDetectorSettings = StationarityDetectorSettings()
    ): StationarityDetectorSettings = StationarityDetectorSettings.fromNoise(
        accelerometerStandardDeviation,
        gyroscopeStandardDeviation,
        base = base
    )

    /**
     * Builds the noise parameters of the Kalman attitude filters.
     *
     * The gyroscope noise is a PSD (rad²/s).
     *
     * The accelerometer (m/s²) and magnetometer (tesla) noises are the standard deviation of one
     * sample at the reference rate of [KalmanAbsoluteAttitudeProcessor] (50 Hz), because the
     * processor scales them with the sample rate. They are derived from the PSD,
     * `σ = sqrt(S / Δt_ref)` with `Δt_ref = 0.02 s`, so that they do not depend on the rate at
     * which the noise was measured. Without a valid [accelerometerPsd] or [magnetometerPsd], the
     * respective standard deviation is used as it is, which is only right if it was measured at
     * 50 Hz.
     *
     * A missing or invalid value is replaced by the processor default.
     *
     * @return the Kalman noise parameters.
     */
    fun toKalmanNoiseParameters(): KalmanNoiseParameters = KalmanNoiseParameters(
        gyroscopeNoisePsd = validOrNull(gyroscopePsd)
            ?: KalmanAbsoluteAttitudeProcessor.DEFAULT_GYROSCOPE_NOISE_PSD,
        accelerometerNoiseStandardDeviation = validOrNull(accelerometerPsd)
            ?.let { sqrt(it / KalmanAccelerometerCorrector.REFERENCE_TIME_INTERVAL_SECONDS) }
            ?: validOrNull(accelerometerStandardDeviation)
            ?: KalmanAbsoluteAttitudeProcessor.DEFAULT_ACCELEROMETER_NOISE_STANDARD_DEVIATION,
        magnetometerNoiseStandardDeviation = validOrNull(magnetometerPsd)
            ?.let { sqrt(it / KalmanAccelerometerCorrector.REFERENCE_TIME_INTERVAL_SECONDS) }
            ?: validOrNull(magnetometerStandardDeviation)
            ?: KalmanAbsoluteAttitudeProcessor.DEFAULT_MAGNETOMETER_NOISE_STANDARD_DEVIATION
    )

    /** Factory that builds a profile from noise estimators, and its helpers. */
    companion object {

        /**
         * Builds a profile from completed noise estimations made with the device at rest.
         *
         * For each sensor the standard deviation is `averageStandardDeviation` (mean of the three
         * axes) and the PSD is `averageNoisePsd`. An estimator that is null, has no result
         * available or whose result is unreliable is ignored, leaving its values null.
         *
         * @param accelerometerNoiseEstimator accelerometer noise estimator, or null.
         * @param gyroscopeNoiseEstimator gyroscope noise estimator, or null.
         * @param magnetometerNoiseEstimator magnetometer noise estimator, or null.
         * @return the measured noise profile.
         */
        fun fromEstimators(
            accelerometerNoiseEstimator: AccumulatedTriadEstimator<*, *, *, *, *, *, *>? = null,
            gyroscopeNoiseEstimator: AccumulatedTriadEstimator<*, *, *, *, *, *, *>? = null,
            magnetometerNoiseEstimator: AccumulatedTriadEstimator<*, *, *, *, *, *, *>? = null
        ): SensorNoiseProfile = SensorNoiseProfile(
            accelerometerStandardDeviation = finished(accelerometerNoiseEstimator)
                ?.averageStandardDeviation,
            gyroscopeStandardDeviation = finished(gyroscopeNoiseEstimator)
                ?.averageStandardDeviation,
            magnetometerStandardDeviation = finished(magnetometerNoiseEstimator)
                ?.averageStandardDeviation,
            accelerometerPsd = finished(accelerometerNoiseEstimator)?.averageNoisePsd,
            gyroscopePsd = finished(gyroscopeNoiseEstimator)?.averageNoisePsd,
            magnetometerPsd = finished(magnetometerNoiseEstimator)?.averageNoisePsd
        )

        /**
         * Indicates whether a PSD of a noise profile was measured.
         *
         * @param psd PSD to check, or null.
         * @return true if it is finite and positive.
         */
        internal fun isValidPsd(psd: Double?): Boolean = validOrNull(psd) != null

        /**
         * Returns the estimator if it has a reliable result.
         *
         * @param estimator estimator to check, or null.
         * @return [estimator] or null if it is null, has no result or the result is unreliable.
         */
        private fun finished(
            estimator: AccumulatedTriadEstimator<*, *, *, *, *, *, *>?
        ): AccumulatedTriadEstimator<*, *, *, *, *, *, *>? =
            estimator?.takeIf { it.resultAvailable && !it.resultUnreliable }

        /**
         * Returns the value if it is finite and positive.
         *
         * @param value value to check.
         * @return [value], or null if it is null, not finite or not positive.
         */
        private fun validOrNull(value: Double?): Double? =
            if (value != null && value.isFinite() && value > 0.0) value else null
    }

    /**
     * Noise parameters of the Kalman attitude filters.
     *
     * @property gyroscopeNoisePsd gyroscope noise PSD, in rad²/s.
     * @property accelerometerNoiseStandardDeviation accelerometer noise standard deviation of one
     * sample at 50 Hz, in m/s².
     * @property magnetometerNoiseStandardDeviation magnetometer noise standard deviation of one
     * sample at 50 Hz, in tesla.
     */
    data class KalmanNoiseParameters(
        val gyroscopeNoisePsd: Double,
        val accelerometerNoiseStandardDeviation: Double,
        val magnetometerNoiseStandardDeviation: Double
    )
}
