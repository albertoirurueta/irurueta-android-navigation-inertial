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

package com.irurueta.android.navigation.inertial.processors.pose.zupt

import android.location.Location
import com.irurueta.android.navigation.inertial.calibration.noise.AccelerometerNoiseEstimator
import com.irurueta.android.navigation.inertial.calibration.noise.GravityNormEstimator
import com.irurueta.android.navigation.inertial.calibration.noise.GyroscopeNoiseEstimator

/**
 * Settings of a [StationarityDetector].
 *
 * The detector computes four statistics over a moving time window and divides each one by its
 * threshold. All thresholds are derived from the values of this class:
 *
 * | Test | Statistic | Enter threshold |
 * |---|---|---|
 * | specific force magnitude | `| mean|f| − g |` | [gravityTolerance] |
 * | accelerometer variance | mean per-axis variance of `f` | `kA σa²` |
 * | gyroscope mean | `| mean(ω) |` | `kM σg + ` [gyroscopeBiasTolerance] |
 * | gyroscope variance | mean per-axis variance of `ω` | `kG σg² + t²` |
 *
 * where `σa` is [accelerometerNoiseStandardDeviation], `σg` is [gyroscopeNoiseStandardDeviation],
 * `kA` is [accelerometerVarianceFactor], `kM` is [gyroscopeMeanFactor], `kG` is
 * [gyroscopeVarianceFactor] and `t` is [gyroscopeTremorTolerance]. The detector enters the
 * stationary state when every statistic has stayed under its enter threshold for
 * [minimumDwellNanoseconds], and leaves it as soon as one statistic reaches its exit threshold,
 * which is the enter threshold multiplied by [hysteresisRatio].
 *
 * Noise values are standard deviations **per axis and per sample**, at the rate the sensor is
 * sampled. They should come from a noise estimation made with the device at rest
 * ([fromNoise], [fromEstimators]). When nothing was measured the defaults are used; they are
 * the noise of a current consumer phone IMU (an accelerometer noise density of about
 * 150 µg/√Hz and a gyroscope noise density of about 0.005 °/s/√Hz over a 100 Hz bandwidth give
 * about 0.015 m/s² and 0.001 rad/s). With the default variance factors a device whose noise is
 * up to twice as large is still detected at rest. With values that are too large slow motion is
 * taken as rest; with values that are too small rest is never detected.
 *
 * Two thresholds have a term that is not sensor noise, because the quantity it covers does not
 * come from the sensor: [gyroscopeBiasTolerance] (an uncompensated gyroscope bias looks like a
 * steady rotation) and [gyroscopeTremorTolerance] (a device held still in a hand keeps wobbling
 * about its own position). Both are kept when the noise is measured.
 *
 * @property location current device location, used only to compute the expected gravity norm `g`
 * with the WGS84 gravity model. If null, standard gravity ([DEFAULT_GRAVITY_NORM]) is used.
 * Ignored when [gravityNorm] is provided.
 * @property gravityNorm measured gravity norm, in m/s² (for instance from a
 * [GravityNormEstimator]). If null, gravity is obtained from [location]. Must be positive and
 * finite when provided.
 * @property windowNanoseconds length of the moving window on which the statistics are computed,
 * in nanoseconds. It is a time, not a number of samples, so the detector behaves the same at any
 * sensor rate. The default is 0.5 s (Groves §15.3.1). Must be positive. The window must hold at
 * least two samples spanning 80 % of its length before anything is detected, so the sensor rate
 * must be above `10 / window` (20 Hz for the default).
 * @property gravityTolerance enter threshold of `| mean|f| − g |`, in m/s². It has to absorb the
 * accelerometer bias and scale-factor error and the error of `g`, which do not average out, so it
 * is not a multiple of the noise. Must be positive.
 * @property accelerometerNoiseStandardDeviation accelerometer noise `σa`: standard deviation per
 * axis and per sample, in m/s². Must be positive.
 * @property gyroscopeNoiseStandardDeviation gyroscope noise `σg`: standard deviation per axis and
 * per sample, in rad/s. Must be positive.
 * @property accelerometerVarianceFactor factor `kA` applied to `σa²` to get the enter threshold
 * of the accelerometer variance. Must be greater than 1, as the variance at rest equals `σa²`.
 * @property gyroscopeMeanFactor factor `kM` applied to `σg` in the enter threshold of the
 * gyroscope mean. Must be positive.
 * @property gyroscopeVarianceFactor factor `kG` applied to `σg²` to get the enter threshold of
 * the gyroscope variance. Must be greater than 1, as the variance at rest equals `σg²`.
 * @property gyroscopeBiasTolerance largest norm of the gyroscope bias that may remain in the
 * measurements given to the detector, in rad/s. It is added to the enter threshold of the
 * gyroscope mean, because a bias is indistinguishable from a slow steady rotation: rotations
 * slower than the resulting threshold are not detected. The default (0.02 rad/s, about 1.1 °/s)
 * covers an uncompensated consumer-grade gyroscope; use a smaller value when the bias is
 * compensated. Must not be negative.
 * @property gyroscopeTremorTolerance largest standard deviation per axis of an oscillating
 * angular rate (the tremor of the hand that holds the device) that still counts as rest, in
 * rad/s. Its square is added to the enter threshold of the gyroscope variance. Groves §15.3.3
 * notes that the residual rotation of a hand-held device at rest exceeds the gyroscope errors: a
 * threshold made only of sensor noise never reports a hand-held device as stationary. A device
 * that only wobbles about a fixed point has no velocity, so accepting the wobble does not make a
 * zero-velocity update wrong; a device that is carried along is still rejected by the two
 * accelerometer tests and a steady rotation by the gyroscope mean test, which this value does not
 * change. The default (0.1 rad/s, about 5.7 °/s) accepts a wobble of 0.2° at 5 Hz. Use 0 to
 * accept only a device that lies still (the threshold is then `kG σg²`). Must not be negative.
 * @property hysteresisRatio ratio between exit and enter thresholds. Must be 1 or greater; 1
 * disables hysteresis.
 * @property minimumDwellNanoseconds time during which every test must pass without interruption
 * before the stationary state is entered, in nanoseconds. Must not be negative.
 * @throws IllegalArgumentException if any value is out of the range stated above.
 * @see StationarityDetector
 * @see "Stationarity detection and zero updates" page (stationarity-zero-updates.adoc, section
 * "Settings and their effect") of the documentation site.
 */
data class StationarityDetectorSettings(
    val location: Location? = null,
    val gravityNorm: Double? = null,
    val windowNanoseconds: Long = DEFAULT_WINDOW_NANOSECONDS,
    val gravityTolerance: Double = DEFAULT_GRAVITY_TOLERANCE,
    val accelerometerNoiseStandardDeviation: Double =
        DEFAULT_ACCELEROMETER_NOISE_STANDARD_DEVIATION,
    val gyroscopeNoiseStandardDeviation: Double = DEFAULT_GYROSCOPE_NOISE_STANDARD_DEVIATION,
    val accelerometerVarianceFactor: Double = DEFAULT_ACCELEROMETER_VARIANCE_FACTOR,
    val gyroscopeMeanFactor: Double = DEFAULT_GYROSCOPE_MEAN_FACTOR,
    val gyroscopeVarianceFactor: Double = DEFAULT_GYROSCOPE_VARIANCE_FACTOR,
    val gyroscopeBiasTolerance: Double = DEFAULT_GYROSCOPE_BIAS_TOLERANCE,
    val gyroscopeTremorTolerance: Double = DEFAULT_GYROSCOPE_TREMOR_TOLERANCE,
    val hysteresisRatio: Double = DEFAULT_HYSTERESIS_RATIO,
    val minimumDwellNanoseconds: Long = DEFAULT_MINIMUM_DWELL_NANOSECONDS
) {
    init {
        require(gravityNorm == null || (gravityNorm.isFinite() && gravityNorm > 0.0)) {
            "gravityNorm must be positive and finite"
        }
        require(windowNanoseconds > 0L) { "windowNanoseconds must be positive" }
        require(gravityTolerance.isFinite() && gravityTolerance > 0.0) {
            "gravityTolerance must be positive and finite"
        }
        require(
            accelerometerNoiseStandardDeviation.isFinite() &&
                    accelerometerNoiseStandardDeviation > 0.0
        ) { "accelerometerNoiseStandardDeviation must be positive and finite" }
        require(
            gyroscopeNoiseStandardDeviation.isFinite() && gyroscopeNoiseStandardDeviation > 0.0
        ) { "gyroscopeNoiseStandardDeviation must be positive and finite" }
        require(accelerometerVarianceFactor.isFinite() && accelerometerVarianceFactor > 1.0) {
            "accelerometerVarianceFactor must be greater than 1 and finite"
        }
        require(gyroscopeMeanFactor.isFinite() && gyroscopeMeanFactor > 0.0) {
            "gyroscopeMeanFactor must be positive and finite"
        }
        require(gyroscopeVarianceFactor.isFinite() && gyroscopeVarianceFactor > 1.0) {
            "gyroscopeVarianceFactor must be greater than 1 and finite"
        }
        require(gyroscopeBiasTolerance.isFinite() && gyroscopeBiasTolerance >= 0.0) {
            "gyroscopeBiasTolerance must not be negative and must be finite"
        }
        require(gyroscopeTremorTolerance.isFinite() && gyroscopeTremorTolerance >= 0.0) {
            "gyroscopeTremorTolerance must not be negative and must be finite"
        }
        require(hysteresisRatio.isFinite() && hysteresisRatio >= 1.0) {
            "hysteresisRatio must be 1 or greater and finite"
        }
        require(minimumDwellNanoseconds >= 0L) { "minimumDwellNanoseconds must not be negative" }
    }

    /**
     * Default values of every setting, used by the primary constructor when a value is not given,
     * and the factories that build settings from noise measured with the device at rest.
     */
    companion object {
        /**
         * Default window length: 0.5 s, the value Groves §15.3.1 gives for body-mounted sensors.
         */
        const val DEFAULT_WINDOW_NANOSECONDS = 500_000_000L

        /**
         * Default tolerance of the specific force magnitude, in m/s². It has to cover the
         * accelerometer bias along gravity, which the detector does not remove: an uncalibrated
         * phone accelerometer can be a few tenths of m/s² off, and with a smaller tolerance such
         * a device would never be reported at rest and the filter would never correct anything.
         * It also covers a 0.2 % scale-factor error (0.02 m/s²) and the variation of gravity
         * over the Earth surface with respect to standard gravity when no location is given (up
         * to 0.03 m/s²).
         *
         * The price is small: a horizontal acceleration `a` changes the magnitude only by about
         * `a² / (2 g)`, so this test never saw accelerations below 2 m/s² and now misses those
         * below 3 m/s²; motion is caught by the variance tests. Like every default here it is an
         * order of magnitude that has not been validated on a device.
         */
        const val DEFAULT_GRAVITY_TOLERANCE = 0.5

        /**
         * Default accelerometer noise standard deviation per axis and per sample, in m/s²:
         * typical of a current consumer phone accelerometer (about 150 µg/√Hz over 100 Hz).
         */
        const val DEFAULT_ACCELEROMETER_NOISE_STANDARD_DEVIATION = 0.015

        /**
         * Default gyroscope noise standard deviation per axis and per sample, in rad/s: typical
         * of a current consumer phone gyroscope (about 0.005 °/s/√Hz over 100 Hz).
         */
        const val DEFAULT_GYROSCOPE_NOISE_STANDARD_DEVIATION = 0.001

        /**
         * Default factor `kA` of the accelerometer variance test (a standard deviation of twice
         * the noise).
         */
        const val DEFAULT_ACCELEROMETER_VARIANCE_FACTOR = 4.0

        /**
         * Default factor `kM` of the gyroscope mean test.
         */
        const val DEFAULT_GYROSCOPE_MEAN_FACTOR = 3.0

        /**
         * Default factor `kG` of the gyroscope variance test (a standard deviation of twice the
         * noise).
         */
        const val DEFAULT_GYROSCOPE_VARIANCE_FACTOR = 4.0

        /**
         * Default gyroscope bias tolerance, in rad/s (about 1.1 °/s): the norm of a
         * consumer-grade bias of 0.5 °/s on each axis is 0.015 rad/s.
         */
        const val DEFAULT_GYROSCOPE_BIAS_TOLERANCE = 0.02

        /**
         * Default gyroscope tremor tolerance, in rad/s (about 5.7 °/s): standard deviation per
         * axis of the angular rate of a device that wobbles while it is held still in a hand. A
         * wobble of 0.2° at 5 Hz, the hand-held scenario of the simulation tests, has an angular
         * rate of 0.11 rad/s in amplitude, that is 0.08 rad/s in standard deviation. The value
         * comes from that simulation and has not been validated on a device.
         */
        const val DEFAULT_GYROSCOPE_TREMOR_TOLERANCE = 0.1

        /**
         * Default ratio between exit and enter thresholds.
         */
        const val DEFAULT_HYSTERESIS_RATIO = 2.0

        /**
         * Default minimum dwell time: 0.25 s.
         */
        const val DEFAULT_MINIMUM_DWELL_NANOSECONDS = 250_000_000L

        /**
         * Standard gravity, in m/s², used when neither a location nor a measured gravity norm is
         * available.
         */
        const val DEFAULT_GRAVITY_NORM = 9.80665

        /**
         * Builds settings from noise values measured with the device at rest.
         *
         * A noise value that is null, not finite or not positive (an estimation that did not
         * complete, or an ideal sensor) is replaced by its default, so the thresholds never
         * collapse to zero. The same applies to [gravityNorm], which falls back to the gravity
         * model at [location].
         *
         * @param accelerometerNoiseStandardDeviation measured accelerometer noise standard
         * deviation per axis, in m/s², or null if not measured.
         * @param gyroscopeNoiseStandardDeviation measured gyroscope noise standard deviation per
         * axis, in rad/s, or null if not measured.
         * @param gravityNorm measured gravity norm in m/s², or null if not measured.
         * @param location current device location, or null if unknown.
         * @param base settings from which every other value is taken.
         * @return settings whose noise and gravity values are the measured ones.
         */
        fun fromNoise(
            accelerometerNoiseStandardDeviation: Double?,
            gyroscopeNoiseStandardDeviation: Double?,
            gravityNorm: Double? = null,
            location: Location? = null,
            base: StationarityDetectorSettings = StationarityDetectorSettings()
        ): StationarityDetectorSettings = base.copy(
            location = location ?: base.location,
            gravityNorm = positiveOrNull(gravityNorm) ?: base.gravityNorm,
            accelerometerNoiseStandardDeviation =
                positiveOrNull(accelerometerNoiseStandardDeviation)
                    ?: base.accelerometerNoiseStandardDeviation,
            gyroscopeNoiseStandardDeviation = positiveOrNull(gyroscopeNoiseStandardDeviation)
                ?: base.gyroscopeNoiseStandardDeviation
        )

        /**
         * Builds settings from the results of the noise estimators of `calibration/noise`, which
         * must have been run with the device at rest and at the sensor delay later used with the
         * detector, as the noise per sample depends on the sampling rate.
         *
         * The noise of each sensor is the average of the standard deviations of its three axes
         * (`averageStandardDeviation`) and the gravity norm is the average norm of the gravity
         * sensor. An estimator that is null or has no result available leaves the value of
         * [base] (see [fromNoise]).
         *
         * @param accelerometerNoiseEstimator accelerometer noise estimator, or null.
         * @param gyroscopeNoiseEstimator gyroscope noise estimator, or null.
         * @param gravityNormEstimator gravity norm estimator, or null.
         * @param location current device location, or null if unknown.
         * @param base settings from which every other value is taken.
         * @return settings whose noise and gravity values are the estimated ones.
         */
        fun fromEstimators(
            accelerometerNoiseEstimator: AccelerometerNoiseEstimator?,
            gyroscopeNoiseEstimator: GyroscopeNoiseEstimator?,
            gravityNormEstimator: GravityNormEstimator? = null,
            location: Location? = null,
            base: StationarityDetectorSettings = StationarityDetectorSettings()
        ): StationarityDetectorSettings = fromNoise(
            accelerometerNoiseEstimator?.averageStandardDeviation,
            gyroscopeNoiseEstimator?.averageStandardDeviation,
            gravityNormEstimator?.averageNorm,
            location,
            base
        )

        /**
         * Returns the value if it is finite and positive.
         *
         * @param value value to check.
         * @return [value], or null if it is null, not finite or not positive.
         */
        private fun positiveOrNull(value: Double?): Double? =
            if (value != null && value.isFinite() && value > 0.0) value else null
    }
}
