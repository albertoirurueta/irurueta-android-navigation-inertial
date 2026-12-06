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

import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.toNEDPosition
import com.irurueta.navigation.frames.NEDPosition
import com.irurueta.navigation.inertial.NEDGravity
import com.irurueta.navigation.inertial.estimators.NEDGravityEstimator
import kotlin.math.abs
import kotlin.math.max
import kotlin.math.sqrt

/**
 * Detects whether the device is stationary from accelerometer and gyroscope measurements, so that
 * zero-velocity updates are only applied at rest.
 *
 * ## Statistics
 *
 * Every sample is stored in a moving window that holds the last
 * [StationarityDetectorSettings.windowNanoseconds] of data (a time, 0.5 s by default as in
 * Groves §15.3.1, so the number of samples follows the sensor rate). With `N` samples of specific
 * force `f_i` (m/s²) and angular rate `ω_i` (rad/s) in the window, four statistics are computed:
 *
 * 1. **Specific force magnitude**: `e_f = | (1/N) Σ |f_i| − g |`. At rest the accelerometer
 *    measures only the reaction to gravity, so the mean magnitude equals `g`. This is the test
 *    quantity of Groves §15.3.1.
 * 2. **Accelerometer variance**: `s²_f = (1/(3N)) Σ |f_i − mean(f)|²`, the average of the
 *    variances of the three axes. At rest it equals the sensor noise variance `σa²`; vibration
 *    and changing accelerations raise it.
 * 3. **Gyroscope mean**: `m_ω = | (1/N) Σ ω_i |`, the magnitude of the mean angular rate vector.
 *    It detects a steady rotation, which has no variance and does not change the specific force
 *    magnitude when the device turns about a fixed point. Averaging the vector before taking its
 *    magnitude makes the noise shrink as `σg √(3/N)`, so the statistic does not depend on the
 *    sensor rate.
 * 4. **Gyroscope variance**: `s²_ω = (1/(3N)) Σ |ω_i − mean(ω)|²`. It detects oscillating
 *    rotations, whose mean is zero. Its threshold has a term for the tremor of a hand, so that a
 *    device held still is not rejected (see below).
 *
 * All four are norms or traces, so they do not depend on the frame (device ENU or NED) in which
 * the measurements are expressed, nor on the attitude of the device.
 *
 * ## Decision
 *
 * Each statistic is divided by its enter threshold (see [StationarityDetectorSettings]):
 *
 * `r = max( e_f / tol_g, s²_f / (kA σa²), m_ω / (kM σg + b_tol), s²_ω / (kG σg² + t²) )`
 *
 * `t` is [StationarityDetectorSettings.gyroscopeTremorTolerance]: the standard deviation of the
 * angular rate of a device that wobbles in the hand that holds it still. Groves §15.3.3 notes
 * that this residual rotation exceeds the gyroscope errors; without the term a hand-held device
 * is never stationary. A wobble about a fixed point has no velocity, so a zero-velocity update
 * remains right. Motion of the device as a whole is left to the two accelerometer tests.
 *
 * `r` is the worst margin ([worstRatio]): below 1 every test passes. The state follows a
 * hysteresis with a dwell time:
 *
 * - not stationary → stationary when `r < 1` has held without interruption for
 *   [StationarityDetectorSettings.minimumDwellNanoseconds];
 * - stationary → not stationary as soon as `r ≥ h`, with `h` the
 *   [StationarityDetectorSettings.hysteresisRatio].
 *
 * A statistic that hovers around its enter threshold therefore does not make the state chatter.
 *
 * ## Confidence
 *
 * The confidence is 0 while not stationary. While stationary it is a smooth function of the worst
 * margin, `c = 1 − S(r / h)` with the smoothstep `S(x) = 3x² − 2x³` clamped to `0 ≤ x ≤ 1`: it is
 * 1 for a perfect rest, 0.5 at `r = h/2` and reaches 0 with zero slope at the exit threshold, so
 * leaving the stationary state is continuous. A consumer of zero-velocity updates can use it to
 * increase the measurement noise as the residual motion grows (Groves §15.3.2).
 *
 * ## Validity
 *
 * Nothing is detected (confidence 0, not stationary) until the window holds at least two samples
 * spanning 80 % of its length, so starting, [reset], a gap in the data or enlarging the window
 * need that time to recover. A sample with a NaN or infinite value resets the detector and gives
 * 0. A sample whose timestamp equals the previous one is ignored, and a timestamp that goes back
 * restarts the detector.
 *
 * ## Limits
 *
 * - **Constant velocity cannot be detected.** An IMU measures specific force and angular rate,
 *   which are identical at rest and in uniform motion, so a device moving smoothly at constant
 *   speed is reported as stationary. A zero-velocity update applied then is wrong; only an
 *   external velocity reference can tell both cases apart.
 * - A horizontal acceleration `a` changes the specific force magnitude only by about `a² / 2g`,
 *   so slow smooth accelerations are caught only by the variance test, when they change within
 *   the window. Two cases are recorded as ignored tests: a 0.5 m move spread over 3 to 4 s
 *   (0.2 m/s² at most) is reported stationary in the middle of the motion, and a noise-free
 *   constant acceleration of 1 m/s² at a fixed attitude passes every test (it changes the
 *   magnitude by 0.05 m/s², under the default tolerance of 0.5 m/s²).
 * - Rotations slower than the gyroscope mean threshold, which includes
 *   [StationarityDetectorSettings.gyroscopeBiasTolerance], are not detected.
 * - A rotation that oscillates with a standard deviation under
 *   [StationarityDetectorSettings.gyroscopeTremorTolerance] is taken as rest. A hand that
 *   wobbles more than about 0.2° at 5 Hz is not: the gravity it tilts raises the accelerometer
 *   variance, and the part of the wobble left in the gyroscope mean adds to the bias.
 * - With the tremor tolerance a rotation that starts is noticed by the gyroscope mean test, not
 *   by the variance test: with the default settings a rotation of 0.1 rad/s ends the stationary
 *   state after 0.23 s (46 % of the window), a faster one proportionally sooner.
 * - Accelerometer bias and the error of `g` add directly to `e_f`; the gyroscope bias adds to
 *   `m_ω`. They lower the confidence and, beyond the tolerances, prevent detection.
 * - The thresholds and their defaults come from simulation only; none has been validated on a
 *   device. A real hand also translates, which raises the accelerometer variance and which the
 *   simulated tremor does not model.
 *
 * Reference: P. D. Groves, *Principles of GNSS, Inertial, and Multisensor Integrated Navigation
 * Systems*, 2nd ed., §15.3.1 (stationary-condition detection) and §15.3.2 (zero velocity update).
 *
 * This class is not thread-safe and allocates nothing per sample once the window is filled.
 *
 * @param settings detector settings: window length, thresholds, hysteresis and the gravity
 * reference. Defaults to the consumer-grade defaults of [StationarityDetectorSettings].
 * @see StationarityDetectorSettings
 * @see "Stationarity detection and zero updates" page (stationarity-zero-updates.adoc, section
 * "Stationarity detector") of the documentation site.
 */
class StationarityDetector(
    settings: StationarityDetectorSettings = StationarityDetectorSettings()
) {
    /**
     * Detector settings. New settings apply from the next sample and keep the samples already
     * in the window: a shorter window drops the oldest ones, a longer one needs to be filled
     * before anything is detected again.
     */
    var settings: StationarityDetectorSettings = settings
        set(value) {
            field = value
            expectedGravityNorm = computeGravityNorm(value)
        }

    /**
     * Expected gravity norm `g` in m/s²: the measured norm of the settings if any, else the WGS84
     * gravity model at the location of the settings if any, else standard gravity.
     */
    var expectedGravityNorm: Double = computeGravityNorm(settings)
        private set

    /**
     * Confidence between 0 and 1 that the device is stationary, as returned by the last call to
     * [process]. It is 0 whenever [isStationary] is false.
     */
    var confidence: Double = 0.0
        private set

    /**
     * Indicates whether the device is stationary after the last processed sample.
     */
    var isStationary: Boolean = false
        private set

    /**
     * Timestamp, in nanoseconds, of the sample from which every test has passed without
     * interruption in the current stationary period (the start of the dwell time), or null while
     * not stationary.
     */
    var stationarySinceNanos: Long? = null
        private set

    /**
     * Worst margin `r` of the last processed sample: the largest ratio between a statistic and
     * its enter threshold. NaN while the window is not valid.
     */
    var worstRatio: Double = Double.NaN
        private set

    /**
     * Statistic `e_f = | mean|f| − g |` of the current window, in m/s². NaN while the window is
     * not valid.
     */
    var specificForceMagnitudeError: Double = Double.NaN
        private set

    /**
     * Mean per-axis variance of the specific force in the current window, in (m/s²)². NaN while
     * the window is not valid.
     */
    var accelerometerVariance: Double = Double.NaN
        private set

    /**
     * Magnitude of the mean angular rate vector in the current window, in rad/s. NaN while the
     * window is not valid.
     */
    var gyroscopeMean: Double = Double.NaN
        private set

    /**
     * Mean per-axis variance of the angular rate in the current window, in (rad/s)². NaN while
     * the window is not valid.
     */
    var gyroscopeVariance: Double = Double.NaN
        private set

    /**
     * Number of samples currently held in the window.
     */
    var windowSampleCount: Int = 0
        private set

    /**
     * Circular buffer of sample timestamps, in nanoseconds.
     */
    private var timestamps = LongArray(INITIAL_CAPACITY)

    /**
     * Circular buffer of samples: six values per sample, `[fx, fy, fz, wx, wy, wz]`.
     */
    private var values = DoubleArray(INITIAL_CAPACITY * VALUES_PER_SAMPLE)

    /**
     * Index of the oldest sample in the circular buffers.
     */
    private var head = 0

    /**
     * Indicates whether at least one sample was processed since construction or [reset].
     */
    private var hasLastTimestamp = false

    /**
     * Timestamp of the last accepted sample, in nanoseconds.
     */
    private var lastTimestamp = 0L

    /**
     * Indicates whether every test is currently passing while not yet stationary (dwell running).
     */
    private var candidate = false

    /**
     * Timestamp from which every test has passed without interruption, in nanoseconds. Only
     * meaningful while [candidate] or [isStationary] is true.
     */
    private var candidateSince = 0L

    /**
     * Processes one accelerometer and gyroscope sample.
     *
     * A bias reported by an uncalibrated Android sensor is subtracted
     * (`uncalibrated − bias`). The coordinate system of the measurements is irrelevant, as the
     * statistics are norms.
     *
     * @param accelerometer accelerometer measurement (specific force, m/s²).
     * @param gyroscope gyroscope measurement (angular rate, rad/s).
     * @param timestamp timestamp of the sample, in nanoseconds.
     * @return confidence between 0 and 1 that the device is stationary; 0 while not stationary,
     * while the window is not filled and for NaN or infinite inputs.
     */
    fun process(
        accelerometer: AccelerometerSensorMeasurement,
        gyroscope: GyroscopeSensorMeasurement,
        timestamp: Long
    ): Double = process(
        accelerometer.ax.toDouble() - (accelerometer.bx?.toDouble() ?: 0.0),
        accelerometer.ay.toDouble() - (accelerometer.by?.toDouble() ?: 0.0),
        accelerometer.az.toDouble() - (accelerometer.bz?.toDouble() ?: 0.0),
        gyroscope.wx.toDouble() - (gyroscope.bx?.toDouble() ?: 0.0),
        gyroscope.wy.toDouble() - (gyroscope.by?.toDouble() ?: 0.0),
        gyroscope.wz.toDouble() - (gyroscope.bz?.toDouble() ?: 0.0),
        timestamp
    )

    /**
     * Processes one sample given as plain values, for callers that compensate the sensor biases
     * themselves. The three components of each sensor must be expressed in the same frame, which
     * may be any.
     *
     * @param fx specific force on the x axis, in m/s².
     * @param fy specific force on the y axis, in m/s².
     * @param fz specific force on the z axis, in m/s².
     * @param wx angular rate about the x axis, in rad/s.
     * @param wy angular rate about the y axis, in rad/s.
     * @param wz angular rate about the z axis, in rad/s.
     * @param timestamp timestamp of the sample, in nanoseconds.
     * @return confidence between 0 and 1 that the device is stationary; 0 while not stationary,
     * while the window is not filled and for NaN or infinite inputs.
     */
    fun process(
        fx: Double,
        fy: Double,
        fz: Double,
        wx: Double,
        wy: Double,
        wz: Double,
        timestamp: Long
    ): Double {
        if (!(fx + fy + fz + wx + wy + wz).isFinite()) {
            // a corrupt sample says nothing about the motion: start again
            reset()
            return 0.0
        }
        if (hasLastTimestamp) {
            if (timestamp == lastTimestamp) {
                return confidence
            }
            if (timestamp < lastTimestamp) {
                reset()
            }
        }
        hasLastTimestamp = true
        lastTimestamp = timestamp

        val window = settings.windowNanoseconds
        evictOlderThan(timestamp - window)
        append(fx, fy, fz, wx, wy, wz, timestamp)

        val span = timestamp - timestamps[head]
        if (windowSampleCount < MIN_SAMPLES || span < window * MIN_WINDOW_COVERAGE) {
            clearStatistics()
            leaveStationary()
            return 0.0
        }

        computeStatistics()
        updateState(timestamp)
        return confidence
    }

    /**
     * Discards the samples of the window and returns to the not stationary state, as after
     * construction. Settings are kept.
     */
    fun reset() {
        head = 0
        windowSampleCount = 0
        hasLastTimestamp = false
        lastTimestamp = 0L
        clearStatistics()
        leaveStationary()
    }

    /**
     * Removes from the window the samples older than the given timestamp.
     *
     * @param limit oldest timestamp to keep, in nanoseconds.
     */
    private fun evictOlderThan(limit: Long) {
        while (windowSampleCount > 0 && timestamps[head] < limit) {
            head = (head + 1) % timestamps.size
            windowSampleCount--
        }
    }

    /**
     * Appends a sample to the window, growing the buffers when they are full.
     *
     * @param fx specific force on the x axis, in m/s².
     * @param fy specific force on the y axis, in m/s².
     * @param fz specific force on the z axis, in m/s².
     * @param wx angular rate about the x axis, in rad/s.
     * @param wy angular rate about the y axis, in rad/s.
     * @param wz angular rate about the z axis, in rad/s.
     * @param timestamp timestamp of the sample, in nanoseconds.
     */
    private fun append(
        fx: Double,
        fy: Double,
        fz: Double,
        wx: Double,
        wy: Double,
        wz: Double,
        timestamp: Long
    ) {
        if (windowSampleCount == timestamps.size) {
            grow()
        }
        val index = (head + windowSampleCount) % timestamps.size
        timestamps[index] = timestamp
        val offset = index * VALUES_PER_SAMPLE
        values[offset] = fx
        values[offset + 1] = fy
        values[offset + 2] = fz
        values[offset + 3] = wx
        values[offset + 4] = wy
        values[offset + 5] = wz
        windowSampleCount++
    }

    /**
     * Doubles the capacity of the circular buffers, moving the oldest sample to index 0.
     */
    private fun grow() {
        val capacity = timestamps.size
        val newTimestamps = LongArray(capacity * 2)
        val newValues = DoubleArray(capacity * 2 * VALUES_PER_SAMPLE)
        for (i in 0 until windowSampleCount) {
            val index = (head + i) % capacity
            newTimestamps[i] = timestamps[index]
            values.copyInto(
                newValues,
                i * VALUES_PER_SAMPLE,
                index * VALUES_PER_SAMPLE,
                (index + 1) * VALUES_PER_SAMPLE
            )
        }
        timestamps = newTimestamps
        values = newValues
        head = 0
    }

    /**
     * Computes the four statistics and the worst margin over the samples of the window. The sums
     * are recomputed on every sample, so no rounding error accumulates.
     */
    private fun computeStatistics() {
        val capacity = timestamps.size
        val n = windowSampleCount
        var sumMagnitude = 0.0
        var meanFx = 0.0
        var meanFy = 0.0
        var meanFz = 0.0
        var meanWx = 0.0
        var meanWy = 0.0
        var meanWz = 0.0
        for (i in 0 until n) {
            val offset = ((head + i) % capacity) * VALUES_PER_SAMPLE
            val fx = values[offset]
            val fy = values[offset + 1]
            val fz = values[offset + 2]
            sumMagnitude += sqrt(fx * fx + fy * fy + fz * fz)
            meanFx += fx
            meanFy += fy
            meanFz += fz
            meanWx += values[offset + 3]
            meanWy += values[offset + 4]
            meanWz += values[offset + 5]
        }
        meanFx /= n
        meanFy /= n
        meanFz /= n
        meanWx /= n
        meanWy /= n
        meanWz /= n

        var sumSquaredF = 0.0
        var sumSquaredW = 0.0
        for (i in 0 until n) {
            val offset = ((head + i) % capacity) * VALUES_PER_SAMPLE
            val dfx = values[offset] - meanFx
            val dfy = values[offset + 1] - meanFy
            val dfz = values[offset + 2] - meanFz
            val dwx = values[offset + 3] - meanWx
            val dwy = values[offset + 4] - meanWy
            val dwz = values[offset + 5] - meanWz
            sumSquaredF += dfx * dfx + dfy * dfy + dfz * dfz
            sumSquaredW += dwx * dwx + dwy * dwy + dwz * dwz
        }

        specificForceMagnitudeError = abs(sumMagnitude / n - expectedGravityNorm)
        accelerometerVariance = sumSquaredF / (AXES * n)
        gyroscopeMean = sqrt(meanWx * meanWx + meanWy * meanWy + meanWz * meanWz)
        gyroscopeVariance = sumSquaredW / (AXES * n)

        val s = settings
        val sigmaA = s.accelerometerNoiseStandardDeviation
        val sigmaG = s.gyroscopeNoiseStandardDeviation
        worstRatio = max(
            max(
                specificForceMagnitudeError / s.gravityTolerance,
                accelerometerVariance / (s.accelerometerVarianceFactor * sigmaA * sigmaA)
            ),
            max(
                gyroscopeMean / (s.gyroscopeMeanFactor * sigmaG + s.gyroscopeBiasTolerance),
                gyroscopeVariance / (
                        s.gyroscopeVarianceFactor * sigmaG * sigmaG +
                                s.gyroscopeTremorTolerance * s.gyroscopeTremorTolerance
                        )
            )
        )
    }

    /**
     * Applies the hysteresis and the dwell time to the worst margin and updates the confidence.
     *
     * @param timestamp timestamp of the current sample, in nanoseconds.
     */
    private fun updateState(timestamp: Long) {
        val ratio = worstRatio
        val exitRatio = settings.hysteresisRatio
        if (isStationary) {
            if (ratio >= exitRatio) {
                leaveStationary()
            }
        } else if (ratio < 1.0) {
            if (!candidate) {
                candidate = true
                candidateSince = timestamp
            }
            if (timestamp - candidateSince >= settings.minimumDwellNanoseconds) {
                candidate = false
                isStationary = true
                stationarySinceNanos = candidateSince
            }
        } else {
            candidate = false
        }

        confidence = if (isStationary) {
            val x = (ratio / exitRatio).coerceIn(0.0, 1.0)
            1.0 - x * x * (3.0 - 2.0 * x)
        } else {
            0.0
        }
    }

    /**
     * Leaves the stationary state and cancels any running dwell time.
     */
    private fun leaveStationary() {
        candidate = false
        isStationary = false
        stationarySinceNanos = null
        confidence = 0.0
    }

    /**
     * Marks the statistics as not available.
     */
    private fun clearStatistics() {
        worstRatio = Double.NaN
        specificForceMagnitudeError = Double.NaN
        accelerometerVariance = Double.NaN
        gyroscopeMean = Double.NaN
        gyroscopeVariance = Double.NaN
    }

    /**
     * Constants and helpers of the detector: the sizes of the window buffers, the minimum number
     * of samples and window coverage for valid statistics, and the expected gravity norm.
     */
    private companion object {
        /**
         * Initial capacity of the window buffers, in samples. They grow as needed.
         */
        const val INITIAL_CAPACITY = 64

        /**
         * Number of values stored per sample (specific force and angular rate triads).
         */
        const val VALUES_PER_SAMPLE = 6

        /**
         * Number of axes of a triad.
         */
        const val AXES = 3

        /**
         * Minimum number of samples in the window for the statistics to be valid.
         */
        const val MIN_SAMPLES = 2

        /**
         * Fraction of the window length that the samples must span for the statistics to be
         * valid.
         */
        const val MIN_WINDOW_COVERAGE = 0.8

        /**
         * Computes the expected gravity norm of some settings.
         *
         * @param settings detector settings.
         * @return gravity norm in m/s².
         */
        fun computeGravityNorm(settings: StationarityDetectorSettings): Double {
            val measured = settings.gravityNorm
            if (measured != null) {
                return measured
            }
            val location = settings.location
                ?: return StationarityDetectorSettings.DEFAULT_GRAVITY_NORM
            val gravity = NEDGravity()
            NEDGravityEstimator.estimateGravity(location.toNEDPosition(), gravity)
            return gravity.norm
        }
    }
}
