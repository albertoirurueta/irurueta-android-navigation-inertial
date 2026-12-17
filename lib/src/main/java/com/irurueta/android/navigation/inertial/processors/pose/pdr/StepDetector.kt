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

package com.irurueta.android.navigation.inertial.processors.pose.pdr

import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.toNEDPosition
import com.irurueta.navigation.inertial.NEDGravity
import com.irurueta.navigation.inertial.estimators.NEDGravityEstimator
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

/**
 * Detects the steps of a walking person from the accelerometer.
 *
 * ## Algorithm
 *
 * For each sample the norm of the specific force `n_k = |f_k|` is computed (it does not depend on
 * how the device is held). Two first-order filters with `α = Δt / (τ + Δt)` give a band-pass
 * signal, so the behavior is the same at any sampling rate:
 *
 * ```
 * b_k = b_{k-1} + α_h (n_k − b_{k-1})      baseline, starts at g
 * h_k = n_k − b_k                           high-pass
 * s_k = s_{k-1} + α_l (h_k − s_{k-1})      low-pass
 * ```
 *
 * A step is the local maximum of `s` (`s_{k-1} > s_{k-2}` and `s_{k-1} ≥ s_k`), so it is reported
 * one sample after it happened and its time is the one of the maximum. It is accepted when
 *
 * - `s_{k-1} ≥ max(a₀, κ p̄)`, where `a₀` is the peak amplitude threshold, `κ` the adaptive
 *   fraction and `p̄` the exponential average (weight 0.25) of the accepted peaks, and
 * - the time since the previous step is at least the minimum step interval.
 *
 * `p̄` must not lock the detector out after a jolt (a knock, the phone caught in the hand), whose
 * peak can be many times that of a step: one peak counts for at most twice the current average, and
 * the average is forgotten when no step is accepted for longer than the maximum step interval.
 *
 * The duration of a step `τ` is the time since the previous step, reported only when it is not
 * longer than the maximum step interval (otherwise the gait was interrupted and it is NaN, as for
 * the first step). The force variance `σ_f²` is the variance of `n` over the samples since the
 * previous step (Welford), which a step length model can use as a measure of the walking
 * intensity.
 *
 * Accelerometer biases are subtracted for uncalibrated measurements. A sample with NaN or
 * infinite values or a timestamp before the previous one resets the detector, and a repeated
 * timestamp is ignored. Not thread-safe; nothing is allocated per sample.
 *
 * @param settings detector settings.
 * @see StepDetectorSettings
 */
class StepDetector(settings: StepDetectorSettings = StepDetectorSettings()) {

    /**
     * Detector settings. New settings apply from the next sample.
     */
    var settings: StepDetectorSettings = settings
        set(value) {
            field = value
            expectedGravityNorm = computeGravityNorm(value)
        }

    /**
     * Gravity norm in m/s² used to start the baseline.
     */
    var expectedGravityNorm: Double = computeGravityNorm(settings)
        private set

    /**
     * Number of steps detected since construction or the last [reset].
     */
    var stepCount: Int = 0
        private set

    /**
     * Timestamp, in nanoseconds, of the peak of the last step, or 0 if there is none.
     */
    var stepTimeNs: Long = 0L
        private set

    /**
     * Duration of the last step in seconds (time since the previous one), or NaN if it is the
     * first of a gait.
     */
    var durationSeconds: Double = Double.NaN
        private set

    /**
     * Variance `σ_f²` of the specific force norm over the last step, in (m/s²)², or NaN if
     * there is no step or the duration is unknown.
     */
    var forceVariance: Double = Double.NaN
        private set

    /**
     * Height of the peak of the last step in m/s², or NaN if there is none.
     */
    var peakHeight: Double = Double.NaN
        private set

    /** Whether a sample has been processed, so that [lastTimestamp] is valid. */
    private var hasLastTimestamp = false
    /** Timestamp of the last sample, in nanoseconds. */
    private var lastTimestamp = 0L
    /** Baseline `b` of the force norm (gravity and slow changes), in m/s². */
    private var baseline = 0.0
    /** Band-passed force norm `s` at the last sample, in m/s². */
    private var filtered = 0.0
    /** Value of `s` one sample before the one being processed: the candidate peak, in m/s². */
    private var previousFiltered = 0.0
    /** Value of `s` two samples before the one being processed, in m/s². */
    private var olderFiltered = 0.0
    /** Timestamp of [previousFiltered], in nanoseconds. */
    private var previousTimestamp = 0L
    /** Number of processed samples, up to the 2 that a peak needs before it. */
    private var sampleCount = 0
    /** Whether a step has been accepted, so that [stepTimeNs] is valid. */
    private var hasStep = false
    /** Exponential average `p̄` of the accepted peaks, in m/s², or 0 when there is none. */
    private var averagePeak = 0.0
    /** Number of samples since the last step (Welford). */
    private var statCount = 0
    /** Mean of the force norm since the last step, in m/s² (Welford). */
    private var statMean = 0.0
    /** Sum of squared deviations of the force norm since the last step, in (m/s²)² (Welford). */
    private var statM2 = 0.0

    /**
     * Processes one accelerometer measurement. Biases of uncalibrated measurements are
     * subtracted.
     *
     * @param accelerometer accelerometer measurement (specific force, m/s²).
     * @param timestampNs timestamp of the sample, in nanoseconds.
     * @return true if a step was detected, whose data is in the properties of the detector.
     */
    fun process(accelerometer: AccelerometerSensorMeasurement, timestampNs: Long): Boolean =
        process(
            accelerometer.ax.toDouble() - (accelerometer.bx?.toDouble() ?: 0.0),
            accelerometer.ay.toDouble() - (accelerometer.by?.toDouble() ?: 0.0),
            accelerometer.az.toDouble() - (accelerometer.bz?.toDouble() ?: 0.0),
            timestampNs
        )

    /**
     * Processes one sample given as plain values, in any frame.
     *
     * @param fx specific force on the x axis, in m/s².
     * @param fy specific force on the y axis, in m/s².
     * @param fz specific force on the z axis, in m/s².
     * @param timestampNs timestamp of the sample, in nanoseconds.
     * @return true if a step was detected, whose data is in the properties of the detector.
     */
    fun process(fx: Double, fy: Double, fz: Double, timestampNs: Long): Boolean {
        if (!(fx + fy + fz).isFinite()) {
            reset()
            return false
        }
        if (hasLastTimestamp) {
            if (timestampNs == lastTimestamp) {
                return false
            }
            if (timestampNs < lastTimestamp) {
                reset()
            }
        }
        val dt = if (hasLastTimestamp) (timestampNs - lastTimestamp) * NANOS_TO_SECONDS else 0.0
        hasLastTimestamp = true
        lastTimestamp = timestampNs

        val norm = sqrt(fx * fx + fy * fy + fz * fz)
        val current = settings
        if (sampleCount == 0) {
            baseline = expectedGravityNorm
            filtered = 0.0
        }
        val alphaHigh = dt / (current.highPassTimeConstantSeconds + dt)
        baseline += alphaHigh * (norm - baseline)
        val high = norm - baseline
        val lowTau = current.lowPassTimeConstantSeconds
        val alphaLow = if (dt + lowTau > 0.0) dt / (lowTau + dt) else 1.0
        filtered += alphaLow * (high - filtered)

        statCount++
        val delta = norm - statMean
        statMean += delta / statCount
        statM2 += delta * (norm - statMean)

        var detected = false
        if (sampleCount >= 2 && previousFiltered > olderFiltered && previousFiltered >= filtered) {
            detected = acceptPeak(current, previousFiltered, previousTimestamp)
        }
        olderFiltered = previousFiltered
        previousFiltered = filtered
        previousTimestamp = timestampNs
        if (sampleCount < 2) {
            sampleCount++
        }
        return detected
    }

    /**
     * Discards the state, including the step count, as after construction. Settings are kept.
     */
    fun reset() {
        hasLastTimestamp = false
        lastTimestamp = 0L
        baseline = 0.0
        filtered = 0.0
        previousFiltered = 0.0
        olderFiltered = 0.0
        previousTimestamp = 0L
        sampleCount = 0
        hasStep = false
        averagePeak = 0.0
        resetStatistics()
        stepCount = 0
        stepTimeNs = 0L
        durationSeconds = Double.NaN
        forceVariance = Double.NaN
        peakHeight = Double.NaN
    }

    /**
     * Decides whether a local maximum of the filtered norm is a step and, if so, stores its data.
     *
     * @param current settings in use.
     * @param height height of the peak, in m/s².
     * @param time time of the peak, in nanoseconds.
     * @return true if the peak is a step.
     */
    private fun acceptPeak(current: StepDetectorSettings, height: Double, time: Long): Boolean {
        val elapsed = if (hasStep) (time - stepTimeNs) * NANOS_TO_SECONDS else Double.NaN
        if (elapsed > current.maximumStepIntervalSeconds) {
            // gait interrupted: the old peaks must not hide those of the new gait
            averagePeak = 0.0
        }
        val threshold = max(current.peakAmplitudeThreshold,
            current.adaptiveThresholdFraction * averagePeak)
        if (height < threshold) {
            return false
        }
        var interval = Double.NaN
        if (hasStep) {
            interval = elapsed
            if (interval < current.minimumStepIntervalSeconds) {
                return false
            }
            if (interval > current.maximumStepIntervalSeconds) {
                // gait interrupted: start a new one
                interval = Double.NaN
            }
        }
        averagePeak = if (averagePeak == 0.0) height
        else averagePeak +
                PEAK_AVERAGE_WEIGHT * (min(height, MAX_PEAK_RATIO * averagePeak) - averagePeak)

        forceVariance = if (!interval.isNaN() && statCount > 1) statM2 / (statCount - 1)
        else Double.NaN
        durationSeconds = interval
        stepTimeNs = time
        peakHeight = height
        stepCount++
        hasStep = true
        resetStatistics()
        return true
    }

    /** Starts the force variance of a new step. */
    private fun resetStatistics() {
        statCount = 0
        statMean = 0.0
        statM2 = 0.0
    }

    private companion object {
        /** Nanoseconds to seconds. */
        const val NANOS_TO_SECONDS = 1e-9
        /** Weight of a new peak in [averagePeak]. */
        const val PEAK_AVERAGE_WEIGHT = 0.25
        /** Largest multiple of [averagePeak] that one peak counts for, against jolts. */
        const val MAX_PEAK_RATIO = 2.0

        /**
         * Gravity norm of the settings: the measured one, the model at the location or the default.
         *
         * @param settings detector settings.
         * @return the norm, in m/s².
         */
        fun computeGravityNorm(settings: StepDetectorSettings): Double {
            val measured = settings.gravityNorm
            if (measured != null) {
                return measured
            }
            val location = settings.location ?: return StepDetectorSettings.DEFAULT_GRAVITY_NORM
            val gravity = NEDGravity()
            NEDGravityEstimator.estimateGravity(location.toNEDPosition(), gravity)
            return gravity.norm
        }
    }
}
