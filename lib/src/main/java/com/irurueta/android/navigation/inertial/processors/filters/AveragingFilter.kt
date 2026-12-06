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

package com.irurueta.android.navigation.inertial.processors.filters

import com.irurueta.navigation.inertial.calibration.Triad
import com.irurueta.units.Measurement
import com.irurueta.units.TimeConverter

/**
 * Base class of the smoothing filters applied to a triad of sensor measurements, such as
 * accelerometer samples that are low-pass filtered to obtain gravity.
 *
 * The base class only keeps the timestamp of the previous sample: [filter] converts the
 * difference between consecutive timestamps (nanoseconds) into a sample interval in seconds and
 * hands it to [process], which each subclass implements. Because the interval is measured on every
 * sample, the amount of smoothing is set by [timeConstant] in seconds and does not depend on the
 * sensor rate.
 *
 * The first sample after construction or after [reset] is only used to store its timestamp, so
 * [filter] returns `false` for it and does not modify the output. Instances are not thread-safe.
 *
 * @param U type of unit of the filtered triad (for example `AccelerationUnit`).
 * @param M type of measurement of each coordinate of the triad (for example `Acceleration`).
 * @param T type of triad being filtered (usually an `AccelerationTriad`).
 * @see Triad
 * @see com.irurueta.navigation.inertial.calibration.AccelerationTriad
 * @see LowPassAveragingFilter
 * @see MeanAveragingFilter
 * @see MedianAveragingFilter
 * @see "Leveling and geomagnetic attitude" page (leveling.adoc, section "Averaging filters") of the
 * documentation site.
 */
abstract class AveragingFilter<U : Enum<*>, M : Measurement<U>, T : Triad<U, M, T>>
private constructor() {

    /**
     * Creates a filter with the provided amount of smoothing.
     *
     * @param timeConstant time constant of the filter, in seconds: the time the output of a
     * low-pass filter needs to cover about 63 % of a step, or the length of the averaging window
     * for the mean and median filters. Defaults to [DEFAULT_TIME_CONSTANT] (0.1 s).
     *
     * @throws IllegalArgumentException if provided value is zero, negative or NaN.
     */
    @Throws(IllegalArgumentException::class)
    constructor(timeConstant: Double = DEFAULT_TIME_CONSTANT) : this() {
        this.timeConstant = timeConstant
    }

    /**
     * Timestamp of previous sample expressed in nanoseconds.
     */
    private var previousTimestamp: Long = -1L

    /**
     * Time constant of the filter, in seconds. It is fixed at construction (or by copying another
     * filter) and it is combined with the measured sample interval on every sample, so that the
     * smoothing is the same at any sensor rate. For [LowPassAveragingFilter] the cutoff frequency
     * is about `1 / (2π·timeConstant)`; for [MeanAveragingFilter] and [MedianAveragingFilter] it is
     * the duration of the window. Defaults to [DEFAULT_TIME_CONSTANT] (0.1 s).
     *
     * @throws IllegalArgumentException if a zero, negative or NaN value is set.
     */
    var timeConstant: Double = DEFAULT_TIME_CONSTANT
        @Throws(IllegalArgumentException::class)
        private set(value) {
            require(value > 0.0)
            field = value
        }

    /**
     * Filters one sample.
     *
     * The sample interval is the difference between [timestamp] and the timestamp of the previous
     * call. The first call after construction or [reset] only stores the timestamp and leaves
     * [output] untouched.
     *
     * @param input sample to be filtered. It is not modified.
     * @param output instance where the filtered value is stored, with the unit of [input]. For
     * [LowPassAveragingFilter] it is also the previous state of the filter, so the same instance
     * must be provided on every call.
     * @param timestamp time of the sample, in nanoseconds, from a monotonic clock (for example
     * `SensorEvent.timestamp`).
     * @return `true` if [output] contains a filtered value; `false` for the first sample and when
     * the interval to the previous sample is zero or negative (the timestamp is stored in both
     * cases).
     */
    fun filter(input: T, output: T, timestamp: Long): Boolean {
        return if (previousTimestamp >= 0) {
            val diff = timestamp - previousTimestamp
            val diffSeconds = TimeConverter.nanosecondToSecond(diff.toDouble())
            previousTimestamp = timestamp
            process(input, output, diffSeconds)
        } else {
            previousTimestamp = timestamp
            false
        }
    }

    /**
     * Resets this filter to its initial state: the previous timestamp is forgotten, so the next
     * sample is only used to store its timestamp. [timeConstant] is kept. An override must call
     * `super.reset()`.
     */
    open fun reset() {
        previousTimestamp = -1L
    }

    /**
     * Copies the state of the base class (previous timestamp and [timeConstant]) from the provided
     * filter into this instance.
     *
     * @param F type of the filter being copied.
     * @param input filter instance to copy from.
     */
    protected fun <F : AveragingFilter<U, M, T>> copyFrom(input: F) {
        previousTimestamp = input.previousTimestamp
        timeConstant = input.timeConstant
    }

    /**
     * Copies the state of the base class (previous timestamp and [timeConstant]) from this
     * instance into the provided filter.
     *
     * @param F type of the filter receiving the copy.
     * @param output filter instance to copy to.
     */
    protected fun <F : AveragingFilter<U, M, T>> copyTo(output: F) {
        output.copyFrom(this)
    }

    /**
     * Filters one sample given the interval to the previous one. Implemented by each subclass and
     * called by [filter] from the second sample on.
     *
     * An implementation must return `false` without modifying [output] when [intervalSeconds] is
     * not positive, and must derive its gain or window length from [intervalSeconds] and
     * [timeConstant], never from a fixed per-sample factor.
     *
     * @param input sample to be filtered. It must not be modified.
     * @param output instance where the filtered value is stored, with the unit of [input].
     * @param intervalSeconds time elapsed since the previous sample, in seconds.
     * @return `true` if [output] contains a filtered value, `false` otherwise.
     */
    protected abstract fun process(input: T, output: T, intervalSeconds: Double): Boolean

    companion object {
        /**
         * Default time constant, in seconds (0.1 s: a low-pass cutoff of about 1.6 Hz, or a window
         * of 5 samples at 50 Hz).
         */
        const val DEFAULT_TIME_CONSTANT = 0.1
    }
}