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

package com.irurueta.android.navigation.inertial

/**
 * Measures the rate at which samples arrive, in samples per second, from their timestamps.
 *
 * Sensor rates depend on the device and on the requested delay (50 to 500 Hz), and the rate that
 * is actually delivered is what the filters work with, so the screens show it.
 *
 * How it works: time is divided into consecutive windows of `windowNanos`. The first sample after
 * construction or [reset] opens the first window at its own timestamp. Every sample whose
 * timestamp falls in the current window `[start, start + windowNanos)` is counted. The first
 * sample at or beyond the end of the window closes it:
 *
 * ```
 * rateHz = samples counted in the window / window length in seconds
 * ```
 *
 * and that sample is the first one of the next window, which starts where the previous one ended
 * (so windows do not drift with the sample jitter). With a period that divides the window, such as
 * 20 ms in a window of 1 s, exactly 50 samples fall in each window and the rate is exactly 50 Hz;
 * otherwise the count alternates between the two nearest integers and the resolution of the rate
 * is `1 / window length` (1 Hz with the default window).
 *
 * [rateHz] always refers to the last *complete* window: it is `NaN` until the first window has
 * been closed and it changes only when a window closes, so a change of rate is visible one window
 * later. A window can only be closed by a later sample; if samples stop, [rateHz] keeps its last
 * value. If a sample arrives two or more windows after the start of the current one, the last
 * complete window contained no sample, so the rate becomes 0 and a new window is opened at that
 * sample.
 *
 * Samples whose timestamp is earlier than the previous accepted one (out of order) are ignored.
 * If the clock itself restarts (for example when a new estimator is started), call [reset].
 *
 * Nothing is allocated per sample. [onSample] and [reset] must be called from a single thread (the
 * one delivering the samples); [rateHz] may be read from any thread.
 *
 * @param windowNanos length of the measuring window in nanoseconds. A longer window gives a
 * steadier and finer value that reacts more slowly. One second by default.
 * @throws IllegalArgumentException if [windowNanos] is not positive.
 */
internal class SampleRateMeter(windowNanos: Long = DEFAULT_WINDOW_NANOS) {

    /**
     * Sample rate over the last complete window, in samples per second (Hz). `NaN` until the
     * first window is complete and after [reset].
     */
    @Volatile
    var rateHz: Double = Double.NaN
        private set

    /**
     * Length of the measuring window, in nanoseconds.
     */
    private val windowNanos: Long

    /**
     * Length of the measuring window, in seconds; the divisor of the sample count.
     */
    private val windowSeconds: Double

    /**
     * Whether a window is open, that is, a sample has been accepted since construction or the
     * last [reset].
     */
    private var started = false

    /**
     * Timestamp at which the current window starts, in nanoseconds.
     */
    private var windowStartNanos = 0L

    /**
     * Timestamp of the last accepted sample, in nanoseconds; earlier samples are ignored.
     */
    private var lastTimestampNanos = 0L

    /**
     * Number of samples counted in the current window.
     */
    private var count = 0

    init {
        require(windowNanos > 0L) { "windowNanos must be positive: $windowNanos" }
        this.windowNanos = windowNanos
        windowSeconds = windowNanos / NANOS_PER_SECOND
    }

    /**
     * Counts one sample.
     *
     * The sample is added to the current window, or, if its timestamp is at or beyond the end of
     * the window, it closes the window (updating [rateHz]) and becomes the first sample of the
     * next one. A sample earlier than the previous accepted one is ignored.
     *
     * @param timestampNanos timestamp of the sample in nanoseconds, from a monotonic clock
     * (typically the sensor timestamp). Only differences between timestamps are used.
     */
    fun onSample(timestampNanos: Long) {
        if (!started) {
            started = true
            windowStartNanos = timestampNanos
            lastTimestampNanos = timestampNanos
            count = 1
            return
        }
        if (timestampNanos - lastTimestampNanos < 0L) {
            // out of order: counting it would attribute it to the wrong window
            return
        }
        lastTimestampNanos = timestampNanos

        val elapsed = timestampNanos - windowStartNanos
        if (elapsed < windowNanos) {
            count++
            return
        }

        if (elapsed - windowNanos < windowNanos) {
            // the sample falls in the window right after the current one
            rateHz = count / windowSeconds
            windowStartNanos += windowNanos
        } else {
            // at least one whole window went by without any sample
            rateHz = 0.0
            windowStartNanos = timestampNanos
        }
        count = 1
    }

    /**
     * Discards the open window and the measured rate: [rateHz] is `NaN` again and the next sample
     * opens a new first window.
     */
    fun reset() {
        started = false
        windowStartNanos = 0L
        lastTimestampNanos = 0L
        count = 0
        rateHz = Double.NaN
    }

    companion object {
        /**
         * Default length of the measuring window: one second, in nanoseconds.
         */
        const val DEFAULT_WINDOW_NANOS = 1_000_000_000L

        /**
         * Nanoseconds in one second.
         */
        private const val NANOS_PER_SECOND = 1e9
    }
}
