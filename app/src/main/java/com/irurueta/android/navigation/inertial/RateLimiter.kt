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
 * Lets an action run at most once per time interval, using timestamps supplied by the caller.
 *
 * Estimator listeners are called at the sensor rate (50 to 500 Hz), but text on screen only needs
 * to change a few times per second: formatting and laying out text for every sample wastes time
 * and makes the digits unreadable. The caller asks [tryAcquire] with the timestamp of each sample
 * and only refreshes the text when it returns `true`.
 *
 * How it works: the limiter remembers the timestamp of the last granted call. A call is granted
 * when it is the first one after construction or [reset], or when at least [minIntervalNanos]
 * have elapsed since the last granted call (`nowNanos - last >= minIntervalNanos`). A granted call
 * becomes the new reference, so the interval is measured between granted calls and not on a fixed
 * grid: with samples every 20 ms and an interval of 100 ms, every fifth sample is granted.
 *
 * Timestamps that go backwards (earlier than the last granted call) are refused and do not move
 * the reference, so an out-of-order sample cannot delay or force a refresh. If the clock itself
 * restarts (for example when a new estimator is started), call [reset].
 *
 * The limiter takes the time from its argument and never reads a clock, so it works with sensor
 * timestamps and is deterministic in tests. It allocates nothing and is not synchronised: call it
 * from a single thread (the thread that delivers the samples).
 *
 * @property minIntervalNanos minimum time between two granted calls, in nanoseconds. Zero grants
 * every call whose timestamp does not go backwards.
 * @throws IllegalArgumentException if [minIntervalNanos] is negative.
 */
internal class RateLimiter(private val minIntervalNanos: Long) {

    /**
     * Whether a call has been granted since construction or the last [reset].
     */
    private var hasLast = false

    /**
     * Timestamp of the last granted call, in nanoseconds. Only meaningful when [hasLast] is set.
     */
    private var lastNanos = 0L

    init {
        require(minIntervalNanos >= 0L) { "minIntervalNanos must not be negative: $minIntervalNanos" }
    }

    /**
     * Asks whether the action may run now.
     *
     * Returns `true` for the first call after construction or [reset], and afterwards whenever at
     * least [minIntervalNanos] have elapsed since the last call that returned `true`. A call that
     * returns `true` becomes the reference for the following ones; a call that returns `false`
     * changes nothing.
     *
     * @param nowNanos current time in nanoseconds, from any monotonic clock (typically the sensor
     * timestamp of the sample being processed). Only differences between timestamps are used.
     * @return `true` if the action may run, `false` if the interval has not elapsed yet or the
     * timestamp is earlier than the last granted one.
     */
    fun tryAcquire(nowNanos: Long): Boolean {
        if (hasLast) {
            // the difference is used (not a comparison of absolute values) so that the result
            // does not depend on the origin of the clock
            val elapsed = nowNanos - lastNanos
            if (elapsed < 0L || elapsed < minIntervalNanos) {
                return false
            }
        }
        hasLast = true
        lastNanos = nowNanos
        return true
    }

    /**
     * Forgets the last granted call, so that the next call to [tryAcquire] returns `true`
     * whatever its timestamp.
     */
    fun reset() {
        hasLast = false
        lastNanos = 0L
    }

    companion object {
        /**
         * Interval used to refresh text on screen: 100 ms, that is 10 times per second.
         */
        const val TEXT_INTERVAL_NANOS = 100_000_000L
    }
}
