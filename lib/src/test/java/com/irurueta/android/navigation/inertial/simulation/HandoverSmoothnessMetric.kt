/*
 * Copyright (C) 2027 Alberto Irurueta Carro (alberto@irurueta.com)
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

package com.irurueta.android.navigation.inertial.simulation

import kotlin.math.hypot

/**
 * Measures how smooth the published horizontal position is across the transitions between sources
 * of position (#117). It is fed once per published sample, in time order, with [add].
 *
 * ## Error of a pair of samples
 *
 * For two samples `a` and `b` the error is the change of the estimated position that the true
 * displacement does not explain: the norm of the horizontal vector
 * `(pEst(b) − pEst(a)) − (pTrue(b) − pTrue(a))`. A constant offset of the estimate gives no error.
 * The standard deviation given with a sample is `s = sqrt(σN² + σE²)`, from
 * `LocalPoseProcessor.getPositionCovariance` in NED.
 *
 * ## Conditions
 *
 * A ratio of the error to its bound below 1 holds; a ratio of 1 or more is a violation.
 *
 * - **Condition 1**: `error / (3 s(b))` for every pair of consecutive samples `a`, `b`. The issue
 *   does not say at which end `s` is taken; it is the one of `b`, the newly published sample. It is
 *   reported for the whole run, [wholeRun], and for the transition windows, [transitionWindows]: a
 *   pair belongs to them when its later sample `b` is in `[T − 1 s, T + 10 s]` of any transition
 *   `T`, both ends included. A pair in the windows of several transitions is counted once.
 * - **Condition 2**: `error / (3 sqrt(s(a)² + s(b)²))` for every window of 1 s whose start `a` is
 *   in `[T − 1 s, T + 10 s]` of a transition `T`, per transition ([transition]); a window that
 *   starts in the windows of several transitions is counted in each of them. `b` is the first
 *   sample at least 1 s after `a` (less [TIME_TOLERANCE_SECONDS], which absorbs rounding). A start
 *   without such a sample, in the last second of the run, is not evaluated. The end `b` may be
 *   after `T + 10 s`.
 *
 * ## Degenerate values
 *
 * With a bound of zero (`s = 0`) an error of zero holds, with a ratio of 0, and any positive error
 * is a violation with an infinite ratio. An error or a standard deviation that is not finite is
 * also a violation with an infinite ratio, so a diverged estimate never holds.
 *
 * ## Re-initialisations
 *
 * [add] can be told that the processor re-initialised part of its state while it processed the
 * sample, so that the change of position of that sample may be a jump. Each statistic then also
 * counts the violations that coincide with one: for condition 1 the later sample `b` of the pair,
 * and for condition 2 any sample after the start `a` of the window up to its end `b`.
 *
 * Feeding a sample allocates nothing once the internal buffer has reached the number of samples of
 * one second. One instance measures one run; [add] with another instance pools several runs. It
 * is not thread safe.
 *
 * @param transitionTimesSeconds instants of the transitions, in the time base of [add].
 * @throws IllegalArgumentException if a transition time is not finite.
 */
class HandoverSmoothnessMetric(transitionTimesSeconds: DoubleArray) {

    /** Condition 1 over every pair of consecutive samples. */
    val wholeRun = Statistic()

    /** Condition 1 over the pairs of consecutive samples of the transition windows. */
    val transitionWindows = Statistic()

    /** Number of transitions. */
    val transitionCount: Int
        get() = times.size

    /** Copy of the instants of the transitions, in seconds. */
    private val times = transitionTimesSeconds.copyOf()

    /** Condition 2, one element per transition. */
    private val windows = Array(times.size) { Statistic() }

    /**
     * Ring buffer of the window starts that still wait for their end, [STRIDE] values per sample:
     * time, estimated north and east, true north and east, and standard deviation.
     */
    private var buffer = DoubleArray(INITIAL_CAPACITY * STRIDE)

    /** Index, in samples, of the oldest window start of [buffer]. */
    private var head = 0

    /** Number of window starts in [buffer]. */
    private var size = 0

    /** Time of the latest sample with a re-initialisation. */
    private var lastReinitialisationTime = Double.NEGATIVE_INFINITY

    /** Time of the previous sample, or `NaN` before the first one. */
    private var previousTime = Double.NaN

    /** Estimated north position of the previous sample. */
    private var previousEstimatedNorth = 0.0

    /** Estimated east position of the previous sample. */
    private var previousEstimatedEast = 0.0

    /** True north position of the previous sample. */
    private var previousTrueNorth = 0.0

    /** True east position of the previous sample. */
    private var previousTrueEast = 0.0

    init {
        require(times.all { it.isFinite() }) { "transition times must be finite" }
    }

    /**
     * Instant of one transition.
     *
     * @param index index of the transition, in the order given to the constructor.
     * @return instant in seconds.
     * @throws IndexOutOfBoundsException if there is no such transition.
     */
    fun transitionTime(index: Int): Double = times[index]

    /**
     * Condition 2 of one transition.
     *
     * @param index index of the transition, in the order given to the constructor.
     * @return statistic of the 1 s windows of that transition.
     * @throws IndexOutOfBoundsException if there is no such transition.
     */
    fun transition(index: Int): Statistic = windows[index]

    /**
     * Adds the next published sample of the run.
     *
     * @param timeSeconds time of the sample, later than the previous one.
     * @param estimatedNorth estimated north position, in meters.
     * @param estimatedEast estimated east position, in meters.
     * @param trueNorth true north position, in meters.
     * @param trueEast true east position, in meters.
     * @param standardDeviation reported horizontal standard deviation `s`, in meters.
     * @param reinitialised whether the state was re-initialised while this sample was processed.
     * @throws IllegalArgumentException if the time does not increase or the standard deviation is
     * negative.
     */
    fun add(
        timeSeconds: Double,
        estimatedNorth: Double,
        estimatedEast: Double,
        trueNorth: Double,
        trueEast: Double,
        standardDeviation: Double,
        reinitialised: Boolean = false
    ) {
        require(timeSeconds.isFinite() && (previousTime.isNaN() || timeSeconds > previousTime)) {
            "time must be finite and increase"
        }
        require(!(standardDeviation < 0.0)) { "standard deviation must not be negative" }
        if (reinitialised) {
            lastReinitialisationTime = timeSeconds
        }

        // condition 1
        if (!previousTime.isNaN()) {
            val error = hypot(
                (estimatedNorth - previousEstimatedNorth) - (trueNorth - previousTrueNorth),
                (estimatedEast - previousEstimatedEast) - (trueEast - previousTrueEast)
            )
            val ratio = ratio(error, standardDeviation)
            wholeRun.evaluate(ratio, timeSeconds, reinitialised)
            if (times.indices.any { isInWindow(timeSeconds, it) }) {
                transitionWindows.evaluate(ratio, timeSeconds, reinitialised)
            }
        }
        previousTime = timeSeconds
        previousEstimatedNorth = estimatedNorth
        previousEstimatedEast = estimatedEast
        previousTrueNorth = trueNorth
        previousTrueEast = trueEast

        // condition 2: this sample ends every pending window that started at least 1 s ago
        while (size > 0) {
            val start = head * STRIDE
            val startTime = buffer[start]
            if (timeSeconds - startTime < WINDOW_SECONDS - TIME_TOLERANCE_SECONDS) {
                break
            }
            val error = hypot(
                (estimatedNorth - buffer[start + 1]) - (trueNorth - buffer[start + 3]),
                (estimatedEast - buffer[start + 2]) - (trueEast - buffer[start + 4])
            )
            val ratio = ratio(error, hypot(buffer[start + 5], standardDeviation))
            for (i in times.indices) {
                if (isInWindow(startTime, i)) {
                    windows[i].evaluate(ratio, startTime, lastReinitialisationTime > startTime)
                }
            }
            head = (head + 1) % (buffer.size / STRIDE)
            size--
        }

        if (times.indices.any { isInWindow(timeSeconds, it) }) {
            if (size == buffer.size / STRIDE) {
                grow()
            }
            val next = (head + size) % (buffer.size / STRIDE) * STRIDE
            buffer[next] = timeSeconds
            buffer[next + 1] = estimatedNorth
            buffer[next + 2] = estimatedEast
            buffer[next + 3] = trueNorth
            buffer[next + 4] = trueEast
            buffer[next + 5] = standardDeviation
            size++
        }
    }

    /**
     * Pools the statistics of another run with the same transitions. Only the statistics are
     * merged; samples of [other] whose window is still open are not used.
     *
     * @param other metric to add.
     * @throws IllegalArgumentException if the transition times differ.
     */
    fun add(other: HandoverSmoothnessMetric) {
        require(times.contentEquals(other.times)) { "transition times differ" }
        wholeRun.add(other.wholeRun)
        transitionWindows.add(other.transitionWindows)
        for (i in windows.indices) {
            windows[i].add(other.windows[i])
        }
    }

    /**
     * Whether an instant is in the window of one transition.
     *
     * @param time instant, in seconds.
     * @param index index of the transition.
     * @return `true` if it is in `[T − 1 s, T + 10 s]`.
     */
    private fun isInWindow(time: Double, index: Int): Boolean {
        val offset = time - times[index]
        return offset >= -SECONDS_BEFORE - TIME_TOLERANCE_SECONDS &&
                offset <= SECONDS_AFTER + TIME_TOLERANCE_SECONDS
    }

    /**
     * Ratio of an error to its bound, 3 times a standard deviation.
     *
     * @param error horizontal error, in meters.
     * @param deviation `s(b)` for condition 1 or `sqrt(s(a)² + s(b)²)` for condition 2, in
     * meters.
     * @return the ratio, infinite for a value that is not finite or an error over a zero bound.
     */
    private fun ratio(error: Double, deviation: Double): Double = when {
        !error.isFinite() || !deviation.isFinite() -> Double.POSITIVE_INFINITY
        error == 0.0 -> 0.0
        else -> error / (SIGMAS * deviation)
    }

    /** Doubles the capacity of [buffer], keeping its samples in order. */
    private fun grow() {
        val larger = DoubleArray(buffer.size * 2)
        val start = head * STRIDE
        buffer.copyInto(larger, 0, start, buffer.size)
        buffer.copyInto(larger, buffer.size - start, 0, start)
        buffer = larger
        head = 0
    }

    /** Result of one condition over a set of pairs of samples. */
    class Statistic {
        /** Number of pairs evaluated. */
        var evaluatedCount = 0L
            private set

        /** Number of pairs with a ratio of 1 or more. */
        var violationCount = 0L
            private set

        /** Number of violations that coincide with a re-initialisation. */
        var reinitialisationViolationCount = 0L
            private set

        /** Largest ratio, 0 if nothing has been evaluated. */
        var worstRatio = 0.0
            private set

        /**
         * Instant of the worst ratio, the first one on a tie, or `NaN` if nothing has been
         * evaluated: the time of `b` for condition 1 and the start `a` of the window for
         * condition 2.
         */
        var worstTimeSeconds = Double.NaN
            private set

        /** Whether the condition holds in every pair evaluated, also when there is none. */
        val holds: Boolean
            get() = violationCount == 0L

        /**
         * Adds one pair.
         *
         * @param ratio ratio of its error to its bound.
         * @param timeSeconds instant of the pair.
         * @param reinitialised whether the pair coincides with a re-initialisation.
         */
        internal fun evaluate(ratio: Double, timeSeconds: Double, reinitialised: Boolean) {
            evaluatedCount++
            if (ratio >= 1.0) {
                violationCount++
                if (reinitialised) {
                    reinitialisationViolationCount++
                }
            }
            keepWorst(ratio, timeSeconds)
        }

        /**
         * Adds the pairs of another statistic.
         *
         * @param other statistic to add.
         */
        internal fun add(other: Statistic) {
            evaluatedCount += other.evaluatedCount
            violationCount += other.violationCount
            reinitialisationViolationCount += other.reinitialisationViolationCount
            if (other.evaluatedCount > 0) {
                keepWorst(other.worstRatio, other.worstTimeSeconds)
            }
        }

        /**
         * Replaces the worst ratio if the given one is larger or is the first.
         *
         * @param ratio ratio of a pair.
         * @param timeSeconds instant of that pair.
         */
        private fun keepWorst(ratio: Double, timeSeconds: Double) {
            if (worstTimeSeconds.isNaN() || ratio > worstRatio) {
                worstRatio = ratio
                worstTimeSeconds = timeSeconds
            }
        }
    }

    companion object {
        /** Time before a transition that belongs to its window, in seconds. */
        const val SECONDS_BEFORE = 1.0

        /** Time after a transition that belongs to its window, in seconds. */
        const val SECONDS_AFTER = 10.0

        /** Length of the windows of condition 2, in seconds. */
        const val WINDOW_SECONDS = 1.0

        /** Tolerance of the comparisons of times, in seconds. */
        const val TIME_TOLERANCE_SECONDS = 1e-6

        /** Standard deviations of the bound of both conditions. */
        private const val SIGMAS = 3.0

        /** Values stored per sample of the buffer. */
        private const val STRIDE = 6

        /** Initial capacity of the buffer, in samples: one second at more than 500 Hz. */
        private const val INITIAL_CAPACITY = 1024
    }
}
