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

import kotlin.math.sqrt
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test

class HandoverSmoothnessMetricTest {

    @Test
    fun add_whenNoError_holdsBothConditions() {
        // the estimate moves with the truth, at a constant offset
        val metric = HandoverSmoothnessMetric(doubleArrayOf(TRANSITION))
        for (i in 0..200) {
            val t = i / RATE
            metric.add(t, 2.0 * t + 5.0, -t - 3.0, 2.0 * t, -t, 1.0)
        }

        assertEquals(200L, metric.wholeRun.evaluatedCount)
        // b in [4, 15] s
        assertEquals(111L, metric.transitionWindows.evaluatedCount)
        // a in [4, 15] s
        assertEquals(111L, metric.transition(0).evaluatedCount)
        for (statistic in listOf(metric.wholeRun, metric.transitionWindows, metric.transition(0))) {
            assertTrue(statistic.holds)
            assertEquals(0.0, statistic.worstRatio, ABSOLUTE_ERROR)
        }
    }

    @Test
    fun add_whenStepJustBelowConditionOne_holds() {
        val metric = run(stepTime = 8.0, step = 2.999)

        assertTrue(metric.wholeRun.holds)
        assertTrue(metric.transitionWindows.holds)
        assertTrue(metric.transition(0).holds)
        assertEquals(2.999 / 3.0, metric.wholeRun.worstRatio, ABSOLUTE_ERROR)
        assertEquals(8.0, metric.wholeRun.worstTimeSeconds, ABSOLUTE_ERROR)
    }

    @Test
    fun add_whenStepAtOrJustAboveConditionOne_violatesOnlyConditionOne() {
        for (step in listOf(3.0, 3.001)) {
            val metric = run(stepTime = 8.0, step = step)

            assertEquals(1L, metric.wholeRun.violationCount)
            assertEquals(1L, metric.transitionWindows.violationCount)
            assertFalse(metric.wholeRun.holds)
            assertEquals(8.0, metric.transitionWindows.worstTimeSeconds, ABSOLUTE_ERROR)
            assertTrue(metric.transition(0).holds)
        }
    }

    @Test
    fun add_whenStepAroundConditionTwoThreshold_countsWindows() {
        val threshold = 3.0 * sqrt(2.0)

        val below = run(stepTime = 8.0, step = threshold - 0.001)
        val above = run(stepTime = 8.0, step = threshold + 0.001)

        assertTrue(below.transition(0).holds)
        assertTrue(below.transition(0).worstRatio < 1.0)
        // the ten windows that start in [7.0, 7.9] s contain the step
        assertEquals(10L, above.transition(0).violationCount)
        assertEquals((threshold + 0.001) / threshold, above.transition(0).worstRatio, ABSOLUTE_ERROR)
        assertEquals(7.0, above.transition(0).worstTimeSeconds, ABSOLUTE_ERROR)
    }

    @Test
    fun add_whenDeviationsDiffer_usesEndForConditionOneAndBothForConditionTwo() {
        val metric = HandoverSmoothnessMetric(doubleArrayOf(TRANSITION))
        for (i in 0..200) {
            val after = i >= 80
            metric.add(i / RATE, if (after) 6.0 else 0.0, 0.0, 0.0, 0.0, if (after) 4.0 else 3.0)
        }

        assertEquals(6.0 / 12.0, metric.wholeRun.worstRatio, ABSOLUTE_ERROR)
        assertEquals(6.0 / 15.0, metric.transition(0).worstRatio, ABSOLUTE_ERROR)
    }

    @Test
    fun add_whenStepOutsideTransitionWindows_onlyCountsInWholeRun() {
        val metric = run(stepTime = 2.5, step = 10.0)

        assertEquals(1L, metric.wholeRun.violationCount)
        assertTrue(metric.transitionWindows.holds)
        assertTrue(metric.transition(0).holds)
    }

    @Test
    fun add_whenWindowStraddlesStartOfTransition_onlyCountsStartsInside() {
        val metric = run(stepTime = 4.5, step = 10.0)

        // starts in [4.0, 4.4] s; those in [3.5, 3.9] s are before the transition window
        assertEquals(5L, metric.transition(0).violationCount)
        assertEquals(4.0, metric.transition(0).worstTimeSeconds, ABSOLUTE_ERROR)
        assertEquals(1L, metric.transitionWindows.violationCount)
    }

    @Test
    fun add_whenWindowStraddlesEndOfTransition_usesSamplesAfterIt() {
        val metric = run(stepTime = 15.5, step = 10.0)

        // starts in [14.5, 15.0] s end after the step and after the transition window
        assertEquals(6L, metric.transition(0).violationCount)
        assertTrue(metric.transitionWindows.holds)
    }

    @Test
    fun add_whenSeveralTransitions_keepsEachOne() {
        val metric = HandoverSmoothnessMetric(doubleArrayOf(5.0, 30.0, 6.0))
        feed(metric, stepTime = 8.0, step = 10.0)

        assertEquals(3, metric.transitionCount)
        assertEquals(10L, metric.transition(0).violationCount)
        assertEquals(0L, metric.transition(1).evaluatedCount)
        assertTrue(metric.transition(1).worstTimeSeconds.isNaN())
        assertEquals(10L, metric.transition(2).violationCount)
        assertEquals(1L, metric.transitionWindows.violationCount)
    }

    @Test
    fun add_whenZeroDeviationAndNoError_holds() {
        val metric = run(stepTime = 8.0, step = 0.0, deviation = 0.0)

        assertTrue(metric.wholeRun.holds)
        assertTrue(metric.transition(0).holds)
        assertEquals(0.0, metric.transition(0).worstRatio, 0.0)
    }

    @Test
    fun add_whenZeroDeviationAndError_violatesWithInfiniteRatio() {
        val metric = run(stepTime = 8.0, step = 1e-6, deviation = 0.0)

        assertEquals(1L, metric.wholeRun.violationCount)
        assertEquals(Double.POSITIVE_INFINITY, metric.wholeRun.worstRatio, 0.0)
        assertEquals(10L, metric.transition(0).violationCount)
        assertEquals(Double.POSITIVE_INFINITY, metric.transition(0).worstRatio, 0.0)
    }

    @Test
    fun add_whenEstimateNotFinite_violates() {
        val metric = run(stepTime = 8.0, step = Double.NaN)

        assertFalse(metric.wholeRun.holds)
        assertEquals(Double.POSITIVE_INFINITY, metric.wholeRun.worstRatio, 0.0)
    }

    @Test
    fun add_whenSamplesIrregular_endsWindowAtFirstSampleOneSecondLater() {
        val metric = HandoverSmoothnessMetric(doubleArrayOf(0.0))
        metric.add(0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
        metric.add(0.9, 0.0, 0.0, 0.0, 0.0, 1.0)
        metric.add(1.3, 0.0, 5.0, 0.0, 0.0, 1.0)
        metric.add(1.4, 0.0, 0.0, 0.0, 0.0, 1.0)

        assertEquals(1L, metric.transition(0).evaluatedCount)
        assertEquals(5.0 / (3.0 * sqrt(2.0)), metric.transition(0).worstRatio, ABSOLUTE_ERROR)
    }

    @Test
    fun add_whenMoreSamplesPerSecondThanInitialCapacity_keepsAllWindows() {
        val rate = 3000.0
        val metric = HandoverSmoothnessMetric(doubleArrayOf(TRANSITION))
        // the buffer is first filled partially and wraps around before it grows
        var t = 0.0
        var i = 0
        while (t < 7.0) {
            metric.add(t, 0.0, 0.0, 0.0, 0.0, 1.0)
            i++
            t = if (t < 6.0) i / RATE else t + 1.0 / rate
        }
        val start = t
        for (j in 0..6000) {
            val time = start + j / rate
            metric.add(time, if (j >= 3000) 10.0 else 0.0, 0.0, 0.0, 0.0, 1.0)
        }

        assertEquals(3000L, metric.transition(0).violationCount)
    }

    @Test
    fun add_whenReinitialised_countsTheViolationsThatCoincide() {
        val metric = HandoverSmoothnessMetric(doubleArrayOf(TRANSITION))
        val other = HandoverSmoothnessMetric(doubleArrayOf(TRANSITION))
        // two jumps of 10 m: the first one coincides with a re-initialisation
        for (i in 0..200) {
            val t = TRANSITION + i * 0.1
            val north = if (i >= 80) 20.0 else if (i >= 50) 10.0 else 0.0
            metric.add(t, north, 0.0, 0.0, 0.0, 1.0, reinitialised = i == 50)
        }
        other.add(metric)

        for (statistic in listOf(other.wholeRun, other.transitionWindows)) {
            assertEquals(1L, statistic.reinitialisationViolationCount)
        }
        assertEquals(2L, other.wholeRun.violationCount)
        // the ten windows of 1 s that contain the first jump
        assertEquals(10L, other.transition(0).reinitialisationViolationCount)
        assertTrue(other.transition(0).violationCount > 10L)
        assertEquals(TRANSITION, other.transitionTime(0), 0.0)
    }

    @Test
    fun addOther_poolsStatistics() {
        val pooled = HandoverSmoothnessMetric(doubleArrayOf(TRANSITION))
        pooled.add(run(stepTime = 8.0, step = 2.0))
        pooled.add(run(stepTime = 9.0, step = 10.0))
        pooled.add(run(stepTime = 7.0, step = 5.0))

        assertEquals(600L, pooled.wholeRun.evaluatedCount)
        assertEquals(2L, pooled.wholeRun.violationCount)
        assertEquals(10.0 / 3.0, pooled.wholeRun.worstRatio, ABSOLUTE_ERROR)
        assertEquals(9.0, pooled.wholeRun.worstTimeSeconds, ABSOLUTE_ERROR)
        assertEquals(20L, pooled.transition(0).violationCount)
        assertEquals(8.0, pooled.transition(0).worstTimeSeconds, ABSOLUTE_ERROR)
    }

    @Test(expected = IllegalArgumentException::class)
    fun addOther_whenTransitionsDiffer_throwsIllegalArgumentException() {
        HandoverSmoothnessMetric(doubleArrayOf(1.0)).add(
            HandoverSmoothnessMetric(doubleArrayOf(2.0))
        )
    }

    @Test(expected = IllegalArgumentException::class)
    fun constructor_whenTransitionNotFinite_throwsIllegalArgumentException() {
        HandoverSmoothnessMetric(doubleArrayOf(Double.NaN))
    }

    @Test(expected = IllegalArgumentException::class)
    fun add_whenTimeDoesNotIncrease_throwsIllegalArgumentException() {
        val metric = HandoverSmoothnessMetric(doubleArrayOf(TRANSITION))
        metric.add(1.0, 0.0, 0.0, 0.0, 0.0, 1.0)
        metric.add(1.0, 0.0, 0.0, 0.0, 0.0, 1.0)
    }

    @Test(expected = IllegalArgumentException::class)
    fun add_whenDeviationNegative_throwsIllegalArgumentException() {
        HandoverSmoothnessMetric(doubleArrayOf(TRANSITION)).add(0.0, 0.0, 0.0, 0.0, 0.0, -1.0)
    }

    /**
     * Runs 20 s at [RATE] with one transition at [TRANSITION], a device at rest and an estimate
     * that steps north.
     *
     * @param stepTime time of the first sample after the step, in seconds.
     * @param step length of the step, in meters.
     * @param deviation standard deviation of every sample, in meters.
     * @return the metric of the run.
     */
    private fun run(
        stepTime: Double,
        step: Double,
        deviation: Double = 1.0
    ): HandoverSmoothnessMetric {
        val metric = HandoverSmoothnessMetric(doubleArrayOf(TRANSITION))
        feed(metric, stepTime, step, deviation)
        return metric
    }

    /**
     * Feeds the samples of [run] to a metric.
     *
     * @param metric metric to feed.
     * @param stepTime time of the first sample after the step, in seconds.
     * @param step length of the step, in meters.
     * @param deviation standard deviation of every sample, in meters.
     */
    private fun feed(
        metric: HandoverSmoothnessMetric,
        stepTime: Double,
        step: Double,
        deviation: Double = 1.0
    ) {
        for (i in 0..200) {
            val t = i / RATE
            val north = if (t >= stepTime) step else 0.0
            metric.add(t, north, 0.0, 0.0, 0.0, deviation)
        }
    }

    private companion object {
        /** Sample rate of the hand-made sequences, in hertz. */
        const val RATE = 10.0

        /** Transition of the hand-made sequences, in seconds. */
        const val TRANSITION = 5.0

        /** Tolerance of the comparisons. */
        const val ABSOLUTE_ERROR = 1e-9
    }
}
