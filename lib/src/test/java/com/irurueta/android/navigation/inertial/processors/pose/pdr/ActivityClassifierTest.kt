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

import com.irurueta.android.navigation.inertial.processors.pose.zupt.StationarityDetector
import com.irurueta.android.navigation.inertial.simulation.HandheldMotion
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.Trajectory
import com.irurueta.android.navigation.inertial.simulation.WalkSegment
import com.irurueta.android.navigation.inertial.simulation.WalkingTrajectory
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertTrue
import org.junit.Assert.fail
import org.junit.Test

/**
 * Tests of [ActivityClassifier] with synthetic step events and with streams simulated from
 * analytic walking and handheld trajectories at 50, 200 and 500 Hz.
 */
class ActivityClassifierTest {

    @Test
    fun settings_whenDefault_haveDocumentedValues() {
        val settings = ActivityClassifierSettings()

        assertEquals(4, settings.minimumSteps)
        assertEquals(4.0, settings.windowSeconds, 0.0)
        assertEquals(1.2, settings.minimumCadenceHz, 0.0)
        assertEquals(2.8, settings.maximumCadenceHz, 0.0)
        assertEquals(0.4, settings.maximumIntervalVariation, 0.0)
        assertEquals(2.5, settings.walkingExitTimeoutSeconds, 0.0)
        assertEquals(0.5, settings.restEnterSeconds, 0.0)
    }

    @Test
    fun settings_whenInvalid_throwIllegalArgumentException() {
        val invalid = listOf<() -> Unit>(
            { ActivityClassifierSettings(minimumSteps = 1) },
            { ActivityClassifierSettings(minimumSteps = ActivityClassifier.MAX_STEPS + 1) },
            { ActivityClassifierSettings(windowSeconds = 0.0) },
            { ActivityClassifierSettings(windowSeconds = Double.NaN) },
            { ActivityClassifierSettings(minimumCadenceHz = 0.0) },
            { ActivityClassifierSettings(maximumCadenceHz = 1.2) },
            { ActivityClassifierSettings(maximumIntervalVariation = 0.0) },
            { ActivityClassifierSettings(walkingExitTimeoutSeconds = -1.0) },
            { ActivityClassifierSettings(restEnterSeconds = -0.1) },
            { ActivityClassifierSettings(restEnterSeconds = Double.POSITIVE_INFINITY) }
        )
        for (block in invalid) {
            try {
                block()
                fail("expected IllegalArgumentException")
            } catch (_: IllegalArgumentException) {
            }
        }
    }

    @Test
    fun constructor_startsUnknown() {
        val classifier = ActivityClassifier()

        assertEquals(ActivityState.UNKNOWN, classifier.state)
        assertEquals(0, classifier.walkingStepCount)
    }

    @Test
    fun process_whenRestHoldsLongEnough_isAtRest() {
        val classifier = ActivityClassifier()

        assertEquals(ActivityState.UNKNOWN, classifier.process(true, false, 0L, 0L))
        assertEquals(ActivityState.UNKNOWN, classifier.process(true, false, 0L, 400_000_000L))
        assertEquals(ActivityState.AT_REST, classifier.process(true, false, 0L, 500_000_000L))
    }

    @Test
    fun process_whenNoStepsAndMoving_isUnknownUntilWindowThenHandheld() {
        val classifier = ActivityClassifier()

        assertEquals(ActivityState.UNKNOWN, classifier.process(false, false, 0L, 0L))
        assertEquals(ActivityState.UNKNOWN, classifier.process(false, false, 0L, 3_900_000_000L))
        assertEquals(
            ActivityState.HANDHELD_MOTION, classifier.process(false, false, 0L, 4_000_000_000L)
        )
    }

    @Test
    fun process_whenRegularCadence_isWalkingAfterMinimumStepsAndExitsAfterTimeout() {
        val classifier = ActivityClassifier()
        val period = 500_000_000L
        for (k in 1..3) {
            assertNotEquals(
                ActivityState.WALKING, classifier.process(false, true, k * period, k * period)
            )
        }
        assertEquals(ActivityState.WALKING, classifier.process(false, true, 4 * period, 4 * period))
        assertEquals(1, classifier.walkingStepCount)

        // no more steps: still walking within the timeout, handheld after it
        assertEquals(
            ActivityState.WALKING, classifier.process(false, false, 0L, 4 * period + 2_400_000_000L)
        )
        assertEquals(
            ActivityState.HANDHELD_MOTION,
            classifier.process(false, false, 0L, 4 * period + 2_600_000_000L)
        )

        // the history was discarded: walking needs the minimum steps again
        assertNotEquals(
            ActivityState.WALKING,
            classifier.process(false, true, 6_000_000_000L, 6_000_000_000L)
        )
    }

    @Test
    fun process_whenOneStepIsMissed_keepsWalkingAndOnlyThatStepIsInvalid() {
        for (cadence in doubleArrayOf(1.25, 1.9, 2.7)) {
            val classifier = ActivityClassifier()
            val period = (1e9 / cadence).toLong()
            for (k in 1..20) {
                if (k == 10) {
                    // missed: only samples without a step go by
                    assertEquals(
                        ActivityState.WALKING, classifier.process(false, false, 0L, k * period)
                    )
                    assertFalse(classifier.isWalkingStep)
                    continue
                }
                val state = classifier.process(false, true, k * period, k * period)
                val message = "cadence $cadence step $k"
                if (k >= 4) {
                    assertEquals(message, ActivityState.WALKING, state)
                }
                assertEquals(message, k >= 4 && k != 11, classifier.isWalkingStep)
            }
            assertEquals(15, classifier.walkingStepCount)
        }
    }

    @Test
    fun process_whenOneStepIsSpurious_keepsWalking() {
        val classifier = ActivityClassifier()
        val period = 500_000_000L
        for (k in 1..8) {
            classifier.process(false, true, k * period, k * period)
        }

        val spurious = 8 * period + 260_000_000L
        assertEquals(ActivityState.WALKING, classifier.process(false, true, spurious, spurious))
        assertFalse(classifier.isWalkingStep)
        for (k in 9..14) {
            assertEquals(
                ActivityState.WALKING, classifier.process(false, true, k * period, k * period)
            )
        }
        assertTrue(classifier.isWalkingStep)
    }

    @Test
    fun process_whenPaceChangesAbruptlyWhileWalking_stopsWalkingUntilRecognisedAgain() {
        val classifier = ActivityClassifier(ActivityClassifierSettings(maximumIntervalVariation = 0.2))
        val period = 400_000_000L
        for (k in 1..8) {
            classifier.process(false, true, k * period, k * period)
        }
        val base = 8 * period
        val slow = 700_000_000L
        for (k in 1..3) {
            classifier.process(false, true, base + k * slow, base + k * slow)
            assertFalse(classifier.isWalkingStep)
        }
        classifier.process(false, true, base + 4 * slow, base + 4 * slow)
        classifier.process(false, true, base + 5 * slow, base + 5 * slow)
        classifier.process(false, true, base + 6 * slow, base + 6 * slow)
        classifier.process(false, true, base + 7 * slow, base + 7 * slow)
        assertTrue(classifier.isWalkingStep)
    }

    @Test
    fun process_whenCadenceOutOfRangeOrIrregular_isNotWalking() {
        val cases = listOf(
            longArrayOf(0, 1_000_000_000, 2_000_000_000, 3_000_000_000), // 1 Hz
            longArrayOf(0, 300_000_000, 600_000_000, 900_000_000), // 3.3 Hz
            longArrayOf(0, 500_000_000, 1_700_000_000, 2_200_000_000) // irregular
        )
        for (times in cases) {
            val classifier = ActivityClassifier()
            for (t in times) {
                assertNotEquals(ActivityState.WALKING, classifier.process(false, true, t, t))
            }
        }
    }

    @Test
    fun process_whenStepsWhileAtRest_areIgnored() {
        val classifier = ActivityClassifier()
        val period = 500_000_000L
        for (k in 0..10) {
            val state = classifier.process(true, true, k * period, k * period)
            assertNotEquals(ActivityState.WALKING, state)
        }
        assertEquals(ActivityState.AT_REST, classifier.state)
    }

    @Test
    fun process_whenWalkingThenRestThenWalking_transitions() {
        val classifier = ActivityClassifier()
        val period = 500_000_000L
        var t = 0L
        for (k in 1..6) {
            t = k * period
            classifier.process(false, true, t, t)
        }
        assertEquals(ActivityState.WALKING, classifier.state)

        // rest verdict not yet confirmed: still walking
        t += 200_000_000L
        assertEquals(ActivityState.WALKING, classifier.process(true, false, 0L, t))
        t += 600_000_000L
        assertEquals(ActivityState.AT_REST, classifier.process(true, false, 0L, t))

        // motion starts: handheld until a gait is recognised
        t += period
        assertEquals(ActivityState.HANDHELD_MOTION, classifier.process(false, false, 0L, t))
        for (k in 1..4) {
            t += period
            classifier.process(false, true, t, t)
        }
        assertEquals(ActivityState.WALKING, classifier.state)
    }

    @Test
    fun process_whenRestUnconfirmedAndWalkingTimesOut_leavesWalking() {
        val classifier = ActivityClassifier(ActivityClassifierSettings(restEnterSeconds = 10.0))
        val period = 500_000_000L
        for (k in 1..5) {
            classifier.process(false, true, k * period, k * period)
        }
        assertEquals(ActivityState.WALKING, classifier.state)

        assertEquals(
            ActivityState.HANDHELD_MOTION,
            classifier.process(true, false, 0L, 5 * period + 3_000_000_000L)
        )
    }

    @Test
    fun process_whenMoreStepsThanCapacity_keepsClassifying() {
        val settings = ActivityClassifierSettings(windowSeconds = 60.0)
        val classifier = ActivityClassifier(settings)
        val period = 400_000_000L
        for (k in 1..100) {
            classifier.process(false, true, k * period, k * period)
        }
        assertEquals(ActivityState.WALKING, classifier.state)
    }

    @Test
    fun process_whenRepeatedStepTime_isIgnored() {
        val classifier = ActivityClassifier()
        val period = 500_000_000L
        for (k in 1..3) {
            classifier.process(false, true, k * period, k * period)
        }
        // the same step time again must not count as a fourth step
        assertNotEquals(ActivityState.WALKING, classifier.process(false, true, 3 * period, 3 * period))
    }

    @Test
    fun process_whenWindowSlides_dropsOldSteps() {
        val classifier = ActivityClassifier()
        classifier.process(false, true, 0L, 0L)
        classifier.process(false, true, 500_000_000L, 500_000_000L)
        // a pause longer than the window: previous steps do not count
        val base = 10_000_000_000L
        for (k in 0..2) {
            val t = base + k * 500_000_000L
            assertNotEquals(ActivityState.WALKING, classifier.process(false, true, t, t))
        }
        val t = base + 1_500_000_000L
        assertEquals(ActivityState.WALKING, classifier.process(false, true, t, t))
    }

    @Test
    fun process_whenTimestampGoesBackwards_resets() {
        val classifier = ActivityClassifier()
        classifier.process(true, false, 0L, 0L)
        classifier.process(true, false, 0L, 1_000_000_000L)
        assertEquals(ActivityState.AT_REST, classifier.state)

        assertEquals(ActivityState.UNKNOWN, classifier.process(false, false, 0L, 500_000_000L))
    }

    @Test
    fun reset_discardsState() {
        val classifier = ActivityClassifier()
        val period = 500_000_000L
        for (k in 1..5) {
            classifier.process(false, true, k * period, k * period)
        }
        assertEquals(ActivityState.WALKING, classifier.state)

        classifier.reset()

        assertEquals(ActivityState.UNKNOWN, classifier.state)
        assertEquals(0, classifier.walkingStepCount)
        assertNotEquals(ActivityState.WALKING, classifier.process(false, true, 100L, 100L))
    }

    @Test
    fun settings_whenChanged_applyFromNextSample() {
        val classifier = ActivityClassifier()
        classifier.settings = ActivityClassifierSettings(minimumSteps = 2)
        val period = 500_000_000L

        classifier.process(false, true, period, period)
        assertEquals(ActivityState.WALKING, classifier.process(false, true, 2 * period, 2 * period))
        assertEquals(2, classifier.settings.minimumSteps)
    }

    @Test
    fun process_whenSimulatedWalkWithStops_followsRestWalkRest() {
        val trajectory = WalkingTrajectory(
            listOf(
                WalkSegment.Stop(3.0), WalkSegment.Straight(25.0), WalkSegment.Stop(5.0)
            )
        )
        val walkStart = 3.0
        val walkEnd = trajectory.durationSeconds - 5.0
        for (rate in RATES) {
            val run = run(trajectory, rate)
            var walkingSeen = 0
            for ((t, state) in run.states) {
                val message = "rate $rate t $t state $state"
                if (t in 2.0..2.9) {
                    assertEquals(message, ActivityState.AT_REST, state)
                }
                if (t < walkStart) {
                    assertNotEquals(message, ActivityState.WALKING, state)
                }
                if (t in (walkStart + 5.0)..(walkEnd - 3.0)) {
                    assertEquals(message, ActivityState.WALKING, state)
                    walkingSeen++
                }
                if (t > trajectory.durationSeconds - 1.5) {
                    assertEquals(message, ActivityState.AT_REST, state)
                }
            }
            assertTrue("rate $rate", walkingSeen > 0)
        }
    }

    @Test
    fun process_whenHandheldNonWalkingMotion_neverWalksAndCountsNoSteps() {
        val trajectories = listOf(
            "slow swing" to HandheldMotion.slowSwing(duration = 20.0),
            "rotate in place" to HandheldMotion.rotateInPlace(duration = 20.0),
            "tremor" to HandheldMotion.tremorWithTranslation(seed = 3L, duration = 20.0)
        )
        for ((name, trajectory) in trajectories) {
            for (rate in RATES) {
                val run = run(trajectory, rate)
                assertEquals("$name rate $rate steps", 0, run.stepCount)
                for ((t, state) in run.states) {
                    assertNotEquals("$name rate $rate t $t", ActivityState.WALKING, state)
                }
                assertFalse(name, run.states.isEmpty())
            }
        }
    }

    private class Run(val states: List<Pair<Double, ActivityState>>, val stepCount: Int)

    private fun run(trajectory: Trajectory, rate: Int): Run {
        val samples = SensorStreamSimulator.simulate(
            trajectory, rate, ImuErrorModel.TYPICAL_PHONE, timestampJitterNs = 100_000
        )
        val stationarity = StationarityDetector()
        val steps = StepDetector()
        val classifier = ActivityClassifier()
        val first = samples.first().timestampNs
        val states = ArrayList<Pair<Double, ActivityState>>(samples.size)
        for (sample in samples) {
            val a = sample.accelerometer
            val w = sample.gyroscope
            stationarity.process(a[0], a[1], a[2], w[0], w[1], w[2], sample.timestampNs)
            val stepped = steps.process(a[0], a[1], a[2], sample.timestampNs)
            val state = classifier.process(
                stationarity.isStationary, stepped, steps.stepTimeNs, sample.timestampNs
            )
            states.add((sample.timestampNs - first) * 1e-9 to state)
        }
        return Run(states, steps.stepCount)
    }

    private companion object {
        val RATES = intArrayOf(50, 200, 500)
    }
}
