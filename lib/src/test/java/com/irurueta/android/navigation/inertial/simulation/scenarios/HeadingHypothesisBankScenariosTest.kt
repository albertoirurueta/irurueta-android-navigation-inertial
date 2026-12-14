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
package com.irurueta.android.navigation.inertial.simulation.scenarios

import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementKind
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingState
import com.irurueta.android.navigation.inertial.processors.external.OnExternalMeasurementProcessedListener
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionFrame
import com.irurueta.android.navigation.inertial.simulation.HeadingOffsets
import com.irurueta.android.navigation.inertial.simulation.Metrics
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.FixNoise
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Source
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Streams
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.TRUE_NED_ALIGNMENT_YAW_RAD
import com.irurueta.algebra.Matrix
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.NEDVelocity
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Ignore
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import java.util.concurrent.Callable
import java.util.concurrent.Executors
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.ln
import kotlin.math.max
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Multiple-hypothesis evaluation of the yaw of the map alignment (#58, Task 10 of its plan),
 * against the coarse initialisation of `HeadingAidingScenariosTest`, which fails its decision
 * rule (Task 9.5). Test code only: nothing here is a production filter bank.
 *
 * ## The bank
 *
 * Twelve [LocalPoseProcessor]s with [HeadingAidingSettings.alignmentKnown] take the same inertial
 * samples, injected attitude and position fixes of one run of [WalkingWifiScenario.standard]
 * ([HeadingAidingFixture]: the runs and fix seeds of `HeadingAidingScenariosTest`). They differ
 * only in the yaw of the [LocalPoseProcessor.mapAlignment] they are given: 0°, 30°, …, 330°, with
 * a standard deviation of 15° ([HeadingAidingSettings.knownYawStandardDeviationRad], half the
 * spacing, 0.26 rad).
 *
 * **Translation of a hypothesis.** The first fix of the scenario is taken at the first sample,
 * when the device is at the origin of its start frame, so the translation of the alignment is
 * that fix for every yaw (no lever arm): `x`, `y` and height of the fix, with
 * [HeadingAidingSettings.knownPositionStandardDeviationMeters] the square root of the mean
 * horizontal variance the fix reports (4 m). That fix is then not enqueued in the hypotheses,
 * so that it is not used twice. It assumes what a caller can do: hold the samples until the
 * first fix is delivered (0.5 s here) and start the bank at the sample of its timestamp. Nothing
 * of the truth is given to a hypothesis; the height of the alignment has the error of the fix
 * (2 m), which is the same in the twelve.
 *
 * **Selection.** Each hypothesis accumulates
 * [com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementResult.normalisedInnovationSquared]
 * of the position fixes that were applied to it, as its
 * [LocalPoseProcessor.externalMeasurementListener] reports them: `δzᵀ S⁻¹ δz` of the pipeline of
 * #57, with `δz` the fix minus the position at its time (3 components), and
 * `S = P_position + R` from the covariance the filter has when the fix is processed, before its
 * update. The selected hypothesis is the one with the smallest sum after 15 s (the fixes taken
 * at 3 to 12 s, 4 of them), after 30 s (3 to 27 s, 9) and, for reference, at the end (19). The
 * sums are comparable because every hypothesis applies the same fixes.
 *
 * ## What is measured
 *
 * The yaw error is that of `HeadingAidingScenariosTest`: [LocalPoseProcessor.getMapHeading]
 * minus the true heading of the device in the map; the reported sigma is
 * [LocalPoseProcessor.mapYawStandardDeviation]. For the true and the Kalman attitude, 50, 200
 * and 500 Hz and four start yaws, over the 40 seeds of the decision rule of Task 9.5:
 *
 * - how often the selected hypothesis is within 30° of the truth at the first sample, and is the
 *   nearest of the twelve;
 * - the yaw error at 30 s and at the last sample (59.75 s, "60 s") of the hypothesis selected at
 *   15 s and at 30 s, of the simple initialisation on the same run, and of two oracles that know
 *   the truth (the hypothesis nearest at the start, and the best one at each time), which bound
 *   what a selection rule could reach with this bank;
 * - whether the selection is better than the simple initialisation: the difference of the
 *   absolute errors of each run, averaged over the three rates of a seed (they share the fixes,
 *   so they are not independent), against its standard error over the seeds.
 *
 * The start yaw matters here, unlike for the simple initialisation, only through the offset of
 * the true yaw from the grid of hypotheses: 0° for the start yaws 0° and 90°, 1° for 179° and
 * 15° (the worst case) for −135°. The start yaws 0° and −135° run the 40 seeds; 90° and 179° run
 * the first 10, which is enough to show that 90° repeats 0° (see
 * [startYaw_onlyItsOffsetFromTheGridOfHypothesesMatters]).
 *
 * Every figure is printed with the prefix `HEADING|` for the documentation. Nothing is tuned to
 * make a figure pass: what does not hold is an `@Ignore`d test that asserts the expected
 * behaviour.
 *
 * ## Outcome (simulation only, December 2026)
 *
 * Figures over the three rates (120 runs of 40 seeds, independent fix seeds, rule of the plan);
 * the pairs are the start yaws 0° and −135°. With the true attitude the rates differ by less
 * than 2°; with the Kalman attitude they differ much (see the tables per rate), 50 Hz being the
 * worst.
 *
 * - **The selection does not find the hypothesis in 30 s.** The selected hypothesis is within
 *   30° of the truth in 0.475 / 0.375 of the runs after 15 s and in 0.650 / 0.458 after 30 s
 *   with the true attitude (0.383 / 0.300 and 0.442 / 0.475 with the Kalman one), and it is 90°
 *   or more away in 0.275 / 0.125 after 15 s and 0.075 / 0.058 after 30 s. Only with the 19
 *   fixes of the whole minute it is 0.975 / 0.917 (true; never 90° away) and 0.542 / 0.717
 *   (Kalman). A wrong hypothesis adds little to its innovations: the fix noise and the 4 m of
 *   the translation dominate `S`, and the filter moves its position and velocity to the fixes.
 * - **The selected hypothesis is worse than the simple initialisation.** True attitude, yaw
 *   error rms at 30 s / 60 s: simple 25.6° / 13.9°; selected at 15 s 63.0° / 39.7° and
 *   59.6° / 37.9°; selected at 30 s 44.0° / 22.8° and 45.2° / 25.4°. Per seed the absolute
 *   error is 7.4° to 31.2° larger, 3.5 to 5.4 standard errors. Kalman attitude: simple
 *   37.3° / 22.5°, selected at 30 s 56.9° / 44.6° and 57.0° / 46.4° (2.2 to 3.2 standard
 *   errors). The reported sigma of the selected hypothesis (19.6° at 30 s) does not cover its
 *   error (0.53 to 0.63 within 2 sigma). "Within 5° after 30 s" holds in 0.10 / 0.06 of the
 *   runs (0.19 for the simple initialisation).
 * - **Re-selecting with every fix does not help consistently.** At 60 s, with the 19 fixes, it
 *   gives 11.8° / 11.6° against 13.9° with the true attitude: no difference (0.9 to 1.4
 *   standard errors). With the Kalman attitude it is better at 200 Hz (14.6° / 13.5° against
 *   21.2°, 3.9 to 4.2 standard errors), the same at 500 Hz (15.8° / 16.9° against 16.5°) and
 *   much worse at 50 Hz (61.6° / 57.1° against 28.2°); over the rates 37.7° / 35.3° against
 *   22.5°.
 * - **The largest likelihood selects the same.** Adding `ln det S` (the weight of a
 *   multiple-model filter) changes no share by more than 0.03.
 * - **The bank does contain a better start.** The hypothesis nearest to the truth (an oracle)
 *   has 6.8° / 15.9° at 30 s and 9.4° / 10.4° at 60 s with the true attitude (9.1° / 21.2° and
 *   20.1° / 23.8° with the Kalman one). But a hypothesis that starts 15° off still has a mean
 *   error of 14.3° at 30 s with a reported sigma of 19.4°: the filter hardly corrects the
 *   heading with these fixes, whatever the start, as `HeadingAidingScenariosTest` found (about
 *   twice the information bound).
 * - **Start yaw.** A start yaw 90° larger gives the same errors (below 1e-10°) and the same
 *   selections: only the offset from the grid matters.
 * - **Fixes of the fixture seeds.** The same conclusions, with a worse selection (0.175 within
 *   30° after 15 s, 0.417 after 30 s).
 * - **Simple initialisation over 40 seeds.** 25.6° / 13.9° rms with the true attitude, against
 *   19.4° to 19.8° / 15.5° to 15.9° over the first 10 seeds (the table of
 *   `HeadingAidingScenariosTest`, reproduced here run by run).
 *
 * **Recommendation.** No follow-up issue for a production bank of this kind: selected by the
 * accumulated innovation at 15 s or 30 s it is worse than the simple initialisation, selected
 * again with every fix it is better in one of six sources and rates after a whole minute, it costs 12
 * processors, and the likelihood does not change it. What limits the heading is the use the
 * filter makes of the fixes after the start, not the start; that is where a follow-up should
 * look (for example the rigid fit kept over the whole buffer, or the heading process noise).
 */
@RunWith(RobolectricTestRunner::class)
class HeadingHypothesisBankScenariosTest {

    /**
     * The sums of the hypotheses of a run are comparable: all of them apply the same number of
     * fixes with a finite normalised innovation, and none restarts its filter.
     */
    @Test
    fun bank_everyHypothesisAppliesTheSameFixes() {
        println(HEADER)
        for (case in CASES) {
            for (rate in ScenarioSupport.RATES_HZ) {
                val runs = results(rate, case)
                val tracks = runs.flatMap { it.hypotheses }
                println(
                    ("HEADING|bank|fixes|%s|%d Hz|n=%d|hypotheses=%d|fixes applied by 15 s=%d to %d|" +
                            "by 30 s=%d to %d|by 60 s=%d to %d|fixes without a normalised " +
                            "innovation=%d|filter faults=%d|first fix to first sample: max=%.4f s|" +
                            "sigma of the translation=%.3f m|normalised innovation computed here " +
                            "against the reported one: largest relative difference=%.2e").format(
                        case.label, rate, runs.size, runs.first().hypotheses.size,
                        tracks.minOf { it.fixes[AT_15] }, tracks.maxOf { it.fixes[AT_15] },
                        tracks.minOf { it.fixes[AT_30] }, tracks.maxOf { it.fixes[AT_30] },
                        tracks.minOf { it.fixes[AT_60] }, tracks.maxOf { it.fixes[AT_60] },
                        tracks.sumOf { it.fixesWithoutInnovation }, tracks.sumOf { it.filterFaults },
                        tracks.maxOf { it.anchorOffsetSeconds }, tracks.first().translationSigma,
                        tracks.maxOf { it.innovationMismatch }
                    )
                )
                for (track in tracks) {
                    assertEquals(FIXES_BY_15, track.fixes[AT_15])
                    assertEquals(FIXES_BY_30, track.fixes[AT_30])
                    assertEquals(FIXES_BY_60, track.fixes[AT_60])
                    assertEquals(0, track.fixesWithoutInnovation)
                    assertEquals(0, track.filterFaults)
                    assertTrue(
                        "normalised innovation off by ${track.innovationMismatch}",
                        track.innovationMismatch < INNOVATION_TOLERANCE
                    )
                    assertEquals(HeadingAidingState.ALIGNED, track.points[AT_60].state)
                }
            }
        }
    }

    /**
     * The simple initialisation of these runs is that of `HeadingAidingScenariosTest`: aligned
     * before 30 s in every run. Its figures over the first 10 seeds are printed to be compared
     * with the convergence table of that class.
     */
    @Test
    fun simpleInitialisation_isAlignedBefore30sInEveryRun() {
        println(HEADER)
        for (case in CASES) {
            for (rate in ScenarioSupport.RATES_HZ) {
                val runs = results(rate, case)
                val first = runs.take(TASK_9_SEEDS).map { it.simple }
                println(
                    ("HEADING|bank|simple initialisation, seeds 1 to %d|%s|%d Hz|n=%d|" +
                            "aligned at %.2f to %.2f s|%s|%s").format(
                        TASK_9_SEEDS, case.label, rate, first.size,
                        first.minOf { it.alignTime }, first.maxOf { it.alignTime },
                        errors(first, AT_30), errors(first, AT_60)
                    )
                )
                for (run in runs) {
                    assertTrue(
                        "${case.label}, $rate Hz: aligned at ${run.simple.alignTime} s",
                        run.simple.alignTime < SELECTION_SECONDS[AT_30]
                    )
                }
            }
        }
    }

    /**
     * Measures the selection: how often the hypothesis with the smallest sum is the nearest to
     * the truth and within 30° of it, for both rules. What holds is asserted: the share within
     * 30° does not decrease with the number of fixes, and with the true attitude and the 19
     * fixes of the run no hypothesis 90° or more from the truth is selected.
     */
    @Test
    fun selection_improvesWithTheNumberOfFixesAndWithAllOfThemIsNotAGrossErrorWithTheTrueAttitude() {
        println(HEADER)
        val failures = ArrayList<String>()
        for (case in CASES) {
            for (rate in ScenarioSupport.RATES_HZ) {
                for (rule in Rule.entries) {
                    println(selectionLine(case.label, "$rate Hz", rule, results(rate, case)))
                }
            }
            val pooled = allRates(case)
            for (rule in Rule.entries) {
                println(selectionLine(case.label, "all rates", rule, pooled))
                if (case.seeds < FULL_SEEDS) {
                    continue
                }
                val shares = CHECKPOINT_LABELS.indices.map { shareWithin30(pooled, it, rule) }
                if (!(shares[AT_15] <= shares[AT_30] && shares[AT_30] <= shares[AT_60])) {
                    failures.add("${case.label}, ${rule.label}: within 30 deg in $shares")
                }
                if (case.source == Source.TRUE) {
                    val largest = pooled.maxOf { abs(it.selected(AT_60, rule).initialYawError) }
                    if (!(largest < GROSS_ERROR_RAD)) {
                        failures.add("${case.label}, ${rule.label}: ${deg(largest)} deg from the truth")
                    }
                }
            }
        }
        assertNone(failures)
    }

    @Ignore(
        "Expected of Task 10 (#58) and not met: the hypothesis with the smallest accumulated " +
                "normalised innovation is within 30 degrees of the truth in 0.475 (true yaw on " +
                "the grid) and 0.375 (halfway) of 120 runs after 15 s and in 0.650 and 0.458 after " +
                "30 s with the true attitude, and in 0.30 to 0.48 with the Kalman attitude (0.95 " +
                "expected). After 15 s there are 4 fixes of 4 m and after 30 s 9; a hypothesis " +
                "90 degrees off adds about one unit per fix to a sum whose noise is larger, " +
                "because the innovation covariance holds the fix noise and the 4 m of the " +
                "translation, and the filter moves its position and velocity to the fixes."
    )
    @Test
    fun selection_after15sAnd30s_isWithin30DegreesOfTheTruthInAtLeast95PercentOfTheRuns() {
        val failures = ArrayList<String>()
        for (case in CASES) {
            for (rate in ScenarioSupport.RATES_HZ) {
                val runs = results(rate, case)
                for (at in intArrayOf(AT_15, AT_30)) {
                    val share = shareWithin30(runs, at, Rule.INNOVATION)
                    if (share < SELECTION_SHARE) {
                        failures.add("${case.label}, $rate Hz, selected at ${CHECKPOINT_LABELS[at]}: $share")
                    }
                }
            }
        }
        assertNone(failures)
    }

    /**
     * Measures the yaw error of the selected hypothesis, of the simple initialisation on the
     * same runs and of the oracles, at 30 s and 60 s. What holds is asserted: the bank contains
     * a better start than the simple initialisation, because the hypothesis nearest to the truth
     * has a smaller error at 30 s.
     */
    @Test
    fun yawError_ofTheHypothesisNearestToTheTruth_isBelowThatOfTheSimpleInitialisationAt30s() {
        println(HEADER)
        val failures = ArrayList<String>()
        for (case in CASES) {
            for (rate in ScenarioSupport.RATES_HZ) {
                val runs = results(rate, case)
                for (estimator in ESTIMATORS) {
                    println(errorLine(case.label, "$rate Hz", estimator, runs))
                }
            }
            val pooled = allRates(case)
            for (estimator in ESTIMATORS) {
                println(errorLine(case.label, "all rates", estimator, pooled))
            }
            val simple = rms(pooled.map { it.simple.points[AT_30].yawError })
            val nearest = rms(pooled.map { it.nearest().points[AT_30].yawError })
            if (!(nearest < simple)) {
                failures.add("${case.label}: nearest ${deg(nearest)} deg, simple ${deg(simple)} deg")
            }
        }
        assertNone(failures)
    }

    /**
     * Compares the selected hypothesis with the simple initialisation run by run. The runs of
     * the three rates of a seed share their fixes, so the differences are averaged over the
     * rates and the standard error is that of the seeds. What holds is asserted: a hypothesis
     * selected at 15 s or at 30 s has a larger error than the simple initialisation, at 30 s and
     * at 60 s, and with the true attitude by more than two standard errors.
     */
    @Test
    fun comparison_hypothesisSelectedAt15sOr30s_isWorseThanTheSimpleInitialisation() {
        println(HEADER)
        val failures = ArrayList<String>()
        for (case in CASES) {
            for (estimator in SELECTIONS) {
                for (at in intArrayOf(AT_30, AT_60)) {
                    for (rate in ScenarioSupport.RATES_HZ) {
                        println(comparisonLine(case, estimator, at, intArrayOf(rate), "$rate Hz"))
                    }
                    println(comparisonLine(case, estimator, at, ScenarioSupport.RATES_HZ, "all rates"))
                    if (case.seeds < FULL_SEEDS || !estimator.fixedTime) {
                        continue
                    }
                    val comparison = comparison(case, estimator, at, ScenarioSupport.RATES_HZ)
                    val limit = if (case.source == Source.TRUE) {
                        -SIGNIFICANT_ERRORS * comparison.standardError
                    } else {
                        0.0
                    }
                    if (!(comparison.gain < limit)) {
                        failures.add(
                            "${case.label}, ${estimator.label}, ${CHECKPOINT_LABELS[at]}: gain " +
                                    "${deg(comparison.gain)} deg, standard error " +
                                    "${deg(comparison.standardError)} deg"
                        )
                    }
                }
            }
        }
        assertNone(failures)
    }

    @Ignore(
        "Expected of Task 10 (#58) and not met: selecting a hypothesis is not better than the " +
                "simple initialisation. Selected at 15 s or 30 s its absolute yaw error is 7.4 to " +
                "31.2 degrees larger per seed with the true attitude (3.5 to 5.4 standard errors) " +
                "and 10.6 to 23.3 degrees larger with the Kalman one; selected again with every " +
                "fix it is 0.9 to 1.8 degrees smaller at 60 s with the true attitude (0.9 to 1.4 " +
                "standard errors, not a difference) and 5.4 to 6.7 degrees larger with the " +
                "Kalman one over the three rates (better only at 200 Hz, by 6.8 to 8.6 degrees; " +
                "worse by 24 to 28 degrees at 50 Hz)."
    )
    @Test
    fun comparison_selectedHypothesisIsBetterThanTheSimpleInitialisationBeyondTheSeedSpread() {
        val failures = ArrayList<String>()
        for (case in CASES.filter { it.seeds == FULL_SEEDS }) {
            for (estimator in SELECTIONS) {
                for (at in intArrayOf(AT_30, AT_60)) {
                    val comparison = comparison(case, estimator, at, ScenarioSupport.RATES_HZ)
                    if (!(comparison.gain > SIGNIFICANT_ERRORS * comparison.standardError)) {
                        failures.add(
                            "${case.label}, ${estimator.label}, ${CHECKPOINT_LABELS[at]}: gain " +
                                    "${deg(comparison.gain)} deg, standard error " +
                                    "${deg(comparison.standardError)} deg"
                        )
                    }
                }
            }
        }
        assertNone(failures)
    }

    @Ignore(
        "Known limit (#58): the issue's \"within 5 degrees after 30 s\" is not met by the " +
                "hypothesis selected at 30 s either: 0.10 and 0.06 of 120 runs with the true " +
                "attitude and 0.05 and 0.07 with the Kalman one (0.19 and 0.06 for the simple " +
                "initialisation). The information bound of the fixes is 9.8 degrees at 30 s."
    )
    @Test
    fun yawError_ofTheHypothesisSelectedAt30s_isWithin5DegreesAt30sInEveryRun() {
        val failures = ArrayList<String>()
        for (case in CASES) {
            for (rate in ScenarioSupport.RATES_HZ) {
                val tracks = results(rate, case).map { it.selected(AT_30, Rule.INNOVATION) }
                val share = tracks.count { abs(it.points[AT_30].yawError) <= FIVE_DEGREES_RAD }
                    .toDouble() / tracks.size
                if (share < 1.0) {
                    failures.add("${case.label}, $rate Hz: $share within 5 deg at 30 s")
                }
            }
        }
        assertNone(failures)
    }

    /**
     * The bank has the symmetry of its grid: a start yaw 90° larger gives the same errors with
     * the hypothesis three places further selected, up to rounding. So the start yaw matters
     * only through the offset of the true yaw from the grid.
     */
    @Test
    fun startYaw_onlyItsOffsetFromTheGridOfHypothesesMatters() {
        println(HEADER)
        for (source in SOURCES) {
            val reference = Case(FixNoise.INDEPENDENT, source, START_YAW_ON_GRID_DEG, FULL_SEEDS)
            val turned = Case(FixNoise.INDEPENDENT, source, START_YAW_QUARTER_TURN_DEG, REDUCED_SEEDS)
            for (rate in ScenarioSupport.RATES_HZ) {
                val a = results(rate, reference).take(REDUCED_SEEDS)
                val b = results(rate, turned)
                var largest = 0.0
                var sameSelection = 0
                var selections = 0
                for (run in a.indices) {
                    for (h in a[run].hypotheses.indices) {
                        val other = b[run].hypotheses[(h + QUARTER_TURN_HYPOTHESES) % HYPOTHESES]
                        for (at in CHECKPOINT_LABELS.indices) {
                            largest = max(
                                largest,
                                abs(a[run].hypotheses[h].points[at].yawError - other.points[at].yawError)
                            )
                        }
                    }
                    for (at in CHECKPOINT_LABELS.indices) {
                        selections++
                        val expected =
                            (a[run].selectedIndex(at, Rule.INNOVATION) + QUARTER_TURN_HYPOTHESES) % HYPOTHESES
                        if (b[run].selectedIndex(at, Rule.INNOVATION) == expected) {
                            sameSelection++
                        }
                    }
                }
                println(
                    ("HEADING|bank|start yaw dependence|%s|%d Hz|n=%d|start yaw %.0f against %.0f deg|" +
                            "largest difference of the yaw error of a hypothesis and the one 90 deg " +
                            "further=%.3e deg|same selection in %d of %d").format(
                        source.label, rate, a.size, START_YAW_ON_GRID_DEG, START_YAW_QUARTER_TURN_DEG,
                        deg(largest), sameSelection, selections
                    )
                )
                assertTrue("${source.label}, $rate Hz: ${deg(largest)} deg", largest < SYMMETRY_TOLERANCE_RAD)
                assertEquals(selections, sameSelection)
            }
        }
    }

    private fun assertNone(failures: List<String>) {
        assertTrue(failures.joinToString("\n", "\n"), failures.isEmpty())
    }

    /** Share of the runs whose hypothesis selected at a time is within 30° of the truth. */
    private fun shareWithin30(runs: List<BankRun>, at: Int, rule: Rule): Double =
        runs.count { abs(it.selected(at, rule).initialYawError) <= WITHIN_RAD }.toDouble() / runs.size

    private fun selectionLine(case: String, rate: String, rule: Rule, runs: List<BankRun>): String {
        val builder = StringBuilder(
            "HEADING|bank|selection|%s|%s|n=%d|%s|".format(case, rate, runs.size, rule.label)
        )
        for (at in CHECKPOINT_LABELS.indices) {
            val selected = runs.map { it.selected(at, rule) }
            val initial = selected.map { abs(it.initialYawError) }
            builder.append(
                ("selected at %s: is the nearest=%.3f, within 30 deg of the truth at the start=%.3f, " +
                        "within 30 deg at the selection=%.3f, more than 90 deg away=%.3f, " +
                        "distance to the truth at the start mean=%.2f deg max=%.2f deg, " +
                        "rank of the nearest mean=%.2f, mean sum per fix: selected=%.3f nearest=%.3f|").format(
                    CHECKPOINT_LABELS[at],
                    runs.count { it.selected(at, rule) === it.nearest() }.toDouble() / runs.size,
                    shareWithin30(runs, at, rule),
                    selected.count { abs(it.points[at].yawError) <= WITHIN_RAD }.toDouble() / runs.size,
                    initial.count { it >= GROSS_ERROR_RAD }.toDouble() / runs.size,
                    deg(initial.average()), deg(initial.max()),
                    runs.map { it.rankOfNearest(at, rule).toDouble() }.average(),
                    selected.map { it.score[rule.ordinal][at] / it.fixes[at] }.average(),
                    runs.map { it.nearest().score[rule.ordinal][at] / it.nearest().fixes[at] }.average()
                )
            )
        }
        return builder.toString()
    }

    private fun errorLine(case: String, rate: String, estimator: Estimator, runs: List<BankRun>) =
        "HEADING|bank|yaw error|%s|%s|n=%d|%s|%s|%s".format(
            case, rate, runs.size, estimator.label,
            errors(runs.map { estimator.pick(it, AT_30) }, AT_30),
            errors(runs.map { estimator.pick(it, AT_60) }, AT_60)
        )

    /** Statistics of the metrics of some tracks at a checkpoint. */
    private fun errors(tracks: List<Track>, at: Int): String {
        val points = tracks.map { it.points[at] }
        val errors = points.map { it.yawError }
        return ("%s: yaw error rms=%.2f deg mean=%.2f deg std=%.2f deg max=%.2f deg, " +
                "sigma=%.2f deg, within 2 sigma=%.3f, within 5 deg=%.3f, within 30 deg=%.3f, " +
                "position error mean=%.2f m max=%.2f m").format(
            CHECKPOINT_LABELS[at], deg(rms(errors)), deg(errors.average()), deg(std(errors)),
            deg(errors.maxOf { abs(it) }), deg(points.map { it.sigma }.average()),
            points.count { abs(it.yawError) <= CONSISTENCY_SIGMAS * it.sigma }.toDouble() / points.size,
            errors.count { abs(it) <= FIVE_DEGREES_RAD }.toDouble() / errors.size,
            errors.count { abs(it) <= WITHIN_RAD }.toDouble() / errors.size,
            points.map { it.positionError }.average(), points.maxOf { it.positionError }
        )
    }

    private fun comparisonLine(
        case: Case,
        estimator: Estimator,
        at: Int,
        rates: IntArray,
        rateLabel: String
    ): String {
        val c = comparison(case, estimator, at, rates)
        return ("HEADING|bank|comparison|%s|%s|%s against the simple initialisation|yaw error at %s|" +
                "seeds=%d|rms: simple=%.2f deg bank=%.2f deg|simple - bank=%.2f deg|" +
                "seed spread of the simple one (std)=%.2f deg|per seed |simple| - |bank|: " +
                "mean=%.2f deg std=%.2f deg standard error=%.2f deg ratio=%.2f|" +
                "seeds where the bank is better=%d of %d|%s").format(
            case.label, rateLabel, estimator.label, CHECKPOINT_LABELS[at], c.seeds,
            deg(c.rmsSimple), deg(c.rmsBank), deg(c.rmsSimple - c.rmsBank), deg(c.spreadSimple),
            deg(c.gain), deg(c.spread), deg(c.standardError), c.gain / c.standardError,
            c.better, c.seeds,
            when {
                c.gain > SIGNIFICANT_ERRORS * c.standardError -> "BANK BETTER beyond 2 standard errors"
                -c.gain > SIGNIFICANT_ERRORS * c.standardError -> "BANK WORSE beyond 2 standard errors"
                else -> "NO DIFFERENCE beyond 2 standard errors"
            }
        )
    }

    /**
     * Compares an estimator of the bank with the simple initialisation at a checkpoint.
     *
     * @param case combination.
     * @param estimator estimator of the bank.
     * @param at index of the checkpoint.
     * @param rates rates whose runs of each seed are averaged.
     * @return the comparison.
     */
    private fun comparison(case: Case, estimator: Estimator, at: Int, rates: IntArray): Comparison {
        val simple = ArrayList<Double>()
        val bank = ArrayList<Double>()
        val gains = DoubleArray(case.seeds)
        for (rate in rates) {
            for ((seed, run) in results(rate, case).withIndex()) {
                val a = run.simple.points[at].yawError
                val b = estimator.pick(run, at).points[at].yawError
                simple.add(a)
                bank.add(b)
                gains[seed] += (abs(a) - abs(b)) / rates.size
            }
        }
        val values = gains.toList()
        val spread = std(values)
        return Comparison(
            case.seeds, rms(simple), rms(bank), std(simple), values.average(), spread,
            spread / sqrt(case.seeds.toDouble()), values.count { it > 0.0 }
        )
    }

    /** Runs of a combination at the three rates, in one list. */
    private fun allRates(case: Case): List<BankRun> =
        ScenarioSupport.RATES_HZ.flatMap { results(it, case) }

    /** Runs of a combination at a rate, one per seed, in order. */
    private fun results(rate: Int, case: Case): List<BankRun> =
        checkNotNull(campaign()[Key(rate, case)]) { "no runs of $case at $rate Hz" }

    /**
     * Runs every combination of [CASES] for each rate and seed, on a few threads. The streams of
     * a rate and seed are simulated once, used by all its combinations and released; the table is
     * gathered in the order of the tasks, so it does not depend on the scheduling.
     */
    private fun campaign(): Map<Key, List<BankRun>> {
        campaign?.let { return it }
        val start = System.nanoTime()
        val threads = (Runtime.getRuntime().availableProcessors() - 2).coerceIn(1, MAX_THREADS)
        val executor = Executors.newFixedThreadPool(threads)
        val table = LinkedHashMap<Key, MutableList<BankRun>>()
        try {
            val futures = ScenarioSupport.RATES_HZ.flatMap { rate ->
                (1L..FULL_SEEDS).map { seed ->
                    executor.submit(
                        Callable {
                            val streams = HeadingAidingFixture.streams(rate, seed, false)
                            CASES.filter { seed <= it.seeds }.map { Key(rate, it) to bank(streams, it) }
                        }
                    )
                }
            }
            for (future in futures) {
                for ((key, run) in future.get()) {
                    table.getOrPut(key) { ArrayList() }.add(run)
                }
            }
        } finally {
            executor.shutdown()
        }
        println(
            "HEADING|bank|campaign|%d runs of %d processors|%d threads|%.1f s".format(
                table.values.sumOf { it.size }, HYPOTHESES + 1, threads, (System.nanoTime() - start) * 1e-9
            )
        )
        campaign = table
        return table
    }

    /** The simple initialisation and the twelve hypotheses on one run. */
    private fun bank(streams: Streams, case: Case) = BankRun(
        run(streams, case, Double.NaN),
        List(HYPOTHESES) { run(streams, case, it * HYPOTHESIS_SPACING_RAD) }
    )

    /**
     * Feeds one realisation of the scenario to a new processor, as `HeadingAidingScenariosTest`
     * does.
     *
     * @param streams streams of a rate and seed.
     * @param case combination to run.
     * @param hypothesisYaw yaw of the alignment the processor is given as known, in radians, or
     * `NaN` for the simple initialisation.
     * @return metrics of the run.
     */
    private fun run(streams: Streams, case: Case, hypothesisYaw: Double): Track {
        val attitudes = streams.attitudes(case.source)
        val fixes = streams.fixes(case.fixNoise)
        val first = attitudes.indexOfFirst { it != null }
        val startYaw = Math.toRadians(case.startYawDeg)
        val isHypothesis = !hypothesisYaw.isNaN()
        val track = Track(hypothesisYaw)
        // the local frame of the processor is the true NED frame turned by the start yaw
        val vn = streams.startVelocityNed[0]
        val ve = streams.startVelocityNed[1]
        val anchor = fixes.first().measurement
        val settings = if (isHypothesis) {
            // what the first fix says of itself, not the truth
            val variance = 0.5 * (anchor.covariance.getElementAt(0, 0) + anchor.covariance.getElementAt(1, 1))
            track.translationSigma = sqrt(variance)
            track.anchorOffsetSeconds =
                abs(anchor.timestampNs - streams.timestamps[first]) * HeadingAidingFixture.NANOS_TO_SECONDS
            HeadingAidingSettings(
                alignmentKnown = true,
                knownYawStandardDeviationRad = HYPOTHESIS_YAW_SIGMA_RAD,
                knownPositionStandardDeviationMeters = track.translationSigma
            )
        } else {
            HeadingAidingSettings()
        }
        val processor = LocalPoseProcessor(
            initialVelocity = NEDVelocity(
                vn * cos(startYaw) - ve * sin(startYaw), vn * sin(startYaw) + ve * cos(startYaw),
                streams.startVelocityNed[2]
            ),
            filterSettings = PoseFilterSettings(),
            externalSettings = ExternalMeasurementSettings(),
            headingAidingSettings = settings
        )
        if (isHypothesis) {
            check(track.anchorOffsetSeconds <= ANCHOR_TOLERANCE_SECONDS) {
                "the first fix is not taken at the first sample: ${track.anchorOffsetSeconds} s"
            }
            // the device is at the origin of the start frame when the fix is taken
            processor.mapAlignment.set(
                anchor.x, anchor.y, if (anchor.is2D) 0.0 else anchor.height, hypothesisYaw
            )
        }
        var sum = 0.0
        var likelihood = 0.0
        var applied = 0
        // S = P_position + R of the fix being processed, both in the local NED frame
        val stateCovariance = PositionCovariance()
        val fixCovariance = Matrix(COMPONENTS, COMPONENTS)
        val innovationCovariance = DoubleArray(COMPONENTS * COMPONENTS)
        processor.externalMeasurementListener = OnExternalMeasurementProcessedListener { result ->
            if (result.updateApplied && result.kind == ExternalMeasurementKind.POSITION_FIX) {
                val value = result.normalisedInnovationSquared
                if (value.isFinite() && result.innovationSize == COMPONENTS) {
                    sum += value
                    applied++
                    for (r in 0 until COMPONENTS) {
                        for (c in 0 until COMPONENTS) {
                            innovationCovariance[r * COMPONENTS + c] =
                                stateCovariance.covariance[r * COMPONENTS + c] + fixCovariance.getElementAt(r, c)
                        }
                    }
                    val determinant = determinant(innovationCovariance)
                    val own = quadraticForm(innovationCovariance, determinant, result.innovation)
                    likelihood += own + ln(determinant)
                    track.innovationMismatch = max(track.innovationMismatch, abs(own - value) / value)
                } else {
                    track.fixesWithoutInnovation++
                }
            }
        }

        val injected = Quaternion()
        val position = DoubleArray(COMPONENTS)
        // the first fix is the translation of a hypothesis
        var nextFix = if (isHypothesis) 1 else 0
        var previousState = HeadingAidingState.UNALIGNED
        var checkpoint = 0
        val last = attitudes.size - 1
        for (i in first..last) {
            val attitude = attitudes[i] ?: continue
            val time = streams.times[i]
            while (nextFix < fixes.size && fixes[nextFix].deliveryNs <= streams.timestamps[i]) {
                if (i > first) {
                    val fix = fixes[nextFix].measurement
                    assertTrue("fix not queued at $time s", processor.enqueue(fix))
                    // the covariance the fix will meet, but for the propagation of this sample
                    processor.getPositionCovariance(stateCovariance, PositionFrame.LOCAL_NED)
                    processor.mapFrame.rotateCovarianceMapToNed(
                        fix.covariance, processor.mapAlignment, fixCovariance
                    )
                }
                nextFix++
            }
            HeadingOffsets.rotateAboutDown(attitude, startYaw, injected)
            processor.process(injected, streams.accelerometer[i], streams.gyroscope[i], streams.timestamps[i])

            val state = processor.headingAidingState
            val yawError = if (state != HeadingAidingState.UNALIGNED) {
                Metrics.angleDifferenceRad(
                    processor.getMapHeading(), TRUE_NED_ALIGNMENT_YAW_RAD - streams.trueHeading[i]
                )
            } else {
                Double.NaN
            }
            if (i == first) {
                track.initialYawError = yawError
            }
            if (state == HeadingAidingState.ALIGNED && previousState == HeadingAidingState.UNALIGNED &&
                track.alignTime.isNaN()
            ) {
                track.alignTime = time
            }
            previousState = state

            while (checkpoint < SELECTION_SECONDS.size &&
                (time >= SELECTION_SECONDS[checkpoint] || i == last)
            ) {
                val point = track.points[checkpoint]
                processor.getMapPosition(position)
                point.state = state
                point.yawError = yawError
                point.sigma = processor.mapYawStandardDeviation
                point.positionError =
                    hypot(position[0] - streams.trueMapX[i], position[1] - streams.trueMapY[i])
                track.score[Rule.INNOVATION.ordinal][checkpoint] = sum
                track.score[Rule.LIKELIHOOD.ordinal][checkpoint] = likelihood
                track.fixes[checkpoint] = applied
                checkpoint++
            }
        }
        track.filterFaults = processor.filterFaultCount
        return track
    }

    /** Determinant of a 3x3 matrix stored row-major. */
    private fun determinant(m: DoubleArray): Double =
        m[0] * (m[4] * m[8] - m[5] * m[7]) - m[1] * (m[3] * m[8] - m[5] * m[6]) +
                m[2] * (m[3] * m[7] - m[4] * m[6])

    /** `vᵀ M⁻¹ v` of a symmetric 3x3 matrix stored row-major, given its determinant. */
    private fun quadraticForm(m: DoubleArray, determinant: Double, v: DoubleArray): Double {
        // cofactors of a symmetric matrix: its adjugate
        val c00 = m[4] * m[8] - m[5] * m[7]
        val c01 = m[5] * m[6] - m[3] * m[8]
        val c02 = m[3] * m[7] - m[4] * m[6]
        val c11 = m[0] * m[8] - m[2] * m[6]
        val c12 = m[1] * m[6] - m[0] * m[7]
        val c22 = m[0] * m[4] - m[1] * m[3]
        return (c00 * v[0] * v[0] + c11 * v[1] * v[1] + c22 * v[2] * v[2] +
                2.0 * (c01 * v[0] * v[1] + c02 * v[0] * v[2] + c12 * v[1] * v[2])) / determinant
    }

    private fun deg(radians: Double) = Math.toDegrees(radians)

    private fun rms(values: List<Double>) = sqrt(values.sumOf { it * it } / values.size)

    private fun std(values: List<Double>): Double {
        val mean = values.average()
        return sqrt(values.sumOf { (it - mean) * (it - mean) } / (values.size - 1))
    }

    /**
     * One combination.
     *
     * @property fixNoise seeds of the error of the fixes.
     * @property source attitude source.
     * @property startYawDeg yaw offset of the injected attitude, in degrees.
     * @property seeds number of scenario seeds that are run, from 1.
     */
    private data class Case(
        val fixNoise: FixNoise,
        val source: Source,
        val startYawDeg: Double,
        val seeds: Int
    ) {
        val label = "%s|%s|start yaw=%.0f deg".format(fixNoise.label, source.label, startYawDeg)
    }

    private data class Key(val rate: Int, val case: Case)

    /** Metrics of a processor at one time. Angles in radians, distances in meters. */
    private class Point {
        var state = HeadingAidingState.UNALIGNED
        var yawError = Double.NaN
        var sigma = Double.NaN
        var positionError = Double.NaN
    }

    /**
     * Metrics of one processor on one run.
     *
     * @property hypothesisYaw yaw of the alignment given as known, in radians; `NaN` for the
     * simple initialisation.
     */
    private class Track(val hypothesisYaw: Double) {
        /** Metrics at 15 s, 30 s and the last sample. */
        val points = Array(SELECTION_SECONDS.size) { Point() }

        /** Sum of each [Rule] over the applied fixes at each checkpoint: `score[rule][at]`. */
        val score = Array(Rule.entries.size) { DoubleArray(SELECTION_SECONDS.size) }

        /** Fixes applied with a finite normalised innovation at each checkpoint. */
        val fixes = IntArray(SELECTION_SECONDS.size)

        /** Yaw error at the first sample, in radians: how far the hypothesis is from the truth. */
        var initialYawError = Double.NaN

        /** Time at which the simple initialisation becomes aligned, in seconds. */
        var alignTime = Double.NaN

        var fixesWithoutInnovation = 0

        /**
         * Largest relative difference between the normalised innovation of the pipeline and the
         * one computed here from the covariance read before the sample.
         */
        var innovationMismatch = 0.0

        var filterFaults = 0

        /** Time between the first fix and the first sample, in seconds. */
        var anchorOffsetSeconds = 0.0

        /** Standard deviation given to the translation of the hypothesis, in meters. */
        var translationSigma = Double.NaN
    }

    /**
     * The processors of one run.
     *
     * @property simple the simple initialisation.
     * @property hypotheses the bank, in the order of their yaws.
     */
    private class BankRun(val simple: Track, val hypotheses: List<Track>) {

        /** Index of the hypothesis with the smallest sum of a rule at a checkpoint. */
        fun selectedIndex(at: Int, rule: Rule): Int {
            var best = 0
            for (h in hypotheses.indices) {
                if (hypotheses[h].score[rule.ordinal][at] < hypotheses[best].score[rule.ordinal][at]) {
                    best = h
                }
            }
            return best
        }

        fun selected(at: Int, rule: Rule): Track = hypotheses[selectedIndex(at, rule)]

        /** Oracle: the hypothesis nearest to the truth at the first sample. */
        fun nearest(): Track = hypotheses.minBy { abs(it.initialYawError) }

        /** Oracle: the hypothesis with the smallest yaw error at a checkpoint. */
        fun best(at: Int): Track = hypotheses.minBy { abs(it.points[at].yawError) }

        /** Place of [nearest] when the hypotheses are ordered by their sum, from 1. */
        fun rankOfNearest(at: Int, rule: Rule): Int {
            val reference = nearest().score[rule.ordinal][at]
            return 1 + hypotheses.count { it.score[rule.ordinal][at] < reference }
        }
    }

    /**
     * What is accumulated over the applied fixes of a hypothesis; the smallest sum is selected.
     */
    private enum class Rule(val label: String) {
        /** `δzᵀ S⁻¹ δz` as the pipeline reports it: the rule of the plan. */
        INNOVATION("smallest accumulated normalised innovation"),

        /**
         * `δzᵀ S⁻¹ δz + ln det S`: minus twice the logarithm of the Gaussian likelihood of the
         * innovations but for a constant, the weight of a hypothesis in a multiple-model filter
         * (Groves 3.4.5).
         */
        LIKELIHOOD("largest likelihood")
    }

    /**
     * A way of choosing one processor of a run for the error at a checkpoint.
     *
     * @property label name in the tables.
     * @property fixedTime `true` for a hypothesis selected at 15 s or at 30 s and kept.
     * @property pick the processor of a run for the error at a checkpoint.
     */
    private class Estimator(
        val label: String,
        val fixedTime: Boolean = false,
        val pick: (BankRun, Int) -> Track
    )

    /**
     * Comparison with the simple initialisation.
     *
     * @property seeds number of seeds.
     * @property rmsSimple rms of the yaw error of the simple initialisation over the runs.
     * @property rmsBank the same of the estimator of the bank.
     * @property spreadSimple standard deviation of the yaw error of the simple initialisation.
     * @property gain mean over the seeds of `|simple| − |bank|`, each averaged over the rates.
     * @property spread standard deviation of that difference over the seeds.
     * @property standardError [spread] divided by the square root of [seeds].
     * @property better seeds in which the difference is positive.
     */
    private class Comparison(
        val seeds: Int,
        val rmsSimple: Double,
        val rmsBank: Double,
        val spreadSimple: Double,
        val gain: Double,
        val spread: Double,
        val standardError: Double,
        val better: Int
    )

    private companion object {
        const val HEADER = "HEADING|=== heading hypothesis bank: WalkingWifiScenario.standard, " +
                "TYPICAL_PHONE, synthetic fixes sigma 4 m every 3 s (latency 0.5 s), 12 hypotheses " +
                "of the alignment yaw every 30 deg (sigma 15 deg) ==="

        /** Components of a position and of the innovation of a 3D fix. */
        const val COMPONENTS = 3

        /**
         * Largest relative difference accepted between the normalised innovation of the pipeline
         * and the one computed here with the covariance of one sample before.
         */
        const val INNOVATION_TOLERANCE = 0.05

        /** Number of hypotheses of the bank. */
        const val HYPOTHESES = 12

        /** Spacing of the yaws of the hypotheses, in radians (30°). */
        const val HYPOTHESIS_SPACING_RAD = 2.0 * PI / HYPOTHESES

        /** Standard deviation of the yaw of a hypothesis, in radians: half the spacing (15°). */
        const val HYPOTHESIS_YAW_SIGMA_RAD = HYPOTHESIS_SPACING_RAD / 2.0

        /** Hypotheses in a quarter of a turn. */
        const val QUARTER_TURN_HYPOTHESES = 3

        /** Times of the selection and of the metrics, in seconds; the last one is the end. */
        val SELECTION_SECONDS = doubleArrayOf(15.0, 30.0, Double.POSITIVE_INFINITY)

        val CHECKPOINT_LABELS = arrayOf("15 s", "30 s", "60 s")

        const val AT_15 = 0

        const val AT_30 = 1

        const val AT_60 = 2

        /** Fixes a hypothesis applies by each checkpoint: those taken at 3 to 12, 27 and 57 s. */
        const val FIXES_BY_15 = 4

        const val FIXES_BY_30 = 9

        const val FIXES_BY_60 = 19

        /** Seeds of the decision rule of Task 9.5, run by the combinations in full. */
        const val FULL_SEEDS = HeadingAidingFixture.SEED_COUNT

        /** Seeds of the combinations that only show the dependence on the start yaw. */
        const val REDUCED_SEEDS = 10

        /** Seeds of the convergence table of `HeadingAidingScenariosTest`. */
        const val TASK_9_SEEDS = 10

        /** Start yaw whose true alignment yaw is a hypothesis, in degrees. */
        const val START_YAW_ON_GRID_DEG = 0.0

        /** Start yaw a quarter of a turn from [START_YAW_ON_GRID_DEG], in degrees. */
        const val START_YAW_QUARTER_TURN_DEG = 90.0

        /** Start yaw whose true alignment yaw is 1° from a hypothesis, in degrees. */
        const val START_YAW_NEAR_GRID_DEG = 179.0

        /** Start yaw whose true alignment yaw is halfway between two hypotheses, in degrees. */
        const val START_YAW_BETWEEN_DEG = -135.0

        val SOURCES = listOf(Source.TRUE, Source.KALMAN)

        /** Combinations that are run. */
        val CASES: List<Case> = SOURCES.flatMap { source ->
            listOf(
                Case(FixNoise.INDEPENDENT, source, START_YAW_ON_GRID_DEG, FULL_SEEDS),
                Case(FixNoise.INDEPENDENT, source, START_YAW_BETWEEN_DEG, FULL_SEEDS),
                Case(FixNoise.INDEPENDENT, source, START_YAW_QUARTER_TURN_DEG, REDUCED_SEEDS),
                Case(FixNoise.INDEPENDENT, source, START_YAW_NEAR_GRID_DEG, REDUCED_SEEDS),
                Case(FixNoise.FIXTURE, source, START_YAW_BETWEEN_DEG, FULL_SEEDS)
            )
        }

        /**
         * "Within 30° of the truth", in radians. The neighbours of a hypothesis that is the true
         * yaw are at 30° up to rounding, so the limit has a margin of a thousandth of a degree.
         */
        const val WITHIN_RAD = 30.001 * PI / 180.0

        /** A hypothesis at least this far from the truth is a gross error, in radians (90°). */
        const val GROSS_ERROR_RAD = PI / 2.0

        /** Smallest share of the runs with a selection within 30° that was expected. */
        const val SELECTION_SHARE = 0.95

        /** Accuracy the issue asks for after 30 s, in radians (5°). */
        const val FIVE_DEGREES_RAD = 5.0 * PI / 180.0

        /** Number of reported standard deviations of the consistency check. */
        const val CONSISTENCY_SIGMAS = 2.0

        /** A mean difference above this many standard errors is taken as a real one. */
        const val SIGNIFICANT_ERRORS = 2.0

        /** Largest time between the first fix and the first sample, in seconds. */
        const val ANCHOR_TOLERANCE_SECONDS = 0.02

        /**
         * Largest difference between the yaw errors of two runs that only differ in a quarter of
         * a turn of the start yaw and of the hypothesis, in radians.
         */
        const val SYMMETRY_TOLERANCE_RAD = 1e-6

        /** Threads of the campaign, at most. */
        const val MAX_THREADS = 6

        /** Estimators of the bank that select a hypothesis without knowing the truth. */
        val SELECTIONS = Rule.entries.flatMap { rule ->
            listOf(
                Estimator("bank, ${rule.label}, selected at 15 s", true) { run, _ ->
                    run.selected(AT_15, rule)
                },
                Estimator("bank, ${rule.label}, selected at 30 s", true) { run, _ ->
                    run.selected(AT_30, rule)
                },
                Estimator("bank, ${rule.label}, selected at the time of the error") { run, at ->
                    run.selected(at, rule)
                }
            )
        }

        val ESTIMATORS = listOf(Estimator("simple initialisation") { run, _ -> run.simple }) +
                SELECTIONS + listOf(
            Estimator("oracle: hypothesis nearest to the truth at the start") { run, _ -> run.nearest() },
            Estimator("oracle: hypothesis with the smallest error at that time") { run, at -> run.best(at) }
        )

        /** Results of [campaign], computed by the first test that needs them. */
        var campaign: Map<Key, List<BankRun>>? = null
    }
}
