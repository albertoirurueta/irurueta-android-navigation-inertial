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

package com.irurueta.android.navigation.inertial.simulation.scenarios

import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.processors.pose.PositionFixGateAction
import com.irurueta.android.navigation.inertial.processors.pose.RangeUpdateMode
import com.irurueta.android.navigation.inertial.simulation.MapOffset
import com.irurueta.android.navigation.inertial.simulation.scenarios.HandoverRunFixture.Kind
import com.irurueta.android.navigation.inertial.simulation.scenarios.HandoverRunFixture.Transition
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Source
import org.junit.Assert.assertTrue
import org.junit.Assume.assumeTrue
import org.junit.Test
import java.io.File
import java.util.Locale
import java.util.concurrent.Callable
import java.util.concurrent.Executors
import kotlin.math.abs
import kotlin.math.max
import kotlin.math.min

/**
 * First candidate remedy of #117: other values of the existing settings of the outdoor position
 * fixes, without any change of the library.
 *
 * ## Candidates
 *
 * The 24 combinations of noise inflation 1.5 / 3, minimum interval 2.5 / 0 s, gate `REJECT` /
 * `INFLATE` and re-initialisation count 5 / 10 / 0. The first of each is the default, so one
 * combination is the library as it is. The outdoor fixes are the only position fixes of the walks,
 * so the global settings of [PoseFilterSettings] are those of the outdoor fix profile
 * (`positionFixProfiles`), which an application with several kinds of fix would use instead.
 *
 * ## Cells and rule
 *
 * The cases, rates, attitudes, seeds and criteria are those of [HandoverSmoothnessScenariosTest]
 * (5 cases x 3 rates x 2 attitudes x 3 criteria, 90 cells). The rule was fixed before measuring:
 * keep a candidate only if strictly more cells pass than with the defaults, no 10 s RMS after a
 * transition of a cell that does not diverge rises by more than 5 % or 0.05 m (either of them),
 * and the existing scenarios are bit-identical when it is off (true for a setting, whose default
 * does not change). Of several that meet it, the one with more passing cells, and then the
 * smaller rise, would be chosen. Diverging cells are those of the baseline: the Kalman attitude at
 * 50 Hz, and at 500 Hz from the start of the gap on.
 *
 * ## Sweep
 *
 * The sweep of every combination takes about 6 minutes, so it only runs when the environment
 * variable [OUTPUT_VARIABLE] names the file where its table is written. What always runs is the
 * defaults and a few rejected combinations at 200 Hz.
 */
class HandoverCandidatesScenariosTest {

    @Test
    fun defaultsAndRejectedCandidates_at200Hz_giveTheMeasuredFigures() {
        check()
    }

    @Test
    fun sweep_everyCombination_writesTheTableAndTheDecision() {
        val output = System.getenv(OUTPUT_VARIABLE)
        assumeTrue("sweep only on request", !output.isNullOrEmpty())

        val results = RATES.associateWith { run(it, CANDIDATES) }
        val evaluations = CANDIDATES.indices.map { c -> evaluate(results, c) }
        val text = report(evaluations)
        File(checkNotNull(output)).writeText(text)
        println(text)
    }

    /**
     * Runs the combinations of [CHECKED] at [CHECKED_RATE_HZ] and compares what they pass and how
     * much they change with the recorded figures.
     */
    private fun check() {
        val results = mapOf(CHECKED_RATE_HZ to run(CHECKED_RATE_HZ, CHECKED.map { it.candidate }))
        val mismatches = ArrayList<String>()
        CHECKED.forEachIndexed { c, expected ->
            val evaluation = evaluate(results, c, CHECKED.map { it.candidate })
            println(
                "CANDIDATE ${expected.candidate}: passing ${evaluation.passing.toList()}, " +
                        "largest rise ${number(evaluation.largestRise)} m " +
                        "(${evaluation.largestRiseAt}), windows over " +
                        "${evaluation.rises}, lost ${evaluation.lost.size}"
            )
            if (expected.passing != evaluation.passing.toList()) {
                mismatches.add(
                    "${expected.candidate}: passing ${evaluation.passing.toList()} instead of " +
                            "${expected.passing}"
                )
            }
            val tolerance =
                max(ALLOWED_RISE_METERS, ALLOWED_RELATIVE_RISE * expected.largestRise)
            if (abs(evaluation.largestRise - expected.largestRise) > tolerance) {
                mismatches.add(
                    "${expected.candidate}: largest rise ${evaluation.largestRise} m instead of " +
                            "${expected.largestRise} m"
                )
            }
            if (evaluation.meetsRule(evaluate(results, 0, CHECKED.map { it.candidate }))) {
                mismatches.add("${expected.candidate} meets the rule at $CHECKED_RATE_HZ Hz")
            }
        }
        assertTrue("$mismatches", mismatches.isEmpty())
    }

    /**
     * Runs every case and attitude of one rate with every candidate, over the seeds in parallel.
     *
     * @param rateHz rate of the inertial samples, in hertz.
     * @param candidates settings to run.
     * @return pooled results indexed by candidate and then by cell, a case and an attitude in the
     * order of [CASES] and [SOURCES].
     */
    private fun run(
        rateHz: Int,
        candidates: List<Candidate>
    ): List<List<HandoverRunFixture.Result>> {
        val pooled = candidates.map {
            List(CASES.size * SOURCES.size) { HandoverRunFixture.Result() }
        }
        val pool = Executors.newFixedThreadPool(
            max(1, min(SEEDS, Runtime.getRuntime().availableProcessors()))
        )
        try {
            val futures = (1L..SEEDS).map { seed ->
                pool.submit(Callable {
                    val attitudes = IndoorOutdoorScenario.standard(rateHz, seed).let { data ->
                        SOURCES.map { HandoverRunFixture.attitudes(data.samples, it) }
                    }
                    val results = candidates.map { ArrayList<HandoverRunFixture.Result>() }
                    for (case in CASES) {
                        val data = IndoorOutdoorScenario.standard(rateHz, seed, case.options)
                        candidates.forEachIndexed { c, candidate ->
                            for (attitude in attitudes) {
                                results[c].add(
                                    HandoverRunFixture.run(
                                        data, attitude, filterSettings = candidate.settings
                                    )
                                )
                            }
                        }
                    }
                    results
                })
            }
            for (future in futures) {
                future.get().forEachIndexed { c, results ->
                    results.forEachIndexed { i, result -> pooled[c][i].add(result) }
                }
            }
        } finally {
            pool.shutdown()
        }
        return pooled
    }

    /**
     * Applies the criteria and the rule to one candidate.
     *
     * @param results results per rate, candidate and cell; the first candidate is the default one.
     * @param candidate index of the candidate.
     * @param candidates the settings that [results] are indexed by.
     * @return what it passes and how much it changes.
     */
    private fun evaluate(
        results: Map<Int, List<List<HandoverRunFixture.Result>>>,
        candidate: Int,
        candidates: List<Candidate> = CANDIDATES
    ): Evaluation {
        val evaluation = Evaluation(candidates[candidate])
        for (rateHz in results.keys) {
            var i = 0
            for (case in CASES) {
                for (source in SOURCES) {
                    val reference = checkNotNull(results[rateHz])[0][i]
                    val result = checkNotNull(results[rateHz])[candidate][i]
                    val name = "${case.name}, $rateHz Hz, ${source.label}"
                    val before = cells(reference)
                    val after = cells(result)
                    for (k in CRITERIA.indices) {
                        if (after[k]) {
                            evaluation.passing[k]++
                        }
                        if (after[k] && !before[k]) {
                            evaluation.gained.add("$name ${CRITERIA[k]}")
                        }
                        if (!after[k] && before[k]) {
                            evaluation.lost.add("$name ${CRITERIA[k]}")
                        }
                        if (!after[k]) {
                            evaluation.failing.add("$name ${CRITERIA[k]}")
                        }
                    }
                    compareRms(evaluation, name, rateHz, source, reference, result)
                    evaluation.reinitialisations += result.counters.reinitialisations
                    i++
                }
            }
        }
        return evaluation
    }

    /**
     * Tells which criteria one pooled cell meets.
     *
     * @param result pooled result.
     * @return whether C1, C2 and RMS pass, in the order of [CRITERIA].
     */
    private fun cells(result: HandoverRunFixture.Result): BooleanArray {
        val metric = checkNotNull(result.smoothness)
        var c2 = true
        var rms = true
        result.transitions.forEachIndexed { i, transition ->
            c2 = c2 && metric.transition(i).holds
            val best = result.transitionErrors.bestSourceRms(transition)
            rms = rms && (best.isNaN() ||
                    result.transitionErrors.rms(Kind.FUSED, transition) <= best)
        }
        return booleanArrayOf(metric.transitionWindows.holds, c2, rms)
    }

    /**
     * Records the largest rises of the 10 s RMS of the cells that do not diverge.
     *
     * @param evaluation where they are recorded.
     * @param name case, rate and attitude.
     * @param rateHz rate of the inertial samples, in hertz.
     * @param source attitude.
     * @param reference result with the default settings.
     * @param result result with the candidate.
     */
    private fun compareRms(
        evaluation: Evaluation,
        name: String,
        rateHz: Int,
        source: Source,
        reference: HandoverRunFixture.Result,
        result: HandoverRunFixture.Result
    ) {
        for (transition in reference.transitions) {
            val diverging = source == Source.KALMAN && (rateHz == 50 ||
                    rateHz == 500 && transition >= Transition.GAP_START)
            if (diverging) {
                continue
            }
            val before = reference.transitionErrors.rms(Kind.FUSED, transition)
            val after = result.transitionErrors.rms(Kind.FUSED, transition)
            val rise = after - before
            val where = "$name, ${transition.label}: ${number(before)} to ${number(after)} m"
            if (rise > evaluation.largestRise) {
                evaluation.largestRise = rise
                evaluation.largestRiseAt = where
            }
            if (rise / before > evaluation.largestRelativeRise) {
                evaluation.largestRelativeRise = rise / before
                evaluation.largestRelativeRiseAt = where
            }
            if (rise > ALLOWED_RISE_METERS || rise > ALLOWED_RELATIVE_RISE * before) {
                evaluation.risesOverBoth +=
                    if (rise > ALLOWED_RISE_METERS && rise > ALLOWED_RELATIVE_RISE * before) 1 else 0
                evaluation.rises++
            }
        }
    }

    /**
     * Writes the table of the sweep and the decision.
     *
     * @param evaluations one per candidate, the first the default one.
     * @return text.
     */
    private fun report(evaluations: List<Evaluation>): String {
        val reference = evaluations.first()
        val text = StringBuilder()
        text.appendLine("# Candidate 1: settings of the outdoor fixes (#117, Task 6)")
        text.appendLine()
        text.appendLine(
            "Seeds 1 to $SEEDS; 90 cells (5 cases x 3 rates x 2 attitudes x C1 / C2 / RMS)."
        )
        text.appendLine(
            "Rise = 10 s RMS after a transition minus that of the defaults, non-diverging cells."
        )
        text.appendLine(
            "rises = windows above 5 % OR 0.05 m (both: above the two at once)."
        )
        text.appendLine()
        text.appendLine(
            "inflation | interval s | gate | count | C1 | C2 | RMS | total | gained | lost | " +
                    "max rise m | max rise % | rises (both) | position re-initialisations | keep"
        )
        for (evaluation in evaluations) {
            val candidate = evaluation.candidate
            text.appendLine(
                "${candidate.inflation} | ${candidate.intervalSeconds} | ${candidate.gate} | " +
                        "${candidate.count} | ${evaluation.passing.joinToString(" | ")} | " +
                        "${evaluation.total} | ${evaluation.gained.size} | " +
                        "${evaluation.lost.size} | ${number(evaluation.largestRise)} | " +
                        "${number(100.0 * evaluation.largestRelativeRise)} | " +
                        "${evaluation.rises} (${evaluation.risesOverBoth}) | " +
                        "${evaluation.reinitialisations} | " +
                        if (evaluation === reference) {
                            "default"
                        } else if (evaluation.meetsRule(reference)) {
                            "yes"
                        } else {
                            "no"
                        }
            )
        }
        val kept = evaluations.drop(1).filter { it.meetsRule(reference) }
            .sortedWith(compareByDescending<Evaluation> { it.total }.thenBy { it.largestRise })
        text.appendLine()
        text.appendLine(
            "Decision: " + (kept.firstOrNull()?.let { "keep ${it.candidate}" }
                ?: "keep none, no candidate meets the rule")
        )
        for (evaluation in evaluations) {
            text.appendLine()
            text.appendLine("## ${evaluation.candidate}")
            text.appendLine("gained: ${evaluation.gained}")
            text.appendLine("lost: ${evaluation.lost}")
            text.appendLine("largest rise: ${evaluation.largestRiseAt}")
            text.appendLine("largest relative rise: ${evaluation.largestRelativeRiseAt}")
            text.appendLine("failing: ${evaluation.failing}")
        }
        return text.toString()
    }

    /**
     * Text of a figure.
     *
     * @param value figure.
     * @return the figure with three decimals.
     */
    private fun number(value: Double) = String.format(Locale.US, "%.3f", value)

    /**
     * One combination of settings.
     *
     * @property inflation noise inflation of the position fixes.
     * @property intervalSeconds minimum interval of the position fixes of one source, in seconds.
     * @property gate what is done with a fix that fails the gate.
     * @property count consecutive rejections that re-initialise the position, 0 for never.
     */
    private data class Candidate(
        val inflation: Double,
        val intervalSeconds: Double,
        val gate: PositionFixGateAction,
        val count: Int
    ) {
        /** Settings of the filter with this combination. */
        val settings: PoseFilterSettings
            get() = PoseFilterSettings(
                rangeUpdateMode = RangeUpdateMode.BOTH,
                positionFixNoiseInflation = inflation,
                minPositionFixIntervalSeconds = intervalSeconds,
                positionFixGateAction = gate,
                positionFixReinitialisationCount = count
            )
    }

    /**
     * What one candidate passes and how much it changes with respect to the defaults.
     *
     * @property candidate candidate.
     */
    private class Evaluation(val candidate: Candidate) {
        /** Passing cells per criterion, in the order of [CRITERIA]. */
        val passing = IntArray(CRITERIA.size)

        /** Cells that pass and did not. */
        val gained = ArrayList<String>()

        /** Cells that passed and do not. */
        val lost = ArrayList<String>()

        /** Cells that do not pass. */
        val failing = ArrayList<String>()

        /** Largest rise of a 10 s RMS, in meters. */
        var largestRise = 0.0

        /** Where [largestRise] happens. */
        var largestRiseAt = "none"

        /** Largest rise of a 10 s RMS relative to its value with the defaults. */
        var largestRelativeRise = 0.0

        /** Where [largestRelativeRise] happens. */
        var largestRelativeRiseAt = "none"

        /** Windows whose rise is above 5 % or 0.05 m. */
        var rises = 0

        /** Windows whose rise is above 5 % and 0.05 m. */
        var risesOverBoth = 0

        /** Position re-initialisations over every cell and seed. */
        var reinitialisations = 0L

        /** Passing cells. */
        val total: Int
            get() = passing.sum()

        /**
         * Applies the decision rule.
         *
         * @param reference evaluation of the defaults.
         * @return whether the candidate is kept.
         */
        fun meetsRule(reference: Evaluation) = total > reference.total && rises == 0
    }

    private companion object {
        /** Environment variable with the file of the table; the sweep only runs when set. */
        const val OUTPUT_VARIABLE = "HANDOVER_SWEEP_OUTPUT"

        /** Number of seeds (1 to this value). */
        const val SEEDS = 10

        /** Allowed rise of a 10 s RMS, in meters. */
        const val ALLOWED_RISE_METERS = 0.05

        /** Allowed rise of a 10 s RMS relative to its value with the defaults. */
        const val ALLOWED_RELATIVE_RISE = 0.05

        /** Rate of the figures that always run, in hertz. */
        const val CHECKED_RATE_HZ = 200

        /**
         * The defaults, one combination per changed setting (the re-initialisation count changes
         * no cell nor any figure of a non-diverging one) and inflation 3 with interval 0, which
         * has the most passing cells of those that change a verdict: 9 of 10 C2 at 200 Hz
         * against 7, but 21 against 22 over every rate, with rises of up to 14.5 m.
         */
        val CHECKED by lazy {
            val reject = PositionFixGateAction.REJECT
            val inflate = PositionFixGateAction.INFLATE
            listOf(
                Checked(Candidate(1.5, 2.5, reject, 5), listOf(0, 7, 0), 0.0),
                Checked(Candidate(1.5, 2.5, inflate, 5), listOf(0, 7, 0), 5.574),
                Checked(Candidate(1.5, 0.0, reject, 5), listOf(0, 4, 0), 32.588),
                Checked(Candidate(3.0, 2.5, reject, 5), listOf(0, 3, 0), 0.798),
                Checked(Candidate(3.0, 0.0, reject, 5), listOf(0, 9, 0), 14.495)
            )
        }

        /** Rates of the inertial samples, in hertz. */
        val RATES = listOf(50, 200, 500)

        /** Criteria of a cell. */
        val CRITERIA = listOf("C1", "C2", "RMS")

        /** Attitudes given to the processor. */
        val SOURCES = listOf(Source.TRUE, Source.KALMAN)

        /** Cases, those of [HandoverSmoothnessScenariosTest]. */
        val CASES = listOf(
            Case("offset 0 m", IndoorOutdoorScenario.Options()),
            Case("offset 1 m", offset(1.0)),
            Case("offset 3 m", offset(3.0)),
            Case("offset 5 m", offset(5.0)),
            Case("no gap", IndoorOutdoorScenario.Options(gapSeconds = 0.0))
        )

        /** The combinations, the default first. */
        val CANDIDATES: List<Candidate> = listOf(1.5, 3.0).flatMap { inflation ->
            listOf(2.5, 0.0).flatMap { interval ->
                PositionFixGateAction.entries.sortedBy { it != PositionFixGateAction.REJECT }
                    .flatMap { gate ->
                        listOf(5, 10, 0).map { Candidate(inflation, interval, gate, it) }
                    }
            }
        }

        /**
         * Options of an offset along the x axis of the map between the two systems.
         *
         * @param meters offset.
         * @return options.
         */
        fun offset(meters: Double) =
            IndoorOutdoorScenario.Options(offset = MapOffset(meters, 0.0, 0.0))
    }

    /**
     * Figures of one combination at [CHECKED_RATE_HZ].
     *
     * @property candidate combination.
     * @property passing passing cells per criterion, in the order of [CRITERIA], of 10 each.
     * @property largestRise largest rise of a 10 s RMS over the defaults, in meters.
     */
    private class Checked(
        val candidate: Candidate,
        val passing: List<Int>,
        val largestRise: Double
    )

    /**
     * One case.
     *
     * @property name name in the tables.
     * @property options conditions of the measurements.
     */
    private class Case(val name: String, val options: IndoorOutdoorScenario.Options)
}
