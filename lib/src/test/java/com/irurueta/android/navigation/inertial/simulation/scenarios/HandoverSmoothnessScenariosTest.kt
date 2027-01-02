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

import com.irurueta.android.navigation.inertial.simulation.HandoverSmoothnessMetric
import com.irurueta.android.navigation.inertial.simulation.MapOffset
import com.irurueta.android.navigation.inertial.simulation.scenarios.HandoverRunFixture.Kind
import com.irurueta.android.navigation.inertial.simulation.scenarios.HandoverRunFixture.Transition
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Source
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Ignore
import org.junit.Test
import java.util.Locale
import java.util.concurrent.Callable
import java.util.concurrent.ConcurrentHashMap
import java.util.concurrent.Executors
import kotlin.math.abs
import kotlin.math.max
import kotlin.math.min

/**
 * Smoothness of the published position across the transitions between sources (#117), measured on
 * the walk of [IndoorOutdoorScenario.standard] with the processor of [HandoverRunFixture] and the
 * default settings (`rangeUpdateMode` `BOTH`). **No remedy was kept**, so these are the figures
 * both before and after #117: they describe what the library does today, not what it should do.
 *
 * ## Remedies measured and rejected
 *
 * - other settings of the outdoor position fixes (see [HandoverCandidatesScenariosTest]): no
 *   combination passes more cells than the defaults;
 * - an offset state between the two groups of sources: 13 cells against 22, removed;
 * - publishing the jump of a position re-initialisation with a time constant of 1, 5, 20 or 60 s
 *   (filter state unchanged, published offset decaying as `exp(-dt / tau)`), removed: no cell is
 *   gained. Position re-initialisations only happen with the Kalman attitude at 50 Hz, so every
 *   other cell is unchanged, and there the published position lags behind a filter that had just
 *   been moved to the fixes: condition 2 still fails in every case (worst ratios of 2.6 to 31) and
 *   the fused RMS after the transitions rises.
 *
 * ## Cases
 *
 * - offset 0 m: the default walk, with its gap of 60 s without any measurement;
 * - offset 1, 3 and 5 m: the same walk with that offset between the two systems;
 * - no gap: the walk without gap, so the degraded zone is on its own.
 *
 * Each runs at 50, 200 and 500 Hz with the true and the Kalman attitude, seeds 1 to 10 pooled.
 *
 * ## Criteria
 *
 * A cell is a case, a rate, an attitude and a criterion:
 *
 * - **C1**: condition 1 of [HandoverSmoothnessMetric] over the transition windows (the whole run
 *   is printed as well) has no violation;
 * - **C2**: condition 2 has no violation at any transition;
 * - **RMS**: in the 10 s after every transition in which a source has a fix, the fused horizontal
 *   RMS is not above that of the best single source.
 *
 * The tests print the table and the cells. They assert the measured figures, not that the cells
 * pass, within 5 % or 0.05, the larger. Figures of a run that diverges (the Kalman attitude at
 * 50 Hz and, from the gap on and over the whole run, at 500 Hz) are only required not to be below
 * half of the recorded ones, as in [IndoorOutdoorBaselineScenariosTest].
 *
 * ## Acceptance tests
 *
 * One test per criterion and case asserts the correct behaviour. Of the 90 cells 22 pass, all of
 * them of C2, so C1 and RMS are `@Ignore`d in every case. The C2 test of a case asserts the
 * passing cells of runs that do not diverge: the true attitude at every rate, the Kalman attitude
 * at 200 Hz where it holds (offsets of 3 and 5 m) and, at 500 Hz, its transitions before the gap.
 * The Kalman cells at 500 Hz also pass from the gap on, but only because the diverging filter
 * reports a large standard deviation, so that is not asserted (nor in the walk without gap, whose
 * later transitions are treated alike). The cells that fail are in `@Ignore`d tests. The
 * narrowest margins of the active assertions are worst ratios of 0.91 (Kalman, 200 Hz, offsets of
 * 3 and 5 m) and 0.86 (true attitude, offset of 5 m), measured on arm64.
 *
 * The simulation of each rate runs once and is shared by the tests.
 */
class HandoverSmoothnessScenariosTest {

    @Test
    fun handover_at50Hz_givesTheMeasuredFigures() {
        check(50, FIGURES_50)
    }

    @Test
    fun handover_at200Hz_givesTheMeasuredFigures() {
        check(200, FIGURES_200)
    }

    @Test
    fun handover_at500Hz_givesTheMeasuredFigures() {
        check(500, FIGURES_500)
    }

    @Ignore(
        "worst ratio 27 with the true attitude at every rate (25 violations); Kalman " +
            "attitude 558 (115) at 50 Hz, 27 (40) at 200 Hz and 69 (34) at 500 Hz"
    )
    @Test
    fun c1_offset0m_holdsInTheTransitionWindows() {
        assertC1(0)
    }

    @Ignore(
        "worst ratio 28 with the true attitude at every rate (25 violations); Kalman " +
            "attitude 443 (112) at 50 Hz, 27 (40) at 200 Hz and 70 (35) at 500 Hz"
    )
    @Test
    fun c1_offset1m_holdsInTheTransitionWindows() {
        assertC1(1)
    }

    @Ignore(
        "worst ratio 31 with the true attitude at every rate (24 violations); Kalman " +
            "attitude 443 (108) at 50 Hz, 26 (35) at 200 Hz and 73 (35) at 500 Hz"
    )
    @Test
    fun c1_offset3m_holdsInTheTransitionWindows() {
        assertC1(2)
    }

    @Ignore(
        "worst ratio 35 with the true attitude at every rate (25 violations); Kalman " +
            "attitude 444 (108) at 50 Hz, 26 (33) at 200 Hz and 77 (34) at 500 Hz"
    )
    @Test
    fun c1_offset5m_holdsInTheTransitionWindows() {
        assertC1(3)
    }

    @Ignore(
        "worst ratio 4.4 with the true attitude at every rate (15 violations); Kalman " +
            "attitude 20 (74) at 50 Hz, 4.0 (18) at 200 Hz and 5.3 (15) at 500 Hz"
    )
    @Test
    fun c1_noGap_holdsInTheTransitionWindows() {
        assertC1(4)
    }

    @Test
    fun c2_offset0m_holdsInTheCellsThatPass() {
        assertC2(0, RATES, Source.TRUE)
        assertC2(0, listOf(500), Source.KALMAN, Transition.GAP_START)
    }

    @Ignore(
        "Kalman attitude: at 50 Hz gap end 1.35 (450 violations), entered degraded 2.63 " +
            "(490) and entry 3.95 (1360); at 200 Hz entered degraded 2.18 (370) and entry " +
            "2.18 (440)"
    )
    @Test
    fun c2_offset0m_holdsInTheCellsThatFail() {
        assertC2(0, listOf(50, 200), Source.KALMAN)
    }

    @Test
    fun c2_offset1m_holdsInTheCellsThatPass() {
        assertC2(1, RATES, Source.TRUE)
        assertC2(1, listOf(500), Source.KALMAN, Transition.GAP_START)
    }

    @Ignore(
        "Kalman attitude: at 50 Hz gap end 1.31 (400 violations), entered degraded 2.59 " +
            "(314) and entry 3.42 (826); at 200 Hz entered degraded 1.23 (200) and entry 1.23 " +
            "(400)"
    )
    @Test
    fun c2_offset1m_holdsInTheCellsThatFail() {
        assertC2(1, listOf(50, 200), Source.KALMAN)
    }

    @Test
    fun c2_offset3m_holdsInTheCellsThatPass() {
        assertC2(2, RATES, Source.TRUE)
        assertC2(2, listOf(200), Source.KALMAN)
        assertC2(2, listOf(500), Source.KALMAN, Transition.GAP_START)
    }

    @Ignore(
        "Kalman attitude at 50 Hz: gap end 1.31 (400 violations), entered degraded 2.50 " +
            "(327) and entry 2.81 (839)"
    )
    @Test
    fun c2_offset3m_holdsInTheCellsThatFail() {
        assertC2(2, listOf(50), Source.KALMAN)
    }

    @Test
    fun c2_offset5m_holdsInTheCellsThatPass() {
        assertC2(3, RATES, Source.TRUE)
        assertC2(3, listOf(200), Source.KALMAN)
        assertC2(3, listOf(500), Source.KALMAN, Transition.GAP_START)
    }

    @Ignore(
        "Kalman attitude at 50 Hz: gap end 1.33 (400 violations), entered degraded 2.58 " +
            "(382) and entry 3.66 (817)"
    )
    @Test
    fun c2_offset5m_holdsInTheCellsThatFail() {
        assertC2(3, listOf(50), Source.KALMAN)
    }

    @Test
    fun c2_noGap_holdsInTheCellsThatPass() {
        assertC2(4, RATES, Source.TRUE)
        assertC2(4, listOf(500), Source.KALMAN, Transition.GAP_START)
    }

    @Ignore(
        "Kalman attitude: at 50 Hz entered degraded 2.69 (386 violations) and entry 2.69 " +
            "(1234); at 200 Hz entry 1.07 (168)"
    )
    @Test
    fun c2_noGap_holdsInTheCellsThatFail() {
        assertC2(4, listOf(50, 200), Source.KALMAN)
    }

    @Ignore(
        "200 Hz, true attitude, fused against best source: exit 14.47 / 12.38 m, left " +
            "degraded 13.39 / 4.55 m, gap end 89.05 / 5.07 m, entered degraded 10.62 / 1.56 " +
            "m, entry 5.28 / 1.32 m"
    )
    @Test
    fun rms_offset0m_isNotAboveTheBestSource() {
        assertRms(0)
    }

    @Ignore(
        "200 Hz, true attitude, fused against best source: exit 14.16 / 12.44 m, left " +
            "degraded 13.09 / 4.77 m, gap end 91.75 / 5.23 m, entered degraded 10.75 / 1.56 " +
            "m, entry 5.32 / 1.32 m"
    )
    @Test
    fun rms_offset1m_isNotAboveTheBestSource() {
        assertRms(1)
    }

    @Ignore(
        "200 Hz, true attitude, fused against best source: exit 14.45 / 12.80 m, left " +
            "degraded 13.57 / 5.73 m, gap end 96.87 / 6.05 m, entered degraded 11.17 / 1.56 " +
            "m, entry 5.39 / 1.32 m"
    )
    @Test
    fun rms_offset3m_isNotAboveTheBestSource() {
        assertRms(2)
    }

    @Ignore(
        "200 Hz, true attitude, fused against best source: exit 14.30 / 13.46 m, left " +
            "degraded 13.55 / 7.14 m, gap end 102.0 / 7.34 m, entered degraded 11.87 / 1.56 " +
            "m, entry 5.60 / 1.32 m"
    )
    @Test
    fun rms_offset5m_isNotAboveTheBestSource() {
        assertRms(3)
    }

    @Ignore(
        "200 Hz, true attitude, fused against best source: exit 14.47 / 12.38 m, left " +
            "degraded 13.39 / 4.55 m, entered degraded 11.71 / 1.56 m, entry 5.26 / 1.32 m"
    )
    @Test
    fun rms_noGap_isNotAboveTheBestSource() {
        assertRms(4)
    }

    /**
     * Runs every case and attitude of one rate over the seeds in parallel, prints the table and
     * compares it with the expected figures.
     *
     * @param rateHz rate of the inertial samples, in hertz.
     * @param expected figures of each case and attitude, in the order of [CASES] and [SOURCES].
     */
    private fun check(rateHz: Int, expected: List<Figures>) {
        val pooled = pooledResults(rateHz)
        val results = pooled.flatten()
        val names = CASES.flatMap { case -> SOURCES.map { case to it } }
        names.forEachIndexed { i, (case, source) ->
            print(rateHz, case, source, results[i])
        }
        names.forEachIndexed { i, (case, source) ->
            val diverging = source == Source.KALMAN && rateHz != 200
            verify(
                "${case.name}, $rateHz Hz, ${source.label} attitude",
                expected[i], results[i], rateHz, diverging
            )
        }
    }

    /**
     * Asserts that condition 1 holds in the transition windows of one case, at every rate and with
     * both attitudes.
     *
     * @param case index of the case in [CASES].
     */
    private fun assertC1(case: Int) {
        val failing = ArrayList<String>()
        forEachCell(case, RATES, SOURCES) { name, result ->
            val statistic = checkNotNull(result.smoothness).transitionWindows
            if (!statistic.holds) {
                failing.add("$name: ${describe(statistic)}")
            }
        }
        assertTrue("$failing", failing.isEmpty())
    }

    /**
     * Asserts that condition 2 holds in some cells of one case.
     *
     * @param case index of the case in [CASES].
     * @param rates rates of the cells, in hertz.
     * @param source attitude of the cells.
     * @param before only the transitions before this one are asserted, every one if `null`.
     */
    private fun assertC2(case: Int, rates: List<Int>, source: Source, before: Transition? = null) {
        val failing = ArrayList<String>()
        forEachCell(case, rates, listOf(source)) { name, result ->
            val metric = checkNotNull(result.smoothness)
            var evaluated = 0L
            result.transitions.forEachIndexed { i, transition ->
                if (before == null || transition < before) {
                    val statistic = metric.transition(i)
                    evaluated += statistic.evaluatedCount
                    if (!statistic.holds) {
                        failing.add("$name, ${transition.label}: ${describe(statistic)}")
                    }
                }
            }
            assertTrue("$name: nothing evaluated", evaluated > 0L)
        }
        assertTrue("$failing", failing.isEmpty())
    }

    /**
     * Asserts that the fused RMS after every transition of one case is not above that of the best
     * single source, at every rate and with both attitudes.
     *
     * @param case index of the case in [CASES].
     */
    private fun assertRms(case: Int) {
        val failing = ArrayList<String>()
        forEachCell(case, RATES, SOURCES) { name, result ->
            for (transition in result.transitions) {
                val best = result.transitionErrors.bestSourceRms(transition)
                val fused = result.transitionErrors.rms(Kind.FUSED, transition)
                if (!best.isNaN() && !(fused <= best)) {
                    failing.add(
                        "$name, ${transition.label}: ${number(fused)} m over ${number(best)} m"
                    )
                }
            }
        }
        assertTrue("$failing", failing.isEmpty())
    }

    /**
     * Visits the pooled results of some cells of one case.
     *
     * @param case index of the case in [CASES].
     * @param rates rates, in hertz.
     * @param sources attitudes.
     * @param block receives the name of each cell and its result.
     */
    private fun forEachCell(
        case: Int,
        rates: List<Int>,
        sources: List<Source>,
        block: (String, HandoverRunFixture.Result) -> Unit
    ) {
        for (rateHz in rates) {
            val pooled = pooledResults(rateHz)[case]
            for (source in sources) {
                block(
                    "${CASES[case].name}, $rateHz Hz, ${source.label} attitude",
                    pooled[SOURCES.indexOf(source)]
                )
            }
        }
    }

    /**
     * Runs every case and attitude of one rate over the seeds in parallel, once per rate: later
     * calls return the same results.
     *
     * @param rateHz rate of the inertial samples, in hertz.
     * @return pooled results, indexed as [CASES] and then as [SOURCES].
     */
    private fun pooledResults(rateHz: Int): List<List<HandoverRunFixture.Result>> =
        POOLED_RESULTS.getOrPut(rateHz) {
            val pooled = CASES.map { SOURCES.map { HandoverRunFixture.Result() } }
            val pool = Executors.newFixedThreadPool(
                max(1, min(SEEDS, Runtime.getRuntime().availableProcessors()))
            )
            try {
                val futures = (1L..SEEDS).map { seed ->
                    pool.submit(Callable {
                        // the samples of one walk, rate and seed are the same in every case
                        val attitudes = IndoorOutdoorScenario.standard(rateHz, seed).let { data ->
                            SOURCES.map { HandoverRunFixture.attitudes(data.samples, it) }
                        }
                        CASES.map { case ->
                            val data = IndoorOutdoorScenario.standard(rateHz, seed, case.options)
                            attitudes.map { HandoverRunFixture.run(data, it) }
                        }
                    })
                }
                for (future in futures) {
                    future.get().forEachIndexed { c, results ->
                        results.forEachIndexed { s, result -> pooled[c][s].add(result) }
                    }
                }
            } finally {
                pool.shutdown()
            }
            pooled
        }

    /**
     * Prints the table of one case, rate and attitude.
     *
     * @param rateHz rate of the inertial samples, in hertz.
     * @param case case.
     * @param source attitude.
     * @param result pooled result.
     */
    private fun print(
        rateHz: Int,
        case: Case,
        source: Source,
        result: HandoverRunFixture.Result
    ) {
        val metric = checkNotNull(result.smoothness)
        val counters = result.counters
        val offset = if (case.options.offset == MapOffset.NONE) "no" else "yes"
        println(
            "HANDOVER ${case.name}, $rateHz Hz, ${source.label} attitude " +
                    "(offset between systems: $offset)"
        )
        println(
            "HANDOVER   re-initialisations: position ${counters.reinitialisations}, " +
                    "range covariance ${counters.rangeReinitialisations}"
        )
        println("HANDOVER   C1 transition windows: ${describe(metric.transitionWindows)}")
        println("HANDOVER   C1 whole run: ${describe(metric.wholeRun)}")
        val failingC2 = ArrayList<String>()
        val failingRms = ArrayList<String>()
        result.transitions.forEachIndexed { i, transition ->
            val c2 = metric.transition(i)
            val fused = result.transitionErrors.rms(Kind.FUSED, transition)
            val best = result.transitionErrors.bestSourceRms(transition)
            if (!c2.holds) {
                failingC2.add(transition.label)
            }
            if (!best.isNaN() && !(fused <= best)) {
                failingRms.add(transition.label)
            }
            val bestText = if (best.isNaN()) "no source" else number(best)
            println(
                "HANDOVER   ${transition.label} (t = ${number(metric.transitionTime(i))} s): " +
                        "C2 ${describe(c2)}; 10 s RMS fused ${number(fused)} m, " +
                        "best source $bestText"
            )
        }
        println(
            "HANDOVER   cells: C1 ${cell(metric.transitionWindows.holds)}" +
                    " (whole run ${cell(metric.wholeRun.holds)}), " +
                    "C2 ${cell(failingC2.isEmpty())} $failingC2, " +
                    "RMS ${cell(failingRms.isEmpty())} $failingRms"
        )
    }

    /**
     * Text of one statistic.
     *
     * @param statistic statistic.
     * @return worst ratio, violations and how many coincide with a re-initialisation.
     */
    private fun describe(statistic: HandoverSmoothnessMetric.Statistic) =
        "worst ${number(statistic.worstRatio)} at ${number(statistic.worstTimeSeconds)} s, " +
                "violations ${statistic.violationCount}/${statistic.evaluatedCount} " +
                "(${statistic.reinitialisationViolationCount} with a re-initialisation)"

    /**
     * Text of a figure of the table.
     *
     * @param value figure.
     * @return the figure with three decimals.
     */
    private fun number(value: Double) = String.format(Locale.US, "%.3f", value)

    /**
     * Text of a cell.
     *
     * @param passes whether the cell passes.
     * @return `pass` or `FAIL`.
     */
    private fun cell(passes: Boolean) = if (passes) "pass" else "FAIL"

    /**
     * Compares one pooled result with its expected figures.
     *
     * @param name name of the case, rate and attitude.
     * @param expected expected figures.
     * @param result pooled result.
     * @param rateHz rate of the inertial samples, in hertz.
     * @param diverging whether the run diverges (see the description of the class).
     */
    private fun verify(
        name: String,
        expected: Figures,
        result: HandoverRunFixture.Result,
        rateHz: Int,
        diverging: Boolean
    ) {
        val counters = result.counters
        assertEquals("$name: faults", 0L, counters.faults)
        assertEquals("$name: processed", counters.enqueued, counters.processed)

        val metric = checkNotNull(result.smoothness)
        val mismatches = ArrayList<String>()
        fun compare(figure: String, expectedValue: Double, value: Double, lowerBound: Boolean) {
            val matches = when {
                expectedValue.isNaN() -> value.isNaN()
                lowerBound -> value >= DIVERGING_LOWER_BOUND * expectedValue
                expectedValue.isInfinite() -> value == expectedValue
                else -> abs(value - expectedValue) <=
                        max(ABSOLUTE_TOLERANCE, RELATIVE_TOLERANCE * expectedValue)
            }
            if (!matches) {
                mismatches.add("$figure: $value instead of $expectedValue")
            }
        }

        // at 500 Hz the Kalman attitude only diverges from the gap on
        val whole = diverging
        compare(
            "position re-initialisations", expected.reinitialisations[0],
            counters.reinitialisations.toDouble(), whole
        )
        compare(
            "range re-initialisations", expected.reinitialisations[1],
            counters.rangeReinitialisations.toDouble(), whole
        )
        val c1 = listOf(metric.transitionWindows, metric.wholeRun)
        c1.forEachIndexed { i, statistic ->
            compare("C1 $i worst", expected.c1[3 * i], statistic.worstRatio, whole)
            compare(
                "C1 $i violations", expected.c1[3 * i + 1],
                statistic.violationCount.toDouble(), whole
            )
            compare(
                "C1 $i with re-initialisation", expected.c1[3 * i + 2],
                statistic.reinitialisationViolationCount.toDouble(), whole
            )
        }
        for (transition in Transition.entries) {
            val j = transition.ordinal
            val i = result.transitions.indexOf(transition)
            val statistic = if (i >= 0) metric.transition(i) else null
            val lowerBound = diverging && (rateHz == 50 || transition >= Transition.GAP_START)
            compare(
                "${transition.label} C2 worst", expected.c2Worst[j],
                statistic?.worstRatio ?: Double.NaN, lowerBound
            )
            compare(
                "${transition.label} C2 violations", expected.c2Violations[j],
                statistic?.violationCount?.toDouble() ?: Double.NaN, lowerBound
            )
            compare(
                "${transition.label} C2 with re-initialisation", expected.c2Reinitialised[j],
                statistic?.reinitialisationViolationCount?.toDouble() ?: Double.NaN, lowerBound
            )
            compare(
                "${transition.label} fused RMS", expected.fused[j],
                result.transitionErrors.rms(Kind.FUSED, transition), lowerBound
            )
            compare(
                "${transition.label} best source RMS", expected.best[j],
                result.transitionErrors.bestSourceRms(transition), false
            )
        }
        assertTrue("$name: $mismatches", mismatches.isEmpty())
    }

    /**
     * One case of the table.
     *
     * @property name name in the printed tables and failures.
     * @property options conditions of the measurements.
     */
    private class Case(val name: String, val options: IndoorOutdoorScenario.Options)

    /**
     * Measured figures of one case, rate and attitude. The arrays per transition are in the order
     * of [Transition], with `NaN` for a transition that the case does not have or a figure that
     * does not exist.
     *
     * @property reinitialisations position and range covariance re-initialisations.
     * @property c1 worst ratio, violations and violations with a re-initialisation of condition 1,
     * in the transition windows and then in the whole run.
     * @property c2Worst worst ratio of condition 2.
     * @property c2Violations violations of condition 2.
     * @property c2Reinitialised violations of condition 2 with a re-initialisation.
     * @property fused fused RMS in the 10 s after the transition, in meters.
     * @property best RMS of the best single source in those 10 s, in meters.
     */
    private class Figures(
        val reinitialisations: DoubleArray,
        val c1: DoubleArray,
        val c2Worst: DoubleArray,
        val c2Violations: DoubleArray,
        val c2Reinitialised: DoubleArray,
        val fused: DoubleArray,
        val best: DoubleArray
    )

    private companion object {
        /** Number of seeds (1 to this value). */
        const val SEEDS = 10

        /** Relative tolerance of a figure. */
        const val RELATIVE_TOLERANCE = 0.05

        /** Absolute tolerance of a figure. */
        const val ABSOLUTE_TOLERANCE = 0.05

        /** Share of the recorded figure that a diverging figure must reach. */
        const val DIVERGING_LOWER_BOUND = 0.5

        /** A figure that does not exist. */
        const val N = Double.NaN

        /** An error over a bound of zero. */
        const val I = Double.POSITIVE_INFINITY

        /** Rates of the inertial samples, in hertz. */
        val RATES = listOf(50, 200, 500)

        /** Pooled results of the rates that have already run. */
        val POOLED_RESULTS = ConcurrentHashMap<Int, List<List<HandoverRunFixture.Result>>>()

        /** Attitudes given to the processor. */
        val SOURCES = listOf(Source.TRUE, Source.KALMAN)

        /** Cases of the table. */
        val CASES = listOf(
            Case("offset 0 m", IndoorOutdoorScenario.Options()),
            Case("offset 1 m", offset(1.0)),
            Case("offset 3 m", offset(3.0)),
            Case("offset 5 m", offset(5.0)),
            Case("no gap", IndoorOutdoorScenario.Options(gapSeconds = 0.0))
        )

        /**
         * Options of an offset along the x axis of the map between the two systems.
         *
         * @param meters offset.
         * @return options.
         */
        fun offset(meters: Double) =
            IndoorOutdoorScenario.Options(offset = MapOffset(meters, 0.0, 0.0))

        /** Figures at 50 Hz, in the order of [CASES] and [SOURCES]. */
        val FIGURES_50 = listOf(
            // offset 0 m, true attitude
            Figures(
                reinitialisations = doubleArrayOf(0.0, 1.0),
                c1 = doubleArrayOf(26.999, 25.0, 0.0, 26.999, 25.0, 0.0),
                c2Worst = doubleArrayOf(0.668, 0.669, 0.037, 0.226, 0.659, 0.659),
                c2Violations = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                c2Reinitialised = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                fused = doubleArrayOf(14.459, 13.362, 8.566, 89.282, 10.620, 5.277),
                best = doubleArrayOf(12.376, 4.549, N, 5.065, 1.564, 1.315)
            ),
            // offset 0 m, Kalman attitude
            Figures(
                reinitialisations = doubleArrayOf(32.0, 79.0),
                c1 = doubleArrayOf(558.363, 115.0, 48.0, 558.363, 186.0, 79.0),
                c2Worst = doubleArrayOf(0.592, 0.809, 0.797, 1.346, 2.631, 3.945),
                c2Violations = doubleArrayOf(0.0, 0.0, 0.0, 450.0, 490.0, 1360.0),
                c2Reinitialised = doubleArrayOf(0.0, 0.0, 0.0, 450.0, 347.0, 1021.0),
                fused = doubleArrayOf(20.041, 26.723, 65.143, 4839.198, 78.221, 34.950),
                best = doubleArrayOf(12.376, 4.549, N, 5.065, 1.564, 1.315)
            ),
            // offset 1 m, true attitude
            Figures(
                reinitialisations = doubleArrayOf(0.0, 1.0),
                c1 = doubleArrayOf(28.283, 25.0, 0.0, 28.283, 25.0, 0.0),
                c2Worst = doubleArrayOf(0.669, 0.669, 0.038, 0.218, 0.676, 0.676),
                c2Violations = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                c2Reinitialised = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                fused = doubleArrayOf(14.155, 13.064, 9.150, 91.998, 10.747, 5.312),
                best = doubleArrayOf(12.440, 4.770, N, 5.225, 1.564, 1.315)
            ),
            // offset 1 m, Kalman attitude
            Figures(
                reinitialisations = doubleArrayOf(32.0, 52.0),
                c1 = doubleArrayOf(442.710, 112.0, 43.0, 442.710, 157.0, 56.0),
                c2Worst = doubleArrayOf(0.649, 0.824, 0.492, 1.305, 2.590, 3.424),
                c2Violations = doubleArrayOf(0.0, 0.0, 0.0, 400.0, 314.0, 826.0),
                c2Reinitialised = doubleArrayOf(0.0, 0.0, 0.0, 400.0, 228.0, 669.0),
                fused = doubleArrayOf(20.241, 27.120, 48.287, 4602.162, 74.981, 28.258),
                best = doubleArrayOf(12.440, 4.770, N, 5.225, 1.564, 1.315)
            ),
            // offset 3 m, true attitude
            Figures(
                reinitialisations = doubleArrayOf(0.0, 0.0),
                c1 = doubleArrayOf(31.049, 24.0, 0.0, 31.049, 24.0, 0.0),
                c2Worst = doubleArrayOf(0.671, 0.671, 0.040, 0.202, 0.799, 0.799),
                c2Violations = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                c2Reinitialised = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                fused = doubleArrayOf(14.442, 13.543, 8.983, 97.124, 11.163, 5.384),
                best = doubleArrayOf(12.804, 5.732, N, 6.047, 1.564, 1.315)
            ),
            // offset 3 m, Kalman attitude
            Figures(
                reinitialisations = doubleArrayOf(32.0, 115.0),
                c1 = doubleArrayOf(443.169, 108.0, 44.0, 443.169, 209.0, 101.0),
                c2Worst = doubleArrayOf(0.648, 0.853, 0.137, 1.314, 2.501, 2.807),
                c2Violations = doubleArrayOf(0.0, 0.0, 0.0, 400.0, 327.0, 839.0),
                c2Reinitialised = doubleArrayOf(0.0, 0.0, 0.0, 400.0, 297.0, 789.0),
                fused = doubleArrayOf(21.280, 29.092, 50.799, 4624.903, 71.297, 29.961),
                best = doubleArrayOf(12.804, 5.732, N, 6.047, 1.564, 1.315)
            ),
            // offset 5 m, true attitude
            Figures(
                reinitialisations = doubleArrayOf(0.0, 0.0),
                c1 = doubleArrayOf(35.155, 25.0, 0.0, 35.155, 25.0, 0.0),
                c2Worst = doubleArrayOf(0.490, 0.490, 0.042, 0.186, 0.860, 0.860),
                c2Violations = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                c2Reinitialised = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                fused = doubleArrayOf(14.295, 13.529, 8.815, 102.240, 11.866, 5.599),
                best = doubleArrayOf(13.458, 7.139, N, 7.338, 1.564, 1.315)
            ),
            // offset 5 m, Kalman attitude
            Figures(
                reinitialisations = doubleArrayOf(32.0, 107.0),
                c1 = doubleArrayOf(443.689, 108.0, 41.0, 443.689, 193.0, 83.0),
                c2Worst = doubleArrayOf(0.649, 0.883, 0.138, 1.325, 2.581, 3.661),
                c2Violations = doubleArrayOf(0.0, 0.0, 0.0, 400.0, 382.0, 817.0),
                c2Reinitialised = doubleArrayOf(0.0, 0.0, 0.0, 400.0, 382.0, 817.0),
                fused = doubleArrayOf(22.515, 31.182, 50.456, 4640.914, 66.821, 28.094),
                best = doubleArrayOf(13.458, 7.139, N, 7.338, 1.564, 1.315)
            ),
            // no gap, true attitude
            Figures(
                reinitialisations = doubleArrayOf(0.0, 1.0),
                c1 = doubleArrayOf(4.410, 15.0, 0.0, 4.410, 15.0, 0.0),
                c2Worst = doubleArrayOf(0.668, 0.669, N, N, 0.764, 0.764),
                c2Violations = doubleArrayOf(0.0, 0.0, N, N, 0.0, 0.0),
                c2Reinitialised = doubleArrayOf(0.0, 0.0, N, N, 0.0, 0.0),
                fused = doubleArrayOf(14.459, 13.362, N, N, 11.703, 5.258),
                best = doubleArrayOf(12.376, 4.549, N, N, 1.564, 1.315)
            ),
            // no gap, Kalman attitude
            Figures(
                reinitialisations = doubleArrayOf(81.0, 145.0),
                c1 = doubleArrayOf(20.047, 74.0, 32.0, 41.047, 308.0, 148.0),
                c2Worst = doubleArrayOf(0.592, 0.809, N, N, 2.689, 2.689),
                c2Violations = doubleArrayOf(0.0, 0.0, N, N, 386.0, 1234.0),
                c2Reinitialised = doubleArrayOf(0.0, 0.0, N, N, 284.0, 833.0),
                fused = doubleArrayOf(20.041, 26.723, N, N, 70.570, 36.220),
                best = doubleArrayOf(12.376, 4.549, N, N, 1.564, 1.315)
            )
        )

        /** Figures at 200 Hz, in the order of [CASES] and [SOURCES]. */
        val FIGURES_200 = listOf(
            // offset 0 m, true attitude
            Figures(
                reinitialisations = doubleArrayOf(0.0, 1.0),
                c1 = doubleArrayOf(27.045, 25.0, 0.0, 27.045, 25.0, 0.0),
                c2Worst = doubleArrayOf(0.668, 0.668, 0.093, 0.227, 0.659, 0.659),
                c2Violations = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                c2Reinitialised = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                fused = doubleArrayOf(14.466, 13.388, 8.543, 89.054, 10.623, 5.280),
                best = doubleArrayOf(12.376, 4.549, N, 5.065, 1.564, 1.315)
            ),
            // offset 0 m, Kalman attitude
            Figures(
                reinitialisations = doubleArrayOf(0.0, 3.0),
                c1 = doubleArrayOf(27.160, 40.0, 3.0, 27.160, 40.0, 3.0),
                c2Worst = doubleArrayOf(0.664, 0.664, 0.087, 0.427, 2.183, 2.183),
                c2Violations = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 370.0, 440.0),
                c2Reinitialised = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 370.0, 440.0),
                fused = doubleArrayOf(14.713, 13.600, 9.544, 90.362, 10.258, 6.293),
                best = doubleArrayOf(12.376, 4.549, N, 5.065, 1.564, 1.315)
            ),
            // offset 1 m, true attitude
            Figures(
                reinitialisations = doubleArrayOf(0.0, 1.0),
                c1 = doubleArrayOf(28.321, 25.0, 0.0, 28.321, 25.0, 0.0),
                c2Worst = doubleArrayOf(0.669, 0.669, 0.079, 0.219, 0.676, 0.676),
                c2Violations = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                c2Reinitialised = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                fused = doubleArrayOf(14.164, 13.088, 9.126, 91.753, 10.751, 5.315),
                best = doubleArrayOf(12.440, 4.770, N, 5.225, 1.564, 1.315)
            ),
            // offset 1 m, Kalman attitude
            Figures(
                reinitialisations = doubleArrayOf(0.0, 2.0),
                c1 = doubleArrayOf(26.736, 40.0, 1.0, 26.736, 40.0, 1.0),
                c2Worst = doubleArrayOf(0.664, 0.664, 0.086, 0.420, 1.232, 1.232),
                c2Violations = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 200.0, 400.0),
                c2Reinitialised = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 200.0, 200.0),
                fused = doubleArrayOf(14.353, 13.248, 10.109, 82.600, 10.307, 6.266),
                best = doubleArrayOf(12.440, 4.770, N, 5.225, 1.564, 1.315)
            ),
            // offset 3 m, true attitude
            Figures(
                reinitialisations = doubleArrayOf(0.0, 0.0),
                c1 = doubleArrayOf(31.073, 24.0, 0.0, 31.073, 24.0, 0.0),
                c2Worst = doubleArrayOf(0.671, 0.671, 0.080, 0.203, 0.802, 0.802),
                c2Violations = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                c2Reinitialised = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                fused = doubleArrayOf(14.450, 13.567, 8.958, 96.870, 11.168, 5.388),
                best = doubleArrayOf(12.804, 5.732, N, 6.047, 1.564, 1.315)
            ),
            // offset 3 m, Kalman attitude
            Figures(
                reinitialisations = doubleArrayOf(0.0, 0.0),
                c1 = doubleArrayOf(26.112, 35.0, 0.0, 26.112, 35.0, 0.0),
                c2Worst = doubleArrayOf(0.665, 0.665, 0.086, 0.407, 0.906, 0.906),
                c2Violations = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                c2Reinitialised = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                fused = doubleArrayOf(14.557, 13.659, 9.966, 80.046, 10.558, 5.112),
                best = doubleArrayOf(12.804, 5.732, N, 6.047, 1.564, 1.315)
            ),
            // offset 5 m, true attitude
            Figures(
                reinitialisations = doubleArrayOf(0.0, 0.0),
                c1 = doubleArrayOf(35.141, 25.0, 0.0, 35.141, 25.0, 0.0),
                c2Worst = doubleArrayOf(0.490, 0.490, 0.166, 0.187, 0.862, 0.862),
                c2Violations = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                c2Reinitialised = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                fused = doubleArrayOf(14.304, 13.553, 8.793, 102.004, 11.873, 5.603),
                best = doubleArrayOf(13.458, 7.139, N, 7.338, 1.564, 1.315)
            ),
            // offset 5 m, Kalman attitude
            Figures(
                reinitialisations = doubleArrayOf(0.0, 0.0),
                c1 = doubleArrayOf(25.863, 33.0, 0.0, 25.863, 33.0, 0.0),
                c2Worst = doubleArrayOf(0.503, 0.503, 0.161, 0.394, 0.901, 0.901),
                c2Violations = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                c2Reinitialised = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                fused = doubleArrayOf(14.339, 13.591, 9.691, 79.587, 11.376, 5.285),
                best = doubleArrayOf(13.458, 7.139, N, 7.338, 1.564, 1.315)
            ),
            // no gap, true attitude
            Figures(
                reinitialisations = doubleArrayOf(0.0, 1.0),
                c1 = doubleArrayOf(4.403, 15.0, 0.0, 4.403, 15.0, 0.0),
                c2Worst = doubleArrayOf(0.668, 0.668, N, N, 0.764, 0.764),
                c2Violations = doubleArrayOf(0.0, 0.0, N, N, 0.0, 0.0),
                c2Reinitialised = doubleArrayOf(0.0, 0.0, N, N, 0.0, 0.0),
                fused = doubleArrayOf(14.466, 13.388, N, N, 11.706, 5.261),
                best = doubleArrayOf(12.376, 4.549, N, N, 1.564, 1.315)
            ),
            // no gap, Kalman attitude
            Figures(
                reinitialisations = doubleArrayOf(0.0, 1.0),
                c1 = doubleArrayOf(3.999, 18.0, 0.0, 3.999, 18.0, 0.0),
                c2Worst = doubleArrayOf(0.664, 0.664, N, N, 0.903, 1.073),
                c2Violations = doubleArrayOf(0.0, 0.0, N, N, 0.0, 168.0),
                c2Reinitialised = doubleArrayOf(0.0, 0.0, N, N, 0.0, 0.0),
                fused = doubleArrayOf(14.713, 13.600, N, N, 11.062, 5.794),
                best = doubleArrayOf(12.376, 4.549, N, N, 1.564, 1.315)
            )
        )

        /** Figures at 500 Hz, in the order of [CASES] and [SOURCES]. */
        val FIGURES_500 = listOf(
            // offset 0 m, true attitude
            Figures(
                reinitialisations = doubleArrayOf(0.0, 1.0),
                c1 = doubleArrayOf(27.017, 25.0, 0.0, 27.017, 25.0, 0.0),
                c2Worst = doubleArrayOf(0.668, 0.668, 0.092, 0.229, 0.659, 0.659),
                c2Violations = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                c2Reinitialised = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                fused = doubleArrayOf(14.468, 13.396, 8.555, 89.200, 10.622, 5.283),
                best = doubleArrayOf(12.376, 4.549, N, 5.065, 1.564, 1.315)
            ),
            // offset 0 m, Kalman attitude
            Figures(
                reinitialisations = doubleArrayOf(0.0, 0.0),
                c1 = doubleArrayOf(68.511, 34.0, 0.0, 68.511, 34.0, 0.0),
                c2Worst = doubleArrayOf(0.654, 0.654, 0.105, 0.471, 0.739, 0.739),
                c2Violations = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                c2Reinitialised = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                fused = doubleArrayOf(14.742, 13.655, 13.109, 258.646, 12.007, 5.514),
                best = doubleArrayOf(12.376, 4.549, N, 5.065, 1.564, 1.315)
            ),
            // offset 1 m, true attitude
            Figures(
                reinitialisations = doubleArrayOf(0.0, 1.0),
                c1 = doubleArrayOf(28.300, 25.0, 0.0, 28.300, 25.0, 0.0),
                c2Worst = doubleArrayOf(0.669, 0.669, 0.079, 0.221, 0.675, 0.675),
                c2Violations = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                c2Reinitialised = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                fused = doubleArrayOf(14.167, 13.096, 9.130, 91.840, 10.749, 5.319),
                best = doubleArrayOf(12.440, 4.770, N, 5.225, 1.564, 1.315)
            ),
            // offset 1 m, Kalman attitude
            Figures(
                reinitialisations = doubleArrayOf(0.0, 0.0),
                c1 = doubleArrayOf(69.835, 35.0, 0.0, 69.835, 35.0, 0.0),
                c2Worst = doubleArrayOf(0.654, 0.654, 0.099, 0.472, 0.740, 0.740),
                c2Violations = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                c2Reinitialised = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                fused = doubleArrayOf(14.395, 13.310, 13.677, 268.232, 12.150, 5.564),
                best = doubleArrayOf(12.440, 4.770, N, 5.225, 1.564, 1.315)
            ),
            // offset 3 m, true attitude
            Figures(
                reinitialisations = doubleArrayOf(0.0, 0.0),
                c1 = doubleArrayOf(31.064, 24.0, 0.0, 31.064, 24.0, 0.0),
                c2Worst = doubleArrayOf(0.671, 0.671, 0.080, 0.205, 0.800, 0.800),
                c2Violations = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                c2Reinitialised = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                fused = doubleArrayOf(14.453, 13.574, 8.959, 96.978, 11.167, 5.392),
                best = doubleArrayOf(12.804, 5.732, N, 6.047, 1.564, 1.315)
            ),
            // offset 3 m, Kalman attitude
            Figures(
                reinitialisations = doubleArrayOf(0.0, 0.0),
                c1 = doubleArrayOf(72.576, 35.0, 0.0, 72.576, 35.0, 0.0),
                c2Worst = doubleArrayOf(0.656, 0.656, 0.181, 0.465, 0.773, 0.773),
                c2Violations = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                c2Reinitialised = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                fused = doubleArrayOf(14.627, 13.805, 12.326, 269.342, 12.616, 5.697),
                best = doubleArrayOf(12.804, 5.732, N, 6.047, 1.564, 1.315)
            ),
            // offset 5 m, true attitude
            Figures(
                reinitialisations = doubleArrayOf(0.0, 0.0),
                c1 = doubleArrayOf(35.102, 25.0, 0.0, 35.102, 25.0, 0.0),
                c2Worst = doubleArrayOf(0.490, 0.490, 0.166, 0.189, 0.861, 0.861),
                c2Violations = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                c2Reinitialised = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                fused = doubleArrayOf(14.307, 13.560, 8.790, 102.062, 11.872, 5.608),
                best = doubleArrayOf(13.458, 7.139, N, 7.338, 1.564, 1.315)
            ),
            // offset 5 m, Kalman attitude
            Figures(
                reinitialisations = doubleArrayOf(0.0, 0.0),
                c1 = doubleArrayOf(76.681, 34.0, 0.0, 76.681, 34.0, 0.0),
                c2Worst = doubleArrayOf(0.511, 0.511, 0.185, 0.477, 0.810, 0.810),
                c2Violations = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                c2Reinitialised = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                fused = doubleArrayOf(14.437, 13.687, 11.994, 276.661, 13.207, 5.836),
                best = doubleArrayOf(13.458, 7.139, N, 7.338, 1.564, 1.315)
            ),
            // no gap, true attitude
            Figures(
                reinitialisations = doubleArrayOf(0.0, 1.0),
                c1 = doubleArrayOf(4.426, 15.0, 0.0, 4.426, 15.0, 0.0),
                c2Worst = doubleArrayOf(0.668, 0.668, N, N, 0.764, 0.764),
                c2Violations = doubleArrayOf(0.0, 0.0, N, N, 0.0, 0.0),
                c2Reinitialised = doubleArrayOf(0.0, 0.0, N, N, 0.0, 0.0),
                fused = doubleArrayOf(14.468, 13.396, N, N, 11.706, 5.265),
                best = doubleArrayOf(12.376, 4.549, N, N, 1.564, 1.315)
            ),
            // no gap, Kalman attitude
            Figures(
                reinitialisations = doubleArrayOf(0.0, 0.0),
                c1 = doubleArrayOf(5.289, 15.0, 0.0, 5.289, 15.0, 0.0),
                c2Worst = doubleArrayOf(0.654, 0.654, N, N, 0.841, 0.841),
                c2Violations = doubleArrayOf(0.0, 0.0, N, N, 0.0, 0.0),
                c2Reinitialised = doubleArrayOf(0.0, 0.0, N, N, 0.0, 0.0),
                fused = doubleArrayOf(14.742, 13.655, N, N, 12.867, 5.473),
                best = doubleArrayOf(12.376, 4.549, N, N, 1.564, 1.315)
            )
        )
    }
}
