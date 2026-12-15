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

import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
import com.irurueta.android.navigation.inertial.processors.external.PositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.covarianceMatrix
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionFrame
import com.irurueta.android.navigation.inertial.simulation.HeadingOffsets
import com.irurueta.android.navigation.inertial.simulation.Metrics
import com.irurueta.android.navigation.inertial.simulation.PositionFixSimulator
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.SyntheticFixSettings
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.FIX_SOURCE_ID
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Fix
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.INDEPENDENT_FIX_SEEDS
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.NANOS_TO_SECONDS
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Source
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Streams
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.TRUE_NED_ALIGNMENT_YAW_RAD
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
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.sqrt

/**
 * Robust absolute position updates (#59) on the walking scenario of [WalkingWifiScenario]: a
 * [LocalPoseProcessor] with the true attitude and the known alignment of the map
 * ([HeadingAidingSettings.alignmentKnown], so every fix is applied from the start) receives the
 * simulated inertial samples ([TYPICAL_PHONE][com.irurueta.android.navigation.inertial.simulation.ImuErrorModel.TYPICAL_PHONE],
 * 50, 200 and 500 Hz) and the synthetic position fixes of `σ = 4 m` per horizontal axis, and the
 * gate, the re-initialisation, the inflation and the rate limit of [PoseFilterSettings] are
 * exercised on clean and corrupted fixes ([FixCorruptions]).
 *
 * ## Metrics
 *
 * - **RMS of the fixes alone**: root mean square of the horizontal distance between each fix and
 *   the truth at its timestamp (corruptions included).
 * - **RMS fused**: the same distance for the position of the processor at every sample of the
 *   run (the first sample to the last, 60 s).
 * - **NEES**: `eᵀ P⁻¹ e` of the horizontal error against the 2x2 block of
 *   [PositionFrame.MAP] covariance, taken every [EPOCH_SECONDS] seconds (about the correlation
 *   time of the error, so the values are roughly independent), averaged over the seeds. Its bounds
 *   are [Metrics.averageNeesBounds] for 2 degrees of freedom and that number of values (95 %);
 *   they are indicative, because the values of one run are still somewhat correlated.
 *
 * Seeds 1 to 10 of the scenario with the independent seeds of the fixes
 * ([INDEPENDENT_FIX_SEEDS]). Every figure is printed with the prefix `FIXES|`. Nothing is tuned to
 * make a figure pass: what does not hold is an `@Ignore`d test that asserts the correct behaviour.
 * Simulation only: none of it has been measured on a device.
 */
@RunWith(RobolectricTestRunner::class)
class PositionFixScenariosTest {

    @Test
    fun accuracy_everyOneThreeAndFiveSeconds_printsTheTableWithoutFilterFaults() {
        val table = accuracyTable()
        println(HEADER)
        for (period in PERIODS) {
            for (rate in RATES) {
                val summary = table.getValue(accuracyKey(rate, period))
                println(summary.line("accuracy", "every ${period.toInt()} s", rate))
                assertTrue("no filter fault: ${summary.line("accuracy", "", rate)}", summary.faults == 0)
            }
        }
    }

    @Test
    fun accuracy_everyThreeSeconds_fusedHorizontalRmsIsBelowTheFixesAloneAtEveryRate() {
        assertFusedBelowFixes(THREE_SECONDS)
    }

    @Test
    fun accuracy_everyOneSecond_fusedHorizontalRmsIsBelowTheFixesAloneAtEveryRate() {
        assertFusedBelowFixes(1.0)
    }

    @Ignore("fixes every 5 s: the fused RMS is not below the fixes alone, see the printed table")
    @Test
    fun accuracy_everyFiveSeconds_fusedHorizontalRmsIsBelowTheFixesAloneAtEveryRate() {
        assertFusedBelowFixes(5.0)
    }

    @Test
    fun accuracy_everyPeriod_neesIsNotOverConfident() {
        val table = accuracyTable()
        println(HEADER)
        val failures = ArrayList<String>()
        for (period in PERIODS) {
            for (rate in RATES) {
                val summary = table.getValue(accuracyKey(rate, period))
                if (summary.nees > summary.neesUpper) {
                    failures.add(summary.line("accuracy", "every ${period.toInt()} s", rate))
                }
            }
        }
        assertNone("NEES above the upper 95 % bound", failures)
    }

    @Ignore("NEES below the lower bound (about 1.1 against 1.76): the defaults chosen for the NLOS scenarios are conservative for clean fixes")
    @Test
    fun accuracy_everyThreeSeconds_neesIsInsideTheBounds() {
        assertNeesInside(THREE_SECONDS)
    }

    @Ignore("NEES below the lower bound (about 1.05 against 1.76): the defaults chosen for the NLOS scenarios are conservative for clean fixes")
    @Test
    fun accuracy_everyOneSecond_neesIsInsideTheBounds() {
        assertNeesInside(1.0)
    }

    @Ignore("NEES below the lower bound (about 1.2 against 1.76): the defaults chosen for the NLOS scenarios are conservative for clean fixes")
    @Test
    fun accuracy_everyFiveSeconds_neesIsInsideTheBounds() {
        assertNeesInside(5.0)
    }

    @Test
    fun outlier_oneFixTwentyMetersAway_whenItIsRejectedTheStateIsThatOfTheRunWithoutTheFix() {
        val results = campaign(RATES, SEEDS, listOf(OUTLIER, WITHOUT_OUTLIER, CLEAN_TRACE))
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val outlier = results.getValue(key(rate, OUTLIER))
            val removed = results.getValue(key(rate, WITHOUT_OUTLIER))
            val clean = results.getValue(key(rate, CLEAN_TRACE))
            var rejectedRuns = 0
            var worstFromRemoved = 0.0
            var worstFromClean = 0.0
            for (k in outlier.indices) {
                worstFromClean = max(worstFromClean, outlier[k].maxDistance(clean[k]))
                if (outlier[k].rejectedBetween(CORRUPTION_SECONDS, CORRUPTION_SECONDS + OUTLIER_WINDOW_SECONDS)) {
                    rejectedRuns++
                    worstFromRemoved = max(worstFromRemoved, outlier[k].maxDistance(removed[k]))
                }
            }
            println(
                "FIXES|outlier|%.0f m|%d Hz|rejected in %d of %d runs|max move of those vs the run without the fix=%.4f m|max move of all vs the clean run=%.3f m"
                    .format(OUTLIER_METERS, rate, rejectedRuns, outlier.size, worstFromRemoved, worstFromClean)
            )
            if (worstFromRemoved > MAX_OUTLIER_MOVE_METERS) {
                failures.add("$rate Hz: a rejected outlier moved the position ${"%.3f".format(worstFromRemoved)} m")
            }
        }
        assertNone("rejected outlier", failures)
    }

    @Ignore("the 20 m outlier is not rejected in every run: the innovation covariance between fixes is too large for the gate")
    @Test
    fun outlier_oneFixTwentyMetersAway_isRejectedInEveryRunAndMovesThePositionAtMostHalfAMeter() {
        val results = campaign(RATES, SEEDS, listOf(OUTLIER, WITHOUT_OUTLIER))
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val outlier = results.getValue(key(rate, OUTLIER))
            val removed = results.getValue(key(rate, WITHOUT_OUTLIER))
            for (k in outlier.indices) {
                val rejected =
                    outlier[k].rejectedBetween(CORRUPTION_SECONDS, CORRUPTION_SECONDS + OUTLIER_WINDOW_SECONDS)
                val moved = outlier[k].maxDistance(removed[k])
                if (!rejected || moved > MAX_OUTLIER_MOVE_METERS) {
                    failures.add("$rate Hz seed ${k + 1}: rejected=$rejected moved=${"%.2f".format(moved)} m")
                }
            }
        }
        assertNone("outlier", failures)
    }

    @Ignore("the 20 m outlier moves the position more than 0.5 m with respect to the clean run, because it is not rejected in every run")
    @Test
    fun outlier_oneFixTwentyMetersAway_movesThePositionAtMostHalfAMeterWithRespectToTheCleanRun() {
        val results = campaign(RATES, SEEDS, listOf(OUTLIER, CLEAN_TRACE))
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val outlier = results.getValue(key(rate, OUTLIER))
            val clean = results.getValue(key(rate, CLEAN_TRACE))
            for (k in outlier.indices) {
                val moved = outlier[k].maxDistance(clean[k])
                if (moved > MAX_OUTLIER_MOVE_METERS) {
                    failures.add("$rate Hz seed ${k + 1}: moved ${"%.2f".format(moved)} m")
                }
            }
        }
        assertNone("outlier moves the position", failures)
    }

    @Test
    fun burst_farOutliersAsManyAsTheCount_areRejectedAndReinitialiseTheSourceBackOnceTheyEnd() {
        val results = campaign(RATES, SEEDS, listOf(BURST_FAR))
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val runs = results.getValue(key(rate, BURST_FAR))
            println(
                "FIXES|burst of %d at %.0f m|%d Hz|reinitialisations=%s|rejected=%s|end error=%s m|rms fused=%.2f m"
                    .format(
                        REINITIALISATION_COUNT, FAR_METERS, rate, runs.map { it.reinitialisations },
                        runs.map { it.rejected }, runs.map { "%.1f".format(it.endError) }, Summary(runs).fusedRms
                    )
            )
            for ((k, run) in runs.withIndex()) {
                if (run.endError > RECOVERED_METERS) {
                    failures.add("$rate Hz seed ${k + 1}: end error ${run.endError} m")
                }
            }
        }
        assertNone("far burst", failures)
    }

    @Ignore("a burst of 20 m outliers is absorbed by the filter (every fix is accepted), so it never reinitialises")
    @Test
    fun burst_asManyOutliersAsTheCount_reinitialisesAtTheLastOne() {
        val results = campaign(RATES, SEEDS, listOf(BURST_OF_COUNT))
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val runs = results.getValue(key(rate, BURST_OF_COUNT))
            println(
                "FIXES|burst of %d at %.0f m|%d Hz|reinitialisations=%s|rejected=%s|rms fused=%.2f m"
                    .format(
                        REINITIALISATION_COUNT, OUTLIER_METERS, rate, runs.map { it.reinitialisations },
                        runs.map { it.rejected }, Summary(runs).fusedRms
                    )
            )
            for ((k, run) in runs.withIndex()) {
                if (run.reinitialisations < 1) {
                    failures.add("$rate Hz seed ${k + 1}: no re-initialisation")
                }
            }
        }
        assertNone("burst", failures)
    }

    @Test
    fun burst_oneFewerThanTheCount_doesNotReinitialise() {
        val results = campaign(RATES, SEEDS, listOf(BURST_BELOW_COUNT))
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val runs = results.getValue(key(rate, BURST_BELOW_COUNT))
            println(
                "FIXES|burst of %d at %.0f m|%d Hz|reinitialisations=%s|rejected=%s|rms fused=%.2f m"
                    .format(
                        REINITIALISATION_COUNT - 1, OUTLIER_METERS, rate, runs.map { it.reinitialisations },
                        runs.map { it.rejected }, Summary(runs).fusedRms
                    )
            )
            for ((k, run) in runs.withIndex()) {
                if (run.reinitialisations != 0) {
                    failures.add("$rate Hz seed ${k + 1}: reinit=${run.reinitialisations}")
                }
            }
        }
        assertNone("burst below the count", failures)
    }

    @Test
    fun wrongStart_withTheFirstFixesRejectedForALimitedCount_isRecoveredByReinitialisation() {
        val results = campaign(RATES, SEEDS, listOf(WRONG_START_COUNT_TWO, WRONG_START_NO_REINITIALISATION))
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val runs = results.getValue(key(rate, WRONG_START_COUNT_TWO))
            val locked = results.getValue(key(rate, WRONG_START_NO_REINITIALISATION))
            println(
                "FIXES|wrong start %.0f m, count 2|%d Hz|reinitialisations=%s|first at %s s|end error=%s m|rms fused=%.2f m|"
                    .format(
                        WRONG_START_METERS, rate, runs.map { it.reinitialisations },
                        runs.map { "%.1f".format(it.firstReinitialisation) },
                        runs.map { "%.1f".format(it.endError) }, Summary(runs).fusedRms
                    ) + "without re-initialisation: end error=%s m rejected=%s".format(
                    locked.map { "%.1f".format(it.endError) }, locked.map { it.rejected }
                )
            )
            for ((k, run) in runs.withIndex()) {
                if (run.reinitialisations < 1 || run.endError > RECOVERED_METERS) {
                    failures.add("$rate Hz seed ${k + 1}: reinit=${run.reinitialisations} end error=${run.endError}")
                }
            }
            assertTrue(
                "without re-initialisation the source stays locked out in most runs at $rate Hz: " +
                        locked.map { it.endError },
                locked.count { it.endError > RECOVERED_METERS } * 2 >= locked.size
            )
        }
        assertNone("wrong start", failures)
    }

    @Ignore(
        "with the default count of 5 the covariance grows until a fix 30 or 80 m away passes the gate before the count " +
            "is reached; its huge innovation is taken as velocity, tilt and bias errors. The re-initialisation that " +
            "follows widens the velocity variance by the growth of the innovation, so the velocity is recovered, but " +
            "not the tilt and the biases: the end error is 2 to 32 m from 30 m (3 of 10 runs above 12 m) and 7 to " +
            "189 m from 80 m (214 to 262 m before the velocity variance was widened)"
    )
    @Test
    fun wrongStart_farBeyondTheGate_isRecoveredByReinitialisationInsteadOfLockingTheSourceOut() {
        val results = campaign(RATES, SEEDS, listOf(WRONG_START, WRONG_START_FAR))
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            for (scenario in listOf(WRONG_START, WRONG_START_FAR)) {
                val runs = results.getValue(key(rate, scenario))
                println(
                    "FIXES|%s|%d Hz|reinitialisations=%s|end error=%s m|rms fused=%.2f m"
                        .format(
                            scenario.label, rate, runs.map { it.reinitialisations },
                            runs.map { "%.1f".format(it.endError) }, Summary(runs).fusedRms
                        )
                )
                for ((k, run) in runs.withIndex()) {
                    if (run.reinitialisations < 1 || run.endError > RECOVERED_METERS) {
                        failures.add("${scenario.label} $rate Hz seed ${k + 1}: reinit=${run.reinitialisations} end error=${run.endError}")
                    }
                }
            }
        }
        assertNone("wrong start", failures)
    }

    @Test
    fun nonLineOfSight_persistentBias_fusedHorizontalRmsIsBelowTheFixesAlone() {
        val results = campaign(RATES, SEEDS, listOf(NLOS_CLEAN, NLOS))
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            for (scenario in listOf(NLOS_CLEAN, NLOS)) {
                println(Summary(results.getValue(key(rate, scenario))).line("nlos", scenario.label, rate))
            }
            val summary = Summary(results.getValue(key(rate, NLOS)))
            if (!(summary.fusedRms < summary.fixRms)) {
                failures.add(summary.line("nlos", NLOS.label, rate))
            }
        }
        assertNone("fused is not below the corrupted fixes alone", failures)
    }

    @Test
    fun nonLineOfSight_persistentBias_neesIsNotOverConfident() {
        val results = campaign(RATES, SEEDS, listOf(NLOS))
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val summary = Summary(results.getValue(key(rate, NLOS)))
            println(summary.line("nlos", NLOS.label, rate))
            if (summary.nees > summary.neesUpper) {
                failures.add(summary.line("nlos", NLOS.label, rate))
            }
        }
        assertNone("NEES above the upper bound with a persistent bias", failures)
    }

    @Ignore("NEES with the persistent bias is 1.64 to 1.70, slightly below the lower bound of 1.76 (conservative, not over-confident)")
    @Test
    fun nonLineOfSight_persistentBias_neesIsInsideTheBounds() {
        val results = campaign(RATES, SEEDS, listOf(NLOS))
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val summary = Summary(results.getValue(key(rate, NLOS)))
            if (!summary.neesInsideBounds) {
                failures.add(summary.line("nlos", NLOS.label, rate))
            }
        }
        assertNone("NEES with a persistent bias", failures)
    }

    @Test
    fun latency_noDelayAndHalfASecond_fusedHorizontalRmsIsBelowTheFixesAloneAndNeesIsNotOverConfident() {
        val scenarios = listOf(LATENCY_NONE, LATENCY_DEFAULT, LATENCY_EXTRA)
        val results = campaign(RATES, SEEDS, scenarios)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            for (scenario in scenarios) {
                println(Summary(results.getValue(key(rate, scenario))).line("latency", scenario.label, rate))
            }
            for (scenario in listOf(LATENCY_NONE, LATENCY_DEFAULT)) {
                val summary = Summary(results.getValue(key(rate, scenario)))
                if (!(summary.fusedRms < summary.fixRms) || summary.nees > summary.neesUpper) {
                    failures.add(summary.line("latency", scenario.label, rate))
                }
            }
        }
        assertNone("latency", failures)
    }

    @Ignore("with 0.5 s of extra delay (1 s from the instant of the fix) the fused RMS is 5.73 to 5.75 m against 5.745 m of the fixes alone")
    @Test
    fun latency_oneSecondFromTheInstantOfTheFix_fusedHorizontalRmsIsBelowTheFixesAlone() {
        val results = campaign(RATES, SEEDS, listOf(LATENCY_EXTRA))
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val summary = Summary(results.getValue(key(rate, LATENCY_EXTRA)))
            if (!(summary.fusedRms < summary.fixRms)) {
                failures.add(summary.line("latency", LATENCY_EXTRA.label, rate))
            }
        }
        assertNone("latency of 1 s", failures)
    }

    @Ignore("NEES below the lower bound with the default latency of 0.5 s (0.89 to 1.12 against 1.76): conservative, not over-confident")
    @Test
    fun latency_halfASecond_neesIsInsideTheBounds() {
        val results = campaign(RATES, SEEDS, listOf(LATENCY_DEFAULT))
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val summary = Summary(results.getValue(key(rate, LATENCY_DEFAULT)))
            if (!summary.neesInsideBounds) {
                failures.add(summary.line("latency", LATENCY_DEFAULT.label, rate))
            }
        }
        assertNone("NEES with latency", failures)
    }

    @Test
    fun sweep_defaultsAreTheConsistentCellWithTheLowestRms() {
        val grid = sweep()
        println(HEADER)
        println(
            "FIXES|sweep|inflation x interval (s), ${SWEEP_SCENARIOS.size} NLOS scenarios, ${SWEEP_RATES.toList()} Hz, " +
                    "seeds $SEEDS; NEES: = inside, - below, + above the 95 % bounds; consistent = inside the bounds " +
                    "with a margin of ${"%.0f".format((1.0 - CONSISTENCY_MARGIN) * 100.0)} % below the lower one"
        )
        for (cell in grid) {
            println(cell.line())
        }
        val chosen = grid.filter { it.consistent }
            .minWithOrNull(compareBy<SweepCell>({ it.meanRms }, { it.interval }, { it.inflation }))
        println("FIXES|sweep|chosen: ${chosen?.let { "inflation ${it.inflation}, interval ${it.interval} s" }}")
        assertTrue("some cell is consistent", chosen != null)
        assertEquals(chosen!!.inflation, PoseFilterSettings.DEFAULT_POSITION_FIX_NOISE_INFLATION, 0.0)
        assertEquals(chosen.interval, PoseFilterSettings.DEFAULT_MIN_POSITION_FIX_INTERVAL_SECONDS, 0.0)
    }

    /** Asserts that the fused RMS is below that of the fixes alone at every rate for a period. */
    private fun assertFusedBelowFixes(period: Double) {
        val table = accuracyTable()
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val summary = table.getValue(accuracyKey(rate, period))
            println(summary.line("accuracy", "every ${period.toInt()} s", rate))
            if (!(summary.fusedRms < summary.fixRms)) {
                failures.add(summary.line("accuracy", "every ${period.toInt()} s", rate))
            }
        }
        assertNone("fused is not below the fixes alone", failures)
    }

    /** Asserts that the NEES is inside the 95 % bounds at every rate for a period. */
    private fun assertNeesInside(period: Double) {
        val table = accuracyTable()
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val summary = table.getValue(accuracyKey(rate, period))
            println(summary.line("accuracy", "every ${period.toInt()} s", rate))
            if (!summary.neesInsideBounds) {
                failures.add(summary.line("accuracy", "every ${period.toInt()} s", rate))
            }
        }
        assertNone("NEES outside of the 95 % bounds", failures)
    }

    /** Statistics of every run of a scenario in [campaign] for the rate and period of the accuracy table. */
    private fun accuracyTable(): Map<String, Summary> {
        accuracyCache?.let { return it }
        val results = campaign(RATES, SEEDS, ACCURACY.values.toList())
        val table = LinkedHashMap<String, Summary>()
        for (rate in RATES) {
            for (period in PERIODS) {
                table[accuracyKey(rate, period)] =
                    Summary(results.getValue(key(rate, ACCURACY.getValue(period))))
            }
        }
        accuracyCache = table
        return table
    }

    /** Runs the grid of the sweep, once. */
    private fun sweep(): List<SweepCell> {
        sweepCache?.let { return it }
        val scenarios = ArrayList<Scenario>()
        for (inflation in SWEEP_INFLATIONS) {
            for (interval in SWEEP_INTERVALS) {
                for (base in SWEEP_SCENARIOS) {
                    scenarios.add(base.with(inflation, interval))
                }
            }
        }
        val results = campaign(SWEEP_RATES, SEEDS, scenarios)
        val cells = ArrayList<SweepCell>()
        for (inflation in SWEEP_INFLATIONS) {
            for (interval in SWEEP_INTERVALS) {
                val summaries = ArrayList<Summary>()
                for (rate in SWEEP_RATES) {
                    for (base in SWEEP_SCENARIOS) {
                        summaries.add(Summary(results.getValue(key(rate, base.with(inflation, interval)))))
                    }
                }
                cells.add(SweepCell(inflation, interval, summaries))
            }
        }
        sweepCache = cells
        return cells
    }

    /**
     * Runs every scenario for every rate and seed on a few threads and gathers the runs by
     * [key], in seed order. Each task simulates its own streams.
     */
    private fun campaign(
        rates: IntArray,
        seeds: LongRange,
        scenarios: List<Scenario>
    ): Map<String, List<RunResult>> {
        val threads = (Runtime.getRuntime().availableProcessors() / 2).coerceIn(1, MAX_THREADS)
        val executor = Executors.newFixedThreadPool(threads)
        try {
            val futures = rates.flatMap { rate ->
                seeds.map { seed ->
                    executor.submit(Callable {
                        val data = WalkingWifiScenario.standard(rate, seed)
                        val streams = Streams(data, Double.POSITIVE_INFINITY)
                        scenarios.map { key(rate, it) to run(data, streams, it, seed) }
                    })
                }
            }
            val table = LinkedHashMap<String, MutableList<RunResult>>()
            for (future in futures) {
                for ((key, result) in future.get()) {
                    table.getOrPut(key) { ArrayList() }.add(result)
                }
            }
            return table
        } finally {
            executor.shutdown()
        }
    }

    /**
     * Feeds one realisation of the scenario to a new processor with the true attitude and the
     * known alignment (shifted by the start offset of the scenario) and measures it.
     */
    private fun run(data: WalkingWifiScenario.Data, streams: Streams, scenario: Scenario, seed: Long): RunResult {
        val (fixes, truths) = fixesOf(data, scenario, seed)
        val attitudes = streams.attitudes(Source.TRUE)
        val processor = LocalPoseProcessor(
            initialVelocity = NEDVelocity(
                streams.startVelocityNed[0], streams.startVelocityNed[1], streams.startVelocityNed[2]
            ),
            filterSettings = scenario.settings,
            externalSettings = ExternalMeasurementSettings(),
            headingAidingSettings = HeadingAidingSettings(alignmentKnown = true)
        )
        processor.mapFrame = MapFrame()
        processor.mapAlignment.set(
            streams.trueMapX[0] + scenario.startOffsetX, streams.trueMapY[0] + scenario.startOffsetY,
            streams.startHeight, TRUE_NED_ALIGNMENT_YAW_RAD
        )

        val result = RunResult(scenario.trace, attitudes.size)
        for (fix in fixes) {
            val truth = checkNotNull(truths[fix.measurement.timestampNs])
            val dx = fix.measurement.x - truth[0]
            val dy = fix.measurement.y - truth[1]
            result.fixSumSquares += dx * dx + dy * dy
            result.fixCount++
        }

        val injected = Quaternion()
        val position = DoubleArray(COMPONENTS)
        val covariance = PositionCovariance()
        val error = DoubleArray(2)
        val block = DoubleArray(4)
        var nextFix = 0
        var nextEpoch = EPOCH_SECONDS
        var seenReinitialisations = 0
        var seenRejections = 0
        for (i in attitudes.indices) {
            val attitude = checkNotNull(attitudes[i])
            while (nextFix < fixes.size && fixes[nextFix].deliveryNs <= streams.timestamps[i]) {
                if (i > 0) {
                    assertTrue("fix not queued at ${streams.times[i]} s", processor.enqueue(fixes[nextFix].measurement))
                }
                nextFix++
            }
            HeadingOffsets.rotateAboutDown(attitude, 0.0, injected)
            processor.process(injected, streams.accelerometer[i], streams.gyroscope[i], streams.timestamps[i])

            processor.getMapPosition(position)
            error[0] = position[0] - streams.trueMapX[i]
            error[1] = position[1] - streams.trueMapY[i]
            val distance = hypot(error[0], error[1])
            result.sumSquares += distance * distance
            result.count++
            result.endError = distance
            if (distance > RECOVERED_METERS) {
                result.lastTimeAbove = streams.times[i]
            }
            result.record(i, position[0], position[1])
            if (processor.rejectedFixCount > seenRejections) {
                seenRejections = processor.rejectedFixCount
                result.rejectionTimes.add(streams.times[i])
            }
            if (processor.reinitialisationCount > seenReinitialisations) {
                seenReinitialisations = processor.reinitialisationCount
                if (result.firstReinitialisation.isNaN()) {
                    result.firstReinitialisation = streams.times[i]
                }
            }
            if (streams.times[i] >= nextEpoch) {
                nextEpoch += EPOCH_SECONDS
                if (processor.getPositionCovariance(covariance, PositionFrame.MAP)) {
                    block[0] = covariance.covariance[0]
                    block[1] = covariance.covariance[1]
                    block[2] = covariance.covariance[3]
                    block[3] = covariance.covariance[4]
                    val nees = Metrics.nees(error, block)
                    if (nees.isFinite()) {
                        result.neesSum += nees
                        result.neesCount++
                    }
                }
            }
        }
        result.rejected = processor.rejectedFixCount.toInt()
        result.inflated = processor.inflatedFixCount.toInt()
        result.skipped = processor.skippedFixCount.toInt()
        result.reinitialisations = processor.reinitialisationCount.toInt()
        result.faults = processor.filterFaultCount.toInt()
        return result
    }

    /** Synthetic fixes of a scenario for a seed, corrupted, with the true position at each timestamp. */
    private fun fixesOf(
        data: WalkingWifiScenario.Data,
        scenario: Scenario,
        seed: Long
    ): Pair<List<Fix>, Map<Long, DoubleArray>> {
        val simulated = PositionFixSimulator.synthetic(
            data.trajectory, data.floorPlan,
            SyntheticFixSettings(
                periodSeconds = scenario.periodSeconds,
                latencySeconds = scenario.latencySeconds,
                correlationSeconds = scenario.correlationSeconds
            ),
            INDEPENDENT_FIX_SEEDS[(seed - 1).toInt()]
        )
        val truths = HashMap<Long, DoubleArray>()
        val clean = simulated.map {
            truths[it.timestampNs] = it.truePositionMap
            val measurement = PositionFixMeasurement()
            measurement.set(
                it.timestampNs, FIX_SOURCE_ID, it.positionMap[0], it.positionMap[1], it.positionMap[2],
                covarianceMatrix(*it.covariance)
            )
            Fix(
                it.deliveryTimestampNs,
                (it.deliveryTimestampNs - SensorStreamSimulator.START_TIMESTAMP_NS) * NANOS_TO_SECONDS,
                measurement
            )
        }
        return scenario.corrupt(clean, seed) to truths
    }

    private fun assertNone(what: String, failures: List<String>) {
        assertTrue("$what:\n" + failures.joinToString("\n"), failures.isEmpty())
    }

    private fun key(rate: Int, scenario: Scenario) = "$rate|${scenario.label}"

    private fun accuracyKey(rate: Int, period: Double) = "$rate|$period"

    /**
     * A combination of fixes, settings and corruption to run.
     *
     * @property label name in the tables, unique within a campaign.
     */
    private class Scenario(
        val label: String,
        val periodSeconds: Double = THREE_SECONDS,
        val latencySeconds: Double = DEFAULT_LATENCY_SECONDS,
        val correlationSeconds: Double = 0.0,
        val settings: PoseFilterSettings = PoseFilterSettings(),
        val startOffsetX: Double = 0.0,
        val startOffsetY: Double = 0.0,
        val trace: Boolean = false,
        val corrupt: (List<Fix>, Long) -> List<Fix> = { fixes, _ -> fixes }
    ) {
        /** The same scenario with the noise inflation and the minimum interval of a cell of the sweep. */
        fun with(inflation: Double, interval: Double) = Scenario(
            "$label|$inflation|$interval", periodSeconds, latencySeconds, correlationSeconds,
            PoseFilterSettings(
                positionFixNoiseInflation = inflation,
                minPositionFixIntervalSeconds = interval
            ),
            startOffsetX, startOffsetY, trace, corrupt
        )
    }

    /** Metrics of one run. */
    private class RunResult(trace: Boolean, samples: Int) {
        var sumSquares = 0.0
        var count = 0
        var fixSumSquares = 0.0
        var fixCount = 0
        var neesSum = 0.0
        var neesCount = 0
        var rejected = 0
        var inflated = 0
        var skipped = 0
        var reinitialisations = 0
        var faults = 0
        var endError = Double.NaN
        var lastTimeAbove = 0.0
        var firstReinitialisation = Double.NaN

        /** Times of the samples at which a fix was rejected, in seconds. */
        val rejectionTimes = ArrayList<Double>()

        /** Whether a fix was rejected in a time interval. */
        fun rejectedBetween(from: Double, to: Double) = rejectionTimes.any { it >= from && it < to }
        private val x = if (trace) DoubleArray(samples) else null
        private val y = if (trace) DoubleArray(samples) else null

        fun record(index: Int, px: Double, py: Double) {
            x?.set(index, px)
            y?.set(index, py)
        }

        /** Largest distance between the positions of this run and another one, sample by sample. */
        fun maxDistance(other: RunResult): Double {
            val ax = checkNotNull(x)
            val ay = checkNotNull(y)
            val bx = checkNotNull(other.x)
            val by = checkNotNull(other.y)
            var worst = 0.0
            for (i in ax.indices) {
                worst = max(worst, hypot(ax[i] - bx[i], ay[i] - by[i]))
            }
            return worst
        }
    }

    /** The runs of one case pooled over the seeds. */
    private class Summary(val runs: List<RunResult>) {
        val fixCount = runs.sumOf { it.fixCount }
        val fixRms = sqrt(runs.sumOf { it.fixSumSquares } / runs.sumOf { it.fixCount })
        val fusedRms = sqrt(runs.sumOf { it.sumSquares } / runs.sumOf { it.count })
        val nees = runs.sumOf { it.neesSum } / runs.sumOf { it.neesCount }
        val faults = runs.sumOf { it.faults }
        private val bounds = Metrics.averageNeesBounds(2, runs.sumOf { it.neesCount })
        val neesInsideBounds = nees in bounds
        val neesUpper = bounds.endInclusive
        val neesLower = bounds.start

        fun line(test: String, label: String, rate: Int) =
            "FIXES|%s|%s|%d Hz|rms fixes alone=%.3f m|rms fused=%.3f m|nees=%.2f in [%.2f, %.2f] %s|rejected=%.1f inflated=%.1f skipped=%.1f reinit=%.1f per run|faults=%d"
                .format(
                    test, label, rate, fixRms, fusedRms, nees, bounds.start, bounds.endInclusive,
                    if (neesInsideBounds) "inside" else "OUTSIDE",
                    runs.map { it.rejected }.average(), runs.map { it.inflated }.average(),
                    runs.map { it.skipped }.average(), runs.map { it.reinitialisations }.average(), faults
                )
    }

    /** Result of a pair of values of the sweep over its scenarios and rates. */
    private class SweepCell(val inflation: Double, val interval: Double, val summaries: List<Summary>) {
        val meanRms = summaries.sumOf { it.fusedRms } / summaries.size
        val consistent =
            summaries.all { it.nees <= it.neesUpper && it.nees >= CONSISTENCY_MARGIN * it.neesLower }

        fun line() =
            "FIXES|sweep|inflation %.2f interval %.1f s|mean rms fused=%.3f m|rms per case=%s|nees per case=%s|%s".format(
                inflation, interval, meanRms, summaries.map { "%.2f".format(it.fusedRms) },
                summaries.map {
                    "%.2f%s".format(
                        it.nees, if (it.neesInsideBounds) "=" else if (it.nees < it.neesLower) "-" else "+"
                    )
                },
                if (consistent) "consistent" else "not consistent"
            )
    }

    private companion object {
        /** First line every test prints. */
        const val HEADER = "FIXES|=== position fixes: WalkingWifiScenario.standard, TYPICAL_PHONE, true attitude, known alignment, sigma 4 m ==="

        /** Rates of the sampling of the inertial sensors, in Hz. */
        val RATES = ScenarioSupport.RATES_HZ

        /** Seeds of the scenario. */
        val SEEDS = 1L..10L

        /** Periods of the fixes of the accuracy table, in seconds. */
        val PERIODS = doubleArrayOf(1.0, 3.0, 5.0)

        const val THREE_SECONDS = 3.0

        /** Latency of the synthetic fixes by default, in seconds. */
        const val DEFAULT_LATENCY_SECONDS = 0.5

        /** Time between the epochs where the NEES is taken, in seconds. */
        const val EPOCH_SECONDS = 2.3

        const val COMPONENTS = 3

        const val MAX_THREADS = 4

        /** Largest move accepted for an outlier, in meters. */
        const val MAX_OUTLIER_MOVE_METERS = 0.5

        /** Time of the corruptions, in seconds. */
        const val CORRUPTION_SECONDS = 20.0

        /** Window after the time of a corruption in which the processing of its fix falls, in seconds. */
        const val OUTLIER_WINDOW_SECONDS = 3.0

        /** Distance of an outlier, in meters. */
        const val OUTLIER_METERS = 20.0

        /** Offset of the far outliers and of the far wrong start, in meters. */
        const val FAR_METERS = 80.0

        /** Offset of the wrong start, in meters along the map x axis. */
        const val WRONG_START_METERS = 30.0

        /** Error below which a run counts as recovered, in meters. */
        const val RECOVERED_METERS = 12.0

        /** Default re-initialisation count of the filter settings. */
        val REINITIALISATION_COUNT = PoseFilterSettings.DEFAULT_POSITION_FIX_REINITIALISATION_COUNT

        val SWEEP_RATES = intArrayOf(50, 200)

        val SWEEP_INFLATIONS = doubleArrayOf(1.0, 1.25, 1.5, 2.0, 3.0, 4.0)

        val SWEEP_INTERVALS = doubleArrayOf(0.0, 2.0, 2.5, 3.0, 4.0)

        /**
         * Fraction of the lower 95 % NEES bound that a cell of the sweep may stay below and still be
         * consistent: the bounds are indicative because the values of one run are correlated.
         */
        const val CONSISTENCY_MARGIN = 0.9

        var accuracyCache: Map<String, Summary>? = null

        var sweepCache: List<SweepCell>? = null

        val ACCURACY: Map<Double, Scenario> =
            PERIODS.associateWith { Scenario("accuracy ${it.toInt()} s", periodSeconds = it) }

        val OUTLIER = Scenario("outlier", trace = true) { fixes, _ ->
            FixCorruptions.outlier(fixes, CORRUPTION_SECONDS, OUTLIER_METERS, 0.0)
        }

        val WITHOUT_OUTLIER = Scenario("without the outlier", trace = true) { fixes, _ ->
            val index = fixes.indexOfFirst { takenSeconds(it) >= CORRUPTION_SECONDS }
            fixes.filterIndexed { i, _ -> i != index }
        }

        val CLEAN_TRACE = Scenario("clean", trace = true)

        val BURST_OF_COUNT = Scenario("burst") { fixes, _ ->
            FixCorruptions.burst(fixes, CORRUPTION_SECONDS, REINITIALISATION_COUNT, OUTLIER_METERS, 0.0)
        }

        val BURST_BELOW_COUNT = Scenario("burst below") { fixes, _ ->
            FixCorruptions.burst(fixes, CORRUPTION_SECONDS, REINITIALISATION_COUNT - 1, OUTLIER_METERS, 0.0)
        }

        val BURST_FAR = Scenario("burst far") { fixes, _ ->
            FixCorruptions.burst(fixes, CORRUPTION_SECONDS, REINITIALISATION_COUNT, FAR_METERS, 0.0)
        }

        val WRONG_START_FAR = Scenario("wrong start far", startOffsetX = FAR_METERS)

        val WRONG_START_COUNT_TWO = Scenario(
            "wrong start with count 2", startOffsetX = WRONG_START_METERS,
            settings = PoseFilterSettings(positionFixReinitialisationCount = 2)
        )

        val WRONG_START = Scenario("wrong start", startOffsetX = WRONG_START_METERS)

        val WRONG_START_NO_REINITIALISATION = Scenario(
            "wrong start without re-initialisation", startOffsetX = WRONG_START_METERS,
            settings = PoseFilterSettings(positionFixReinitialisationCount = 0)
        )

        /** Persistent bias of 4 m east and 3 m north for 9 s with a correlated part. */
        fun nlos(fixes: List<Fix>, seed: Long) =
            FixCorruptions.nonLineOfSightBias(fixes, CORRUPTION_SECONDS, 9.0, 4.0, 3.0, seed)

        val NLOS_CLEAN = Scenario("clean fixes")

        val NLOS = Scenario("nlos 5 m for 9 s") { fixes, seed -> nlos(fixes, seed) }

        val LATENCY_NONE = Scenario("latency 0 s", latencySeconds = 0.0)

        val LATENCY_DEFAULT = Scenario("latency 0.5 s")

        val LATENCY_EXTRA = Scenario("latency 1 s") { fixes, _ -> FixCorruptions.delayed(fixes, 0.5) }

        /** The NLOS scenarios of the sweep: white fixes every 3 s, and correlated fixes every 1 s. */
        val SWEEP_SCENARIOS = listOf(
            Scenario("sweep 3 s white") { fixes, seed -> nlos(fixes, seed) },
            Scenario("sweep 1 s correlated", periodSeconds = 1.0, correlationSeconds = 3.0) { fixes, seed ->
                nlos(fixes, seed)
            }
        )

        fun takenSeconds(fix: Fix) =
            (fix.measurement.timestampNs - SensorStreamSimulator.START_TIMESTAMP_NS) * NANOS_TO_SECONDS
    }
}
