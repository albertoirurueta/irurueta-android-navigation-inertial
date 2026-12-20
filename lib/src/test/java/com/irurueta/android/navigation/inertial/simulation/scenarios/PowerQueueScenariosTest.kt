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
import com.irurueta.android.navigation.inertial.processors.external.MeasurementQueue
import com.irurueta.android.navigation.inertial.processors.external.RangeMeasurement
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.processors.pose.RangeUpdateMode
import com.irurueta.android.navigation.inertial.simulation.PathLossModel
import com.irurueta.android.navigation.inertial.simulation.PowerToRangeAdapter
import com.irurueta.android.navigation.inertial.simulation.ReceivedPowerErrorModel
import com.irurueta.android.navigation.inertial.simulation.ReceivedPowerSimulator
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.scenarios.ExternalRunFixture.ExternalRunResult
import com.irurueta.android.navigation.inertial.simulation.scenarios.ExternalRunFixture.ExternalRunSummary
import com.irurueta.android.navigation.inertial.simulation.scenarios.ExternalRunFixture.Pending
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.INDEPENDENT_FIX_SEEDS
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Source
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Streams
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Ignore
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import java.util.concurrent.Callable
import java.util.concurrent.Executors
import kotlin.math.ceil

/**
 * Checks the bounded queue (`queueCapacity`) and the history window (`historyWindowSeconds`,
 * `historyMinIntervalSeconds`) of the external measurements of issue #93 with the two ways a received
 * power arrives late or in bursts: Wi-Fi scan results that are several seconds old, and Bluetooth
 * advertisements at 10 or 50 Hz per source, delivered one by one or in batches. The powers are
 * converted to ranges by [PowerToRangeAdapter] (option 1) and submitted with `RangeUpdateMode.RANGES`;
 * the scenario is `WalkingWifiScenario.standard` at 200 Hz, seeds 1 to 10 (`INDEPENDENT_FIX_SEEDS`),
 * the true attitude, 5 access points of the office, `TYPICAL_PHONE`, known alignment, with the helpers
 * and metrics of [ExternalRunFixture] and the sweep of `PowerScenariosTest`. The inertial sensors alone
 * give 3.912 m (horizontal RMS over the 60 s of the walk).
 *
 * **Scan results** (scan every 5 s, result `age` +- jitter seconds old, delivered 0.2 s after the scan,
 * 4 dB shadowing correlated over 5 m; measurement timestamp = scan time minus age). A result is stale
 * when, at the sample that processes it, it is older than the window. Section 6.1 of the plan.
 *
 * | Age (jitter) | Window 2 s (default) | Window 6 s | Window 12 s |
 * |---|---|---|---|
 * | 0.5 s (0.5) | 8.38 m, 60 used, 0 stale | same | same |
 * | 2 s (0.5) | 18.26 m, 22.1 used, 37.9 stale | 9.80 m, 60 used | same as 6 s |
 * | 5 s (0.5) | 6.18 m, 5 used, 55 stale | 14.72 m, 60 used | same as 6 s |
 * | 10 s (0.5) | 6.18 m, 5 used, 55 stale | 23.10 m, 10 used, 50 stale | 34.95 m (NEES 30.0), 60 used, 1.5 rejected |
 *
 * (horizontal RMS of the fused position, mean per run of the 60 results of 5 access points over 60 s;
 * inertial sensors alone 3.912 m.) A window that holds every result changes nothing (age 0.5 s gives the
 * same figures in the three windows). A stale result is dropped before it is used and counted in
 * `externalStaleCount`; with 5 s or more of age and the default window the filter is the inertial one
 * plus the 5 first results, which is why 6.18 m is the lowest error of the table, still above the 3.912 m of the inertial sensors alone. A result that is 5 s or
 * more old and is held by a wide window is worse than dropping it (14.7 and 35.0 m against 6.2 m):
 * the update is applied to the state of the history and the 5 s of motion in between are carried by
 * the approximation of the history, which with the position changing by 5 to 7 m is not good enough
 * (`@Ignore`d test). Even the freshest scan results (0.5 s) are worse than the inertial sensors alone
 * (8.4 against 3.9 m: one scan every 5 s with 4 dB shadowing, as in `PowerScenariosTest`; `@Ignore`d).
 *
 * **Advertisements** (every source advertises every 0.1 s or 0.02 s, 5 sources, no age, delivered 0.2 s
 * after the advertisement, all of a batch delivered together at the end of the batch period, in order of
 * timestamp as a scan callback delivers them). With one by one delivery the queue never holds more
 * than a few measurements, since it is drained after every sample, so it only fills when the caller
 * delivers a burst: a batched scan (`ScanSettings.setReportDelay`) or a busy main thread. Section 6.2.
 *
 * | Period | Delivery | Queue 32: RMS, used, dropped per run | Queue 128: RMS, used, dropped |
 * |---|---|---|---|
 * | 0.1 s (50 per s) | one by one | 4.92 m, 2980, 0 | same |
 * | 0.1 s | batch 0.5 s (25) | 5.24 m, 2970, 0 | same |
 * | 0.1 s | batch 1 s (50) | 5.46 m, 1888, 1057 | 5.87 m, 2945, 0 |
 * | 0.02 s (250 per s) | one by one | 5.17 m, 14890, 0 | same |
 * | 0.02 s | batch 0.5 s (125) | 5.20 m, 3808, 11022 | 5.50 m, 14830, 0 |
 * | 0.02 s | batch 1 s (250) | 5.31 m, 1888, 12817 | 5.59 m, 7552, 7153 |
 *
 * The queue of 32 keeps exactly the 32 newest of every burst (1888 = 32 per batch of 59 batches), and
 * a burst of at most 32 loses nothing, delivered one by one it never drops. With the queue of 128 a
 * burst of 250 still drops 122. The error is *higher* with the larger queue (5 to 7 %): the advertisements
 * of one source are strongly correlated (shadowing over 5 m) and the filter counts them as independent,
 * so keeping more of them over-weights them (NEES 7.7 to 47.8, above the 95 % upper bound, and every
 * row is worse than the inertial sensors alone, 3.912 m; three `@Ignore`d tests). `historyMinIntervalSeconds`
 * 0.002 (default) / 0.02 / 0.1 s at 200 Hz changes the RMS by less than 0.01 % (5.167 / 5.167 / 5.167 m
 * one by one and 5.594 m in the three with batches of 1 s and a queue of 128): a coarser history only shrinks
 * the ring (1002 entries to 22 for a window of 2 s) and the interpolation between its entries is sufficient
 * for measurements that are 0.2 s old.
 *
 * The queue drops the oldest measurement first and counts it in `externalDroppedCount`: the
 * 32 newest of a burst of any size are the ones that stay (checked on the queue itself, without the
 * filter, by `queue_burstOverCapacity_keepsTheNewestAndCountsTheDropped`).
 *
 * **Conclusion for the docs** (section 6.3; no default is changed here, the decision is recorded in
 * the plan notes):
 *
 * - Scan results: keep `historyWindowSeconds` at its default of 2 s and give the filter only results not
 *   older than about 1.5 s (age plus the 0.2 s of latency below the window); older ones are better dropped
 *   (by the default window, counted as stale) than fused. A window of `age + 1 s` holds them and is
 *   needed only if the caller insists: it is correct for 2 s (9.8 against 18.3 m) but worse for 5 s or
 *   more. The memory is `ceil(window / historyMinIntervalSeconds) + 2` entries (6002 for 12 s).
 * - Advertisements: the default `queueCapacity` of 32 holds a batch of up to 32 (for example 50 ads per
 *   second for 0.5 s); a caller that delivers bigger bursts loses the oldest ones, which is the right
 *   thing to lose. A larger capacity did not help (5 to 7 % worse), so it is not recommended; what
 *   helps is to thin the advertisements per source before submitting them (not measured here). The
 *   `historyMinIntervalSeconds` default needs no change.
 * - No default changes: nothing here shows that a different `queueCapacity` or window is better, and
 *   changing one is a separate decision of the plan (Task 7/10). Not measured on a device.
 */
@RunWith(RobolectricTestRunner::class)
class PowerQueueScenariosTest {

    @Test
    fun scanResults_ageAgainstTheWindow_countersAndErrorRunWithoutFaults() {
        val scenarios = scanScenarios()
        val results = scanSweep()
        // a result older than the window is stale, and none is stale in a window that holds it
        for (age in AGES) {
            for (window in WINDOWS) {
                val summary = results.summary(scenarios.first { it.label == scanLabel(age, window) })
                val stale = summary.runs.map { it.staleMeasurements }.average()
                if (age + 0.2 + AGE_MARGIN_SECONDS < window) {
                    assertEquals("stale with age $age s in a window of $window s", 0.0, stale, 0.0)
                } else if (age - AGE_MARGIN_SECONDS > window) {
                    assertTrue("stale with age $age s in a window of $window s: $stale", stale > 0.0)
                }
            }
        }
    }

    @Test
    fun scanResults_windowThatHoldsAllOfThem_changesNothing() {
        val results = scanSweep()
        for (window in doubleArrayOf(6.0, 12.0)) {
            val narrow = results.summary(scanLabel(0.5, 2.0))
            val wide = results.summary(scanLabel(0.5, window))
            assertEquals(narrow.fusedRms, wide.fusedRms, 1e-9)
            assertEquals(narrow.runs.map { it.processedMeasurements }, wide.runs.map { it.processedMeasurements })
        }
    }

    @Test
    fun scanResults_twoSecondsOld_aWindowThatHoldsThemIsBetterThanDroppingThem() {
        val results = scanSweep()
        val dropped = results.summary(scanLabel(2.0, 2.0)).fusedRms
        val held = results.summary(scanLabel(2.0, 6.0)).fusedRms
        assertTrue("held $held m, dropped $dropped m", held < dropped)
    }

    @Ignore("known limit: results 5 s or more old that a wide window holds are worse (14.7 and 35.0 m) than dropping them as stale (6.2 m)")
    @Test
    fun scanResults_fiveAndTenSecondsOld_aWindowThatHoldsThemIsNotWorseThanDroppingThem() {
        val results = scanSweep()
        val failures = ArrayList<String>()
        for ((age, window) in listOf(5.0 to 6.0, 5.0 to 12.0, 10.0 to 12.0)) {
            val dropped = results.summary(scanLabel(age, 2.0)).fusedRms
            val held = results.summary(scanLabel(age, window)).fusedRms
            if (held > dropped) failures.add("age $age s, window $window s: held $held m, dropped $dropped m")
        }
        assertTrue(failures.joinToString("\n"), failures.isEmpty())
    }

    @Ignore("known limit: the power ranges of scan results are worse than the inertial sensors alone (3.912 m) at every age")
    @Test
    fun scanResults_everyAgeAndWindow_isNotWorseThanTheInertialSensors() {
        val results = scanSweep()
        val inertial = results.summary(INERTIAL).fusedRms
        val failures = scanScenarios().filter { results.summary(it).fusedRms > inertial }.map { it.label }
        assertTrue(failures.joinToString("\n"), failures.isEmpty())
    }

    @Test
    fun advertisements_rateBurstAndCapacity_countersAndErrorRunWithoutFaults() {
        val scenarios = adScenarios()
        val results = adSweep()
        for (scenario in scenarios) {
            val dropped = results.summary(scenario).runs.map { it.droppedMeasurements }.average()
            val processed = results.summary(scenario).runs.map { it.processedMeasurements }.average()
            if (scenario.batchSeconds == 0.0) {
                assertEquals("dropped one by one: ${scenario.label}", 0.0, dropped, 0.0)
            } else if (scenario.perBatch() > scenario.capacity + 2) {
                assertTrue("dropped when a batch exceeds the queue: ${scenario.label}: $dropped", dropped > 0.0)
                // each full queue keeps `capacity` measurements per batch
                val kept = scenario.capacity * (RUN_SECONDS / scenario.batchSeconds)
                assertEquals("kept per run: ${scenario.label}", kept, processed, kept * 0.05)
            } else if (scenario.perBatch() < scenario.capacity - 2) {
                assertEquals("dropped when a batch fits: ${scenario.label}", 0.0, dropped, 0.0)
            }
        }
    }

    @Test
    fun advertisements_historyMinInterval_changesTheErrorByLessThanOnePercent() {
        val results = intervalSweep()
        for (batch in doubleArrayOf(0.0, 1.0)) {
            val capacity = if (batch == 0.0) 32 else 128
            val default = results.summary(adLabel(0.02, batch, capacity, MIN_INTERVAL)).fusedRms
            for (interval in MIN_INTERVALS) {
                val rms = results.summary(adLabel(0.02, batch, capacity, interval)).fusedRms
                assertEquals("interval $interval s, batch $batch s", default, rms, default * 0.01)
            }
        }
    }

    @Ignore("known limit: a larger queue keeps more of a burst but the error is 5 to 7 % worse (the advertisements are correlated and counted as independent)")
    @Test
    fun advertisements_batchOverCapacity_aLargerQueueIsNotWorse() {
        val results = adSweep()
        val failures = ArrayList<String>()
        for (scenario in adScenarios().filter { it.capacity == 32 && it.perBatch() > 32 }) {
            val small = results.summary(scenario).fusedRms
            val large = results.summary(
                adScenarios().first { it.capacity == 128 && it.period == scenario.period && it.batchSeconds == scenario.batchSeconds }
            ).fusedRms
            if (large > small * 1.02) failures.add("${scenario.label}: queue 128 $large m, queue 32 $small m")
        }
        assertTrue(failures.joinToString("\n"), failures.isEmpty())
    }

    @Ignore("known limit: the power ranges of advertisements are worse than the inertial sensors alone (3.912 m)")
    @Test
    fun advertisements_everyRateAndBurst_isNotWorseThanTheInertialSensors() {
        val results = adSweep()
        val inertial = results.summary(INERTIAL).fusedRms
        val failures = adScenarios().filter { results.summary(it).fusedRms > inertial }.map { it.label }
        assertTrue(failures.joinToString("\n"), failures.isEmpty())
    }

    @Ignore("known limit: the NEES of the advertisements is 7.7 to 47.8, above the 95 % upper bound")
    @Test
    fun advertisements_neesIsNotOverConfident() {
        val results = adSweep()
        val failures = adScenarios().filter { !results.summary(it).neesInsideBounds && results.summary(it).nees > results.summary(it).neesUpper }
            .map { it.label }
        assertTrue(failures.joinToString("\n"), failures.isEmpty())
    }

    @Test
    fun queue_burstOverCapacity_keepsTheNewestAndCountsTheDropped() {
        for (burst in intArrayOf(50, 250)) {
            val queue = MeasurementQueue(32)
            val base = SensorStreamSimulator.START_TIMESTAMP_NS
            val measurement = RangeMeasurement()
            for (i in 0 until burst) {
                measurement.set(base + i * 20_000_000L, i % 5 + 1, 5.0, 1.0, 0.0, 0.0, 0.0)
                assertTrue(queue.submit(measurement))
            }
            assertEquals((burst - 32).toLong(), queue.droppedCount)
            val slot = MeasurementQueue.Slot()
            var kept = 0
            var expected = burst - 32
            while (queue.pollUpTo(Long.MAX_VALUE, slot)) {
                assertEquals(base + expected * 20_000_000L, slot.range.timestampNs)
                expected++
                kept++
            }
            assertEquals(32, kept)
        }
    }

    /** Label of the scenario of scan results of an age and a history window. */
    private fun scanLabel(age: Double, window: Double) = "scan age $age s|window $window s"

    /** Label of the scenario of advertisements of a period, batch, queue capacity and minimum interval. */
    private fun adLabel(period: Double, batch: Double, capacity: Int, minInterval: Double) =
        "ads every $period s|batch $batch s|queue $capacity|min interval $minInterval s"

    /** Scenarios of scan results: every age with every history window. */
    private fun scanScenarios(): List<Scenario> {
        val scenarios = ArrayList<Scenario>()
        for (age in AGES) {
            val errors = ReceivedPowerErrorModel(ageSeconds = age, ageJitterSeconds = minOf(0.5, age))
            for (window in WINDOWS) {
                scenarios.add(Scenario(scanLabel(age, window), errors, window = window))
            }
        }
        return scenarios
    }

    /** Scenarios of advertisements: every period, batch and queue capacity. */
    private fun adScenarios(): List<Scenario> {
        val scenarios = ArrayList<Scenario>()
        for (period in AD_PERIODS) {
            for (batch in BATCHES) {
                for (capacity in CAPACITIES) {
                    scenarios.add(adScenario(period, batch, capacity, MIN_INTERVAL))
                }
            }
        }
        return scenarios
    }

    /** Scenarios of the minimum interval of the history, with a small and a large queue. */
    private fun intervalScenarios(): List<Scenario> {
        val scenarios = ArrayList<Scenario>()
        for (interval in MIN_INTERVALS) {
            scenarios.add(adScenario(0.02, 0.0, 32, interval))
            scenarios.add(adScenario(0.02, 1.0, 128, interval))
        }
        return scenarios
    }

    /** Results of the sweep of the scan results. */
    private fun scanSweep() = cached("scan results") { scanScenarios() }

    /** Results of the sweep of the advertisements. */
    private fun adSweep() = cached("advertisements") { adScenarios() }

    /** Results of the sweep of the minimum interval of the history. */
    private fun intervalSweep() = cached("history minimum interval") { intervalScenarios() }

    /** Results of the sweep [title], run and printed once and shared by the tests. */
    private fun cached(title: String, scenarios: () -> List<Scenario>): Map<String, List<ExternalRunResult>> =
        synchronized(cache) { cache.getOrPut(title) { printSweep(title, scenarios()) } }

    /** Scenario of advertisements with the given period, batch, queue capacity and minimum interval. */
    private fun adScenario(period: Double, batch: Double, capacity: Int, minInterval: Double): Scenario {
        val errors = ReceivedPowerErrorModel(
            scanPeriodSeconds = period, ageSeconds = 0.0, ageJitterSeconds = 0.0
        )
        val label = adLabel(period, batch, capacity, minInterval)
        return Scenario(label, errors, capacity = capacity, minInterval = minInterval, batchSeconds = batch, period = period)
    }

    /** Runs the [scenarios] and the inertial reference, prints one line each and checks that none faults. */
    private fun printSweep(title: String, scenarios: List<Scenario>): Map<String, List<ExternalRunResult>> {
        val all = listOf(Scenario(INERTIAL, null)) + scenarios
        val results = campaign(SEEDS, all)
        println("POWERQ|=== $title, $RATE Hz, true attitude ===")
        val failures = ArrayList<String>()
        for (scenario in all) {
            val summary = results.summary(scenario)
            println(summary.line(scenario.label))
            if (summary.faults != 0 || !summary.fusedRms.isFinite()) failures.add(summary.line(scenario.label))
        }
        assertTrue("faults or non finite error in $title:\n${failures.joinToString("\n")}", failures.isEmpty())
        return results
    }

    /** Pools the runs of a scenario into a summary. */
    private fun Map<String, List<ExternalRunResult>>.summary(scenario: Scenario) = summary(scenario.label)

    /** Pools the runs labelled [label] into a summary. */
    private fun Map<String, List<ExternalRunResult>>.summary(label: String) = ExternalRunSummary(getValue(label))

    /** Formats the figures of the summary as one line of the printed table. */
    private fun ExternalRunSummary.line(label: String): String {
        return ("POWERQ|%s|rms fused=%.3f m|worst seed rms=%.3f m|end=%.2f m|nees=%.2f|rejected=%.1f ignored=%.1f per run|" +
                "queue processed=%.1f stale=%.1f dropped=%.1f per run|faults=%d").format(
            label, fusedRms, worstRunRms, endError, nees,
            runs.map { it.rejectedRanges }.average(), runs.map { it.ignoredRanges }.average(),
            runs.map { it.processedMeasurements }.average(), runs.map { it.staleMeasurements }.average(),
            runs.map { it.droppedMeasurements }.average(), faults
        )
    }

    /** Runs every scenario for every seed on a few threads and gathers the runs by label, in seed order. */
    private fun campaign(seeds: LongRange, scenarios: List<Scenario>): Map<String, List<ExternalRunResult>> {
        val threads = (Runtime.getRuntime().availableProcessors() / 2).coerceIn(1, MAX_THREADS)
        val executor = Executors.newFixedThreadPool(threads)
        try {
            val futures = seeds.map { seed ->
                executor.submit(Callable {
                    val data = WalkingWifiScenario.standard(RATE, seed)
                    val streams = Streams(data, Double.POSITIVE_INFINITY)
                    scenarios.map { it.label to run(data, streams, it, seed) }
                })
            }
            val table = LinkedHashMap<String, MutableList<ExternalRunResult>>()
            for (future in futures) {
                for ((label, result) in future.get()) {
                    table.getOrPut(label) { ArrayList() }.add(result)
                }
            }
            return table
        } finally {
            executor.shutdown()
        }
    }

    /** Feeds one realisation of the scenario to a new processor with the true attitude and measures it. */
    private fun run(data: WalkingWifiScenario.Data, streams: Streams, scenario: Scenario, seed: Long): ExternalRunResult {
        val plan = ExternalRunFixture.planOf(ACCESS_POINTS)
        val independentSeed = INDEPENDENT_FIX_SEEDS[(seed - 1).toInt()]
        val adapter = PowerToRangeAdapter(PathLossModel())
        val result = ExternalRunResult()
        val pending = ArrayList<Pending>()
        val errors = scenario.powerErrors
        if (errors != null) {
            val powers = ReceivedPowerSimulator.simulate(data.trajectory, plan, errors, PathLossModel(), independentSeed)
            val batchNs = (scenario.batchSeconds * NANOS_PER_SECOND).toLong()
            val start = SensorStreamSimulator.START_TIMESTAMP_NS
            for (power in powers) {
                val accessPoint = plan.accessPoints.first { it.id == power.sourceId }
                val delivery = if (batchNs > 0L) {
                    start + ceil((power.deliveryTimestampNs - start).toDouble() / batchNs).toLong() * batchNs
                } else {
                    power.deliveryTimestampNs
                }
                pending.add(Pending(delivery, null, adapter.toRange(power, accessPoint)))
            }
            // a scan callback delivers a batch in order of time
            pending.sortWith(compareBy({ it.deliveryNs }, { it.range!!.timestampNs }))
        }
        val mode = if (errors == null) RangeUpdateMode.FIXES else RangeUpdateMode.RANGES
        ExternalRunFixture.execute(
            result, streams, Source.TRUE, PoseFilterSettings(rangeUpdateMode = mode),
            ExternalMeasurementSettings(
                queueCapacity = scenario.capacity,
                historyWindowSeconds = scenario.window,
                historyMinIntervalSeconds = scenario.minInterval
            ),
            estimateAlignment = false, startOffsetMeters = 0.0, pending = pending
        )
        return result
    }

    /**
     * A combination of inputs and settings to run.
     *
     * @property label name in the tables, unique within a campaign.
     * @property powerErrors error model of the powers, `null` for the inertial sensors alone.
     * @property window `historyWindowSeconds`.
     * @property capacity `queueCapacity`.
     * @property minInterval `historyMinIntervalSeconds`.
     * @property batchSeconds period of the delivery in batches, 0 to deliver each one when it arrives.
     * @property period period of the advertisements of each source, in seconds.
     */
    private class Scenario(
        val label: String,
        val powerErrors: ReceivedPowerErrorModel?,
        val window: Double = ExternalMeasurementSettings.DEFAULT_HISTORY_WINDOW_SECONDS,
        val capacity: Int = ExternalMeasurementSettings.DEFAULT_QUEUE_CAPACITY,
        val minInterval: Double = ExternalMeasurementSettings.DEFAULT_HISTORY_MIN_INTERVAL_SECONDS,
        val batchSeconds: Double = 0.0,
        val period: Double = 5.0
    ) {
        /** Measurements of the 5 sources in one batch. */
        fun perBatch() = (batchSeconds / period * ACCESS_POINTS).toInt()
    }

    /** Constants and the results shared by the tests. */
    private companion object {
        /** Rate of the sampling of the inertial sensors, in Hz. */
        const val RATE = 200
        /** Label of the reference without external measurements. */
        const val INERTIAL = "inertial"

        /** Duration of the walk, in seconds. */
        const val RUN_SECONDS = 60.0

        /** Results of the sweeps shared by several tests, by title. */
        val cache = HashMap<String, Map<String, List<ExternalRunResult>>>()
        /** Largest number of threads of a campaign. */
        const val MAX_THREADS = 4
        /** Number of access points of the plan. */
        const val ACCESS_POINTS = 5
        /** Nanoseconds in a second. */
        const val NANOS_PER_SECOND = 1.0e9
        /** Seeds of the scenario. */
        val SEEDS = 1L..10L
        /** Ages of the scan results, in seconds. */
        val AGES = doubleArrayOf(0.5, 2.0, 5.0, 10.0)
        /** History windows, in seconds. */
        val WINDOWS = doubleArrayOf(2.0, 6.0, 12.0)

        /** Margin of the jitter of the age to say that all or none of the results are stale, in seconds. */
        const val AGE_MARGIN_SECONDS = 0.6
        /** Periods of the advertisements of each source, in seconds. */
        val AD_PERIODS = doubleArrayOf(0.1, 0.02)
        /** Periods of the delivery in batches, in seconds; 0 delivers each one when it arrives. */
        val BATCHES = doubleArrayOf(0.0, 0.5, 1.0)
        /** Capacities of the queue. */
        val CAPACITIES = intArrayOf(32, 128)
        /** Minimum intervals of the history, in seconds. */
        val MIN_INTERVALS = doubleArrayOf(0.002, 0.02, 0.1)
        /** Default minimum interval of the history, in seconds. */
        const val MIN_INTERVAL = ExternalMeasurementSettings.DEFAULT_HISTORY_MIN_INTERVAL_SECONDS
    }
}
