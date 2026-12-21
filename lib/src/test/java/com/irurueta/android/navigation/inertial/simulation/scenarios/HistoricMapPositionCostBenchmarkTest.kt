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
import com.irurueta.android.navigation.inertial.processors.external.HistoricMapPosition
import com.irurueta.android.navigation.inertial.processors.external.HistoricMapPosition.HistoricCovarianceSource
import com.irurueta.android.navigation.inertial.processors.external.HistoricPositionStatus
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
import com.irurueta.android.navigation.inertial.processors.external.StateHistory
import com.irurueta.android.navigation.inertial.processors.external.minAllocatedBytes
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionFrame
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.NANOS_PER_SECOND
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Source
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Streams
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.TRUE_NED_ALIGNMENT_YAW_RAD
import com.irurueta.android.navigation.inertial.simulation.scenarios.HistoricMapPositionFixture.Aiding
import com.irurueta.android.navigation.inertial.simulation.scenarios.HistoricMapPositionFixture.COMPONENTS
import com.irurueta.android.navigation.inertial.simulation.scenarios.HistoricMapPositionFixture.Replay
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.NEDVelocity
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import java.lang.management.ManagementFactory
import java.util.logging.Logger
import kotlin.math.max
import kotlin.math.roundToInt

/**
 * Cost of the map position at a past time ([LocalPoseProcessor.getMapPositionAt], #94): time per
 * sample of [LocalPoseProcessor.process] with and without the history and with one query per
 * sample, time of one query, and memory of the history, at 50, 200 and 500 Hz.
 *
 * ## Scenario
 *
 * One realisation (seed 1) of [WalkingWifiScenario.standard] with the true attitude and the
 * inertial sensors of `TYPICAL_PHONE`. The timed runs submit no external measurement, so what is
 * timed is the processor step and the query and not the updates; the bit-identity runs also
 * submit the position fixes and the ranges of [HistoricMapPositionFixture.pending]. The processors
 * are those of [HistoricMapPositionFixture.processor] (default filter settings, and with external
 * settings the default [ExternalMeasurementSettings] and heading aiding with the known
 * alignment), plus one without a filter, for which a query writes no covariance.
 *
 * ## Measurement
 *
 * - **Per sample**: one pair of `System.nanoTime` around the whole replay of a configuration
 *   ([CONFIGURATIONS]), divided by the number of samples. With "query per sample" the loop also
 *   asks, after every sample, for the position 1 s before it, at a time half way between two
 *   samples (so that it is interpolated). The cost of the history is the difference between the
 *   configurations with and without external settings, and that of the queries the difference
 *   with and without them.
 * - **Per query**: after the replay, [BURST_QUERIES] queries of times spread over the last 1.9 s,
 *   between one pair of `System.nanoTime`.
 * - The configurations are interleaved in every repetition; after [WARM_UP_RUNS] repetitions the
 *   median of [RUNS] is logged as `COST|` lines. The rates run from the highest to the lowest so
 *   that the short replay of 50 Hz runs on compiled code.
 * - **Memory**: the arrays of a [StateHistory] with the default settings, counted from its
 *   capacity (one `long` of time, 3 doubles of position, 3 of velocity and 4 of attitude per
 *   entry), and the bytes the thread allocates when it constructs one.
 *
 * ## Criteria (written before any figure was read)
 *
 * "No extra cost when the history is not enabled" (#94) is taken as:
 *
 * 1. Without [LocalPoseProcessor.externalSettings] a query per sample returns
 *    [HistoricPositionStatus.NOT_AVAILABLE], leaves its result untouched, and the position, the
 *    velocity and the position covariance of every sample are **bit-identical** to those of a
 *    processor that is never queried. Asserted.
 * 2. With external settings (no measurements, position fixes and ranges) the queries change
 *    nothing: the same three outputs are bit-identical with and without three queries per sample
 *    (0.5, 1.0 and 1.9 s back), and every query is [HistoricPositionStatus.AVAILABLE]. Asserted.
 * 3. A query without external settings is one null check: its time is recorded and expected to be
 *    a few nanoseconds. **Timings are logged, never compared**: they depend on the machine and on
 *    what else runs on it, so the only assertion on them is that they are positive.
 * 4. The history of the default settings has 1002 entries of 88 bytes. Asserted; the allocation
 *    of its construction is asserted to be those arrays plus at most [MAX_HISTORY_OVERHEAD_BYTES]
 *    when the virtual machine measures it and no coverage agent is attached.
 *
 * The task of the plan also asked for a variant that stores the position covariance of every
 * sample (`historyStoresCovariance`). That option was implemented, measured and **removed**
 * before this benchmark (it was not closer to the real error than the current covariance, see
 * [HistoricMapPositionCovarianceScenariosTest]), so it has no row here. It would have added the
 * 6 doubles of the upper triangle of a 3x3 block to every entry: 48 bytes per entry, 48 096 bytes
 * (about 48 kB, 55 % more) with the 1002 entries of the defaults.
 *
 * ## Results
 *
 * Criteria 1, 2 and 4 hold at the three rates: 8 964 / 35 850 / 89 625 queries at 50 / 200 /
 * 500 Hz are all not available without external settings and all available with them (no
 * measurements, fixes and ranges), and the outputs are bit-identical with and without them.
 *
 * Timings of one run on a development machine, with the coverage agent that Gradle attaches to
 * the unit tests of the debug variant (medians of [RUNS]; they are orders of magnitude, not
 * figures of a phone). Microseconds per sample of the replay and, last column, nanoseconds per
 * query of the burst:
 *
 * | Configuration | 50 Hz | 200 Hz | 500 Hz | Query (50 / 200 / 500 Hz) |
 * |---------------|-------|--------|--------|---------------------------|
 * | filter, no external settings | 1.962 | 2.136 | 2.534 | 2.5 / 2.4 / 2.5 ns (not available) |
 * | filter, no external settings, query per sample | 2.042 | 2.144 | 2.531 | 2.4 / 2.4 / 2.5 ns |
 * | filter, history | 2.174 | 2.340 | 2.711 | 84.1 / 90.6 / 98.2 ns |
 * | filter, history, query per sample | 2.238 | 2.340 | 2.768 | 85.4 / 91.3 / 93.7 ns |
 * | no filter, no external settings | 0.060 | 0.060 | 0.060 | 2.5 / 2.4 / 2.3 ns |
 * | no filter, history | 0.073 | 0.071 | 0.072 | 51.7 / 51.2 / 58.9 ns |
 * | no filter, history, query per sample | 0.120 | 0.117 | 0.115 | 51.9 / 52.5 / 58.8 ns |
 *
 * - **Without external settings** a query takes about 2.5 ns (the null check and the loop) and a
 *   query per sample does not change the time of the replay beyond the spread of the repetitions
 *   (+4.1 % at 50 Hz, +0.4 % at 200 Hz, -0.1 % at 500 Hz; the spread of one configuration is 3 to
 *   8 %). Criterion 3 holds.
 * - **The history** (external settings and heading aiding with a known alignment, nothing
 *   queued, no query) costs 0.18 to 0.21 microseconds per sample with a filter (7 to 11 % of the
 *   step) and 0.011 to 0.013 without one. This cost is the one of #57, not of the query: #94
 *   adds nothing to the sample path.
 * - **A query** takes 84 to 98 ns with a filter (interpolation, conversion to the map and the
 *   current covariance rotated to the map) and 51 to 59 ns without one (no covariance). One query
 *   per sample adds 0 to 0.06 microseconds to the replay with a filter (inside the spread) and
 *   0.044 to 0.047 without one: at most 3 % of a filtered step.
 * - **Memory**: 1002 entries of 88 bytes, 88 176 bytes of arrays with the defaults (window of
 *   2 s, an entry every 2 ms); constructing the history allocates 88 360 bytes (the arrays, their
 *   headers, the object and a scratch array of 4 doubles). It is allocated once, with the
 *   external settings, and does not depend on the queries. A window of `w` seconds needs
 *   `(ceil(w / 0.002) + 2) · 88` bytes: 440 kB for 10 s.
 */
@RunWith(RobolectricTestRunner::class)
class HistoricMapPositionCostBenchmarkTest {

    @Test
    fun cost_logsTimePerSampleAndPerQueryOfEveryConfiguration() {
        LOGGER.info(HEADER)
        for (rate in RATES_HZ) {
            val input = Input(Streams(WalkingWifiScenario.standard(rate), Double.POSITIVE_INFINITY), rate)
            repeat(WARM_UP_RUNS) {
                for (configuration in CONFIGURATIONS) {
                    run(configuration, input)
                }
            }
            val perSample = Array(CONFIGURATIONS.size) { DoubleArray(RUNS) }
            val perQuery = Array(CONFIGURATIONS.size) { DoubleArray(RUNS) }
            for (repetition in 0 until RUNS) {
                for ((c, configuration) in CONFIGURATIONS.withIndex()) {
                    val timing = run(configuration, input)
                    perSample[c][repetition] = timing.nanosPerSample
                    perQuery[c][repetition] = timing.nanosPerQuery
                    assertStatuses(configuration, input, timing)
                }
            }
            var reference = Double.NaN
            for ((c, configuration) in CONFIGURATIONS.withIndex()) {
                perSample[c].sort()
                perQuery[c].sort()
                val median = perSample[c][RUNS / 2]
                if (reference.isNaN()) {
                    reference = median
                }
                LOGGER.info(
                    ("COST|%s|%d Hz|%d samples|median=%.3f us/sample|min=%.3f|max=%.3f|" +
                            "relativeToFirst=%.3f|query median=%.1f ns|min=%.1f|max=%.1f").format(
                        configuration.name, rate, input.size,
                        median * NANOS_TO_MICROS, perSample[c].first() * NANOS_TO_MICROS,
                        perSample[c].last() * NANOS_TO_MICROS, median / reference,
                        perQuery[c][RUNS / 2], perQuery[c].first(), perQuery[c].last()
                    )
                )
                assertTrue(configuration.name, median > 0.0)
                assertTrue(configuration.name, perQuery[c][RUNS / 2] > 0.0)
            }
        }
    }

    @Test
    fun queries_withoutExternalSettings_areNotAvailableAndChangeNothing() {
        for (rate in RATES_HZ) {
            val data = WalkingWifiScenario.standard(rate)
            val streams = Streams(data, Double.POSITIVE_INFINITY)
            val silent = trace(data, streams, Aiding.NONE, null, rate, false)
            val queried = trace(data, streams, Aiding.NONE, null, rate, true)

            assertTrue("$rate Hz", queried.queries > 0)
            assertEquals("$rate Hz", queried.queries, queried.notAvailable)
            assertEquals("$rate Hz", 0, queried.available)
            assertTrue("$rate Hz: a query wrote its result", queried.resultUntouched)
            assertArrayEquals("$rate Hz", silent.bits, queried.bits)
            LOGGER.info(
                "COST|bit-identity|no external settings|%d Hz|%d samples|%d queries, all NOT_AVAILABLE"
                    .format(rate, streams.timestamps.size, queried.queries)
            )
        }
    }

    @Test
    fun queries_withExternalSettings_doNotChangeTheState() {
        for (rate in RATES_HZ) {
            val data = WalkingWifiScenario.standard(rate)
            val streams = Streams(data, Double.POSITIVE_INFINITY)
            for (aiding in Aiding.entries) {
                val settings = ExternalMeasurementSettings()
                val silent = trace(data, streams, aiding, settings, rate, false)
                val queried = trace(data, streams, aiding, settings, rate, true)

                val label = "${aiding.label}, $rate Hz"
                assertTrue(label, queried.queries > 0)
                assertEquals(label, queried.queries, queried.available)
                assertEquals(label, HistoricCovarianceSource.CURRENT, queried.covarianceSource)
                assertEquals(label, 0, silent.notQueued)
                assertEquals(label, 0, queried.notQueued)
                assertArrayEquals(label, silent.bits, queried.bits)
                LOGGER.info(
                    "COST|bit-identity|history, %s|%d Hz|%d samples|%d queries, all AVAILABLE"
                        .format(aiding.label, rate, streams.timestamps.size, queried.queries)
                )
            }
        }
    }

    @Test
    fun history_defaultSettings_hasTheEntriesAndTheBytesOfTheDescription() {
        val settings = ExternalMeasurementSettings()
        val windowNs = (settings.historyWindowSeconds * NANOS_PER_SECOND).toLong()
        val intervalNs = (settings.historyMinIntervalSeconds * NANOS_PER_SECOND).toLong()
        val history = StateHistory(windowNs, intervalNs)
        val bytes = history.capacity.toLong() * BYTES_PER_ENTRY

        assertEquals(DEFAULT_CAPACITY, history.capacity)
        assertEquals(DEFAULT_HISTORY_BYTES, bytes)

        val bean = ManagementFactory.getThreadMXBean() as? com.sun.management.ThreadMXBean
        val supported = bean != null && bean.isThreadAllocatedMemorySupported
        var holder: StateHistory? = null
        val measured = if (supported) {
            minAllocatedBytes(ALLOCATION_REPETITIONS) { holder = StateHistory(windowNs, intervalNs) }
        } else {
            -1L
        }
        LOGGER.info(
            ("COST|memory|history of %.1f s every %.3f s|entries=%d|%d bytes per entry|arrays=%d bytes|" +
                    "allocated by the constructor=%d bytes (supported=%s)|a stored covariance would add " +
                    "%d bytes per entry, %d bytes").format(
                settings.historyWindowSeconds, settings.historyMinIntervalSeconds, history.capacity,
                BYTES_PER_ENTRY, bytes, measured, supported,
                REMOVED_COVARIANCE_BYTES_PER_ENTRY,
                history.capacity.toLong() * REMOVED_COVARIANCE_BYTES_PER_ENTRY
            )
        )
        if (supported && !coverageAgentPresent()) {
            assertEquals(DEFAULT_CAPACITY, checkNotNull(holder).capacity)
            assertTrue("allocated $measured bytes", measured >= bytes)
            assertTrue("allocated $measured bytes", measured <= bytes + MAX_HISTORY_OVERHEAD_BYTES)
        }
    }

    /**
     * Asserts that the queries of a timed run had the status of its configuration: available with
     * the history (every time is inside the window), not available without external settings.
     *
     * @param configuration configuration of the run.
     * @param input input of the run.
     * @param timing result of the run.
     */
    private fun assertStatuses(configuration: Configuration, input: Input, timing: Timing) {
        val perSample = if (configuration.query) input.size else 0
        val expected = if (configuration.external) perSample + BURST_QUERIES else 0
        assertEquals(configuration.name, expected, timing.available)
        if (configuration.external) {
            assertEquals(
                configuration.name,
                if (configuration.filter) HistoricCovarianceSource.CURRENT else HistoricCovarianceSource.NONE,
                timing.covarianceSource
            )
        }
    }

    /**
     * Replays the samples of an input through a new processor of a configuration and times the
     * whole replay and, after it, a burst of queries.
     *
     * @param configuration configuration of the processor and of the loop.
     * @param input samples and times of the queries.
     * @return the times and the number of available queries.
     */
    private fun run(configuration: Configuration, input: Input): Timing {
        val processor = processor(configuration, input.streams)
        val result = HistoricMapPosition()
        val accelerometer = input.streams.accelerometer
        val gyroscope = input.streams.gyroscope
        val timestamps = input.streams.timestamps
        val query = configuration.query
        var available = 0

        val start = System.nanoTime()
        for (i in 0 until input.size) {
            processor.process(input.attitudes[i], accelerometer[i], gyroscope[i], timestamps[i])
            if (query && processor.getMapPositionAt(input.queryTimes[i], result) ==
                HistoricPositionStatus.AVAILABLE
            ) {
                available++
            }
        }
        val elapsed = System.nanoTime() - start

        val burst = input.burstTimes
        val burstStart = System.nanoTime()
        for (n in 0 until BURST_QUERIES) {
            if (processor.getMapPositionAt(burst[n % burst.size], result) ==
                HistoricPositionStatus.AVAILABLE
            ) {
                available++
            }
        }
        val burstElapsed = System.nanoTime() - burstStart

        return Timing(
            elapsed.toDouble() / input.size,
            burstElapsed.toDouble() / BURST_QUERIES,
            available,
            result.covarianceSource
        )
    }

    /**
     * Processor of a configuration: the one of [HistoricMapPositionFixture.processor] with a
     * filter, or a pure mechanisation with the same start velocity, map frame and alignment.
     *
     * @param configuration configuration to build.
     * @param streams streams of the run.
     * @return a new processor.
     */
    private fun processor(configuration: Configuration, streams: Streams): LocalPoseProcessor {
        val settings = if (configuration.external) ExternalMeasurementSettings() else null
        if (configuration.filter) {
            return HistoricMapPositionFixture.processor(streams, Aiding.NONE, settings)
        }
        val processor = LocalPoseProcessor(
            initialVelocity = NEDVelocity(
                streams.startVelocityNed[0], streams.startVelocityNed[1], streams.startVelocityNed[2]
            ),
            externalSettings = settings
        )
        processor.mapFrame = MapFrame()
        processor.mapAlignment.set(
            streams.trueMapX[0], streams.trueMapY[0], streams.startHeight, TRUE_NED_ALIGNMENT_YAW_RAD
        )
        return processor
    }

    /**
     * Replays a run with a [Replay] and keeps the raw bits of the map position, the map velocity
     * and the map position covariance the processor reports after every sample.
     *
     * @param data realisation of the scenario.
     * @param streams streams of [data].
     * @param aiding measurements the run submits.
     * @param settings external settings of the processor, or `null` for none.
     * @param rate sampling rate of [data], in Hz.
     * @param query whether the position of [TRACE_DELAYS_SECONDS] before every sample is asked
     * for after it.
     * @return the outputs and the statuses of the queries.
     */
    private fun trace(
        data: WalkingWifiScenario.Data,
        streams: Streams,
        aiding: Aiding,
        settings: ExternalMeasurementSettings?,
        rate: Int,
        query: Boolean
    ): Trace {
        val processor = HistoricMapPositionFixture.processor(streams, aiding, settings)
        val replay = Replay(streams, processor, HistoricMapPositionFixture.pending(data, streams, aiding))
        val lags = IntArray(TRACE_DELAYS_SECONDS.size) { (TRACE_DELAYS_SECONDS[it] * rate).roundToInt() }
        val bits = LongArray(replay.size * VALUES_PER_SAMPLE)
        val position = DoubleArray(COMPONENTS)
        val velocity = DoubleArray(COMPONENTS)
        val covariance = PositionCovariance()
        val result = HistoricMapPosition()
        result.timestampNs = UNTOUCHED_TIMESTAMP_NS
        var queries = 0
        var available = 0
        var notAvailable = 0
        var untouched = true

        while (replay.count < replay.size) {
            val j = replay.step()
            if (query) {
                for (lag in lags) {
                    val status = processor.getMapPositionAt(replay.timestampNs(max(j - lag, 0)), result)
                    queries++
                    when (status) {
                        HistoricPositionStatus.AVAILABLE -> available++
                        HistoricPositionStatus.NOT_AVAILABLE -> notAvailable++
                        else -> Unit
                    }
                    if (status != HistoricPositionStatus.AVAILABLE) {
                        untouched = untouched && result.timestampNs == UNTOUCHED_TIMESTAMP_NS
                    }
                }
            }
            processor.getMapPosition(position)
            processor.getMapVelocity(velocity)
            covariance.covariance.fill(0.0)
            processor.getPositionCovariance(covariance, PositionFrame.MAP)
            val offset = j * VALUES_PER_SAMPLE
            for (c in 0 until COMPONENTS) {
                bits[offset + c] = position[c].toRawBits()
                bits[offset + COMPONENTS + c] = velocity[c].toRawBits()
            }
            for (c in covariance.covariance.indices) {
                bits[offset + 2 * COMPONENTS + c] = covariance.covariance[c].toRawBits()
            }
        }
        return Trace(
            bits, queries, available, notAvailable, untouched, replay.notQueued, result.covarianceSource
        )
    }

    /**
     * Tells whether the coverage agent is attached to the virtual machine: it instruments the
     * code and allocates on its own.
     *
     * @return true if the agent is present.
     */
    private fun coverageAgentPresent() = System.getProperty("jacoco-agent.destfile") != null ||
            ManagementFactory.getRuntimeMXBean().inputArguments.any { it.contains("jacoco") }

    /**
     * Result of a timed run.
     *
     * @property nanosPerSample time of the replay divided by its samples, in nanoseconds.
     * @property nanosPerQuery time of the burst divided by its queries, in nanoseconds.
     * @property available number of queries, of the replay and of the burst, that were available.
     * @property covarianceSource covariance source of the last available query.
     */
    private class Timing(
        val nanosPerSample: Double,
        val nanosPerQuery: Double,
        val available: Int,
        val covarianceSource: HistoricCovarianceSource
    )

    /**
     * Outputs and query statuses of a traced run.
     *
     * @property bits raw bits of the position, velocity and covariance of every sample.
     * @property queries number of queries.
     * @property available number of queries that were available.
     * @property notAvailable number of queries that were not available.
     * @property resultUntouched whether every query that was not available left its result as it
     * was.
     * @property notQueued number of measurements the queue of the processor did not take.
     * @property covarianceSource covariance source of the last available query.
     */
    private class Trace(
        val bits: LongArray,
        val queries: Int,
        val available: Int,
        val notAvailable: Int,
        val resultUntouched: Boolean,
        val notQueued: Int,
        val covarianceSource: HistoricCovarianceSource
    )

    /**
     * Processor and loop of a timed run.
     *
     * @property name name in the logged lines.
     * @property filter whether the processor has a filter (a query then writes the current
     * covariance).
     * @property external whether the processor has external settings, and so a history.
     * @property query whether the past position is asked for after every sample.
     */
    private class Configuration(
        val name: String,
        val filter: Boolean,
        val external: Boolean,
        val query: Boolean
    )

    /**
     * Input of the timed runs of one rate, converted beforehand so that the timed loop holds only
     * the processor step and the query.
     *
     * @property streams streams of the realisation.
     * @param rate sampling rate, in Hz.
     */
    private class Input(val streams: Streams, rate: Int) {
        /** Number of samples. */
        val size = streams.timestamps.size

        /** True attitude of every sample, body to NED. */
        val attitudes: Array<Quaternion> = streams.attitudes(Source.TRUE).let { list ->
            Array(size) { checkNotNull(list[it]) }
        }

        /**
         * Time asked for after each sample: half way between the sample [QUERY_DELAY_SECONDS]
         * before it and the next one, or the first sample while there is no such sample.
         */
        val queryTimes: LongArray

        /**
         * Times of the burst of queries after the replay: one per sample of the last
         * [BURST_SPAN_SECONDS], half way to the next sample.
         */
        val burstTimes: LongArray

        init {
            val timestamps = streams.timestamps
            val lag = (QUERY_DELAY_SECONDS * rate).roundToInt()
            queryTimes = LongArray(size) {
                val k = it - lag
                if (k < 0) timestamps[0] else (timestamps[k] + timestamps[k + 1]) / 2
            }
            val span = (BURST_SPAN_SECONDS * rate).roundToInt()
            burstTimes = LongArray(span) {
                val k = size - 1 - span + it
                (timestamps[k] + timestamps[k + 1]) / 2
            }
        }
    }

    private companion object {
        /** Logger of the cost figures of #94. */
        val LOGGER: Logger = Logger.getLogger(HistoricMapPositionCostBenchmarkTest::class.java.name)

        /** First logged line of the timings. */
        const val HEADER = "COST|=== map position at a past time: WalkingWifiScenario.standard, seed 1, " +
                "true attitude, no measurements; time of the replay per sample and of a burst per query ==="

        /** Sampling rates, in Hz, from the highest to the lowest. */
        val RATES_HZ = intArrayOf(500, 200, 50)

        /** Repetitions of every configuration that are not measured. */
        const val WARM_UP_RUNS = 2

        /** Measured repetitions of every configuration; the median is reported. */
        const val RUNS = 5

        /** Delay of the query of every sample of a timed run, in seconds. */
        const val QUERY_DELAY_SECONDS = 1.0

        /** Time span before the last sample that the burst of queries covers, in seconds. */
        const val BURST_SPAN_SECONDS = 1.9

        /** Number of queries of the burst that is timed after a replay. */
        const val BURST_QUERIES = 100_000

        /** Delays of the queries of a traced run, in seconds. */
        val TRACE_DELAYS_SECONDS = doubleArrayOf(0.5, 1.0, 1.9)

        /** Values kept per sample of a traced run: position, velocity and 3x3 covariance. */
        const val VALUES_PER_SAMPLE = 2 * COMPONENTS + COMPONENTS * COMPONENTS

        /** Timestamp set in a result to see that a query does not write it. */
        const val UNTOUCHED_TIMESTAMP_NS = -7L

        /** Microseconds per nanosecond. */
        const val NANOS_TO_MICROS = 1e-3

        /**
         * Bytes of the arrays of a [StateHistory] per entry: one `long` of time and 3 + 3 + 4
         * doubles of position, velocity and attitude.
         */
        const val BYTES_PER_ENTRY = 8L * (1 + 3 + 3 + 4)

        /**
         * Bytes per entry of the position covariance (6 doubles of the upper triangle) that the
         * removed `historyStoresCovariance` option stored.
         */
        const val REMOVED_COVARIANCE_BYTES_PER_ENTRY = 48L

        /** Entries of the history with the default settings: `ceil(2 s / 2 ms) + 2`. */
        const val DEFAULT_CAPACITY = 1002

        /** Bytes of the arrays of the history with the default settings. */
        const val DEFAULT_HISTORY_BYTES = 88_176L

        /**
         * Bytes a [StateHistory] may allocate besides the entries: the object, the headers of its
         * arrays and its scratch arrays.
         */
        const val MAX_HISTORY_OVERHEAD_BYTES = 1_024L

        /** Windows of the measurement of the allocation of a [StateHistory]. */
        const val ALLOCATION_REPETITIONS = 5

        /**
         * Timed configurations. The first one is the reference of the relative figures.
         */
        val CONFIGURATIONS = listOf(
            Configuration("filter, no external settings", filter = true, external = false, query = false),
            Configuration(
                "filter, no external settings, query per sample",
                filter = true, external = false, query = true
            ),
            Configuration("filter, history", filter = true, external = true, query = false),
            Configuration("filter, history, query per sample", filter = true, external = true, query = true),
            Configuration("no filter, no external settings", filter = false, external = false, query = false),
            Configuration("no filter, history", filter = false, external = true, query = false),
            Configuration("no filter, history, query per sample", filter = false, external = true, query = true)
        )
    }
}
