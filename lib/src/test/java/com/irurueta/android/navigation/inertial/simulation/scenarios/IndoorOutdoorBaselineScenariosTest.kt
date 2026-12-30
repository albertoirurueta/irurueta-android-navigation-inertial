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

import com.irurueta.android.navigation.inertial.processors.pose.RangeUpdateMode
import com.irurueta.android.navigation.inertial.simulation.MapOffset
import com.irurueta.android.navigation.inertial.simulation.scenarios.HandoverRunFixture.Kind
import com.irurueta.android.navigation.inertial.simulation.scenarios.HandoverRunFixture.Phase
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Source
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.Locale
import java.util.concurrent.Callable
import java.util.concurrent.Executors
import kotlin.math.abs
import kotlin.math.max
import kotlin.math.min

/**
 * Baseline of the current library on the walks of [IndoorOutdoorScenario] (issue #112), with the
 * processor of [HandoverRunFixture]: `rangeUpdateMode` `BOTH` on the indoor and outdoor walk,
 * which has ranges, and the default `FIXES` on the outdoor walk, which has none; every other
 * setting at its default. With `BOTH` the processor adds `rangeAccelerationNoisePsd` while the
 * device moves, also outdoors and in the gap, so the outdoor figures of the indoor and outdoor
 * walk are those of that configuration, not of a processor that only takes fixes. **These figures are the reference
 * for #115 and #117**: they describe what the library does today, not what it should do, so a
 * change that improves them has to record the new ones.
 *
 * Every figure is a horizontal RMS error in meters, pooled over the seeds 1 to 10, of simulated
 * sensors and measurements whose defaults are guesses: nothing was measured on a device. A figure
 * is asserted within 5 % or 0.05 m, the larger. The tests print the measured tables and counters.
 *
 * The fused figures of a run that diverges (the Kalman attitude at 50 Hz, and outdoors and
 * around the gap at 500 Hz) are not asserted that closely: a diverging filter amplifies a
 * difference in the last bit of `Math.sin` or `Math.exp`, which may exist between the processor
 * the figures were recorded on (arm64) and another one. They are only required not to be below
 * half of the recorded figure, so the test still fails, and asks for new figures, when the
 * divergence is fixed.
 *
 * ## Reading the tables
 *
 * - **indoor** and **outdoor** are the fixes of each source on their own, at their own timestamps
 *   (no latency, one error per fix); **fused** is the processor, at every sample.
 * - **outdoors** leaves the gap out but contains the 10 s after it, which dominate the fused figure
 *   of the default walk (37.5 m against 7.2 m without gap, true attitude at 200 Hz).
 *
 * ## Where the fused position is worse than the source alone
 *
 * In every outdoor, indoor and transition figure of every case, the fused position is worse than
 * the source alone of that phase. Recorded as measured; fixing it belongs to #115 and #117. The
 * source alone does not pay its latency and has no error between its fixes.
 *
 * - **Everywhere outdoors**: outdoors, after each transition and on the outdoor walk. With the
 *   default walk at 200 Hz and the true attitude: outdoors 37.5 m against 7.9 m, after exit
 *   14.5 m against 12.4 m; the outdoor walk 5.3 m against 4.5 m.
 * - **Indoors**: 2.3 m against 1.7 m, and 5.3 m against 1.3 m in the 10 s after entry.
 * - **Gap**: no source has a measurement, and the position drifts with the inertial sensors alone
 *   (127 m RMS). The 10 s after it have an RMS of 89 m although the fixes are applied again,
 *   because they include the drifted position of the time until the first fix is delivered
 *   (period and latency of the fixes).
 * - **Kalman attitude at 50 Hz**: 19.0 m indoors, 1991 m outdoors, 4839 m after the gap, and
 *   26.8 m against 4.5 m on the outdoor walk (the tilt error of that filter at 50 Hz, #99). It
 *   also has many more rejected fixes and ranges. At 500 Hz its gap error (343 m) is larger than
 *   at 200 Hz (128 m); the cause was not investigated.
 *
 * ## Measurements
 *
 * No filter fault, and no measurement is refused by the queue, dropped, stale or invalid. Fixes
 * skipped by the minimum interval between fixes (2.5 s) and measurements rejected by the gates
 * are part of the baseline and are only printed. With the default gap the heading aiding becomes
 * `LOST` during it, as it has to without any fix, and returns with the next fix.
 *
 * ## Cost
 *
 * With the seeds in parallel the class takes about 70 s on a 10-core arm64 machine, and about
 * 140 s when the virtual machine is limited to 4 processors.
 */
class IndoorOutdoorBaselineScenariosTest {

    @Test
    fun indoorOutdoorWalk_at50Hz_givesTheBaseline() {
        check(listOf(Case("walk 50 Hz", WALK50))) { seed, _ ->
            IndoorOutdoorScenario.standard(50, seed)
        }
    }

    @Test
    fun indoorOutdoorWalk_at200Hz_givesTheBaseline() {
        check(listOf(Case("walk 200 Hz", WALK200))) { seed, _ ->
            IndoorOutdoorScenario.standard(200, seed)
        }
    }

    @Test
    fun indoorOutdoorWalk_at500Hz_givesTheBaseline() {
        check(listOf(Case("walk 500 Hz", WALK500))) { seed, _ ->
            IndoorOutdoorScenario.standard(500, seed)
        }
    }

    @Test
    fun outdoorWalk_at50Hz_givesTheBaseline() {
        check(listOf(Case("outdoor 50 Hz", OUT50)), RangeUpdateMode.FIXES) { seed, _ ->
            IndoorOutdoorScenario.outdoor(50, seed)
        }
    }

    @Test
    fun outdoorWalk_at200Hz_givesTheBaseline() {
        check(listOf(Case("outdoor 200 Hz", OUT200)), RangeUpdateMode.FIXES) { seed, _ ->
            IndoorOutdoorScenario.outdoor(200, seed)
        }
    }

    @Test
    fun outdoorWalk_at500Hz_givesTheBaseline() {
        check(listOf(Case("outdoor 500 Hz", OUT500)), RangeUpdateMode.FIXES) { seed, _ ->
            IndoorOutdoorScenario.outdoor(500, seed)
        }
    }

    @Test
    fun indoorOutdoorWalk_withOffsetBetweenSystems_givesTheBaseline() {
        check(
            listOf(
                Case("offset 1 m", OFF1, offset(1.0)),
                Case("offset 3 m", OFF3, offset(3.0)),
                Case("offset 5 m", OFF5, offset(5.0))
            )
        ) { seed, options -> IndoorOutdoorScenario.standard(200, seed, options) }
    }

    @Test
    fun indoorOutdoorWalk_withoutGap_givesTheBaseline() {
        check(
            listOf(Case("no gap", NOGAP, IndoorOutdoorScenario.Options(gapSeconds = 0.0)))
        ) { seed, options -> IndoorOutdoorScenario.standard(200, seed, options) }
    }

    /**
     * Runs the cases over the seeds in parallel, prints their tables and compares them with the
     * expected ones. The cases share the inertial samples, and so the attitudes, of each seed.
     *
     * @param cases cases of one walk and rate.
     * @param rangeUpdateMode measurements that the built-in updater applies.
     * @param scenario run of a seed with some options.
     */
    private fun check(
        cases: List<Case>,
        rangeUpdateMode: RangeUpdateMode = RangeUpdateMode.BOTH,
        scenario: (Long, IndoorOutdoorScenario.Options) -> IndoorOutdoorScenario.Data
    ) {
        val pooled = cases.map { case -> case.expected.map { HandoverRunFixture.Result() } }
        val pool = Executors.newFixedThreadPool(
            max(1, min(SEEDS, Runtime.getRuntime().availableProcessors()))
        )
        try {
            val futures = (1L..SEEDS).map { seed ->
                pool.submit(Callable {
                    val runs = cases.map { scenario(seed, it.options) }
                    val sources = cases.first().expected.map { it.source }
                    val attitudes = sources.map {
                        HandoverRunFixture.attitudes(runs.first().samples, it)
                    }
                    runs.map { data -> attitudes.map { HandoverRunFixture.run(data, it, rangeUpdateMode) } }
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

        cases.forEachIndexed { c, case ->
            case.expected.forEachIndexed { s, expected -> print(case, expected, pooled[c][s]) }
        }
        cases.forEachIndexed { c, case ->
            case.expected.forEachIndexed { s, expected ->
                verify("${case.name}, ${expected.source.label} attitude", expected, pooled[c][s])
            }
        }
    }

    /**
     * Prints the table and the counters of one case and attitude.
     *
     * @param case case.
     * @param expected attitude.
     * @param result pooled result.
     */
    private fun print(case: Case, expected: Expected, result: HandoverRunFixture.Result) {
        println("${case.name}, ${expected.source.label} attitude: ${result.counters}")
        println("  " + Phase.entries.joinToString(", ") { it.label })
        for (kind in Kind.entries) {
            val values = Phase.entries.joinToString(", ") {
                val value = result.errors.rms(kind, it)
                if (value.isNaN()) "-" else String.format(Locale.US, "%.3f", value)
            }
            println("  ${kind.label}: $values")
        }
    }

    /**
     * Compares one result with its expected figures and checks that no measurement was lost.
     *
     * @param name name of the case and attitude.
     * @param expected expected figures.
     * @param result pooled result.
     */
    private fun verify(name: String, expected: Expected, result: HandoverRunFixture.Result) {
        val counters = result.counters
        assertTrue("$name: no measurement", counters.enqueued > 0L)
        assertEquals("$name: faults", 0L, counters.faults)
        assertEquals("$name: not queued", 0L, counters.notQueued)
        assertEquals("$name: dropped", 0L, counters.dropped)
        assertEquals("$name: stale", 0L, counters.stale)
        assertEquals("$name: invalid", 0L, counters.invalid)
        assertEquals("$name: processed", counters.enqueued, counters.processed)

        val mismatches = ArrayList<String>()
        for (kind in Kind.entries) {
            val figures = when (kind) {
                Kind.INDOOR_SOURCE -> expected.indoor
                Kind.OUTDOOR_SOURCE -> expected.outdoor
                Kind.FUSED -> expected.fused
            }
            for (phase in Phase.entries) {
                val figure = figures[phase.ordinal]
                val value = result.errors.rms(kind, phase)
                val matches = if (figure.isNaN()) {
                    value.isNaN()
                } else if (kind == Kind.FUSED && phase in expected.diverging) {
                    value >= DIVERGING_LOWER_BOUND * figure
                } else {
                    abs(value - figure) <= max(ABSOLUTE_TOLERANCE, RELATIVE_TOLERANCE * figure)
                }
                if (!matches) {
                    mismatches.add("${kind.label} ${phase.label}: $value instead of $figure")
                }
            }
        }
        assertTrue("$name: $mismatches", mismatches.isEmpty())
    }

    /**
     * Options of an offset along the x axis of the map between the two systems.
     *
     * @param meters offset.
     * @return options.
     */
    private fun offset(meters: Double) =
        IndoorOutdoorScenario.Options(offset = MapOffset(meters, 0.0, 0.0))

    /**
     * One case of a walk and rate.
     *
     * @property name name in the printed tables and failures.
     * @property expected expected figures of each attitude.
     * @property options conditions of the measurements.
     */
    private class Case(
        val name: String,
        val expected: List<Expected>,
        val options: IndoorOutdoorScenario.Options = IndoorOutdoorScenario.Options()
    )

    /**
     * Expected figures of one attitude, each in the order of [Phase].
     *
     * @property source attitude given to the processor.
     * @property indoor indoor source alone.
     * @property outdoor outdoor source alone.
     * @property fused fused position.
     * @property diverging phases in which the fused position diverges, so that its figure is
     * only a lower bound (see the description of the class).
     */
    private class Expected(
        val source: Source,
        val indoor: DoubleArray,
        val outdoor: DoubleArray,
        val fused: DoubleArray,
        val diverging: Set<Phase> = emptySet()
    )

    private companion object {
        /** Number of seeds (1 to this value). */
        const val SEEDS = 10

        /** Relative tolerance of a figure. */
        const val RELATIVE_TOLERANCE = 0.05

        /** Absolute tolerance of a figure, in meters. */
        const val ABSOLUTE_TOLERANCE = 0.05

        /** Share of the recorded figure that a diverging figure must reach. */
        const val DIVERGING_LOWER_BOUND = 0.5

        /** A figure without any error to compare. */
        const val N = Double.NaN

        /**
         * Figures of a row in the order of [Phase].
         *
         * @param values one figure per phase.
         * @return the row.
         */
        fun row(vararg values: Double): DoubleArray {
            require(values.size == Phase.entries.size)
            return values
        }

        /** Figures of the indoor and outdoor walk at 50 Hz. */
        val WALK50 = listOf(
            Expected(
                Source.TRUE,
                indoor = row(1.709, N, N, 1.315, N, N),
                outdoor = row(N, 7.948, 12.376, N, N, 5.065),
                fused = row(2.331, 37.631, 14.459, 5.277, 127.740, 89.282)
            ),
            Expected(
                Source.KALMAN,
                indoor = row(1.709, N, N, 1.315, N, N),
                outdoor = row(N, 7.948, 12.376, N, N, 5.065),
                fused = row(19.043, 1991.132, 20.041, 34.950, 2672.681, 4839.198),
                diverging = Phase.entries.toSet()
            )
        )

        /** Figures of the indoor and outdoor walk at 200 Hz. */
        val WALK200 = listOf(
            Expected(
                Source.TRUE,
                indoor = row(1.709, N, N, 1.315, N, N),
                outdoor = row(N, 7.948, 12.376, N, N, 5.065),
                fused = row(2.333, 37.539, 14.466, 5.280, 127.110, 89.054)
            ),
            Expected(
                Source.KALMAN,
                indoor = row(1.709, N, N, 1.315, N, N),
                outdoor = row(N, 7.948, 12.376, N, N, 5.065),
                fused = row(2.723, 38.078, 14.713, 6.293, 128.085, 90.362)
            )
        )

        /** Figures of the indoor and outdoor walk at 500 Hz. */
        val WALK500 = listOf(
            Expected(
                Source.TRUE,
                indoor = row(1.709, N, N, 1.315, N, N),
                outdoor = row(N, 7.948, 12.376, N, N, 5.065),
                fused = row(2.335, 37.598, 14.468, 5.283, 127.298, 89.200)
            ),
            Expected(
                Source.KALMAN,
                indoor = row(1.709, N, N, 1.315, N, N),
                outdoor = row(N, 7.948, 12.376, N, N, 5.065),
                fused = row(2.435, 106.702, 14.742, 5.514, 343.301, 258.646),
                diverging = setOf(Phase.OUTDOORS, Phase.GAP, Phase.AFTER_GAP)
            )
        )

        /** Figures of the outdoor walk at 50 Hz. */
        val OUT50 = listOf(
            Expected(
                Source.TRUE,
                indoor = row(N, N, N, N, N, N),
                outdoor = row(N, 4.510, N, N, N, N),
                fused = row(N, 5.328, N, N, N, N)
            ),
            Expected(
                Source.KALMAN,
                indoor = row(N, N, N, N, N, N),
                outdoor = row(N, 4.510, N, N, N, N),
                fused = row(N, 26.818, N, N, N, N),
                diverging = setOf(Phase.OUTDOORS)
            )
        )

        /** Figures of the outdoor walk at 200 Hz. */
        val OUT200 = listOf(
            Expected(
                Source.TRUE,
                indoor = row(N, N, N, N, N, N),
                outdoor = row(N, 4.510, N, N, N, N),
                fused = row(N, 5.334, N, N, N, N)
            ),
            Expected(
                Source.KALMAN,
                indoor = row(N, N, N, N, N, N),
                outdoor = row(N, 4.510, N, N, N, N),
                fused = row(N, 5.726, N, N, N, N)
            )
        )

        /** Figures of the outdoor walk at 500 Hz. */
        val OUT500 = listOf(
            Expected(
                Source.TRUE,
                indoor = row(N, N, N, N, N, N),
                outdoor = row(N, 4.510, N, N, N, N),
                fused = row(N, 5.335, N, N, N, N)
            ),
            Expected(
                Source.KALMAN,
                indoor = row(N, N, N, N, N, N),
                outdoor = row(N, 4.510, N, N, N, N),
                fused = row(N, 5.835, N, N, N, N)
            )
        )

        /** Figures of an offset of 1 m, at 200 Hz. */
        val OFF1 = listOf(
            Expected(
                Source.TRUE,
                indoor = row(1.709, N, N, 1.315, N, N),
                outdoor = row(N, 8.109, 12.440, N, N, 5.225),
                fused = row(2.346, 38.614, 14.164, 5.315, 131.344, 91.753)
            ),
            Expected(
                Source.KALMAN,
                indoor = row(1.709, N, N, 1.315, N, N),
                outdoor = row(N, 8.109, 12.440, N, N, 5.225),
                fused = row(2.710, 34.960, 14.353, 6.266, 122.237, 82.600)
            )
        )

        /** Figures of an offset of 3 m, at 200 Hz. */
        val OFF3 = listOf(
            Expected(
                Source.TRUE,
                indoor = row(1.709, N, N, 1.315, N, N),
                outdoor = row(N, 8.771, 12.804, N, N, 6.047),
                fused = row(2.373, 40.785, 14.450, 5.388, 137.985, 96.870)
            ),
            Expected(
                Source.KALMAN,
                indoor = row(1.709, N, N, 1.315, N, N),
                outdoor = row(N, 8.771, 12.804, N, N, 6.047),
                fused = row(2.270, 34.079, 14.557, 5.112, 120.955, 80.046)
            )
        )

        /** Figures of an offset of 5 m, at 200 Hz. */
        val OFF5 = listOf(
            Expected(
                Source.TRUE,
                indoor = row(1.709, N, N, 1.315, N, N),
                outdoor = row(N, 9.803, 13.458, N, N, 7.338),
                fused = row(2.451, 42.985, 14.304, 5.603, 145.005, 102.004)
            ),
            Expected(
                Source.KALMAN,
                indoor = row(1.709, N, N, 1.315, N, N),
                outdoor = row(N, 9.803, 13.458, N, N, 7.338),
                fused = row(2.335, 34.077, 14.339, 5.285, 121.710, 79.587)
            )
        )

        /** Figures of the walk without gap, at 200 Hz. */
        val NOGAP = listOf(
            Expected(
                Source.TRUE,
                indoor = row(1.709, N, N, 1.315, N, N),
                outdoor = row(N, 6.469, 12.376, N, N, N),
                fused = row(2.326, 7.179, 14.466, 5.261, N, N)
            ),
            Expected(
                Source.KALMAN,
                indoor = row(1.709, N, N, 1.315, N, N),
                outdoor = row(N, 6.469, 12.376, N, N, N),
                fused = row(2.526, 7.312, 14.713, 5.794, N, N)
            )
        )
    }
}
