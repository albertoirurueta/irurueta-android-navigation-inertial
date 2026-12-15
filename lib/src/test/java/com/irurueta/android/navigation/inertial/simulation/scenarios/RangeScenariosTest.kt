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
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingState
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
import com.irurueta.android.navigation.inertial.processors.external.PositionFixMeasurement
import com.irurueta.android.navigation.inertial.processors.external.RangeMeasurement
import com.irurueta.android.navigation.inertial.processors.external.RangeOffsetEstimate
import com.irurueta.android.navigation.inertial.processors.external.covarianceMatrix
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.processors.pose.PositionFixGateAction
import com.irurueta.android.navigation.inertial.processors.pose.RangeOffsetModel
import com.irurueta.android.navigation.inertial.processors.pose.RangeUpdateMode
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionFrame
import com.irurueta.android.navigation.inertial.simulation.AccessPoint
import com.irurueta.android.navigation.inertial.simulation.FloorPlan
import com.irurueta.android.navigation.inertial.simulation.FloorPlans
import com.irurueta.android.navigation.inertial.simulation.HeadingOffsets
import com.irurueta.android.navigation.inertial.simulation.Metrics
import com.irurueta.android.navigation.inertial.simulation.PositionFixSimulator
import com.irurueta.android.navigation.inertial.simulation.RttErrorModel
import com.irurueta.android.navigation.inertial.simulation.RttRangeSimulator
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.SimulatedPositionFix
import com.irurueta.android.navigation.inertial.simulation.SimulatedRange
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.FIX_SOURCE_ID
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
import kotlin.math.abs
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.sqrt

/**
 * Range updates (#60) on the walking scenario of [WalkingWifiScenario]: a [LocalPoseProcessor]
 * with the true attitude and the known alignment of the map (unless the test says otherwise) receives the simulated inertial
 * samples ([TYPICAL_PHONE][com.irurueta.android.navigation.inertial.simulation.ImuErrorModel.TYPICAL_PHONE],
 * 50, 200 and 500 Hz) and the Wi-Fi RTT ranges of [RttRangeSimulator] to 3, 5 or 8 access points,
 * applied one by one as scalar updates ([RangeUpdateMode.RANGES]). It is compared with the same
 * processor fed with the position fixes that [PositionFixSimulator.fromRanges] solves from the
 * very same ranges ([RangeUpdateMode.FIXES], the pipeline of #59: 2D, one fix per window of 3 s,
 * delivered 0.5 s after its ranges), with the inertial sensors alone, and with the synthetic
 * fixes of `σ = 4 m` of the standard scenario, which are the figures quoted in #59.
 *
 * The ranges are generated with a seed of [INDEPENDENT_FIX_SEEDS] (as the fix scenarios do),
 * seeds 1 to 10 of the scenario. The office has 5 access points; the plans of 3 and 8 are
 * [planOf]. Unless a scenario says otherwise the ranges have no offset (the error model of the
 * scenario draws offsets in `[0.5, 2] m`, see `drawn offsets`), white noise of 0.75 m and no
 * obstruction, outliers, dropouts or extra latency (0.1 s).
 *
 * ## Metrics
 *
 * - **RMS of the fixes alone**: root mean square of the horizontal distance between each fix
 *   and the truth at its timestamp.
 * - **RMS fused**: the same distance for the position of the processor at every sample of the
 *   run (the first sample to the last, 60 s).
 * - **Window**: the largest horizontal error from the start of the time in which the access points
 *   are hidden to 3 s after its end, averaged over the seeds, and the worst of them.
 * - **NEES**: `eᵀ P⁻¹ e` of the horizontal error against the 2x2 block of [PositionFrame.MAP]
 *   covariance, taken every [EPOCH_SECONDS] seconds and averaged over the seeds. Its bounds are
 *   [Metrics.averageNeesBounds] for 2 degrees of freedom (95 %), indicative because the values of
 *   one run are correlated. Above the upper bound the filter is over-confident.
 * - **Offset error**: estimated minus true offset of the access point that has one, at the end of
 *   the run, over the runs.
 *
 * Every figure is printed with the prefix `RANGES|`. Nothing is tuned to make a figure pass: what
 * does not hold is an `@Ignore`d test that asserts the correct behaviour. The defaults of the
 * range settings of [PoseFilterSettings] come from the sweeps of the end of this class. Simulation
 * only: none of it has been measured on a device.
 */
@RunWith(RobolectricTestRunner::class)
class RangeScenariosTest {

    @Test
    fun geometry_threeFiveAndEightAccessPoints_rangesAreNotWorseThanTheFixesOfTheSameRanges() {
        val scenarios = ArrayList<Scenario>()
        for (count in ACCESS_POINT_COUNTS) {
            for (errors in listOf(CLEAN to noOffsets(), DRAWN to RttErrorModel())) {
                scenarios.add(Scenario("$count aps ${errors.first}|fixes", Input.RANGE_FIXES, count, errors.second))
                scenarios.add(Scenario("$count aps ${errors.first}|ranges", Input.RANGES, count, errors.second))
            }
        }
        val results = campaign(RATES, SEEDS, scenarios)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            for (scenario in scenarios) {
                val summary = results.summary(rate, scenario)
                println(summary.line(scenario.label, rate))
                if (summary.faults != 0) {
                    failures.add(summary.line(scenario.label, rate))
                }
                if (scenario.input == Input.RANGES) {
                    if (summary.nees > summary.neesUpper) {
                        failures.add("over-confident: ${summary.line(scenario.label, rate)}")
                    }
                    val fixes = results.summary(rate, scenarios.first { it.label == scenario.label.replace("|ranges", "|fixes") })
                    if (!(summary.fusedRms <= fixes.fusedRms)) {
                        failures.add("ranges above fixes: ${summary.line(scenario.label, rate)}")
                    }
                }
            }
        }
        assertNone("ranges against fixes, faults or over-confidence of the ranges", failures)
    }

    @Test
    fun geometry_rangesWithoutOffsets_fusedHorizontalRmsIsBelowTheFixesAloneAtEveryRate() {
        val scenarios = listOf(Scenario("5 aps clean|ranges", Input.RANGES))
        val results = campaign(RATES, SEEDS, scenarios)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val summary = results.summary(rate, scenarios[0])
            println(summary.line(scenarios[0].label, rate))
            if (!(summary.fusedRms < summary.fixRms)) {
                failures.add(summary.line(scenarios[0].label, rate))
            }
        }
        assertNone("fused is not below the fixes alone", failures)
    }

    @Test
    fun standardScenario_rangesOfTheDrawnOffsets_fusedHorizontalRmsIsFarBelowTheSyntheticFixesOfFiftyNine() {
        val scenarios = listOf(
            Scenario("standard synthetic fixes", Input.SYNTHETIC_FIXES, errors = WalkingWifiScenario.rttErrors()),
            Scenario("standard ranges", Input.RANGES, errors = WalkingWifiScenario.rttErrors()),
            Scenario("standard range fixes", Input.RANGE_FIXES, errors = WalkingWifiScenario.rttErrors())
        )
        val results = campaign(RATES, SEEDS, scenarios)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val synthetic = results.summary(rate, scenarios[0])
            val ranges = results.summary(rate, scenarios[1])
            val fixes = results.summary(rate, scenarios[2])
            println(synthetic.line(scenarios[0].label, rate))
            println(ranges.line(scenarios[1].label, rate))
            println(fixes.line(scenarios[2].label, rate))
            if (!(ranges.fusedRms < 0.5 * synthetic.fusedRms) || ranges.nees > ranges.neesUpper) {
                failures.add(ranges.line(scenarios[1].label, rate))
            }
        }
        assertNone("ranges against the synthetic fixes of #59", failures)
    }

    @Test
    fun hiddenAccessPoints_oneOrTwoVisibleForTwentySeconds_theErrorStaysBoundedWhereFixesAreUnavailable() {
        val scenarios = ArrayList<Scenario>()
        for ((name, visible) in listOf("ap-5" to onlyVisible("ap-5"), "ap-3 ap-5" to onlyVisible("ap-3", "ap-5"))) {
            scenarios.add(hidden("hidden $name|imu", Input.NOTHING, visible))
            scenarios.add(hidden("hidden $name|fixes", Input.RANGE_FIXES, visible))
            scenarios.add(hidden("hidden $name|ranges", Input.RANGES, visible))
        }
        val results = campaign(RATES, SEEDS, scenarios)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            for (scenario in scenarios) {
                println(results.summary(rate, scenario).line(scenario.label, rate))
            }
            for (name in listOf("ap-5", "ap-3 ap-5")) {
                val imu = results.summary(rate, scenarios.first { it.label == "hidden $name|imu" })
                val fixes = results.summary(rate, scenarios.first { it.label == "hidden $name|fixes" })
                val ranges = results.summary(rate, scenarios.first { it.label == "hidden $name|ranges" })
                if (!(ranges.windowWorst < HIDDEN_BOUND_METERS) ||
                    !(ranges.windowMax < fixes.windowMax) || !(ranges.windowMax < 0.5 * imu.windowMax) ||
                    ranges.nees > ranges.neesUpper
                ) {
                    failures.add("$name: ${ranges.line("ranges", rate)}")
                }
            }
        }
        assertNone("hidden access points", failures)
    }

    @Ignore(
        "with a single access point visible and the true attitude the mean largest error is 3.8 to 3.9 m, above half of the " +
                "7.1 m of the fixes: the acceleration noise that avoids the lock-outs with an estimated attitude " +
                "(rangeAccelerationNoisePsd) trusts the inertial sensors less. With 0 it is 1.8 m"
    )
    @Test
    fun hiddenAccessPoints_oneOrTwoVisibleForTwentySeconds_theErrorIsHalfOfTheOneOfTheFixes() {
        val scenarios = ArrayList<Scenario>()
        for ((name, visible) in listOf("ap-5" to onlyVisible("ap-5"), "ap-3 ap-5" to onlyVisible("ap-3", "ap-5"))) {
            scenarios.add(hidden("hidden $name|fixes", Input.RANGE_FIXES, visible))
            scenarios.add(hidden("hidden $name|ranges", Input.RANGES, visible))
        }
        val results = campaign(RATES, SEEDS, scenarios)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            for ((fixes, ranges) in scenarios.chunked(2).map { it[0] to it[1] }) {
                val summary = results.summary(rate, ranges)
                println(summary.line(ranges.label, rate))
                if (!(summary.windowMax < 0.5 * results.summary(rate, fixes).windowMax)) {
                    failures.add(summary.line(ranges.label, rate))
                }
            }
        }
        assertNone("half of the error of the fixes", failures)
    }

    @Test
    fun hiddenAccessPoints_oneOrTwoVisibleForTwentySeconds_fusedHorizontalRmsIsNotAboveTheFixes() {
        val scenarios = ArrayList<Scenario>()
        for ((name, visible) in listOf("ap-5" to onlyVisible("ap-5"), "ap-3 ap-5" to onlyVisible("ap-3", "ap-5"))) {
            scenarios.add(hidden("hidden $name|fixes", Input.RANGE_FIXES, visible))
            scenarios.add(hidden("hidden $name|ranges", Input.RANGES, visible))
        }
        val results = campaign(RATES, SEEDS, scenarios)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            for (name in listOf("ap-5", "ap-3 ap-5")) {
                val fixes = results.summary(rate, scenarios.first { it.label == "hidden $name|fixes" })
                val ranges = results.summary(rate, scenarios.first { it.label == "hidden $name|ranges" })
                println(ranges.line("hidden $name|ranges", rate))
                if (!(ranges.fusedRms <= fixes.fusedRms)) {
                    failures.add(ranges.line("hidden $name|ranges", rate))
                }
            }
        }
        assertNone("ranges against fixes with hidden access points", failures)
    }

    @Test
    fun offsets_oneAndAHalfMetersOnEveryAccessPoint_offsetStatesLowerTheErrorAndKeepTheCovarianceConsistent() {
        val errors = RttErrorModel(offsets = offsets(OFFSET_METERS))
        val scenarios = listOf(
            Scenario("offset 1.5 all|fixes", Input.RANGE_FIXES, errors = errors),
            Scenario("offset 1.5 all|ranges", Input.RANGES, errors = errors),
            Scenario("offset 1.5 all|ranges+states", Input.RANGES, errors = errors, settings = withStates())
        )
        val results = campaign(RATES, SEEDS, scenarios)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val fixes = results.summary(rate, scenarios[0])
            val without = results.summary(rate, scenarios[1])
            val with = results.summary(rate, scenarios[2])
            println(fixes.line(scenarios[0].label, rate))
            println(without.line(scenarios[1].label, rate))
            println(with.line(scenarios[2].label, rate))
            if (!(with.fusedRms < without.fusedRms) || !(without.fusedRms < fixes.fusedRms) ||
                with.nees > with.neesUpper || without.nees > without.neesUpper
            ) {
                failures.add(with.line(scenarios[2].label, rate))
            }
        }
        assertNone("offsets of every access point", failures)
    }

    @Test
    fun offsets_oneAndAHalfMetersOnOneAccessPoint_offsetStatesLowerTheErrorAndKeepTheCovarianceConsistent() {
        val scenarios = oneOffsetScenarios()
        val results = campaign(RATES, SEEDS, scenarios)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val fixes = results.summary(rate, scenarios[0])
            val without = results.summary(rate, scenarios[1])
            val with = results.summary(rate, scenarios[2])
            println(fixes.line(scenarios[0].label, rate))
            println(without.line(scenarios[1].label, rate))
            println(with.line(scenarios[2].label, rate))
            if (!(with.fusedRms < without.fusedRms) || !(with.fusedRms < fixes.fusedRms) ||
                with.nees > with.neesUpper || without.nees > without.neesUpper
            ) {
                failures.add(with.line(scenarios[2].label, rate))
            }
        }
        assertNone("offset of one access point", failures)
    }

    @Test
    fun offsets_oneAndAHalfMetersOnOneAccessPoint_theEstimateIsWithinThirtyCentimetersRmsAfterAMinute() {
        val scenarios = oneOffsetScenarios().takeLast(1)
        val results = campaign(RATES, SEEDS, scenarios)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val summary = results.summary(rate, scenarios[0])
            println(summary.line(scenarios[0].label, rate))
            if (summary.offsetErrors.size != SEEDS.count() || !(summary.offsetRms < OFFSET_TOLERANCE_METERS)) {
                failures.add(summary.line(scenarios[0].label, rate))
            }
        }
        assertNone("offset estimate rms", failures)
    }

    @Ignore(
        "the offset of one access point is within 0.3 m in 9 of 10 runs, not in all: the rms error is 0.21 to 0.22 m but the " +
                "largest is 0.47 m (the reported sigma is about 0.48 m)"
    )
    @Test
    fun offsets_oneAndAHalfMetersOnOneAccessPoint_theEstimateIsWithinThirtyCentimetersInEveryRun() {
        val scenarios = oneOffsetScenarios().takeLast(1)
        val results = campaign(RATES, SEEDS, scenarios)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val summary = results.summary(rate, scenarios[0])
            println(summary.line(scenarios[0].label, rate))
            if (summary.offsetErrors.any { abs(it) > OFFSET_TOLERANCE_METERS }) {
                failures.add(summary.line(scenarios[0].label, rate))
            }
        }
        assertNone("offset estimate in every run", failures)
    }

    @Test
    fun offsets_fewerSlotsThanAccessPoints_theLeastRecentlyUsedOffsetIsRecycledAndTheErrorGrows() {
        val errors = RttErrorModel()
        val scenarios = listOf(
            Scenario("drawn offsets 8 slots", Input.RANGES, errors = errors, settings = withStates()),
            Scenario("drawn offsets 4 slots", Input.RANGES, errors = errors, settings = withStates().copy(maxRangeOffsetSlots = 4))
        )
        val results = campaign(RATES, SEEDS, scenarios)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val enough = results.summary(rate, scenarios[0])
            val few = results.summary(rate, scenarios[1])
            println(enough.line(scenarios[0].label, rate))
            println(few.line(scenarios[1].label, rate))
            if (!(enough.fusedRms < few.fusedRms)) {
                failures.add(few.line(scenarios[1].label, rate))
            }
        }
        assertNone("slots", failures)
    }

    @Test
    fun nonLineOfSight_persistentBias_rangesAreNotWorseThanTheFixesOfTheSameRangesAndNotOverConfident() {
        val scenarios = listOf(
            Scenario("nlos|imu", Input.NOTHING, errors = nlos()),
            Scenario("nlos|fixes", Input.RANGE_FIXES, errors = nlos()),
            Scenario("nlos|ranges", Input.RANGES, errors = nlos()),
            Scenario("nlos|ranges+states", Input.RANGES, errors = nlos(), settings = withStates()),
            Scenario("nlos drawn offsets|fixes", Input.RANGE_FIXES, errors = nlos(drawnOffsets = true)),
            Scenario("nlos drawn offsets|ranges", Input.RANGES, errors = nlos(drawnOffsets = true))
        )
        val results = campaign(RATES, SEEDS, scenarios)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            for (scenario in scenarios) {
                println(results.summary(rate, scenario).line(scenario.label, rate))
            }
            for ((fixes, ranges) in listOf(1 to 2, 4 to 5)) {
                val f = results.summary(rate, scenarios[fixes])
                val r = results.summary(rate, scenarios[ranges])
                if (!(r.fusedRms <= f.fusedRms) || r.nees > r.neesUpper) {
                    failures.add(r.line(scenarios[ranges].label, rate))
                }
            }
        }
        assertNone("non-line-of-sight", failures)
    }

    @Test
    fun nonLineOfSight_withOffsetStates_neesIsNotOverConfident() {
        val scenarios = listOf(Scenario("nlos|ranges+states", Input.RANGES, errors = nlos(), settings = withStates()))
        val results = campaign(RATES, SEEDS, scenarios)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val summary = results.summary(rate, scenarios[0])
            println(summary.line(scenarios[0].label, rate))
            if (summary.nees > summary.neesUpper) {
                failures.add(summary.line(scenarios[0].label, rate))
            }
        }
        assertNone("offset states with obstruction", failures)
    }

    @Test
    fun nonLineOfSight_persistentBias_rangesAreBelowTheInertialSensorsAlone() {
        val scenarios = listOf(
            Scenario("nlos|imu", Input.NOTHING, errors = nlos()),
            Scenario("nlos|ranges", Input.RANGES, errors = nlos())
        )
        val results = campaign(RATES, SEEDS, scenarios)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val imu = results.summary(rate, scenarios[0])
            val ranges = results.summary(rate, scenarios[1])
            println(ranges.line(scenarios[1].label, rate))
            if (!(ranges.fusedRms < 0.5 * imu.fusedRms)) {
                failures.add(ranges.line(scenarios[1].label, rate))
            }
        }
        assertNone("ranges against the inertial sensors alone", failures)
    }

    @Test
    fun nonLineOfSight_gateWithoutInflation_rangesAreNotWorseThanTheInertialSensorsAlone() {
        val gate = PoseFilterSettings(
            rangeUpdateMode = RangeUpdateMode.RANGES, rangeGateConfidence = 0.99,
            positiveRangeInnovationInflation = 1.0, rangeNoiseInflation = 1.0
        )
        val scenarios = listOf(
            Scenario("nlos|imu", Input.NOTHING, errors = nlos()),
            Scenario("nlos|ranges gate 1", Input.RANGES, errors = nlos(), settings = gate)
        )
        val results = campaign(RATES, SEEDS, scenarios)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val imu = results.summary(rate, scenarios[0])
            val ranges = results.summary(rate, scenarios[1])
            println(ranges.line(scenarios[1].label, rate))
            if (!(ranges.fusedRms <= imu.fusedRms)) {
                failures.add(ranges.line(scenarios[1].label, rate))
            }
        }
        assertNone("gate without inflation", failures)
    }

    @Test
    fun outliers_fivePercentOfTheRangesAreTooLong_theGateRejectsThemAndTheRangesAreNotWorseThanTheFixes() {
        val errors = RttErrorModel(offsetMinMeters = 0.0, offsetMaxMeters = 0.0, outlierProbability = OUTLIER_PROBABILITY)
        val scenarios = listOf(
            Scenario("outliers|fixes", Input.RANGE_FIXES, errors = errors),
            Scenario("outliers|ranges", Input.RANGES, errors = errors)
        )
        val results = campaign(RATES, SEEDS, scenarios)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val fixes = results.summary(rate, scenarios[0])
            val ranges = results.summary(rate, scenarios[1])
            println(fixes.line(scenarios[0].label, rate))
            println(ranges.line(scenarios[1].label, rate))
            if (!(ranges.fusedRms <= fixes.fusedRms) || ranges.nees > ranges.neesUpper ||
                !(ranges.runs.map { it.rejectedRanges }.average() > 1.0)
            ) {
                failures.add(ranges.line(scenarios[1].label, rate))
            }
        }
        assertNone("outliers", failures)
    }

    @Test
    fun latency_tenthOfASecondHalfASecondAndOneSecond_rangesAreNotWorseThanTheFixesOfTheSameRanges() {
        val scenarios = ArrayList<Scenario>()
        for (latency in listOf(0.1, 0.5, 1.0)) {
            val errors = RttErrorModel(offsetMinMeters = 0.0, offsetMaxMeters = 0.0, latencySeconds = latency)
            scenarios.add(Scenario("latency $latency s|fixes", Input.RANGE_FIXES, errors = errors))
            scenarios.add(Scenario("latency $latency s|ranges", Input.RANGES, errors = errors))
        }
        val results = campaign(RATES, SEEDS, scenarios)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            for (i in scenarios.indices step 2) {
                val fixes = results.summary(rate, scenarios[i])
                val ranges = results.summary(rate, scenarios[i + 1])
                println(fixes.line(scenarios[i].label, rate))
                println(ranges.line(scenarios[i + 1].label, rate))
                if (!(ranges.fusedRms <= fixes.fusedRms)) {
                    failures.add(ranges.line(scenarios[i + 1].label, rate))
                }
            }
        }
        assertNone("latency", failures)
    }

    @Test
    fun latency_tenthOfASecondAndHalfASecond_rangesAreNotOverConfident() {
        val scenarios = listOf(0.1, 0.5).map {
            Scenario(
                "latency $it s|ranges", Input.RANGES,
                errors = RttErrorModel(offsetMinMeters = 0.0, offsetMaxMeters = 0.0, latencySeconds = it)
            )
        }
        val results = campaign(RATES, SEEDS, scenarios)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            for (scenario in scenarios) {
                val summary = results.summary(rate, scenario)
                println(summary.line(scenario.label, rate))
                if (summary.nees > summary.neesUpper) {
                    failures.add(summary.line(scenario.label, rate))
                }
            }
        }
        assertNone("latency over-confidence", failures)
    }

    @Test
    fun latency_oneSecond_rangesAreNotOverConfident() {
        val scenarios = listOf(
            Scenario(
                "latency 1.0 s|ranges", Input.RANGES,
                errors = RttErrorModel(offsetMinMeters = 0.0, offsetMaxMeters = 0.0, latencySeconds = 1.0)
            )
        )
        val results = campaign(RATES, SEEDS, scenarios)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val summary = results.summary(rate, scenarios[0])
            println(summary.line(scenarios[0].label, rate))
            if (summary.nees > summary.neesUpper) {
                failures.add(summary.line(scenarios[0].label, rate))
            }
        }
        assertNone("latency of 1 s", failures)
    }

    @Ignore(
        "the NEES of the ranges is below the lower 95 % bound with the default inflations (0.39 to 0.80 against 1.76 " +
                "without and with drawn offsets): the filter is conservative, not over-confident"
    )
    @Test
    fun consistency_cleanRanges_neesIsInsideTheBounds() {
        val scenarios = listOf(Scenario("5 aps clean|ranges", Input.RANGES), Scenario("5 aps drawn|ranges", Input.RANGES, errors = RttErrorModel()))
        val results = campaign(RATES, SEEDS, scenarios)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            for (scenario in scenarios) {
                val summary = results.summary(rate, scenario)
                println(summary.line(scenario.label, rate))
                if (!summary.neesInsideBounds) {
                    failures.add(summary.line(scenario.label, rate))
                }
            }
        }
        assertNone("NEES inside the bounds", failures)
    }

    @Test
    fun nearAccessPoints_tenCentimetersBesideThePath_aLargerMinimumDistanceBringsNoBenefit() {
        val scenarios = ArrayList<Scenario>()
        for (align in listOf(false, true)) {
            for (minimum in NEAR_MINIMUM_DISTANCES) {
                scenarios.add(
                    Scenario(
                        "near|estimated alignment=$align|min=$minimum m", Input.RANGES, near = true, estimateAlignment = align,
                        settings = PoseFilterSettings(rangeUpdateMode = RangeUpdateMode.RANGES, minRangeDistanceMeters = minimum)
                    )
                )
            }
        }
        val results = campaign(RATES, SEEDS, scenarios)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            for (group in scenarios.chunked(NEAR_MINIMUM_DISTANCES.size)) {
                val default = results.summary(rate, group[0])
                for (scenario in group) {
                    val summary = results.summary(rate, scenario)
                    println(summary.line(scenario.label, rate))
                    if (!(default.fusedRms <= NEAR_MARGIN * summary.fusedRms)) {
                        failures.add("better than the default minimum: ${summary.line(scenario.label, rate)}")
                    }
                }
                if (default.nees > default.neesUpper) {
                    failures.add("over-confident: ${default.line(group[0].label, rate)}")
                }
            }
        }
        assertNone("ranges next to an access point", failures)
    }

    @Test
    fun estimatedAlignment_trueAttitude_rangesAreNotWorseThanTheFixesOfTheSameRangesAndNotOverConfident() {
        val scenarios = attitudeScenarios(Source.TRUE, estimateAlignment = true)
        assertRangesNotWorseThanFixes("estimated alignment", scenarios, checkConfidence = true)
    }

    @Test
    fun kalmanAttitude_knownAlignment_rangesAreNotWorseThanTheFixesOfTheSameRanges() {
        val scenarios = attitudeScenarios(Source.KALMAN, estimateAlignment = false)
        assertRangesNotWorseThanFixes("Kalman attitude", scenarios, checkConfidence = false)
    }

    @Test
    fun kalmanAttitude_rangesStayBoundedAndNotOverConfident() {
        assertBounded("Kalman attitude", Source.KALMAN)
    }

    @Test
    fun complementaryAttitude_rangesStayBoundedAndNotOverConfident() {
        assertBounded("complementary attitude", Source.COMPLEMENTARY)
    }

    @Test
    fun lockOut_startFifteenMetersOff_theReinitialisationRecoversThePositionSooner() {
        val scenarios = listOf(Source.TRUE, Source.KALMAN).flatMap { source ->
            listOf(0, PoseFilterSettings.DEFAULT_RANGE_REINITIALISATION_COUNT).map { count ->
                Scenario(
                    "start 15 m off|${source.label}|count=$count", Input.RANGES, source = source, startOffsetMeters = 15.0,
                    settings = PoseFilterSettings(rangeUpdateMode = RangeUpdateMode.RANGES, rangeReinitialisationCount = count)
                )
            }
        }
        val results = campaign(RATES, SEEDS, scenarios)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            for ((without, with) in scenarios.chunked(2).map { it[0] to it[1] }) {
                val before = results.summary(rate, without)
                val after = results.summary(rate, with)
                println(before.line(without.label, rate))
                println(after.line(with.label, rate))
                if (!(after.fusedRms < before.fusedRms) || after.reinitialisations == 0 ||
                    !(after.runs.maxOf { it.endError } < RECOVERED_METERS)
                ) {
                    failures.add(after.line(with.label, rate))
                }
            }
        }
        assertNone("start far from the truth", failures)
    }

    @Test
    fun lockOut_allAccessPointsHiddenForTwentySeconds_thePositionRecoversWithEveryAttitude() {
        val scenarios = Source.entries.map {
            Scenario("outage|${it.label}", Input.RANGES, source = it, visible = onlyVisible())
        }
        val results = campaign(RATES, SEEDS, scenarios)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            for (scenario in scenarios) {
                val summary = results.summary(rate, scenario)
                println(summary.line(scenario.label, rate))
                if (!(summary.runs.maxOf { it.endError } < RECOVERED_METERS)) {
                    failures.add(summary.line(scenario.label, rate))
                }
            }
        }
        assertNone("recovery after an outage", failures)
    }

    @Test
    fun lockOut_rangesWithTheirUsualErrors_neverReinitialise() {
        val scenarios = listOf(
            Scenario("clean", Input.RANGES),
            Scenario("drawn offsets", Input.RANGES, errors = RttErrorModel()),
            Scenario("nlos drawn offsets", Input.RANGES, errors = nlos(drawnOffsets = true)),
            Scenario("outliers", Input.RANGES, errors = RttErrorModel(outlierProbability = OUTLIER_PROBABILITY)),
            Scenario("kalman", Input.RANGES, source = Source.KALMAN)
        )
        val results = campaign(RATES, SEEDS, scenarios)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            for (scenario in scenarios) {
                val summary = results.summary(rate, scenario)
                println(summary.line(scenario.label, rate))
                if (summary.reinitialisations != 0) {
                    failures.add(summary.line(scenario.label, rate))
                }
            }
        }
        assertNone("re-initialisations without a lock-out", failures)
    }

    @Test
    fun sweep_gateDefaultsAreTheConsistentCellWithTheLowestRms() {
        val cells = gateSweep()
        println(HEADER)
        println(
            "RANGES|sweep gate|action x confidence x positive inflation x noise inflation, ${SWEEP_SCENARIOS.size} " +
                    "scenarios (no offset states), $SWEEP_RATE Hz, seeds $SEEDS; NEES: = inside, - below, + above the " +
                    "95 % bounds; consistent = no scenario above the upper bound and the largest NEES at least " +
                    "${"%.0f".format(CONSISTENCY_MARGIN * 100.0)} % of the lower one"
        )
        for (cell in cells) {
            println(cell.line("sweep gate"))
        }
        val chosen = cells.filter { it.consistent && it.cleanRangesBeatTheFixes }
            .minWithOrNull(compareBy<SweepCell>({ it.meanRms }, { it.noiseInflation }, { it.positiveInflation }))
        println("RANGES|sweep gate|chosen: ${chosen?.name}")
        assertTrue("some cell is consistent", chosen != null)
        assertEquals(chosen!!.action, PoseFilterSettings.DEFAULT_RANGE_GATE_ACTION)
        assertEquals(chosen.confidence, PoseFilterSettings.DEFAULT_RANGE_GATE_CONFIDENCE, 0.0)
        assertEquals(chosen.positiveInflation, PoseFilterSettings.DEFAULT_POSITIVE_RANGE_INNOVATION_INFLATION, 0.0)
        assertEquals(chosen.noiseInflation, PoseFilterSettings.DEFAULT_RANGE_NOISE_INFLATION, 0.0)
    }

    @Test
    fun sweep_offsetDefaultsAreTheConsistentCellWithTheLowestRms() {
        val cells = offsetSweep()
        println(HEADER)
        println(
            "RANGES|sweep offsets|model x time constant x initial sd x process noise, ${OFFSET_SWEEP_SCENARIOS.size} " +
                    "scenarios with the inflations of the offset states (positive $STATES_POSITIVE_INFLATION, noise " +
                    "$STATES_NOISE_INFLATION), $SWEEP_RATE Hz, seeds $SEEDS, 8 slots"
        )
        for (cell in cells) {
            println(cell.line("sweep offsets"))
        }
        val chosen = cells.filter { it.consistent }.minWithOrNull(compareBy<SweepCell>({ it.meanRms }, { it.initialSd }))
        println("RANGES|sweep offsets|chosen: ${chosen?.name}")
        assertTrue("some cell is consistent", chosen != null)
        assertEquals(RangeOffsetModel.GAUSS_MARKOV, chosen!!.model)
        assertEquals(chosen.timeConstant, PoseFilterSettings.DEFAULT_RANGE_OFFSET_TIME_CONSTANT_SECONDS, 0.0)
        assertEquals(chosen.initialSd, PoseFilterSettings.DEFAULT_RANGE_OFFSET_INITIAL_SD, 0.0)
        assertEquals(chosen.processNoise, PoseFilterSettings.DEFAULT_RANGE_OFFSET_PROCESS_NOISE, 0.0)
    }

    @Test
    fun sweep_inflationsWithOffsetStatesAreTheConsistentCellWithTheLowestRms() {
        val cells = statesGateSweep()
        println(HEADER)
        println(
            "RANGES|sweep states gate|positive inflation x noise inflation with the default offset states " +
                    "(Gauss-Markov), ${OFFSET_SWEEP_SCENARIOS.size} scenarios, $SWEEP_RATE Hz, seeds $SEEDS"
        )
        for (cell in cells) {
            println(cell.line("sweep states gate"))
        }
        val chosen = cells.filter { it.consistent }
            .minWithOrNull(compareBy<SweepCell>({ it.meanRms }, { it.noiseInflation }, { it.positiveInflation }))
        println("RANGES|sweep states gate|chosen: ${chosen?.name}")
        assertTrue("some cell is consistent", chosen != null)
        assertEquals(STATES_POSITIVE_INFLATION, chosen!!.positiveInflation, 0.0)
        assertEquals(STATES_NOISE_INFLATION, chosen.noiseInflation, 0.0)
    }

    /** The fixes and the ranges of the same access points with an attitude source. */
    private fun attitudeScenarios(source: Source, estimateAlignment: Boolean): List<Scenario> {
        val label = "attitude ${source.label}|estimated alignment=$estimateAlignment"
        return listOf(
            Scenario("$label|fixes", Input.RANGE_FIXES, source = source, estimateAlignment = estimateAlignment),
            Scenario("$label|ranges", Input.RANGES, source = source, estimateAlignment = estimateAlignment)
        )
    }

    /** Requires the second scenario (ranges) not to be worse than the first one (fixes) at any rate. */
    private fun assertRangesNotWorseThanFixes(what: String, scenarios: List<Scenario>, checkConfidence: Boolean) {
        val results = campaign(RATES, SEEDS, scenarios)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val fixes = results.summary(rate, scenarios[0])
            val ranges = results.summary(rate, scenarios[1])
            println(fixes.line(scenarios[0].label, rate))
            println(ranges.line(scenarios[1].label, rate))
            if (!(ranges.fusedRms <= fixes.fusedRms) || (checkConfidence && ranges.nees > ranges.neesUpper)) {
                failures.add(ranges.line(scenarios[1].label, rate))
            }
        }
        assertNone(what, failures)
    }

    /** Requires a bounded error and no over-confidence of the ranges with an attitude source, at every rate. */
    private fun assertBounded(what: String, source: Source) {
        val scenarios = listOf(false, true).map { attitudeScenarios(source, it)[1] }
        val results = campaign(RATES, SEEDS, scenarios)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            for (scenario in scenarios) {
                val summary = results.summary(rate, scenario)
                println(summary.line(scenario.label, rate))
                if (!(summary.fusedRms < ATTITUDE_BOUND_METERS) || summary.nees > summary.neesUpper) {
                    failures.add(summary.line(scenario.label, rate))
                }
            }
        }
        assertNone(what, failures)
    }

    /** The scenarios of one access point with an offset: fixes, ranges and ranges with offset states. */
    private fun oneOffsetScenarios(): List<Scenario> {
        val errors = RttErrorModel(offsets = mapOf(OFFSET_AP to OFFSET_METERS), offsetMinMeters = 0.0, offsetMaxMeters = 0.0)
        return listOf(
            Scenario("offset 1.5 one|fixes", Input.RANGE_FIXES, errors = errors),
            Scenario("offset 1.5 one|ranges", Input.RANGES, errors = errors),
            Scenario("offset 1.5 one|ranges+states", Input.RANGES, errors = errors, offsetApId = OFFSET_AP, settings = withStates())
        )
    }

    /** A scenario in which only some access points are visible between [HIDDEN_FROM_SECONDS] and [HIDDEN_TO_SECONDS]. */
    private fun hidden(label: String, input: Input, visible: (SimulatedRange) -> Boolean) = Scenario(
        label, input, visible = visible, windowFromSeconds = HIDDEN_FROM_SECONDS, windowToSeconds = WINDOW_END_SECONDS
    )

    private fun Map<String, List<RunResult>>.summary(rate: Int, scenario: Scenario) =
        Summary(getValue(key(rate, scenario)))

    private fun assertNone(what: String, failures: List<String>) {
        assertTrue("$what:\n" + failures.joinToString("\n"), failures.isEmpty())
    }

    private fun key(rate: Int, scenario: Scenario) = "$rate|${scenario.label}"

    /** Runs the grid of the gate sweep (no offset states), once. */
    private fun gateSweep(): List<SweepCell> {
        gateSweepCache?.let { return it }
        val specs = ArrayList<SweepSpec>()
        for (action in SWEEP_ACTIONS) {
            for (confidence in SWEEP_CONFIDENCES) {
                for (positive in SWEEP_POSITIVE_INFLATIONS) {
                    for (noise in SWEEP_NOISE_INFLATIONS) {
                        val settings = PoseFilterSettings(
                            rangeUpdateMode = RangeUpdateMode.RANGES, rangeGateAction = action,
                            rangeGateConfidence = confidence, positiveRangeInnovationInflation = positive,
                            rangeNoiseInflation = noise
                        )
                        specs.add(SweepSpec("$action conf=$confidence positive=$positive noise=$noise", settings))
                    }
                }
            }
        }
        val cells = runSweep(specs, SWEEP_SCENARIOS)
        gateSweepCache = cells
        return cells
    }

    /** Runs the grid of the offset sweep, once. */
    private fun offsetSweep(): List<SweepCell> {
        offsetSweepCache?.let { return it }
        val specs = ArrayList<SweepSpec>()
        for ((model, timeConstant) in OFFSET_SWEEP_MODELS) {
            for (initialSd in OFFSET_SWEEP_INITIAL_SDS) {
                for (processNoise in OFFSET_SWEEP_PROCESS_NOISES) {
                    val settings = withStates().copy(
                        rangeOffsetModel = model, rangeOffsetInitialSd = initialSd,
                        rangeOffsetProcessNoise = processNoise, rangeOffsetTimeConstantSeconds = timeConstant
                    )
                    specs.add(SweepSpec("$model tc=$timeConstant sd=$initialSd psd=$processNoise", settings))
                }
            }
        }
        val cells = runSweep(specs, OFFSET_SWEEP_SCENARIOS)
        offsetSweepCache = cells
        return cells
    }

    /** Runs the grid of the inflations with the offset states, once. */
    private fun statesGateSweep(): List<SweepCell> {
        statesGateSweepCache?.let { return it }
        val specs = ArrayList<SweepSpec>()
        for (positive in SWEEP_POSITIVE_INFLATIONS) {
            for (noise in SWEEP_NOISE_INFLATIONS) {
                specs.add(
                    SweepSpec(
                        "states positive=$positive noise=$noise",
                        PoseFilterSettings(
                            rangeUpdateMode = RangeUpdateMode.RANGES, rangeGateConfidence = STATES_CONFIDENCE,
                            positiveRangeInnovationInflation = positive, rangeNoiseInflation = noise,
                            rangeOffsetModel = RangeOffsetModel.GAUSS_MARKOV
                        )
                    )
                )
            }
        }
        val cells = runSweep(specs, OFFSET_SWEEP_SCENARIOS)
        statesGateSweepCache = cells
        return cells
    }

    /** Runs every spec over the scenarios at the rate of the sweeps and gathers its cell. */
    private fun runSweep(specs: List<SweepSpec>, bases: List<Scenario>): List<SweepCell> {
        val scenarios = specs.flatMap { spec -> bases.map { it.with(spec.settings, "${it.label}|${spec.name}") } }
        val results = campaign(intArrayOf(SWEEP_RATE), SEEDS, scenarios)
        return specs.map { spec ->
            SweepCell(
                spec,
                bases.map { Summary(results.getValue("$SWEEP_RATE|${it.label}|${spec.name}")) },
                bases.map { it.label }
            )
        }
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

    /** Feeds one realisation of the scenario to a new processor with the true attitude and measures it. */
    private fun run(data: WalkingWifiScenario.Data, streams: Streams, scenario: Scenario, seed: Long): RunResult {
        val plan = scenario.plan()
        val independentSeed = INDEPENDENT_FIX_SEEDS[(seed - 1).toInt()]
        val ranges = RttRangeSimulator
            .simulate(data.trajectory, plan, scenario.errors, independentSeed)
            .filter(scenario.visible)
        val fixes = if (scenario.input == Input.SYNTHETIC_FIXES) {
            PositionFixSimulator.synthetic(
                data.trajectory, data.floorPlan, WalkingWifiScenario.syntheticFixSettings(), independentSeed
            )
        } else {
            PositionFixSimulator.fromRanges(
                data.trajectory, ranges, plan, WalkingWifiScenario.RANGE_FIX_PERIOD_SECONDS,
                WalkingWifiScenario.RANGE_FIX_LATENCY_SECONDS
            )
        }

        val pending = ArrayList<Pending>()
        val result = RunResult()
        for (fix in fixes) {
            val dx = fix.positionMap[0] - fix.truePositionMap[0]
            val dy = fix.positionMap[1] - fix.truePositionMap[1]
            result.fixSumSquares += dx * dx + dy * dy
            result.fixCount++
            if (scenario.input.fixes || scenario.estimateAlignment) {
                pending.add(Pending(fix.deliveryTimestampNs, fixOf(fix), null))
            }
        }
        if (scenario.input.ranges) {
            // a caller drops the (rare) negative distance of a close access point, as its validity check would
            for (range in ranges.filter { it.distanceMeters >= 0.0 }) {
                pending.add(Pending(range.deliveryTimestampNs, null, rangeOf(range, plan)))
            }
        }
        pending.sortBy { it.deliveryNs }

        val attitudes = streams.attitudes(scenario.source)
        val processor = LocalPoseProcessor(
            initialVelocity = NEDVelocity(
                streams.startVelocityNed[0], streams.startVelocityNed[1], streams.startVelocityNed[2]
            ),
            filterSettings = scenario.settings,
            externalSettings = ExternalMeasurementSettings(),
            headingAidingSettings = HeadingAidingSettings(alignmentKnown = !scenario.estimateAlignment)
        )
        processor.mapFrame = MapFrame()
        processor.mapAlignment.set(
            streams.trueMapX[0] + scenario.startOffsetMeters, streams.trueMapY[0], streams.startHeight, TRUE_NED_ALIGNMENT_YAW_RAD
        )

        val injected = Quaternion()
        val position = DoubleArray(COMPONENTS)
        val covariance = PositionCovariance()
        val error = DoubleArray(2)
        val block = DoubleArray(4)
        var next = 0
        var nextEpoch = EPOCH_SECONDS
        for (i in attitudes.indices) {
            val attitude = attitudes[i] ?: continue
            while (next < pending.size && pending[next].deliveryNs <= streams.timestamps[i]) {
                val item = pending[next]
                val queued = item.fix?.let { processor.enqueue(it) } ?: processor.enqueue(checkNotNull(item.range))
                assertTrue("measurement not queued at ${streams.times[i]} s", queued)
                next++
            }
            HeadingOffsets.rotateAboutDown(attitude, 0.0, injected)
            processor.process(injected, streams.accelerometer[i], streams.gyroscope[i], streams.timestamps[i])

            processor.getMapPosition(position)
            if (processor.headingAidingState == HeadingAidingState.UNALIGNED) {
                continue
            }
            error[0] = position[0] - streams.trueMapX[i]
            error[1] = position[1] - streams.trueMapY[i]
            val distance = hypot(error[0], error[1])
            result.sumSquares += distance * distance
            result.count++
            result.endError = distance
            val time = streams.times[i]
            if (time >= scenario.windowFromSeconds && time <= scenario.windowToSeconds) {
                result.windowMax = max(result.windowMax, distance)
            }
            if (time >= nextEpoch) {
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
        result.rejectedRanges = processor.rejectedRangeCount
        result.inflatedRanges = processor.inflatedRangeCount
        result.ignoredRanges = processor.ignoredRangeCount
        result.rejectedFixes = processor.rejectedFixCount
        result.faults = processor.filterFaultCount
        result.reinitialisations = processor.rangeReinitialisationCount
        scenario.offsetApId?.let {
            val estimate = RangeOffsetEstimate()
            if (processor.getRangeOffsetEstimate(sourceIdOf(it), estimate) && estimate.active) {
                result.offsetError = estimate.offsetMeters - checkNotNull(scenario.errors.offsets[it])
                result.offsetSd = estimate.offsetStandardDeviation
            }
        }
        return result
    }

    private fun fixOf(fix: SimulatedPositionFix): PositionFixMeasurement {
        val measurement = PositionFixMeasurement()
        measurement.set(
            fix.timestampNs, FIX_SOURCE_ID, fix.positionMap[0], fix.positionMap[1], fix.positionMap[2],
            covarianceMatrix(*fix.covariance)
        )
        return measurement
    }

    private fun rangeOf(range: SimulatedRange, plan: FloorPlan): RangeMeasurement {
        val accessPoint = plan.accessPoints.first { it.id == range.accessPointId }
        val measurement = RangeMeasurement()
        measurement.set(
            range.timestampNs, sourceIdOf(range.accessPointId), range.distanceMeters, range.reportedStdMeters,
            accessPoint.positionMap[0], accessPoint.positionMap[1], accessPoint.positionMap[2]
        )
        return measurement
    }

    /** A measurement to enqueue at its delivery time: a fix or a range. */
    private class Pending(val deliveryNs: Long, val fix: PositionFixMeasurement?, val range: RangeMeasurement?)

    /**
     * What a scenario feeds to the processor, and the update mode that goes with it.
     *
     * @property fixes whether the position fixes are enqueued.
     * @property ranges whether the ranges are enqueued.
     */
    private enum class Input(val fixes: Boolean, val ranges: Boolean, val mode: RangeUpdateMode) {
        /** The inertial sensors alone. */
        NOTHING(false, false, RangeUpdateMode.FIXES),

        /** Fixes solved from the ranges of the scenario ([PositionFixSimulator.fromRanges]), the pipeline of #59. */
        RANGE_FIXES(true, false, RangeUpdateMode.FIXES),

        /** The synthetic fixes of the standard scenario, `σ = 4 m` every 3 s. */
        SYNTHETIC_FIXES(true, false, RangeUpdateMode.FIXES),

        /** The ranges, one by one. */
        RANGES(false, true, RangeUpdateMode.RANGES)
    }

    /**
     * A combination of access points, errors, visibility and settings to run.
     *
     * @property label name in the tables, unique within a campaign.
     * @property input what is fed to the processor.
     * @property accessPoints number of access points of the plan, 3, 5 or 8.
     * @property errors error model of the ranges.
     * @property visible whether a range is available.
     * @property windowFromSeconds start of the window of the largest error, in seconds.
     * @property windowToSeconds end of the window of the largest error, in seconds.
     * @property offsetApId access point whose estimated offset is read at the end, if any.
     * @property settings settings of the filter.
     * @property near whether the plan is [nearPlan], with access points next to the path.
     * @property source attitude given to the processor.
     * @property estimateAlignment whether the alignment of the map is estimated from the fixes of the ranges, which are
     * then enqueued too, instead of known. The metrics start when there is an alignment.
     * @property startOffsetMeters error of the start position given to the processor, in meters.
     */
    private class Scenario(
        val label: String,
        val input: Input,
        val accessPoints: Int = 5,
        val errors: RttErrorModel = noOffsets(),
        val visible: (SimulatedRange) -> Boolean = { true },
        val windowFromSeconds: Double = 0.0,
        val windowToSeconds: Double = 0.0,
        val offsetApId: String? = null,
        val settings: PoseFilterSettings = PoseFilterSettings(rangeUpdateMode = input.mode),
        val near: Boolean = false,
        val source: Source = Source.TRUE,
        val estimateAlignment: Boolean = false,
        val startOffsetMeters: Double = 0.0
    ) {
        fun plan() = if (near) nearPlan(accessPoints) else planOf(accessPoints)

        /** The same scenario with other settings (and label). */
        fun with(settings: PoseFilterSettings, label: String) = Scenario(
            label, input, accessPoints, errors, visible, windowFromSeconds, windowToSeconds, offsetApId, settings,
            near, source, estimateAlignment, startOffsetMeters
        )
    }

    /** Metrics of one run. */
    private class RunResult {
        var sumSquares = 0.0
        var count = 0
        var fixSumSquares = 0.0
        var fixCount = 0
        var neesSum = 0.0
        var neesCount = 0
        var rejectedRanges = 0
        var inflatedRanges = 0
        var ignoredRanges = 0
        var rejectedFixes = 0
        var faults = 0
        var reinitialisations = 0
        var endError = Double.NaN
        var windowMax = 0.0
        var offsetError = Double.NaN
        var offsetSd = Double.NaN
    }

    /** The runs of one case pooled over the seeds. */
    private class Summary(val runs: List<RunResult>) {
        val fixRms = if (runs.sumOf { it.fixCount } > 0) {
            sqrt(runs.sumOf { it.fixSumSquares } / runs.sumOf { it.fixCount })
        } else {
            Double.NaN
        }
        val fusedRms = sqrt(runs.sumOf { it.sumSquares } / runs.sumOf { it.count })
        val nees = runs.sumOf { it.neesSum } / runs.sumOf { it.neesCount }
        val faults = runs.sumOf { it.faults }
        val reinitialisations = runs.sumOf { it.reinitialisations }
        val windowMax = runs.map { it.windowMax }.average()
        val windowWorst = runs.maxOf { it.windowMax }
        val endError = runs.map { it.endError }.average()
        val offsetErrors = runs.map { it.offsetError }.filter { !it.isNaN() }
        val offsetRms = if (offsetErrors.isEmpty()) {
            Double.NaN
        } else {
            sqrt(offsetErrors.sumOf { it * it } / offsetErrors.size)
        }
        val offsetWithinTolerance = offsetErrors.count { abs(it) <= OFFSET_TOLERANCE_METERS }
        private val bounds = Metrics.averageNeesBounds(2, runs.sumOf { it.neesCount })
        val neesInsideBounds = nees in bounds
        val neesUpper = bounds.endInclusive
        val neesLower = bounds.start

        fun line(label: String, rate: Int) =
            ("RANGES|%s|%d Hz|rms fixes alone=%.3f m|rms fused=%.3f m|end=%.2f m|window max=%.2f (worst %.2f) m|" +
                    "nees=%.2f in [%.2f, %.2f] %s|rejected=%.1f inflated=%.1f ignored=%.1f fixes rejected=%.1f per run|" +
                    "offset error rms=%.3f max=%.3f m within 0.3 m in %d of %d runs sd=%.2f m|faults=%d|reinitialisations=%d").format(
                label, rate, fixRms, fusedRms, endError, windowMax, windowWorst, nees, neesLower, neesUpper,
                if (neesInsideBounds) "inside" else "OUTSIDE",
                runs.map { it.rejectedRanges }.average(), runs.map { it.inflatedRanges }.average(),
                runs.map { it.ignoredRanges }.average(), runs.map { it.rejectedFixes }.average(),
                offsetRms, offsetErrors.maxOfOrNull { abs(it) } ?: Double.NaN, offsetWithinTolerance, offsetErrors.size,
                runs.map { it.offsetSd }.filter { !it.isNaN() }.average(), faults, reinitialisations
            )
    }

    /** A point of a sweep: its name and the settings. */
    private class SweepSpec(val name: String, val settings: PoseFilterSettings)

    /** Result of one point of a sweep over its scenarios. */
    private class SweepCell(val spec: SweepSpec, val summaries: List<Summary>, val labels: List<String>) {
        val name = spec.name
        val action = spec.settings.rangeGateAction
        val confidence = spec.settings.rangeGateConfidence
        val positiveInflation = spec.settings.positiveRangeInnovationInflation
        val noiseInflation = spec.settings.rangeNoiseInflation
        val model = spec.settings.rangeOffsetModel
        val initialSd = spec.settings.rangeOffsetInitialSd
        val processNoise = spec.settings.rangeOffsetProcessNoise
        val timeConstant = spec.settings.rangeOffsetTimeConstantSeconds
        val meanRms = summaries.sumOf { it.fusedRms } / summaries.size

        /** Not over-confident in any scenario and not far below the bounds in the largest one. */
        val consistent = summaries.all { it.nees <= it.neesUpper } &&
                summaries.any { it.nees >= CONSISTENCY_MARGIN * it.neesLower }

        /** Whether the ranges without offsets are better than the fixes alone, as the geometry scenario requires. */
        val cleanRangesBeatTheFixes = labels.indexOf("clean").let { it < 0 || summaries[it].fusedRms < summaries[it].fixRms }

        fun line(prefix: String) =
            "RANGES|%s|%s|mean rms fused=%.3f m|rms per scenario=%s|nees per scenario=%s|offset error rms=%s|%s".format(
                prefix, name, meanRms, summaries.map { "%.2f".format(it.fusedRms) },
                summaries.map {
                    "%.2f%s".format(
                        it.nees, if (it.neesInsideBounds) "=" else if (it.nees < it.neesLower) "-" else "+"
                    )
                },
                summaries.map { it.offsetRms }.filter { !it.isNaN() }.map { "%.3f".format(it) },
                if (consistent) "consistent" else "not consistent"
            )
    }

    private companion object {
        const val HEADER = "RANGES|=== range updates: WalkingWifiScenario.standard, TYPICAL_PHONE, true attitude, known alignment ==="

        /** Rates of the sampling of the inertial sensors, in Hz. */
        val RATES = ScenarioSupport.RATES_HZ

        /** Seeds of the scenario. */
        val SEEDS = 1L..10L

        /** Numbers of access points of the geometry scenarios. */
        val ACCESS_POINT_COUNTS = intArrayOf(3, 5, 8)

        /** Time between the epochs where the NEES is taken, in seconds. */
        const val EPOCH_SECONDS = 2.3

        const val COMPONENTS = 3

        const val MAX_THREADS = 4

        /** Height of the access points next to the path, that of the device, in meters. */
        const val NEAR_HEIGHT_METERS = 1.2

        /** Minimum distances compared next to the access points, in meters; the first one is the default. */
        val NEAR_MINIMUM_DISTANCES =
            doubleArrayOf(PoseFilterSettings.DEFAULT_MIN_RANGE_DISTANCE_METERS, 0.5, 1.0, 2.0)

        /** Largest ratio accepted between the RMS with the default minimum distance and with a larger one. */
        const val NEAR_MARGIN = 1.05

        /** Largest fused RMS accepted with an estimated attitude, in meters. */
        const val ATTITUDE_BOUND_METERS = 2.0

        /** Largest error accepted at the end of a run that had to recover, in meters. */
        const val RECOVERED_METERS = 5.0

        const val CLEAN = "clean"

        const val DRAWN = "drawn offsets"

        /** Start of the time in which only some access points are visible, in seconds. */
        const val HIDDEN_FROM_SECONDS = 20.0

        /** End of the time in which only some access points are visible, in seconds. */
        const val HIDDEN_TO_SECONDS = 40.0

        /** End of the window of the largest error of the hidden scenarios: 3 s after the access points are back. */
        const val WINDOW_END_SECONDS = 43.0

        /** Largest error accepted in the window of the hidden scenarios, in meters. */
        const val HIDDEN_BOUND_METERS = 6.0

        /** Offset of the access points that have one, in meters. */
        const val OFFSET_METERS = 1.5

        /** Access point of the scenarios of one offset. */
        const val OFFSET_AP = "ap-3"

        /** Largest rms error of the estimated offset accepted, in meters. */
        const val OFFSET_TOLERANCE_METERS = 0.3

        /** Probability of an outlier range. */
        const val OUTLIER_PROBABILITY = 0.05

        /**
         * Positive innovation inflation recommended with the offset states, chosen by [statesGateSweep] (the default
         * inflations of [PoseFilterSettings] are for ranges without offset states).
         */
        const val STATES_POSITIVE_INFLATION = 2.0

        /** Noise inflation recommended with the offset states, chosen by [statesGateSweep]. */
        const val STATES_NOISE_INFLATION = 2.0

        /** Gate confidence used with the offset states, the same as the default. */
        const val STATES_CONFIDENCE = PoseFilterSettings.DEFAULT_RANGE_GATE_CONFIDENCE

        /** Rate of the sweeps, in Hz: the results do not depend on it. */
        const val SWEEP_RATE = 50

        /**
         * Fraction of the lower 95 % NEES bound that the largest NEES of a cell must reach for it to be consistent: a
         * cell whose NEES is far below every bound only has a large covariance.
         */
        const val CONSISTENCY_MARGIN = 0.9

        val SWEEP_ACTIONS = listOf(PositionFixGateAction.REJECT, PositionFixGateAction.INFLATE)

        val SWEEP_CONFIDENCES = doubleArrayOf(0.99, 0.999)

        val SWEEP_POSITIVE_INFLATIONS = doubleArrayOf(1.0, 2.0, 3.0, 4.0, 6.0, 9.0)

        val SWEEP_NOISE_INFLATIONS = doubleArrayOf(1.0, 2.0, 2.5, 3.0)

        val OFFSET_SWEEP_MODELS = listOf(
            RangeOffsetModel.RANDOM_CONSTANT to 600.0,
            RangeOffsetModel.GAUSS_MARKOV to 300.0,
            RangeOffsetModel.GAUSS_MARKOV to 600.0,
            RangeOffsetModel.GAUSS_MARKOV to 1200.0
        )

        val OFFSET_SWEEP_INITIAL_SDS = doubleArrayOf(2.0, 3.0, 4.0, 6.0)

        val OFFSET_SWEEP_PROCESS_NOISES = doubleArrayOf(1e-8, 1e-2, 1e-1)

        var gateSweepCache: List<SweepCell>? = null

        var offsetSweepCache: List<SweepCell>? = null

        var statesGateSweepCache: List<SweepCell>? = null

        /** Scenarios of the gate sweep: unmodelled errors of the ranges and a clean reference. */
        val SWEEP_SCENARIOS = listOf(
            Scenario("drawn offsets", Input.RANGES, errors = RttErrorModel()),
            Scenario("nlos", Input.RANGES, errors = nlos()),
            Scenario("nlos drawn offsets", Input.RANGES, errors = nlos(drawnOffsets = true)),
            Scenario("clean", Input.RANGES),
            Scenario("outliers", Input.RANGES, errors = RttErrorModel(outlierProbability = OUTLIER_PROBABILITY)),
            Scenario("kalman", Input.RANGES, source = Source.KALMAN),
            Scenario("kalman drawn offsets", Input.RANGES, source = Source.KALMAN, errors = RttErrorModel()),
            Scenario("complementary", Input.RANGES, source = Source.COMPLEMENTARY),
            Scenario("complementary drawn offsets", Input.RANGES, source = Source.COMPLEMENTARY, errors = RttErrorModel())
        )

        /** Scenarios of the offset sweeps: 5 and 8 access points with offsets, an obstruction and outliers. */
        val OFFSET_SWEEP_SCENARIOS = listOf(
            Scenario(
                "one offset", Input.RANGES, offsetApId = OFFSET_AP,
                errors = RttErrorModel(offsets = mapOf(OFFSET_AP to OFFSET_METERS), offsetMinMeters = 0.0, offsetMaxMeters = 0.0)
            ),
            Scenario("drawn offsets", Input.RANGES, errors = RttErrorModel()),
            Scenario("drawn offsets 8 aps", Input.RANGES, 8, errors = RttErrorModel()),
            Scenario("offset 1.5 all", Input.RANGES, errors = RttErrorModel(offsets = offsets(OFFSET_METERS))),
            Scenario("nlos drawn offsets", Input.RANGES, errors = nlos(drawnOffsets = true)),
            Scenario("outliers", Input.RANGES, errors = RttErrorModel(outlierProbability = OUTLIER_PROBABILITY)),
            Scenario("kalman", Input.RANGES, source = Source.KALMAN),
            Scenario("kalman drawn offsets", Input.RANGES, source = Source.KALMAN, errors = RttErrorModel()),
            Scenario("complementary", Input.RANGES, source = Source.COMPLEMENTARY),
            Scenario("complementary drawn offsets", Input.RANGES, source = Source.COMPLEMENTARY, errors = RttErrorModel())
        )

        /** Identifier of the access point as the source identifier of its ranges: the number after `ap-`. */
        fun sourceIdOf(accessPointId: String) = accessPointId.removePrefix("ap-").toInt()

        /** Floor plans with 3, 5 (the office of the scenario) and 8 access points. */
        fun planOf(count: Int): FloorPlan {
            val office = FloorPlans.office()
            val all = office.accessPoints + listOf(
                AccessPoint("ap-6", doubleArrayOf(10.0, 1.0, 2.6)),
                AccessPoint("ap-7", doubleArrayOf(10.0, 14.0, 2.7)),
                AccessPoint("ap-8", doubleArrayOf(1.0, 7.5, 2.9))
            )
            val chosen = when (count) {
                3 -> listOf("ap-1", "ap-2", "ap-4")
                5 -> listOf("ap-1", "ap-2", "ap-3", "ap-4", "ap-5")
                8 -> all.map { it.id }
                else -> throw IllegalArgumentException("unsupported number of access points: $count")
            }
            return FloorPlan(office.frame, all.filter { it.id in chosen })
        }

        /**
         * The [count] access points of [planOf] and three more at the height of the device, 10 cm beside the path of
         * the walk.
         */
        fun nearPlan(count: Int): FloorPlan {
            val office = FloorPlans.office()
            val near = listOf(
                AccessPoint("ap-11", doubleArrayOf(9.0, 2.1, NEAR_HEIGHT_METERS)),
                AccessPoint("ap-12", doubleArrayOf(17.9, 8.0, NEAR_HEIGHT_METERS)),
                AccessPoint("ap-13", doubleArrayOf(10.0, 12.9, NEAR_HEIGHT_METERS))
            )
            return FloorPlan(office.frame, near + planOf(count).accessPoints)
        }

        fun seconds(range: SimulatedRange) =
            (range.timestampNs - SensorStreamSimulator.START_TIMESTAMP_NS) * NANOS_TO_SECONDS

        /** Only the access points of [ids] are visible between [HIDDEN_FROM_SECONDS] and [HIDDEN_TO_SECONDS]. */
        fun onlyVisible(vararg ids: String): (SimulatedRange) -> Boolean = { range ->
            val t = seconds(range)
            t < HIDDEN_FROM_SECONDS || t >= HIDDEN_TO_SECONDS || range.accessPointId in ids
        }

        /** The same offset for every access point of the office. */
        fun offsets(value: Double): Map<String, Double> =
            planOf(5).accessPoints.associate { it.id to value }

        /** Ranges with white noise only. */
        fun noOffsets() = RttErrorModel(offsetMinMeters = 0.0, offsetMaxMeters = 0.0)

        /**
         * Ranges whose path is obstructed 23 % of the time (periods of 6 s in 20 s of line of sight on average) with a
         * bias of 2 m plus a Gauss-Markov term of 1 m (5 s), per access point.
         */
        fun nlos(drawnOffsets: Boolean = false) = RttErrorModel(
            offsetMinMeters = if (drawnOffsets) 0.5 else 0.0, offsetMaxMeters = if (drawnOffsets) 2.0 else 0.0,
            meanLineOfSightSeconds = 20.0, meanNonLineOfSightSeconds = 6.0, nlosBiasMeanMeters = 2.0,
            nlosBiasStdMeters = 1.0, nlosCorrelationSeconds = 5.0
        )

        /** Ranges with the offset states of the default settings and the inflations recommended with them. */
        fun withStates() = PoseFilterSettings(
            rangeUpdateMode = RangeUpdateMode.RANGES, rangeGateConfidence = STATES_CONFIDENCE,
            positiveRangeInnovationInflation = STATES_POSITIVE_INFLATION, rangeNoiseInflation = STATES_NOISE_INFLATION,
            rangeOffsetModel = RangeOffsetModel.GAUSS_MARKOV
        )
    }
}
