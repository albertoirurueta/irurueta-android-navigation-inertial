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
import com.irurueta.android.navigation.inertial.processors.external.covarianceMatrix
import com.irurueta.android.navigation.inertial.processors.pose.FloorConstraintState
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.processors.pose.RangeUpdateMode
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionFrame
import com.irurueta.android.navigation.inertial.simulation.FloorPlans
import com.irurueta.android.navigation.inertial.simulation.HeadingOffsets
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.Metrics
import com.irurueta.android.navigation.inertial.simulation.PositionFixSimulator
import com.irurueta.android.navigation.inertial.simulation.PressureErrorModel
import com.irurueta.android.navigation.inertial.simulation.PressureSimulator
import com.irurueta.android.navigation.inertial.simulation.RttRangeSimulator
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.SimulatedPositionFix
import com.irurueta.android.navigation.inertial.simulation.SimulatedRange
import com.irurueta.android.navigation.inertial.simulation.Trajectory
import com.irurueta.android.navigation.inertial.simulation.TruthState
import com.irurueta.android.navigation.inertial.simulation.WalkSegment
import com.irurueta.android.navigation.inertial.simulation.WalkingTrajectory
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.FIX_SOURCE_ID
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.INDEPENDENT_FIX_SEEDS
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Source
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Streams
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.TRUE_NED_ALIGNMENT_YAW_RAD
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.NEDVelocity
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
 * The floor (constant height) constraint of #61 on the walking scenarios of #56: a
 * [LocalPoseProcessor] with the known alignment of the map receives the simulated inertial samples
 * ([TYPICAL_PHONE][ImuErrorModel.TYPICAL_PHONE], 50, 200 and 500 Hz, seeds 1 to 10) with and
 * without [PoseFilterSettings.floorConstraintEnabled], alone or with the synthetic fixes of
 * `σ = 4 m` of [WalkingWifiScenario] or its five RTT ranges, and with the true or the Kalman
 * attitude.
 *
 * ## Tracks
 *
 * - **Flat**: [WalkingWifiScenario.trajectory], 60 s on one floor (device between 1.20 and 1.24 m).
 * - **Stairs**: 6 m, then 3 m of rise over 5 m of run (a flight of stairs at the cruise speed of
 *   1.4 m/s: 3.6 s, a mean vertical speed of 0.84 m/s), then the walk continues on the new floor.
 * - **Ramp**: 1 m of rise over 12 m of run (8 %), a mean vertical speed of 0.117 m/s.
 * - **Lift**: the walker stops 16 s and the device rises 3 m between 8 and 12 s at up to 1 m/s
 *   with 1 s ramps ([LiftTrajectory], constant vertical velocity while it is at rest).
 *
 * ## Metrics
 *
 * - **Vertical RMS** and **horizontal RMS**: of the height and of the horizontal distance to the
 *   truth at every sample of the run, pooled over the seeds.
 * - **Post climb**: the largest height error from 3 s after the end of the climb to the end of the
 *   run, averaged over the seeds, and the worst of them.
 * - **NEES of the height**: `e² / σ²` of the height against the vertical variance of the MAP
 *   covariance, every [EPOCH_SECONDS] seconds, averaged. Bounds [Metrics.averageNeesBounds] for 1
 *   degree of freedom (indicative: the values of one run are correlated).
 * - **Latency** and **false suspensions** of the automatic floor change detection: the time from
 *   the start of the climb (rise above 0.1 m) to the first transition to
 *   [FloorConstraintState.SUSPENDED], and the transitions outside of the climb.
 *
 * Every figure is printed with the prefix `FLOOR|`. Nothing is tuned to make a figure pass: what
 * does not hold is an `@Ignore`d test that asserts the correct behaviour. Simulation only: none of
 * it has been measured on a device.
 *
 * ## What the scenarios found
 *
 * - On the flat track the constraint holds the height (vertical RMS 0.018 m against 2.65 m without
 *   it, inertial only; 0.018 m against 1.28 m with fixes).
 * - The gain of the vertical updates is restricted to the down velocity and the down position
 *   (consider-state treatment of the tilt, the biases, the horizontal states and the heading). With
 *   the gain of the full covariance the constraint made the horizontal error 4 to 4.6 times larger
 *   (17.2 m against 4.0 m, inertial only, true attitude), because the unmodelled bounce of the hand
 *   was read as tilt and bias error. With the restricted gain it is 3.999 / 3.912 / 3.907 m
 *   against 3.998 / 3.912 / 3.906 m without the constraint at 50 / 200 / 500 Hz. With ranges it is
 *   still 29% worse (1.37 against 1.06 m).
 * - On stairs the automatic suspension triggers 0.44 s after the first 0.1 m of rise. The detector
 *   watches the inertial motion without the corrections of the constraint, and those corrections
 *   are given back when it suspends, so the error afterwards is at most 0.074 m inertial only and
 *   0.154 m with fixes (9.1 m without the constraint). The ramp (1 m) leaves 0.38 to 0.42 m.
 * - A height reported by the caller is always taken: at most 0.030 m after stairs, ramp and lift.
 *   Without it the lift fails (3.1 m), because the walker is at rest and the zero updates hold the
 *   height while it moves.
 * - A velocity threshold of 0.2 m/s is better in the sweep (ramp 0.085 m), but with fixes one run of
 *   the stairs then ends 4 m off, so the default stays at 0.3 m/s.
 * - The Kalman attitude at 50 Hz diverges in some runs (horizontal error of tens of meters); its
 *   tilt error looks like a climb and causes false suspensions (vertical RMS 0.57 m with ranges).
 * - A barometer detector detects the stairs after 1.0 s and the lift after 1.1 s without false
 *   suspensions with noise only, but a door or ventilation step of 0.1 hPa suspends it twice per
 *   run and a drift of 5 hPa/h suspends it on the flat track.
 */
@RunWith(RobolectricTestRunner::class)
class FloorConstraintScenariosTest {

    @Test
    fun flatWalking_inertialOnlyTrueAttitude_constraintBringsVerticalRmsBelowThirtyCentimetres() {
        val cases = listOf(
            Case("flat imu true|off", Track.FLAT, constraint = false),
            Case("flat imu true|on", Track.FLAT)
        )
        val results = campaign(RATES, SEEDS, cases)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val off = results.summary(rate, cases[0])
            val on = results.summary(rate, cases[1])
            println(off.line(cases[0].label, rate))
            println(on.line(cases[1].label, rate))
            if (!(on.verticalRms < MAX_VERTICAL_RMS_METERS) || on.faults != 0) {
                failures.add(on.line(cases[1].label, rate))
            }
        }
        assertNone("vertical RMS with the constraint", failures)
    }

    @Test
    fun flatWalking_inertialOnlyTrueAttitude_horizontalErrorIsNotWorseWithTheConstraint() {
        val cases = listOf(
            Case("flat imu true|off", Track.FLAT, constraint = false),
            Case("flat imu true|on", Track.FLAT)
        )
        val results = campaign(RATES, SEEDS, cases)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            val off = results.summary(rate, cases[0])
            val on = results.summary(rate, cases[1])
            println("FLOOR|horizontal|$rate Hz|off=%.3f m|on=%.3f m".format(off.horizontalRms, on.horizontalRms))
            if (!(on.horizontalRms <= off.horizontalRms * HORIZONTAL_MARGIN)) {
                failures.add("$rate Hz: off=${off.horizontalRms} on=${on.horizontalRms}")
            }
        }
        assertNone("horizontal RMS with the constraint above the one without", failures)
    }

    @Test
    fun flatWalking_withFixesRangesAndEstimatedAttitude_verticalRmsIsBelowThirtyCentimetres() {
        assertFlatVerticalRms { case, rate -> case.source != Source.KALMAN || rate != SWEEP_RATE }
    }

    @Ignore(
        "with ranges the vertical RMS is 0.572 m (0.248 m with fixes and 0.287 m inertial only): the Kalman attitude diverges in some runs at 50 Hz (horizontal RMS 54 m inertial only), its tilt error is integrated as a vertical velocity and the floor change detector takes it for a climb"
    )
    @Test
    fun flatWalking_kalmanAttitudeAtFiftyHertz_verticalRmsIsBelowThirtyCentimetres() {
        assertFlatVerticalRms { case, rate -> case.source == Source.KALMAN && rate == SWEEP_RATE }
    }

    @Ignore(
        "with the gain restricted to the down velocity and position the horizontal error with fixes is not worse (true attitude 4.998 / 4.972 / 4.971 m against 5.023 / 4.995 / 4.996 m off), but with ranges it is 29% worse (true attitude 1.370 / 1.371 / 1.371 m against 1.064 / 1.066 / 1.066 m; Kalman 1.881 / 1.376 / 1.331 m against 1.638 / 1.071 / 1.061 m at 50 / 200 / 500 Hz), above the 5% margin: the ranges already observe the height, so the constraint adds no information and the unmodelled bounce of the hand enters as a correlated vertical error"
    )
    @Test
    fun flatWalking_withFixesRangesAndEstimatedAttitude_horizontalErrorIsNotWorseWithTheConstraint() {
        val cases = ArrayList<Case>()
        for (input in listOf(Input.FIXES, Input.RANGES)) {
            for (source in listOf(Source.TRUE, Source.KALMAN)) {
                cases.add(Case("flat ${input.label} ${source.label}|off", Track.FLAT, input, source, constraint = false))
                cases.add(Case("flat ${input.label} ${source.label}|on", Track.FLAT, input, source))
            }
        }
        val results = campaign(RATES, SEEDS, cases)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            for ((off, on) in cases.chunked(2).map { it[0] to it[1] }) {
                val a = results.summary(rate, off)
                val b = results.summary(rate, on)
                println("FLOOR|horizontal|${on.label}|$rate Hz|off=%.3f m|on=%.3f m".format(a.horizontalRms, b.horizontalRms))
                if (!(b.horizontalRms <= a.horizontalRms * HORIZONTAL_MARGIN)) {
                    failures.add("${on.label} $rate Hz: off=${a.horizontalRms} on=${b.horizontalRms}")
                }
            }
        }
        assertNone("horizontal RMS with the constraint above the one without", failures)
    }

    @Ignore(
        "the NEES of the height is above the 95% bound of 1.18 with the constraint: 1.20 (imu, true, 50 Hz), 1.22 / 1.20 / 1.20 (fixes, true, 50 / 200 / 500 Hz), 4.10 / 1.32 (imu, Kalman, 50 / 200 Hz); the white noise of 0.2 m per sample does not describe the correlated bounce"
    )
    @Test
    fun flatWalking_withAndWithoutFixes_heightNeesIsNotOverConfident() {
        val cases = listOf(
            Case("flat imu true|on", Track.FLAT),
            Case("flat fixes true|on", Track.FLAT, Input.FIXES),
            Case("flat ranges true|on", Track.FLAT, Input.RANGES),
            Case("flat imu kalman|on", Track.FLAT, Input.NOTHING, Source.KALMAN)
        )
        val results = campaign(RATES, SEEDS, cases)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            for (case in cases) {
                val summary = results.summary(rate, case)
                println(summary.line(case.label, rate))
                if (summary.nees > summary.neesUpper) {
                    failures.add("over-confident: ${summary.line(case.label, rate)}")
                }
            }
        }
        assertNone("NEES of the height", failures)
    }

    @Test
    fun stairs_automaticSuspension_heightAfterTheStairsIsWithinHalfAMetreOfTheTruth() {
        val cases = listOf(
            Case("stairs imu true|off", Track.STAIRS, constraint = false),
            Case("stairs imu true|auto", Track.STAIRS)
        )
        val failures = assertStairs(cases, listOf(cases[1]))
        assertNone("height after the stairs", failures)
    }

    @Test
    fun stairs_callerReportsTheFloorChangeWhenTheClimbStarts_heightAfterTheStairsIsWithinHalfAMetreOfTheTruth() {
        val cases = listOf(Case("stairs imu true|notify start", Track.STAIRS, notify = Notify.AT_CLIMB_START))
        val failures = assertStairs(cases, cases)
        assertNone("height after the stairs with the floor change reported at their start", failures)
    }

    @Test
    fun stairs_callerReportsTheFloorChange_afterTheClimb_heightAfterTheStairsIsWithinHalfAMetreOfTheTruth() {
        val cases = listOf(
            Case("stairs imu true|notify end with height", Track.STAIRS, notify = Notify.AT_CLIMB_END_WITH_HEIGHT),
            Case("stairs imu true|notify end", Track.STAIRS, notify = Notify.AT_CLIMB_END)
        )
        val failures = assertStairs(cases, cases)
        assertNone("height after the stairs with the floor change reported at their end", failures)
    }

    @Test
    fun stairs_withFixesAndEstimatedAttitude_heightAfterTheStairsIsWithinHalfAMetreOfTheTruth() {
        val cases = ArrayList<Case>()
        for (source in listOf(Source.TRUE, Source.KALMAN)) {
            cases.add(Case("stairs fixes ${source.label}|off", Track.STAIRS, Input.FIXES, source, constraint = false))
            cases.add(Case("stairs fixes ${source.label}|auto", Track.STAIRS, Input.FIXES, source))
            cases.add(Case("stairs imu ${source.label}|auto", Track.STAIRS, Input.NOTHING, source))
        }
        val failures = assertStairs(cases, cases.filter { it.constraint })
        assertNone("height after the stairs", failures)
    }

    @Test
    fun ramp_automaticSuspension_heightAfterTheRampIsWithinHalfAMetreOfTheTruth() {
        val cases = listOf(
            Case("ramp imu true|off", Track.RAMP, constraint = false),
            Case("ramp imu true|auto", Track.RAMP),
            Case("ramp imu true|notify end with height", Track.RAMP, notify = Notify.AT_CLIMB_END_WITH_HEIGHT)
        )
        val failures = assertStairs(cases, cases.filter { it.constraint })
        assertNone("height after the ramp", failures)
    }

    @Ignore(
        "the lift is detected (0.6 s, 10 of 10 runs) but the error after it is 3.11 m (worst 3.12 m): the walker stands still, so at constant speed the zero updates hold the height while the lift moves (4.13 / 4.06 / 3.48 m without the constraint at 50 / 200 / 500 Hz)"
    )
    @Test
    fun lift_automaticSuspension_heightAfterTheLiftIsWithinHalfAMetreOfTheTruth() {
        val cases = listOf(
            Case("lift imu true|off", Track.LIFT, constraint = false),
            Case("lift imu true|auto", Track.LIFT)
        )
        val failures = assertStairs(cases, listOf(cases[1]))
        assertNone("height after the lift", failures)
    }

    @Ignore(
        "reporting the floor change without the new height does not recover the height after the lift (3.36 m), because the zero updates at rest hold the position during the lift; with the new height it is recovered"
    )
    @Test
    fun lift_callerReportsTheFloorChangeWithoutHeight_heightAfterTheLiftIsWithinHalfAMetreOfTheTruth() {
        val cases = listOf(
            Case("lift imu true|notify start", Track.LIFT, notify = Notify.AT_CLIMB_START)
        )
        val failures = assertStairs(cases, cases)
        assertNone("height after the lift with a reported floor change", failures)
    }

    @Test
    fun lift_callerReportsTheNewHeight_heightAfterTheLiftIsWithinHalfAMetreOfTheTruth() {
        val cases = listOf(
            Case("lift imu true|notify end with height", Track.LIFT, notify = Notify.AT_CLIMB_END_WITH_HEIGHT)
        )
        val failures = assertStairs(cases, cases)
        assertNone("height after the lift with the new height reported", failures)
    }

    @Test
    fun floorChangeDetection_inertialDetector_latencyAndFalseSuspensionsOnFlatAndStairs() {
        val cases = listOf(
            Case("flat imu true|auto", Track.FLAT),
            Case("flat fixes kalman|auto", Track.FLAT, Input.FIXES, Source.KALMAN),
            Case("stairs imu true|auto", Track.STAIRS),
            Case("ramp imu true|auto", Track.RAMP),
            Case("lift imu true|auto", Track.LIFT)
        )
        val results = campaign(RATES, SEEDS, cases)
        println(HEADER)
        for (rate in RATES) {
            for (case in cases) {
                println(results.summary(rate, case).detectionLine(case.label, rate))
            }
        }
        val flat = results.summary(SWEEP_RATE, cases[0])
        val stairs = results.summary(SWEEP_RATE, cases[2])
        assertTrue("false suspensions on flat walking: ${flat.falseSuspensions}", flat.falseSuspensions == 0)
        assertTrue("stairs detected in every run", stairs.detected == SEEDS.count())
    }

    @Test
    fun barometer_pressureDetectorAgainstTheInertialOne_latencyAndFalseSuspensions() {
        val cases = listOf(
            Case("flat imu true|auto", Track.FLAT),
            Case("stairs imu true|auto", Track.STAIRS),
            Case("lift imu true|auto", Track.LIFT)
        )
        val results = campaign(intArrayOf(SWEEP_RATE), SEEDS, cases)
        println(HEADER)
        val failures = ArrayList<String>()
        for (case in cases) {
            println(results.summary(SWEEP_RATE, case).detectionLine("inertial ${case.label}", SWEEP_RATE))
        }
        for (track in listOf(Track.FLAT, Track.STAIRS, Track.RAMP, Track.LIFT)) {
            val info = TrackInfo.of(track)
            for ((name, model) in BAROMETER_MODELS) {
                val latencies = ArrayList<Double>()
                var falseSuspensions = 0
                var missed = 0
                for (seed in SEEDS) {
                    val outcome = PressureDetector.evaluate(info, model, seed)
                    falseSuspensions += outcome.falseSuspensions
                    if (info.hasClimb) {
                        if (outcome.latency.isNaN()) missed++ else latencies.add(outcome.latency)
                    }
                }
                println(
                    "FLOOR|barometer|%s|%s|detected=%d of %d|latency mean=%.2f s max=%.2f s|false suspensions=%d in %d runs".format(
                        track.label, name, if (info.hasClimb) SEEDS.count() - missed else 0, if (info.hasClimb) SEEDS.count() else 0,
                        latencies.average(), latencies.maxOrNull() ?: Double.NaN, falseSuspensions, SEEDS.count()
                    )
                )
                if (name == "noise only" && track != Track.RAMP && (missed > 0 || falseSuspensions > 0)) {
                    failures.add("${track.label} $name: missed=$missed false=$falseSuspensions")
                }
            }
        }
        assertNone("barometer detector with noise only", failures)
    }

    @Test
    fun sweep_floorSettings_printsTheGridOfOneHundredCellsWithoutFaults() {
        val cells = sweep()
        println(HEADER)
        for (cell in cells.sortedBy { it.score }) {
            println(cell.line())
        }
        val defaults = cells.first {
            it.noise == PoseFilterSettings.DEFAULT_FLOOR_HEIGHT_NOISE_STANDARD_DEVIATION &&
                    it.velocityThreshold == PoseFilterSettings.DEFAULT_FLOOR_CHANGE_VELOCITY_THRESHOLD_METERS_PER_SECOND &&
                    it.heightThreshold == PoseFilterSettings.DEFAULT_FLOOR_CHANGE_HEIGHT_THRESHOLD_METERS
        }
        println(defaults.line().replace("FLOOR|sweep|", "FLOOR|sweep defaults|"))
        assertTrue("grid of ${SWEEP_NOISES.size * SWEEP_VELOCITY_THRESHOLDS.size * SWEEP_HEIGHT_THRESHOLDS.size} cells", cells.size == 100)
        assertTrue("faults in the sweep", cells.all { cell -> cell.summaries.all { it.faults == 0 } })
    }

    @Test
    fun sweep_floorSettings_theDefaultsMeetTheCriteria() {
        val cells = sweep()
        val defaults = cells.first {
            it.noise == PoseFilterSettings.DEFAULT_FLOOR_HEIGHT_NOISE_STANDARD_DEVIATION &&
                    it.velocityThreshold == PoseFilterSettings.DEFAULT_FLOOR_CHANGE_VELOCITY_THRESHOLD_METERS_PER_SECOND &&
                    it.heightThreshold == PoseFilterSettings.DEFAULT_FLOOR_CHANGE_HEIGHT_THRESHOLD_METERS
        }
        assertTrue("the defaults do not meet the criteria: ${defaults.line()}", defaults.meetsCriteria)
    }

    // -------------------------------------------------------------------------------------

    /** Asserts the vertical RMS with the constraint on the flat track for the [asserted] cases and rates. */
    private fun assertFlatVerticalRms(asserted: (Case, Int) -> Boolean) {
        val cases = ArrayList<Case>()
        for (input in listOf(Input.FIXES, Input.RANGES)) {
            for (source in listOf(Source.TRUE, Source.KALMAN)) {
                cases.add(Case("flat ${input.label} ${source.label}|off", Track.FLAT, input, source, constraint = false))
                cases.add(Case("flat ${input.label} ${source.label}|on", Track.FLAT, input, source))
            }
        }
        for (source in listOf(Source.KALMAN, Source.COMPLEMENTARY)) {
            cases.add(Case("flat imu ${source.label}|off", Track.FLAT, Input.NOTHING, source, constraint = false))
            cases.add(Case("flat imu ${source.label}|on", Track.FLAT, Input.NOTHING, source))
        }
        val results = campaign(RATES, SEEDS, cases)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            for (case in cases) {
                val summary = results.summary(rate, case)
                println(summary.line(case.label, rate))
                if (case.constraint && asserted(case, rate) && (!(summary.verticalRms < MAX_VERTICAL_RMS_METERS) || summary.faults != 0)) {
                    failures.add(summary.line(case.label, rate))
                }
            }
        }
        assertNone("vertical RMS with the constraint", failures)
    }

    private fun assertStairs(cases: List<Case>, asserted: List<Case>): List<String> {
        val results = campaign(RATES, SEEDS, cases)
        println(HEADER)
        val failures = ArrayList<String>()
        for (rate in RATES) {
            for (case in cases) {
                val summary = results.summary(rate, case)
                println(summary.line(case.label, rate))
                if (case in asserted && (!(summary.postWorst < MAX_POST_CLIMB_ERROR_METERS) || summary.faults != 0)) {
                    failures.add(summary.line(case.label, rate))
                }
            }
        }
        return failures
    }

    private fun Map<String, List<RunResult>>.summary(rate: Int, case: Case) = Summary(getValue(key(rate, case)))

    private fun assertNone(what: String, failures: List<String>) {
        assertTrue("$what:\n" + failures.joinToString("\n"), failures.isEmpty())
    }

    private fun key(rate: Int, case: Case) = "$rate|${case.label}"

    /** Runs the grid of the sweep once. */
    private fun sweep(): List<SweepCell> {
        sweepCache?.let { return it }
        val specs = ArrayList<Case>()
        val bases = SWEEP_BASES
        for (noise in SWEEP_NOISES) {
            for (velocity in SWEEP_VELOCITY_THRESHOLDS) {
                for (height in SWEEP_HEIGHT_THRESHOLDS) {
                    for (base in bases) {
                        specs.add(base.with("${base.label}|n=$noise v=$velocity h=$height", noise, velocity, height))
                    }
                }
            }
        }
        val results = campaign(intArrayOf(SWEEP_RATE), SEEDS, specs + bases.map { it.with("${it.label}|off", constraint = false) })
        val off = bases.map { Summary(results.getValue("$SWEEP_RATE|${it.label}|off")) }
        val cells = ArrayList<SweepCell>()
        for (noise in SWEEP_NOISES) {
            for (velocity in SWEEP_VELOCITY_THRESHOLDS) {
                for (height in SWEEP_HEIGHT_THRESHOLDS) {
                    val summaries = bases.map {
                        Summary(results.getValue("$SWEEP_RATE|${it.label}|n=$noise v=$velocity h=$height"))
                    }
                    cells.add(SweepCell(noise, velocity, height, bases.map { it.label }, summaries, off))
                }
            }
        }
        sweepCache = cells
        return cells
    }

    /**
     * Runs every case for every rate and seed on a few threads and gathers the runs by [key], in
     * seed order. Each task simulates its own streams.
     */
    private fun campaign(rates: IntArray, seeds: LongRange, cases: List<Case>): Map<String, List<RunResult>> {
        val threads = (Runtime.getRuntime().availableProcessors() / 2).coerceIn(1, MAX_THREADS)
        val executor = Executors.newFixedThreadPool(threads)
        try {
            val futures = rates.flatMap { rate ->
                seeds.map { seed ->
                    executor.submit(Callable {
                        val streams = HashMap<String, Streams>()
                        cases.map { case ->
                            val data = streams.getOrPut("${case.track}|${case.idealSensors}") { streamsOf(case.track, rate, seed, case.idealSensors) }
                            key(rate, case) to run(data, case, seed)
                        }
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

    /** Streams of one realisation of a track. */
    private fun streamsOf(track: Track, rate: Int, seed: Long, idealSensors: Boolean): Streams {
        val info = TrackInfo.of(track)
        val samples = SensorStreamSimulator.simulate(
            info.trajectory, rate, if (idealSensors) ImuErrorModel.NONE else ImuErrorModel.TYPICAL_PHONE, seed = seed
        )
        val data = WalkingWifiScenario.Data(
            rate, seed, info.walk, FloorPlans.office(), samples, emptyList(), emptyList(), emptyList()
        )
        return Streams(data, Double.POSITIVE_INFINITY)
    }

    /** Feeds one realisation of a track to a new processor and measures it. */
    private fun run(streams: Streams, case: Case, seed: Long): RunResult {
        val info = TrackInfo.of(case.track)
        val plan = FloorPlans.office()
        val independentSeed = INDEPENDENT_FIX_SEEDS[(seed - 1).toInt()]
        val pending = ArrayList<Pending>()
        if (case.input == Input.FIXES) {
            for (fix in PositionFixSimulator.synthetic(
                info.trajectory, plan, WalkingWifiScenario.syntheticFixSettings(), independentSeed
            )) {
                pending.add(Pending(fix.deliveryTimestampNs, fixOf(fix), null))
            }
        }
        if (case.input == Input.RANGES) {
            for (range in RttRangeSimulator.simulate(info.trajectory, plan, WalkingWifiScenario.rttErrors(), independentSeed)
                .filter { it.distanceMeters >= 0.0 }) {
                pending.add(Pending(range.deliveryTimestampNs, null, rangeOf(range, plan)))
            }
        }
        pending.sortBy { it.deliveryNs }

        val attitudes = streams.attitudes(case.source)
        val processor = LocalPoseProcessor(
            initialVelocity = NEDVelocity(
                streams.startVelocityNed[0], streams.startVelocityNed[1], streams.startVelocityNed[2]
            ),
            filterSettings = case.settings,
            externalSettings = ExternalMeasurementSettings(),
            headingAidingSettings = HeadingAidingSettings(alignmentKnown = true)
        )
        processor.mapFrame = MapFrame()
        processor.mapAlignment.set(
            streams.trueMapX[0], streams.trueMapY[0], streams.startHeight, TRUE_NED_ALIGNMENT_YAW_RAD
        )

        val result = RunResult()
        val injected = Quaternion()
        val position = DoubleArray(COMPONENTS)
        val covariance = PositionCovariance()
        val notifyAt = case.notify.timeSeconds(info)
        var notified = false
        var next = 0
        var nextEpoch = EPOCH_SECONDS
        var previous = FloorConstraintState.INACTIVE
        for (i in attitudes.indices) {
            val attitude = attitudes[i] ?: continue
            val time = streams.times[i]
            while (next < pending.size && pending[next].deliveryNs <= streams.timestamps[i]) {
                val item = pending[next]
                val queued = item.fix?.let { processor.enqueue(it) } ?: processor.enqueue(checkNotNull(item.range))
                assertTrue("measurement not queued at $time s", queued)
                next++
            }
            if (!notified && !notifyAt.isNaN() && time >= notifyAt) {
                notified = true
                processor.notifyFloorChange(case.notify.heightMeters(info))
            }
            HeadingOffsets.rotateAboutDown(attitude, 0.0, injected)
            processor.process(injected, streams.accelerometer[i], streams.gyroscope[i], streams.timestamps[i])

            val state = processor.floorConstraintState
            if (previous == FloorConstraintState.ACTIVE && state == FloorConstraintState.SUSPENDED) {
                result.suspensions++
                if (info.hasClimb && time >= info.climbStart - PRE_CLIMB_MARGIN_SECONDS &&
                    time <= info.climbEnd + POST_CLIMB_MARGIN_SECONDS
                ) {
                    if (result.latency.isNaN()) {
                        result.latency = time - info.climbStart
                    }
                } else {
                    result.falseSuspensions++
                }
            }
            previous = state

            if (processor.headingAidingState == HeadingAidingState.UNALIGNED) {
                continue
            }
            processor.getMapPosition(position)
            val truthHeight = info.heightAt(time)
            val vertical = position[2] - truthHeight
            val horizontal = hypot(position[0] - streams.trueMapX[i], position[1] - streams.trueMapY[i])
            result.verticalSumSquares += vertical * vertical
            result.horizontalSumSquares += horizontal * horizontal
            result.count++
            result.endVertical = vertical
            if (info.hasClimb && time >= info.climbEnd + SETTLE_AFTER_CLIMB_SECONDS) {
                result.postMax = max(result.postMax, abs(vertical))
            }
            if (time >= nextEpoch) {
                nextEpoch += EPOCH_SECONDS
                if (processor.getPositionCovariance(covariance, PositionFrame.MAP)) {
                    val variance = covariance.covariance[8]
                    if (variance > 0.0 && vertical.isFinite()) {
                        result.neesSum += vertical * vertical / variance
                        result.neesCount++
                    }
                }
            }
        }
        result.floorUpdates = processor.floorUpdateCount
        result.rejectedUpdates = processor.rejectedFloorUpdateCount
        result.suspendedSeconds = processor.suspendedSeconds
        result.faults = processor.filterFaultCount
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

    private fun rangeOf(range: SimulatedRange, plan: com.irurueta.android.navigation.inertial.simulation.FloorPlan): RangeMeasurement {
        val accessPoint = plan.accessPoints.first { it.id == range.accessPointId }
        val measurement = RangeMeasurement()
        measurement.set(
            range.timestampNs, range.accessPointId.removePrefix("ap-").toInt(), range.distanceMeters, range.reportedStdMeters,
            accessPoint.positionMap[0], accessPoint.positionMap[1], accessPoint.positionMap[2]
        )
        return measurement
    }

    /** A measurement to enqueue at its delivery time: a fix or a range. */
    private class Pending(val deliveryNs: Long, val fix: PositionFixMeasurement?, val range: RangeMeasurement?)

    /** Tracks of the scenarios. */
    private enum class Track(val label: String) {
        FLAT("flat"), STAIRS("stairs"), RAMP("ramp"), LIFT("lift")
    }

    /**
     * What is fed to the processor besides the inertial samples.
     *
     * @property label name in the tables.
     */
    private enum class Input(val label: String, val mode: RangeUpdateMode) {
        NOTHING("imu", RangeUpdateMode.FIXES),
        FIXES("fixes", RangeUpdateMode.FIXES),
        RANGES("ranges", RangeUpdateMode.RANGES)
    }

    /** When and how the caller reports the floor change. */
    private enum class Notify {
        NONE,

        /** [LocalPoseProcessor.notifyFloorChange] without height when the climb starts. */
        AT_CLIMB_START,

        /** [LocalPoseProcessor.notifyFloorChange] without height when the climb ends. */
        AT_CLIMB_END,

        /** [LocalPoseProcessor.notifyFloorChange] with the height of the new floor when the climb ends. */
        AT_CLIMB_END_WITH_HEIGHT;

        fun timeSeconds(info: TrackInfo): Double = when (this) {
            NONE -> Double.NaN
            AT_CLIMB_START -> info.climbStart
            AT_CLIMB_END, AT_CLIMB_END_WITH_HEIGHT -> info.climbEnd
        }

        fun heightMeters(info: TrackInfo): Double? =
            if (this == AT_CLIMB_END_WITH_HEIGHT) info.carryHeight + info.rise else null
    }

    /**
     * A combination of track, input, attitude and settings to run.
     *
     * @property label name in the tables, unique within a campaign.
     */
    private class Case(
        val label: String,
        val track: Track,
        val input: Input = Input.NOTHING,
        val source: Source = Source.TRUE,
        val constraint: Boolean = true,
        val noise: Double = PoseFilterSettings.DEFAULT_FLOOR_HEIGHT_NOISE_STANDARD_DEVIATION,
        val velocityThreshold: Double = PoseFilterSettings.DEFAULT_FLOOR_CHANGE_VELOCITY_THRESHOLD_METERS_PER_SECOND,
        val heightThreshold: Double = PoseFilterSettings.DEFAULT_FLOOR_CHANGE_HEIGHT_THRESHOLD_METERS,
        val notify: Notify = Notify.NONE,
        val idealSensors: Boolean = false
    ) {
        val settings = PoseFilterSettings(
            rangeUpdateMode = input.mode,
            floorConstraintEnabled = constraint,
            floorHeightNoiseStandardDeviation = noise,
            floorChangeVelocityThresholdMetersPerSecond = velocityThreshold,
            floorChangeHeightThresholdMeters = heightThreshold
        )

        fun with(
            label: String,
            noise: Double = this.noise,
            velocityThreshold: Double = this.velocityThreshold,
            heightThreshold: Double = this.heightThreshold,
            constraint: Boolean = this.constraint
        ) = Case(label, track, input, source, constraint, noise, velocityThreshold, heightThreshold, notify, idealSensors)
    }

    /**
     * Truth of a track: its trajectory, the walk that carries it and when it climbs.
     *
     * @property trajectory trajectory the samples are simulated from.
     * @property walk the walk under [trajectory] (the same object unless the lift is added to it).
     * @property climbStart time at which the rise exceeds 0.1 m, in seconds; `NaN` without climb.
     * @property climbEnd time at which the rise gets within 0.1 m of its end, in seconds; `NaN` without climb.
     * @property rise height gained, in meters.
     */
    private class TrackInfo(
        val trajectory: Trajectory,
        val walk: WalkingTrajectory,
        val rise: Double
    ) {
        val carryHeight = walk.parameters.carryHeightMeters
        val hasClimb = rise != 0.0
        var climbStart = Double.NaN
        var climbEnd = Double.NaN

        init {
            if (hasClimb) {
                var t = 0.0
                val step = 0.01
                while (t <= trajectory.durationSeconds) {
                    val gained = trajectory.truthAt(t).positionEnu[2] - carryHeight
                    if (climbStart.isNaN() && gained > CLIMB_START_RISE_METERS) {
                        climbStart = t
                    }
                    if (gained > rise - CLIMB_START_RISE_METERS) {
                        climbEnd = t
                        break
                    }
                    t += step
                }
            }
        }

        /** True height of the device above the floor of the map at a time, in meters. */
        fun heightAt(t: Double) = trajectory.truthAt(t).positionEnu[2]

        companion object {
            private val cache = HashMap<Track, TrackInfo>()

            @Synchronized
            fun of(track: Track): TrackInfo = cache.getOrPut(track) {
                val left = WalkSegment.Turn(Math.PI / 2.0, WalkingWifiScenario.TURN_RADIUS_METERS)
                val tail = listOf(
                    left, WalkSegment.Straight(7.0), left, WalkSegment.Straight(6.0),
                    WalkSegment.Stop(WalkingWifiScenario.STOP_SECONDS), WalkSegment.Straight(6.0)
                )
                val parameters = WalkingWifiScenario.walkingParameters()
                when (track) {
                    Track.FLAT -> {
                        val walk = WalkingWifiScenario.trajectory()
                        TrackInfo(walk, walk, 0.0)
                    }

                    Track.STAIRS -> {
                        val walk = WalkingTrajectory(
                            listOf(WalkSegment.Straight(6.0), WalkSegment.Climb(5.0, STAIRS_RISE_METERS), WalkSegment.Straight(3.0)) + tail,
                            parameters
                        )
                        TrackInfo(walk, walk, STAIRS_RISE_METERS)
                    }

                    Track.RAMP -> {
                        val walk = WalkingTrajectory(
                            listOf(WalkSegment.Straight(2.0), WalkSegment.Climb(12.0, RAMP_RISE_METERS)) + tail,
                            parameters
                        )
                        TrackInfo(walk, walk, RAMP_RISE_METERS)
                    }

                    Track.LIFT -> {
                        val walk = WalkingTrajectory(
                            listOf(
                                WalkSegment.Straight(6.0), WalkSegment.Stop(LIFT_STOP_SECONDS), WalkSegment.Straight(6.0),
                                left, WalkSegment.Straight(7.0)
                            ),
                            parameters
                        )
                        TrackInfo(LiftTrajectory(walk, LIFT_START_SECONDS, LIFT_RISE_METERS), walk, LIFT_RISE_METERS)
                    }
                }
            }
        }
    }

    /**
     * A trajectory with a vertical motion added: a lift that rises [riseMeters] from [startSeconds]
     * with a trapezoidal vertical speed (1 s ramps to 1 m/s, constant velocity in between) while the
     * device does what the base trajectory does.
     */
    private class LiftTrajectory(
        private val base: Trajectory,
        private val startSeconds: Double,
        private val riseMeters: Double
    ) : Trajectory {
        private val ramp = 1.0
        private val peak = 1.0
        private val cruise = riseMeters / peak - ramp
        private val total = 2.0 * ramp + cruise
        private val acceleration = peak / ramp

        override val durationSeconds: Double get() = base.durationSeconds

        override fun truthAt(t: Double): TruthState {
            val truth = base.truthAt(t)
            val position = truth.positionEnu.copyOf()
            val velocity = truth.velocityEnu.copyOf()
            position[2] += rise(t - startSeconds)
            velocity[2] += speed(t - startSeconds)
            return TruthState(truth.attitude, position, velocity)
        }

        override fun angularRateDevice(t: Double): DoubleArray = base.angularRateDevice(t)

        override fun accelerationEnu(t: Double): DoubleArray {
            val a = base.accelerationEnu(t).copyOf()
            a[2] += verticalAcceleration(t - startSeconds)
            return a
        }

        private fun rise(tau: Double): Double = when {
            tau <= 0.0 -> 0.0
            tau < ramp -> 0.5 * acceleration * tau * tau
            tau < ramp + cruise -> 0.5 * peak * ramp + peak * (tau - ramp)
            tau < total -> riseMeters - 0.5 * acceleration * (total - tau) * (total - tau)
            else -> riseMeters
        }

        private fun speed(tau: Double): Double = when {
            tau <= 0.0 -> 0.0
            tau < ramp -> acceleration * tau
            tau < ramp + cruise -> peak
            tau < total -> acceleration * (total - tau)
            else -> 0.0
        }

        private fun verticalAcceleration(tau: Double): Double = when {
            tau <= 0.0 -> 0.0
            tau < ramp -> acceleration
            tau < ramp + cruise -> 0.0
            tau < total -> -acceleration
            else -> 0.0
        }
    }

    /** Metrics of one run. */
    private class RunResult {
        var verticalSumSquares = 0.0
        var horizontalSumSquares = 0.0
        var count = 0
        var neesSum = 0.0
        var neesCount = 0
        var endVertical = Double.NaN
        var postMax = 0.0
        var floorUpdates = 0
        var rejectedUpdates = 0
        var suspendedSeconds = 0.0
        var faults = 0
        var suspensions = 0
        var falseSuspensions = 0
        var latency = Double.NaN
    }

    /** The runs of one case pooled over the seeds. */
    private class Summary(val runs: List<RunResult>) {
        val verticalRms = sqrt(runs.sumOf { it.verticalSumSquares } / runs.sumOf { it.count })
        val horizontalRms = sqrt(runs.sumOf { it.horizontalSumSquares } / runs.sumOf { it.count })
        val nees = runs.sumOf { it.neesSum } / runs.sumOf { it.neesCount }
        val faults = runs.sumOf { it.faults }
        val postMean = runs.map { it.postMax }.average()
        val postWorst = runs.maxOf { it.postMax }
        val endRms = sqrt(runs.sumOf { it.endVertical * it.endVertical } / runs.size)
        val falseSuspensions = runs.sumOf { it.falseSuspensions }
        val suspensions = runs.sumOf { it.suspensions }
        val detected = runs.count { !it.latency.isNaN() }
        private val bounds = Metrics.averageNeesBounds(1, runs.sumOf { it.neesCount })
        val neesUpper = bounds.endInclusive
        val neesLower = bounds.start

        fun line(label: String, rate: Int) =
            ("FLOOR|%s|%d Hz|vertical rms=%.3f m|horizontal rms=%.3f m|end vertical rms=%.3f m|post climb max mean=%.3f worst=%.3f m|" +
                    "nees=%.2f in [%.2f, %.2f]|updates=%.0f rejected=%.1f suspended=%.1f s per run|faults=%d").format(
                label, rate, verticalRms, horizontalRms, endRms, postMean, postWorst, nees, neesLower, neesUpper,
                runs.map { it.floorUpdates }.average(), runs.map { it.rejectedUpdates }.average(),
                runs.map { it.suspendedSeconds }.average(), faults
            )

        fun detectionLine(label: String, rate: Int) =
            "FLOOR|detection|%s|%d Hz|detected=%d of %d|latency mean=%.2f s max=%.2f s|suspensions=%d false=%d in %d runs|post worst=%.3f m".format(
                label, rate, detected, runs.size, runs.map { it.latency }.filter { !it.isNaN() }.average(),
                runs.map { it.latency }.filter { !it.isNaN() }.maxOrNull() ?: Double.NaN,
                suspensions, falseSuspensions, runs.size, postWorst
            )
    }

    /** Result of one point of the sweep over its scenarios. */
    private class SweepCell(
        val noise: Double,
        val velocityThreshold: Double,
        val heightThreshold: Double,
        val labels: List<String>,
        val summaries: List<Summary>,
        val off: List<Summary>
    ) {
        private val flat = summaries[0]
        private val flatFixes = summaries[1]
        private val stairs = summaries[2]
        private val ramp = summaries[3]

        /** Criteria of #61: flat vertical RMS below 0.3 m, horizontal not worse, stairs and ramp within 0.5 m. */
        val meetsCriteria = flat.verticalRms < MAX_VERTICAL_RMS_METERS &&
                flatFixes.verticalRms < MAX_VERTICAL_RMS_METERS &&
                flat.horizontalRms <= off[0].horizontalRms * HORIZONTAL_MARGIN &&
                flatFixes.horizontalRms <= off[1].horizontalRms * HORIZONTAL_MARGIN &&
                stairs.postWorst < MAX_POST_CLIMB_ERROR_METERS && ramp.postWorst < MAX_POST_CLIMB_ERROR_METERS &&
                flat.falseSuspensions == 0

        /** Mean of the vertical RMS of the flat tracks and of the worst post climb error of the climbs, in meters. */
        val score = (flat.verticalRms + flatFixes.verticalRms + stairs.postMean + ramp.postMean) / 4.0

        fun line() =
            ("FLOOR|sweep|n=%.2f v=%.2f h=%.2f|score=%.3f|%s|flat vertical=%.3f horizontal=%.3f (off %.3f)|" +
                    "flat fixes vertical=%.3f horizontal=%.3f (off %.3f)|stairs post mean=%.3f worst=%.3f|" +
                    "ramp post mean=%.3f worst=%.3f|false suspensions flat=%d").format(
                noise, velocityThreshold, heightThreshold, score, if (meetsCriteria) "meets" else "fails",
                flat.verticalRms, flat.horizontalRms, off[0].horizontalRms,
                flatFixes.verticalRms, flatFixes.horizontalRms, off[1].horizontalRms,
                stairs.postMean, stairs.postWorst, ramp.postMean, ramp.postWorst, flat.falseSuspensions
            )
    }

    /** What a pressure detector did on one run. */
    private class PressureOutcome(val latency: Double, val falseSuspensions: Int)

    /**
     * Test-only floor change detector on a barometer, the pressure counterpart of the inertial one of
     * `LocalPoseProcessor`: the pressure is converted to height with the standard atmosphere and
     * filtered with a time constant of [FILTER_SECONDS]; the constraint is suspended when the rate
     * of the filtered height over [WINDOW_SECONDS] exceeds the velocity threshold or the height
     * departs from the reference by more than the height threshold, and resumes, re-anchoring the
     * reference, after [SETTLE_SECONDS] of quiet. Thresholds are the defaults of the filter.
     */
    private object PressureDetector {
        const val FILTER_SECONDS = 1.0
        const val WINDOW_SECONDS = 2.0
        const val SETTLE_SECONDS = 1.0

        fun evaluate(info: TrackInfo, model: PressureErrorModel, seed: Long): PressureOutcome {
            val samples = PressureSimulator.simulate(info.trajectory, model, seed)
            val velocityThreshold = PoseFilterSettings.DEFAULT_FLOOR_CHANGE_VELOCITY_THRESHOLD_METERS_PER_SECOND
            val heightThreshold = PoseFilterSettings.DEFAULT_FLOOR_CHANGE_HEIGHT_THRESHOLD_METERS
            val times = ArrayList<Double>()
            val heights = ArrayList<Double>()
            var filtered = Double.NaN
            var reference = Double.NaN
            var suspended = false
            var quiet = 0.0
            var latency = Double.NaN
            var falseSuspensions = 0
            var previousTime = 0.0
            for (sample in samples) {
                val t = (sample.timestampNs - SensorStreamSimulator.START_TIMESTAMP_NS) * 1e-9
                val h = PressureSimulator.heightFromPressure(sample.pressureHpa, model)
                if (filtered.isNaN()) {
                    filtered = h
                    reference = h
                } else {
                    val alpha = 1.0 - kotlin.math.exp(-(t - previousTime) / FILTER_SECONDS)
                    filtered += alpha * (h - filtered)
                }
                previousTime = t
                times.add(t)
                heights.add(filtered)
                var index = times.size - 1
                while (index > 0 && times[index] > t - WINDOW_SECONDS) {
                    index--
                }
                val rate = if (t - times[index] >= WINDOW_SECONDS * 0.99) (filtered - heights[index]) / (t - times[index]) else 0.0
                val fast = abs(rate) > velocityThreshold
                if (!suspended) {
                    if (fast || abs(filtered - reference) > heightThreshold) {
                        suspended = true
                        quiet = 0.0
                        if (info.hasClimb && t >= info.climbStart - PRE_CLIMB_MARGIN_SECONDS &&
                            t <= info.climbEnd + POST_CLIMB_MARGIN_SECONDS
                        ) {
                            if (latency.isNaN()) latency = t - info.climbStart
                        } else {
                            falseSuspensions++
                        }
                    }
                } else {
                    quiet = if (fast) 0.0 else quiet + (1.0 / model.sampleRateHz)
                    if (quiet >= SETTLE_SECONDS) {
                        reference = filtered
                        suspended = false
                    }
                }
            }
            return PressureOutcome(latency, falseSuspensions)
        }
    }

    private companion object {
        const val HEADER = "FLOOR|=== floor constraint: flat, stairs, ramp and lift tracks, TYPICAL_PHONE, known alignment ==="

        /** Rates of the sampling of the inertial sensors, in Hz. */
        val RATES = ScenarioSupport.RATES_HZ

        /** Seeds of the scenario. */
        val SEEDS = 1L..10L

        /** Time between the epochs where the NEES is taken, in seconds. */
        const val EPOCH_SECONDS = 2.3

        const val COMPONENTS = 3

        const val MAX_THREADS = 4

        /** Criterion of #61: vertical RMS on the flat track, in meters. */
        const val MAX_VERTICAL_RMS_METERS = 0.3

        /** Criterion of #61: height error after the stairs, in meters. */
        const val MAX_POST_CLIMB_ERROR_METERS = 0.5

        /** Largest ratio of the horizontal RMS with the constraint to the one without it. */
        const val HORIZONTAL_MARGIN = 1.05

        /** Rise of the flight of stairs, in meters. */
        const val STAIRS_RISE_METERS = 3.0

        /** Rise of the ramp, in meters. */
        const val RAMP_RISE_METERS = 1.0

        /** Rise of the lift, in meters. */
        const val LIFT_RISE_METERS = 3.0

        /** Time at which the lift starts, in seconds. */
        const val LIFT_START_SECONDS = 8.0

        /** Seconds the walker stands still at the lift. */
        const val LIFT_STOP_SECONDS = 16.0

        /** Rise that marks the start of a climb and the distance to its end that marks its end, in meters. */
        const val CLIMB_START_RISE_METERS = 0.1

        /** Time before the start of the climb from which a suspension still counts as detecting it, in seconds. */
        const val PRE_CLIMB_MARGIN_SECONDS = 1.0

        /** Time after the end of the climb until which a suspension still counts as detecting it, in seconds. */
        const val POST_CLIMB_MARGIN_SECONDS = 1.0

        /** Time after the end of the climb from which the height error is measured, in seconds. */
        const val SETTLE_AFTER_CLIMB_SECONDS = 3.0

        const val SWEEP_RATE = 50

        val SWEEP_NOISES = doubleArrayOf(0.05, 0.1, 0.2, 0.3, 0.5)

        val SWEEP_VELOCITY_THRESHOLDS = doubleArrayOf(0.15, 0.2, 0.3, 0.5, 0.8)

        val SWEEP_HEIGHT_THRESHOLDS = doubleArrayOf(0.3, 0.5, 0.75, 1.0)

        /** The scenarios of the sweep: flat inertial, flat with fixes, stairs and ramp. */
        val SWEEP_BASES = listOf(
            Case("flat imu", Track.FLAT),
            Case("flat fixes", Track.FLAT, Input.FIXES),
            Case("stairs imu", Track.STAIRS),
            Case("ramp imu", Track.RAMP)
        )

        /** Barometer error models of the evaluation. */
        val BAROMETER_MODELS = listOf(
            "noise only" to PressureErrorModel(),
            "drift 1 hPa/h" to PressureErrorModel(driftHpaPerHour = 1.0),
            "drift 5 hPa/h" to PressureErrorModel(driftHpaPerHour = 5.0),
            "step 0.1 hPa for 5 s" to PressureErrorModel(stepHpa = 0.1, stepStartSeconds = 30.0, stepDurationSeconds = 5.0),
            "drift 1 hPa/h and step" to PressureErrorModel(
                driftHpaPerHour = 1.0, stepHpa = 0.1, stepStartSeconds = 30.0, stepDurationSeconds = 5.0
            )
        )

        private var sweepCache: List<SweepCell>? = null
    }
}
