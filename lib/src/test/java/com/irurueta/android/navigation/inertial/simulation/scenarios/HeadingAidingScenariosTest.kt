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

import com.irurueta.android.navigation.inertial.ENUtoNEDConverter
import com.irurueta.android.navigation.inertial.processors.attitude.KalmanAbsoluteAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.external.ExternalMeasurementSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingSettings
import com.irurueta.android.navigation.inertial.processors.external.HeadingAidingState
import com.irurueta.android.navigation.inertial.processors.external.MapFrame
import com.irurueta.android.navigation.inertial.processors.external.MapGeoReference
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.processors.pose.TiltCorrectionPause
import com.irurueta.android.navigation.inertial.processors.pose.pdr.PedestrianSettings
import com.irurueta.android.navigation.inertial.processors.pose.pdr.StepLengthSettings
import com.irurueta.android.navigation.inertial.simulation.AttitudeRunner
import com.irurueta.android.navigation.inertial.simulation.HeadingOffsets
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.Metrics
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.FixNoise
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.NANOS_PER_SECOND
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Source
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Streams
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.TRUE_NED_ALIGNMENT_YAW_RAD
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.streams
import com.irurueta.android.testutils.getPrivateProperty
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.NEDFrame
import com.irurueta.navigation.frames.NEDVelocity
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Ignore
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import java.util.concurrent.Callable
import java.util.concurrent.Executors
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.max
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Heading aiding of the 6DoF pipeline (#58) on the walking scenario of [WalkingWifiScenario]: a
 * [LocalPoseProcessor] that does not know its start heading receives the inertial samples
 * ([ImuErrorModel.TYPICAL_PHONE], 50, 200 and 500 Hz) and the synthetic position fixes (`σ = 4 m`
 * per horizontal axis every 3 s, delivered 0.5 s late), and has to find and track the transform
 * between its start frame and the map.
 *
 * ## Set-up
 *
 * The injected attitude is that of the source (the truth, the Kalman attitude or the
 * complementary one) rotated about the down axis by a start yaw `ψ0` plus an optional constant
 * drift ([HeadingOffsets.rotateAboutDown], [HeadingOffsets.driftingYaw]), so the local frame of
 * the processor is the true NED frame turned by `ψ(t)`. The map of the office is ENU (x east,
 * y north), for which the alignment of a true NED start frame has a yaw of 90°; the true yaw of
 * the alignment is therefore `90° + ψ(t)` plus the heading error of the source. Each fix is
 * enqueued right before the first sample at or after its delivery time, through the pipeline of
 * #57 and the built-in updater (no user updater).
 *
 * ## Metrics
 *
 * - **Map yaw error**: [LocalPoseProcessor.getMapHeading] minus the true heading of the device in
 *   the map. The map heading is `mapAlignment.yawRad` minus the heading of the corrected attitude,
 *   which is the injected one plus [LocalPoseProcessor.headingCorrectionRad], so this is the
 *   alignment yaw composed with the heading correction against the truth; with the true attitude
 *   it equals `mapAlignment.yawRad − headingCorrectionRad − (90° + ψ(t))` (printed as `formula`).
 *   With another source the heading error of the source is part of the truth of the alignment,
 *   because the inertial track turns with it.
 * - **Reported sigma**: [LocalPoseProcessor.mapYawStandardDeviation].
 * - **Position error**: horizontal distance between [LocalPoseProcessor.getMapPosition] and the
 *   truth in the map.
 *
 * They are taken at 30 s and at the last sample (59.75 s, called 60 s), and the yaw error also at
 * the sample where the state becomes [HeadingAidingState.ALIGNED]. The information bound is
 * [HeadingOffsets.yawInformationBound] of the fixes taken up to each time (0.1706 rad = 9.77° at
 * 30 s, 0.1310 rad = 7.50° at 60 s).
 *
 * Every figure is printed with the prefix `HEADING|` for the documentation. Nothing is tuned to
 * make a figure pass: what does not hold is an `@Ignore`d test that asserts the correct
 * behaviour.
 *
 * ## Seeds of the fixes
 *
 * The errors of the synthetic fixes of consecutive scenario seeds are correlated (see
 * [FixNoise]), so the runs use the same fixes with a seed drawn from a master generator
 * (`independent seeds`). The convergence and initialisation tables are also printed with the
 * fixes of the fixture as they are (`fixture seeds`), which is what "seeds 1 to 10 of
 * `WalkingWifiScenario.standard`" literally means; no conclusion differs between both.
 *
 * ## Outcome (simulation only, December 2026)
 *
 * - **Decision rule of the initialisation (Task 9.5 of the plan of #58): FAILS.** The yaw error
 *   at the moment of alignment is below 45° in 0.925 of 40 seeds with the true attitude and in
 *   0.55 to 0.825 with the Kalman attitude (0.95 needed), for every start yaw and rate (0.900 and
 *   0.25 to 0.675 with the fixture seeds). The multiple-hypothesis evaluation (Task 10) was
 *   therefore run, in `HeadingHypothesisBankScenariosTest`, and its outcome is negative: a bank
 *   of 12 hypotheses every 30° selected by the accumulated normalised innovation at 15 s or
 *   30 s is worse than this initialisation (44 to 63° against 25.6° rms at 30 s with the true
 *   attitude over 40 seeds), and re-selected with every fix it is no different at 60 s. No
 *   production bank is recommended: what limits the heading is the use the filter makes of the
 *   fixes after the start, not the start.
 * - **Convergence (Task 9.2).** The state is `ALIGNED` before 30 s in every run (12.5 s with the
 *   true attitude, 12.5 to 15.5 s with the Kalman one). With the true attitude the yaw error is
 *   19.4 to 19.8° rms at 30 s and 15.5 to 15.9° at 60 s, about twice the information bound, and
 *   the reported sigma (26.5° and 14.8°) covers it; single seeds reach 48.6° and 36.9°. With the
 *   Kalman attitude it is 27.4 to 35.8° at 30 s and 19.0 to 29.0° at 60 s and not covered. The
 *   error does not depend on the start yaw at all. The issue's "within 5° after 30 s" is not met
 *   (0.27 of the runs with the true attitude, 0.07 with the Kalman one).
 * - **Drift (Task 9.3).** The error with aiding does not grow with a drift of 3 or 10 °/min.
 *   Removing the estimated heading drift does not help (17.9° against 15.7° rms at 60 s, seed
 *   spread 15°), so [HeadingAidingSettings.estimateHeadingDrift] stays `false`.
 * - **Stop and loss (Task 9.4).** Zero updates change the heading correction by at most
 *   2.5e-4 rad (0.014°) during the stop: not exactly zero, the second-order twist of tilt
 *   corrections that do not commute. After the timeout the state is `LOST`, the sigma only grows
 *   (0.12 to 0.21°/s) and the next fix returns to `ALIGNED`.
 * - **Default gate of the position fixes (#59).** Every scenario above opens the gate of #59
 *   (confidence 0.999999999, no noise inflation, rate limit or re-initialisation), because its
 *   defaults were chosen for another scenario. The convergence is also run with the default
 *   [PoseFilterSettings]: with the true attitude nothing changes (19.1 to 19.4° rms at 30 s,
 *   15.1 to 15.6° at 60 s, covered, mean position error 3.3 to 3.5 m); with the Kalman attitude it
 *   is worse at 50 and 200 Hz (18.2 to 33.9° at 60 s against 19.0 to 29.0°, mean position error
 *   6.6 to 53.9 m against 4.6 to 34.6 m), an `@Ignore`d test.
 * - **Step model (#81).** With the pedestrian dead reckoning of #62 (default step length) the
 *   Kalman attitude gives 16.5 / 14.6 / 13.4° rms at 30 s and 14.1 / 16.1 / 15.8° at 60 s (50 /
 *   200 / 500 Hz, every start yaw), within 2 sigma in at least 0.9 of the runs, as the true
 *   attitude does (13.4 to 13.7° and 14.4 to 15.0°). With the default gate of the fixes (#59),
 *   which is what a caller gets, it holds too: Kalman 16.1 / 13.7 / 12.5° at 30 s and 9.1 / 15.3 /
 *   16.1° at 60 s, true 12.4 to 12.6° and 13.7 to 14.2°, covered. Three `@Ignore`d tests: single
 *   seeds reach 31 to 38° at 60 s, the error is not smaller at 60 s than at 30 s, and at 50 Hz
 *   the position at 60 s is worse (47.4 m against 34.6 m; 53.9 m with the default gate).
 * - **Complementary attitude (#58 Task 9.6, #81 Task 5): rejected.** With the complementary
 *   attitude the map yaw does not converge: 131 to 157° rms at 30 s and 60 s, at most 0.1 of the
 *   runs within 2 sigma, because its tilt error under the accelerations of the walk (the same
 *   that leaves 0.27 m after a 0.5 m move) puts the inertial track 23 to 36 m off before the
 *   alignment, so the coarse initialisation fits noise and that error is not in any covariance.
 *   Pausing its tilt correction (the Kalman pause of #81 applied through its `accelerationGate`)
 *   does nothing before the first stop of the walk and only a pause armed from the first sample
 *   converges, with 22 to 26° rms at 30 s and 25 to 32° at 60 s, above the 22.5° (3 times the
 *   information bound) criterion at every rate; without it 134 to 157°. `LocalPoseEstimator`
 *   therefore refuses [Source.COMPLEMENTARY] with heading aiding unless the alignment is given, and the
 *   scenario tests of that configuration were removed. With a geo-referenced map the NED frame is valid once
 *   aligned and its heading error is minus the map yaw error.
 *
 * The streams and the attitude sources of each rate and seed are simulated once and shared by
 * every combination, and the rates and seeds run on a few threads.
 */
@RunWith(RobolectricTestRunner::class)
class HeadingAidingScenariosTest {

    /**
     * The closed-loop run of the Kalman attitude (#81): `tiltPauseSeconds = 0.0` keeps the
     * precomputed attitude, so the run does not depend on whether the attitudes were cached or
     * computed anew; a pause that was never armed by a rest does nothing before the first stop
     * of the walk (the scenario starts moving at once); and a pause armed at the start changes
     * the run.
     */
    @Test
    fun run_tiltPause_zeroKeepsThePrecomputedAttitudeAndAPositiveValueChangesTheRun() {
        val rate = ScenarioSupport.RATES_HZ.first()
        val config = Config(Source.KALMAN, START_YAWS_DEG.first())
        val cached = streams(rate, 1L, false, ALIGNMENT_RUN_SECONDS)
        cached.attitudes(Source.KALMAN)
        val fresh = streams(rate, 1L, false, ALIGNMENT_RUN_SECONDS)

        val withCache = run(cached, config, untilAligned = true)
        val withoutCache = run(fresh, config, untilAligned = true)
        val neverRested = run(cached, config.copy(tiltPauseSeconds = 4.0), untilAligned = true)
        val armed = run(
            cached, config.copy(tiltPauseSeconds = 4.0, pauseArmedAtStart = true), untilAligned = true
        )

        assertFalse(withCache.alignTime.isNaN())
        assertEquals(withCache.alignTime, withoutCache.alignTime, 0.0)
        assertEquals(withCache.alignYawError, withoutCache.alignYawError, 0.0)
        assertEquals(withCache.alignTrackError, withoutCache.alignTrackError, 0.0)
        assertEquals(withCache.alignTime, neverRested.alignTime, 0.0)
        assertEquals(withCache.alignYawError, neverRested.alignYawError, 0.0)
        assertEquals(withCache.alignTrackError, neverRested.alignTrackError, 0.0)
        assertTrue(
            "the armed pause changed nothing",
            armed.alignTime != withCache.alignTime ||
                    armed.alignYawError != withCache.alignYawError ||
                    armed.alignTrackError != withCache.alignTrackError
        )
    }

    /**
     * Measures heading aiding with the Kalman attitude when its accelerometer correction is paused
     * while the processor is not stationary, and with shorter initialisation windows (#81). It
     * prints `HEADING|pause|...` lines and asserts only what always holds: no run throws, the
     * default configuration aligns every seed and every printed figure that exists is finite.
     * Decision and figures: see the documentation of the class and `HeadingAidingSettings`.
     *
     * The complementary filter (`ComplementaryAttitudeProcessor`, the filter of
     * [Source.COMPLEMENTARY]) was also measured with this pause, by setting its mutable
     * `accelerationGate` to a value no sample passes while paused (exactly "no tilt correction"),
     * and is rejected with heading aiding; see "Complementary attitude" in the documentation of
     * the class. Those cells were removed with the rejection.
     *
     * Another finding: the walk of the scenario starts moving at once, so the stationarity
     * detector never reports rest before the first stop (20 to 35 s) and `TiltCorrectionPause`,
     * which pauses only after a first rest, does nothing before the alignment. The cells with
     * `armed` start the pause after [PAUSE_WARM_UP_SECONDS], as if the device had been at rest before;
     * the cells with `unarmed` show that without it nothing changes.
     */
    @Test
    fun convergence_tiltPauseAndInitialisationWindows_isMeasuredForTheKalmanAttitude() {
        val cells = pauseCells()
        val start = System.nanoTime()
        val converged = gather(SEEDS) { rate, seed ->
            val streams = streams(rate, seed, false)
            cells.map { Key(rate, it) to run(streams, it) }
        }
        val aligned = gather(DECISION_SEEDS) { rate, seed ->
            val streams = streams(rate, seed, false, ALIGNMENT_RUN_SECONDS)
            cells.map { Key(rate, it) to run(streams, it, untilAligned = true) }
        }
        println(
            "HEADING|pause|measurement|%d cells|%.1f s".format(cells.size, (System.nanoTime() - start) * 1e-9)
        )
        println(
            "HEADING|pause|columns|cell|rate|initialisation: runs, aligned, never aligned, median alignment " +
                    "time, yaw error rms at alignment, share below 45 deg, inertial track error before the " +
                    "alignment (rms and max over the fixes)|convergence: runs, aligned, yaw error rms at " +
                    "30 s and 60 s, share within 2 sigma at 30 s and 60 s, horizontal position error mean " +
                    "at 30 s and 60 s"
        )
        for (config in cells) {
            for (rate in ScenarioSupport.RATES_HZ) {
                val alignment = checkNotNull(aligned[Key(rate, config)])
                val convergence = checkNotNull(converged[Key(rate, config)])
                println(measurementLine("pause", pauseLabel(config), config, rate, alignment, convergence))
                if (config == cells.first()) {
                    assertTrue("$rate Hz: not every seed aligned", convergence.none { it.alignTime.isNaN() })
                }
                for (run in convergence.filter { !it.alignTime.isNaN() }) {
                    assertTrue(run.at30.yawError.isFinite() && run.end.yawError.isFinite())
                }
            }
        }
    }

    /**
     * Measures heading aiding with the pedestrian dead reckoning of #62 switched on (#81): each
     * step is a horizontal velocity update along the walking direction, whose `H` has a heading
     * term while heading aiding is on, so the steps carry information on the heading between the
     * fixes and bound the velocity of the inertial track before the alignment. It prints
     * `HEADING|steps|...` lines for the true and the Kalman attitude, without the step model, with
     * the default step length and with the step length of the simulated walk
     * ([PedestrianScenarioSupport.TRUE_C0]), and asserts only what always holds: no run throws, the
     * combination without the step model aligns every seed and every printed figure that exists is
     * finite.
     *
     * Measured (start yaw 0, 50 / 200 / 500 Hz, yaw error rms over 10 seeds at 30 s and at 60 s):
     * - Kalman attitude: 31.1 / 35.8 / 27.4 and 29.0 / 22.0 / 19.0 degrees without the step model;
     *   16.5 / 14.6 / 13.4 and 14.1 / 16.1 / 15.8 with the default step length; 16.4 / 13.9 / 13.0
     *   and 16.4 / 13.6 / 14.7 with the true one. The error of the inertial track before the
     *   alignment (rms) goes from 6.14 / 5.04 / 2.34 m to about 1.5 m and to about 0.3 m.
     * - true attitude: 19.8 / 19.6 / 19.4 and 15.8 / 15.9 / 15.5 degrees without it; about 13.5 and
     *   14.4 to 15.0 with the default step length; about 12.4 and 12.2 to 12.6 with the true one.
     * - not solved: at 50 Hz with the Kalman attitude 17 to 22 of the 94 step updates are rejected
     *   and the mean position error at 60 s is 47 to 55 m (34.6 m without the step model); with the
     *   true step length the alignment is earlier (9.5 s against 12.5 s) and worse (30.9 degrees
     *   rms, 0.80 to 0.825 of 40 seeds below 45 degrees against 0.925 to 0.95).
     */
    @Test
    fun convergence_stepModel_isMeasuredForTheTrueAndKalmanAttitudes() {
        val cells = stepCells()
        val start = System.nanoTime()
        val converged = gather(SEEDS) { rate, seed ->
            val streams = streams(rate, seed, false)
            cells.map { Key(rate, it) to run(streams, it) }
        }
        val aligned = gather(DECISION_SEEDS) { rate, seed ->
            val streams = streams(rate, seed, false, ALIGNMENT_RUN_SECONDS)
            cells.map { Key(rate, it) to run(streams, it, untilAligned = true) }
        }
        println(
            "HEADING|steps|measurement|%d cells|%.1f s".format(cells.size, (System.nanoTime() - start) * 1e-9)
        )
        for (config in cells) {
            for (rate in ScenarioSupport.RATES_HZ) {
                val alignment = checkNotNull(aligned[Key(rate, config)])
                val convergence = checkNotNull(converged[Key(rate, config)])
                println(measurementLine("steps", stepLabel(config), config, rate, alignment, convergence))
                if (config.stepLengthC0.isNaN()) {
                    assertTrue("$rate Hz: not every seed aligned", convergence.none { it.alignTime.isNaN() })
                }
                for (run in convergence.filter { !it.alignTime.isNaN() }) {
                    assertTrue(run.at30.yawError.isFinite() && run.end.yawError.isFinite())
                }
            }
        }
    }

    /** Combinations of the measurement of the step model: per source, off, default and true step length. */
    private fun stepCells(): List<Config> = HEADING_AIDING_SOURCES.flatMap { source ->
        val base = Config(source, START_YAWS_DEG.first())
        listOf(
            base,
            base.copy(stepLengthC0 = StepLengthSettings.DEFAULT_C0),
            base.copy(stepLengthC0 = PedestrianScenarioSupport.TRUE_C0)
        )
    }

    /** Name of the settings of a combination of the measurement of the step model. */
    private fun stepLabel(config: Config) =
        if (config.stepLengthC0.isNaN()) "step model=off" else "step model c0=%.2f m".format(config.stepLengthC0)

    /** Combinations of the measurement of the tilt pause, the first one being the default one. */
    private fun pauseCells(): List<Config> {
        val base = Config(Source.KALMAN, START_YAWS_DEG.first())
        val armed = base.copy(tiltPauseSeconds = 10.0, pauseArmedAtStart = true)
        return listOf(
            base,
            armed.copy(tiltPauseSeconds = 4.0),
            armed,
            armed.copy(tiltPauseSeconds = 20.0),
            // a pause that no rest has armed
            base.copy(tiltPauseSeconds = 10.0),
            // the windows, one at a time, without and with the pause
            base.copy(initDistanceMeters = 4.0),
            base.copy(maxInitialYawStandardDeviationRad = 0.35),
            base.copy(initBufferCapacity = 3),
            armed.copy(maxInitialYawStandardDeviationRad = 0.35),
            armed.copy(initBufferCapacity = 3)
        )
    }

    /**
     * One line of a measurement (`test`, with the settings named by `label`): a combination (one
     * start yaw) at a rate, with the runs until the alignment (one per seed of [DECISION_SEEDS]) and
     * the runs of the whole scenario (one per seed of [SEEDS]).
     */
    private fun measurementLine(
        test: String,
        label: String,
        config: Config,
        rate: Int,
        alignment: List<RunResult>,
        convergence: List<RunResult>
    ): String {
        val times = alignment.filter { !it.alignTime.isNaN() }.map { it.alignTime }
        val errors = alignment.filter { !it.alignTime.isNaN() }.map { abs(it.alignYawError) }
        val fixes = alignment.sumOf { it.preTrackCount }
        val trackRms = if (fixes == 0) Double.NaN else sqrt(alignment.sumOf { it.preTrackSumSquares } / fixes)
        val ok = convergence.filter { !it.alignTime.isNaN() }
        val at30 = ok.map { it.at30 }
        val end = ok.map { it.end }
        return ("HEADING|%s|%s|%s|start yaw=%.0f deg|%d Hz|init: n=%d aligned=%d never=%d " +
                "median t=%.1f s yaw rms=%.1f deg below 45 deg=%.3f track rms=%.2f m max=%.2f m|" +
                "conv: n=%d aligned=%d 30 s rms=%.1f deg 60 s rms=%.1f deg within 2 sigma=%.2f/%.2f " +
                "position error mean=%.2f/%.2f m|steps=%.0f updates=%.0f rejected=%.0f").format(
            test, config.source.label, label, config.startYawDeg, rate, alignment.size,
            times.size, alignment.size - times.size,
            if (times.isEmpty()) Double.NaN else median(times),
            if (errors.isEmpty()) Double.NaN else deg(rms(errors)),
            belowDecisionYaw(alignment).toDouble() / alignment.size, trackRms,
            alignment.maxOf { it.preTrackMax }, convergence.size, ok.size,
            if (ok.isEmpty()) Double.NaN else deg(rms(at30.map { it.yawError })),
            if (ok.isEmpty()) Double.NaN else deg(rms(end.map { it.yawError })),
            if (ok.isEmpty()) Double.NaN else shareWithin(at30),
            if (ok.isEmpty()) Double.NaN else shareWithin(end),
            if (ok.isEmpty()) Double.NaN else at30.map { it.positionError }.average(),
            if (ok.isEmpty()) Double.NaN else end.map { it.positionError }.average(),
            convergence.map { it.steps }.average(), convergence.map { it.stepUpdates }.average(),
            convergence.map { it.rejectedStepUpdates }.average()
        )
    }

    /** Name of the settings of a combination of the measurement of the tilt pause. */
    private fun pauseLabel(config: Config) =
        ("pause=%s|init distance=%.0f m|max yaw sigma=%.2f rad|buffer=%d").format(
            if (config.tiltPauseSeconds == 0.0) "off" else
                "%.0f s %s".format(
                    config.tiltPauseSeconds, if (config.pauseArmedAtStart) "armed" else "unarmed"
                ),
            config.initDistanceMeters, config.maxInitialYawStandardDeviationRad,
            config.initBufferCapacity
        )

    /**
     * What holds of Task 9.2 with the true attitude: every seed is aligned before 30 s, at least
     * 90% of the errors are within twice the reported sigma, the error over the seeds (rms) is
     * below 3 times the information bound and it is smaller at 60 s than at 30 s.
     */
    @Test
    fun convergence_trueAttitude_alignsBefore30sAndIsConsistentWithTheReportedSigma() {
        val verdict = convergence(Source.TRUE)

        assertNone(verdict.notAligned)
        assertNone(verdict.inconsistent)
        assertNone(verdict.rmsAboveBound)
        assertNone(verdict.notImproving)
    }

    @Ignore(
        "Known limit (#58, Task 9.2): with the true attitude and TYPICAL_PHONE sensors the yaw " +
                "error is not below 3 times the information bound in every seed: up to 48.6 " +
                "degrees at 30 s against 29.3, and 36.9 degrees at 60 s against 22.5 (rms 19.8 and " +
                "15.9 degrees, about twice the bound of 9.8 and 7.5). The coarse initialisation is " +
                "accepted at 12.5 s with a predicted yaw sigma of 24 degrees (the threshold is " +
                "0.5 rad), and the heading process noise of the filter lets its variance grow " +
                "between turns, so the fixes are not used as the bound assumes; with ideal sensors " +
                "the figures are the same. The reported sigma covers the error."
    )
    @Test
    fun convergence_trueAttitude_yawErrorOfEverySeedIsBelowThreeTimesTheInformationBound() {
        assertNone(convergence(Source.TRUE).aboveBound)
    }

    @Test
    fun convergence_kalmanAttitude_alignsBefore30s() {
        assertNone(convergence(Source.KALMAN).notAligned)
    }

    @Ignore(
        "Known limit (#58, Task 9.2): with the Kalman attitude the yaw error is neither below 3 " +
                "times the information bound (rms 27.4 to 35.8 degrees at 30 s against 29.3 at 50 " +
                "and 200 Hz, up to 56.9 degrees in one seed at 60 s against 22.5) nor covered by " +
                "the reported sigma (0.6 to 1.0 of the seeds within 2 sigma). The attitude filter " +
                "takes the accelerations of the walk as tilt, so the inertial track of the 12.5 to " +
                "15.5 s before the alignment is wrong by 9 to 18 m and the rigid fit of the coarse " +
                "initialisation is taken from it; that error is not in its predicted sigma. Measured in " +
                "#81 (test convergence_tiltPauseAndInitialisationWindows_isMeasuredForTheKalmanAttitude): " +
                "the tilt pause of maxTiltCorrectionPauseSeconds does not arm before the first stop " +
                "of the walk, so it changes nothing before the alignment; armed after 2 s of " +
                "convergence it is no better (31 to 53 degrees rms at 30 s against 27 to 36 off); " +
                "initDistanceMeters 8, 6 and 4 give identical results, a maxInitialYawStandardDeviationRad " +
                "of 0.35 only delays the alignment and a smaller initBufferCapacity is mixed or worse."
    )
    @Test
    fun convergence_kalmanAttitude_yawErrorIsBelowThreeTimesTheInformationBoundAndConsistent() {
        val verdict = convergence(Source.KALMAN)

        assertNone(verdict.aboveBound)
        assertNone(verdict.inconsistent)
    }

    /**
     * With the step model of #62 (default step length) and the true attitude: every seed is
     * aligned before 30 s, at least 90% of the errors are within twice the reported sigma and the
     * error over the seeds (rms) is below 3 times the information bound.
     */
    @Test
    fun convergence_stepModel_trueAttitude_alignsBefore30sAndIsConsistentWithTheReportedSigma() {
        val verdict = convergence(Source.TRUE, stepLengthC0 = StepLengthSettings.DEFAULT_C0)

        assertNone(verdict.notAligned)
        assertNone(verdict.inconsistent)
        assertNone(verdict.rmsAboveBound)
    }

    /**
     * With the step model of #62 (default step length) and the Kalman attitude, what #81 asks for:
     * every seed is aligned before 30 s, at least 90% of the errors are within twice the reported
     * sigma and the error over the seeds (rms) is below 3 times the information bound.
     */
    @Test
    fun convergence_stepModel_kalmanAttitude_alignsBefore30sAndIsConsistentWithTheReportedSigma() {
        val verdict = convergence(Source.KALMAN, stepLengthC0 = StepLengthSettings.DEFAULT_C0)

        assertNone(verdict.notAligned)
        assertNone(verdict.inconsistent)
        assertNone(verdict.rmsAboveBound)
    }

    @Ignore(
        "Known limit (#81): with the step model of #62 and the Kalman attitude the yaw error over " +
                "the seeds (rms) is below 3 times the information bound, but not in every seed: at " +
                "60 s the largest is 31.1 / 38.1 / 37.2 degrees at 50 / 200 / 500 Hz against 22.5 " +
                "(at 30 s it is below: 29.2 / 21.5 / 20.1 against 29.3). The true attitude has the " +
                "same limit without the step model (#58)."
    )
    @Test
    fun convergence_stepModel_kalmanAttitude_yawErrorOfEverySeedIsBelowThreeTimesTheInformationBound() {
        assertNone(convergence(Source.KALMAN, stepLengthC0 = StepLengthSettings.DEFAULT_C0).aboveBound)
    }

    /**
     * The step model must not make the position at the end of the walk worse. It prints the mean
     * horizontal position error at 60 s with and without it.
     */
    @Ignore(
        "Known limit (#81, #62): at 50 Hz with the Kalman attitude the step model makes the " +
                "position at 60 s worse (mean 47.4 m against 34.6 m, largest 105 m; 17 of the 94 " +
                "step updates are rejected by the gate), although the heading is better: the " +
                "attitude of the Kalman filter diverges at 50 Hz in some seeds. At 200 and 500 Hz " +
                "it is better (2.43 and 2.86 m against 4.59 and 5.71 m, no update rejected)."
    )
    @Test
    fun convergence_stepModel_kalmanAttitude_positionErrorIsNotAboveTheOneWithoutTheStepModel() {
        val failures = ArrayList<String>()
        for (yaw in START_YAWS_DEG) {
            for (rate in ScenarioSupport.RATES_HZ) {
                val off = results(rate, Config(Source.KALMAN, yaw)).map { it.end.positionError }.average()
                val runs = results(rate, Config(Source.KALMAN, yaw, stepLengthC0 = StepLengthSettings.DEFAULT_C0))
                val on = runs.map { it.end.positionError }.average()
                println(
                    ("HEADING|steps|position|kalman|start yaw=%.0f deg|%d Hz|mean error at 60 s off=%.2f m " +
                            "on=%.2f m max on=%.2f m|step updates=%.1f rejected=%.1f").format(
                        yaw, rate, off, on, runs.maxOf { it.end.positionError },
                        runs.map { it.stepUpdates }.average(), runs.map { it.rejectedStepUpdates }.average()
                    )
                )
                if (!(on <= off)) {
                    failures.add("kalman, start yaw $yaw, $rate Hz: $on m with the step model, $off m without")
                }
            }
        }
        assertNone(failures)
    }

    /**
     * The step model must keep the convergence: the yaw error over the seeds (rms) at 60 s must be
     * below the one at 30 s, as it is without the step model with the true attitude.
     */
    @Ignore(
        "Known limit (#81): with the step model of #62 the yaw error over the seeds (rms) is not " +
                "smaller at 60 s than at 30 s: 13.4 / 13.6 / 13.7 degrees at 30 s and 14.4 / 14.9 / " +
                "15.0 at 60 s with the true attitude (50 / 200 / 500 Hz), 14.6 and 13.4 against " +
                "16.1 and 15.8 with the Kalman one at 200 and 500 Hz (at 50 Hz it improves, 16.5 to " +
                "14.1). Without the step model it improves (19.4 to 19.8 against 15.5 to 15.9 with " +
                "the true attitude), from a larger error at 30 s. Not explained."
    )
    @Test
    fun convergence_stepModel_yawErrorIsSmallerAt60sThanAt30s() {
        val failures = ArrayList<String>()
        for (source in HEADING_AIDING_SOURCES) {
            failures.addAll(convergence(source, stepLengthC0 = StepLengthSettings.DEFAULT_C0).notImproving)
        }
        assertNone(failures)
    }

    /**
     * The step model with the default [PoseFilterSettings] (the gate of the position fixes of #59
     * as a caller gets it) and the true attitude: aligned before 30 s, consistent with the reported
     * sigma and below 3 times the information bound (rms).
     */
    @Test
    fun convergence_stepModel_defaultGateOfTheFixes_trueAttitude_alignsBefore30sAndIsConsistentWithTheReportedSigma() {
        val verdict = convergence(Source.TRUE, defaultGate = true, stepLengthC0 = StepLengthSettings.DEFAULT_C0)

        assertNone(verdict.notAligned)
        assertNone(verdict.inconsistent)
        assertNone(verdict.rmsAboveBound)
    }

    /**
     * The step model with the default [PoseFilterSettings] and the Kalman attitude: what a caller
     * that follows the documentation runs.
     */
    @Test
    fun convergence_stepModel_defaultGateOfTheFixes_kalmanAttitude_alignsBefore30sAndIsConsistentWithTheReportedSigma() {
        val verdict = convergence(Source.KALMAN, defaultGate = true, stepLengthC0 = StepLengthSettings.DEFAULT_C0)

        assertNone(verdict.notAligned)
        assertNone(verdict.inconsistent)
        assertNone(verdict.rmsAboveBound)
    }

    /**
     * The same runs with inertial sensors without errors, to separate what the estimator does
     * from what the errors of the sensors and of the attitude source add.
     */
    @Test
    fun convergence_idealSensors_isMeasuredForTheTrueAndKalmanAttitudes() {
        for (source in IDEAL_SOURCES) {
            val verdict = convergence(source, idealSensors = true)

            assertNone(verdict.notAligned)
        }
    }

    /**
     * The same runs with the synthetic fixes of the fixture as they are, whose errors are
     * correlated between consecutive seeds (see [FixNoise]): the figures of "seeds 1 to 10 of
     * `WalkingWifiScenario.standard`", for the record.
     */
    @Test
    fun convergence_fixesOfTheFixtureSeeds_isMeasuredForTheTrueAndKalmanAttitudes() {
        for (source in IDEAL_SOURCES) {
            assertNone(convergence(source, noise = FixNoise.FIXTURE).notAligned)
        }
        assertNone(convergence(Source.TRUE, idealSensors = true, noise = FixNoise.FIXTURE).notAligned)
    }

    /**
     * The same runs with the default gate of the position fixes of #59 (99 % gate, noise
     * inflation, rate limit per source and re-initialisation), which every other scenario of this
     * class opens: the default configuration of a processor with heading aiding. With the true
     * attitude what holds with the open gate holds too (19.1 to 19.4 degrees rms at 30 s and 15.1 to
     * 15.6 at 60 s, against 19.4 to 19.8 and 15.5 to 15.9).
     */
    @Test
    fun convergence_defaultGateOfTheFixes_trueAttitude_alignsBefore30sAndIsConsistentWithTheReportedSigma() {
        val verdict = convergence(Source.TRUE, defaultGate = true)

        assertNone(verdict.notAligned)
        assertNone(verdict.inconsistent)
        assertNone(verdict.rmsAboveBound)
        assertNone(verdict.notImproving)
    }

    @Test
    fun convergence_defaultGateOfTheFixes_kalmanAttitude_alignsBefore30s() {
        assertNone(convergence(Source.KALMAN, defaultGate = true).notAligned)
    }

    @Ignore(
        "Known limit (#59 on top of #58): with the Kalman attitude and the default gate of the " +
                "fixes the yaw error is 26.8 to 36.7 degrees rms at 30 s and 18.2 to 33.9 at 60 s " +
                "(27.4 to 35.8 and 19.0 to 29.0 with the gate open), above 3 times the information " +
                "bound at 50 and 200 Hz and not covered by the reported sigma (0.4 to 0.8 of the " +
                "seeds within 2 sigma at 60 s), and the mean position error at 60 s is 6.6 to " +
                "53.9 m (4.6 to 34.6 m with the gate open). The inertial track of this source is " +
                "wrong by metres per second (the attitude filter takes the accelerations of the " +
                "walk as tilt), so correct fixes fall outside the gate and are dropped."
    )
    @Test
    fun convergence_defaultGateOfTheFixes_kalmanAttitude_yawErrorIsBelowThreeTimesTheInformationBoundAndConsistent() {
        val verdict = convergence(Source.KALMAN, defaultGate = true)

        assertNone(verdict.rmsAboveBound)
        assertNone(verdict.inconsistent)
    }

    @Test
    fun convergence_errorDoesNotDependOnTheStartYawBeyondTheSeedSpread() {
        println(HEADER)
        for (source in listOf(Source.TRUE, Source.KALMAN)) {
            for (rate in ScenarioSupport.RATES_HZ) {
                for (checkpoint in CHECKPOINTS) {
                    val perYaw = START_YAWS_DEG.map { yaw ->
                        results(rate, Config(source, yaw)).map { checkpoint.of(it).yawError }
                    }
                    val rms = perYaw.map { rms(it) }
                    val spread = perYaw.maxOf { std(it) }
                    // the same seed has the same fixes: how far the start yaw alone moves the error
                    var sameSeed = 0.0
                    for (seed in perYaw.first().indices) {
                        val values = perYaw.map { it[seed] }
                        sameSeed = max(sameSeed, values.max() - values.min())
                    }
                    val range = rms.max() - rms.min()
                    println(
                        ("HEADING|start yaw dependence|%s|%d Hz|%s|rms per start yaw=%s deg|" +
                                "range of the rms=%.2e deg|seed spread (std)=%.3f deg|" +
                                "largest change of one seed with the start yaw=%.2e deg").format(
                            source.label, rate, checkpoint.label,
                            rms.joinToString("/") { "%.2f".format(deg(it)) }, deg(range),
                            deg(spread), deg(sameSeed)
                        )
                    )
                    assertTrue(
                        "${source.label} $rate Hz ${checkpoint.label}: rms range ${deg(range)} deg " +
                                "above the seed spread ${deg(spread)} deg",
                        range <= spread
                    )
                }
            }
        }
    }

    @Test
    fun driftingSource_withoutAiding_headingErrorGrowsWithTheDrift() {
        println(HEADER)
        for (rate in ScenarioSupport.RATES_HZ) {
            var previous = -1.0
            for (drift in DRIFTS_DEG_PER_MIN) {
                val runs = results(rate, Config(Source.TRUE, DRIFT_START_YAW_DEG, drift, aided = false))
                val end = runs.map { it.end.yawError }
                // the alignment stays at the start yaw while the injected heading drifts away
                val expected = -Math.toRadians(drift) / SECONDS_PER_MINUTE * runs.first().end.time
                println(
                    ("HEADING|drift|no aiding (true start alignment given, no fixes)|" +
                            "drift=%.0f deg/min|%d Hz|n=%d|yaw error 30 s: mean=%.3f deg|" +
                            "60 s: mean=%.3f deg max abs=%.3f deg|-drift x time=%.3f deg|" +
                            "position error 60 s: mean=%.2f m max=%.2f m").format(
                        drift, rate, runs.size, deg(runs.map { it.at30.yawError }.average()),
                        deg(end.average()), deg(end.maxOf { abs(it) }), deg(expected),
                        runs.map { it.end.positionError }.average(),
                        runs.maxOf { it.end.positionError }
                    )
                )
                for (value in end) {
                    assertEquals(
                        "$rate Hz drift $drift: the error is the accumulated drift",
                        expected, value, UNAIDED_TOLERANCE_RAD
                    )
                }
                val mean = end.map { abs(it) }.average()
                assertTrue("$rate Hz drift $drift: grows with the drift", mean > previous)
                previous = mean
            }
        }
    }

    /**
     * What holds of "with aiding the heading error stays within the bound": the error with
     * aiding does not grow with the drift of the source (the difference to the run without drift
     * is within the seed spread), with and without the removal of the estimated drift.
     */
    @Test
    fun driftingSource_withAiding_headingErrorDoesNotGrowWithTheDrift() {
        println(HEADER)
        for (estimate in booleanArrayOf(false, true)) {
            for (rate in ScenarioSupport.RATES_HZ) {
                var reference = Double.NaN
                var spread = Double.NaN
                for (drift in DRIFTS_DEG_PER_MIN) {
                    val config =
                        Config(Source.TRUE, DRIFT_START_YAW_DEG, drift, estimateDrift = estimate)
                    val runs = results(rate, config)
                    println(
                        line(
                            "drift", "true|estimateHeadingDrift=$estimate|drift=%.0f deg/min".format(drift),
                            rate, runs
                        )
                    )
                    val end = runs.map { it.end.yawError }
                    if (reference.isNaN()) {
                        reference = rms(end)
                        spread = std(end)
                    }
                    assertTrue(
                        "estimate $estimate, $rate Hz, drift $drift: rms ${deg(rms(end))} deg at 60 s, " +
                                "${deg(reference)} deg without drift, seed spread ${deg(spread)} deg",
                        rms(end) <= reference + spread
                    )
                }
            }
        }
        for (rate in ScenarioSupport.RATES_HZ) {
            val runs = results(rate, Config(Source.KALMAN, DRIFT_START_YAW_DEG, estimateDrift = true))
            println(line("drift", "kalman|estimateHeadingDrift=true|drift=0 deg/min", rate, runs))
        }
    }

    /**
     * The default of [HeadingAidingSettings.estimateHeadingDrift] follows the measurement: it is
     * `true` only if removing the estimated drift gives a smaller yaw error at 60 s by more than
     * the seed spread for some drift rate, and not a larger one by more than the seed spread for
     * any. The errors of the three rates are pooled; the seed spread is the standard deviation
     * of the error over those runs without the removal.
     */
    @Test
    fun estimateHeadingDrift_defaultIsTheValueTheMeasuredRuleGives() {
        println(HEADER)
        var better = false
        var worse = false
        val rows = DRIFTS_DEG_PER_MIN.map { Source.TRUE to it } + (Source.KALMAN to 0.0)
        for ((source, drift) in rows) {
            val off = ScenarioSupport.RATES_HZ.flatMap { rate ->
                results(rate, Config(source, DRIFT_START_YAW_DEG, drift)).map { it.end.yawError }
            }
            val on = ScenarioSupport.RATES_HZ.flatMap { rate ->
                results(rate, Config(source, DRIFT_START_YAW_DEG, drift, estimateDrift = true))
                    .map { it.end.yawError }
            }
            val spread = std(off)
            val difference = rms(off) - rms(on)
            if (difference > spread) better = true
            if (-difference > spread) worse = true
            println(
                ("HEADING|drift decision|%s|drift=%.0f deg/min|n=%d|yaw error 60 s rms: off=%.3f deg " +
                        "on=%.3f deg|off - on=%.3f deg|seed spread (std, off)=%.3f deg|" +
                        "runs where on is better=%d of %d|largest change of one run=%.3f deg").format(
                    source.label, drift, off.size, deg(rms(off)), deg(rms(on)), deg(difference),
                    deg(spread), off.indices.count { abs(on[it]) < abs(off[it]) }, off.size,
                    deg(off.indices.maxOf { abs(abs(on[it]) - abs(off[it])) })
                )
            )
        }
        val decision = better && !worse
        println(
            "HEADING|drift decision|estimateHeadingDrift default by the rule=$decision|" +
                    "current default=${HeadingAidingSettings.DEFAULT_ESTIMATE_HEADING_DRIFT}"
        )
        assertEquals(decision, HeadingAidingSettings.DEFAULT_ESTIMATE_HEADING_DRIFT)
        assertEquals(decision, HeadingAidingSettings().estimateHeadingDrift)
    }

    /**
     * During the stop, with the fixes withheld, only zero updates act. Their heading gain row is
     * zero, so the heading correction can only change by the twist that tilt corrections about
     * different axes leave when they are composed: at most the product of the largest tilt of
     * the accumulated correction and the tilt applied during the stop.
     */
    @Test
    fun stop_withFixesWithheld_zeroUpdatesLeaveTheHeadingCorrectionWithinASecondOrderTwist() {
        println(HEADER)
        for (estimate in booleanArrayOf(false, true)) {
            for (rate in ScenarioSupport.RATES_HZ) {
                val config = Config(
                    Source.TRUE, STOP_START_YAW_DEG, fixes = FixPolicy.WITHHELD_IN_STOP,
                    estimateDrift = estimate
                )
                val runs = results(rate, config)
                val change = runs.maxOf { abs(it.stopLastCorrection - it.stopFirstCorrection) }
                val deviation = runs.maxOf { it.stopMaxDeviation }
                println(
                    ("HEADING|stop|fixes withheld during the stop|estimateHeadingDrift=%s|%d Hz|" +
                            "n=%d|stop samples=%d|stationary samples: min=%d|" +
                            "heading correction last - first: max abs=%.3e rad (%.5f deg)|" +
                            "max deviation from the first=%.3e rad|exactly equal in %d of %d runs|" +
                            "tilt of the attitude correction: max=%.3e rad|tilt applied during " +
                            "the stop: max=%.3e rad|deviation / (tilt x applied tilt): max=%.3f|" +
                            "heading correction at the stop: mean abs=%.3f deg").format(
                        estimate, rate, runs.size, runs.first().stopSamples,
                        runs.minOf { it.stopStationarySamples }, change, deg(change), deviation,
                        runs.count { it.stopLastCorrection == it.stopFirstCorrection }, runs.size,
                        runs.maxOf { it.stopMaxTilt }, runs.maxOf { it.stopTiltPath },
                        runs.maxOf { it.stopMaxDeviation / (it.stopMaxTilt * it.stopTiltPath) },
                        deg(runs.map { abs(it.stopFirstCorrection) }.average())
                    )
                )
                if (estimate) {
                    // measured only: the removal of the estimated drift turns the heading
                    continue
                }
                for (run in runs) {
                    assertEquals(HeadingAidingState.ALIGNED, run.stopState)
                    assertTrue("$rate Hz: stop of ${run.stopSamples} samples", run.stopSamples > 4 * rate)
                    assertTrue(
                        "$rate Hz: zero updates applied (${run.stopStationarySamples} samples)",
                        run.stopStationarySamples > rate
                    )
                    assertTrue(
                        "$rate Hz: heading correction moved ${run.stopMaxDeviation} rad, tilt " +
                                "${run.stopMaxTilt} rad, applied ${run.stopTiltPath} rad",
                        run.stopMaxDeviation <= run.stopMaxTilt * run.stopTiltPath
                    )
                }
            }
        }
    }

    @Test
    fun fixesStoppedAt30s_isLostAfterTheTimeoutWithAGrowingSigmaAndAlignedAgainWhenTheyResume() {
        println(HEADER)
        for (case in LOSS_CASES) {
            for (rate in ScenarioSupport.RATES_HZ) {
                val runs = results(rate, case.config)
                println(
                    ("HEADING|loss|fixes stopped at 30 s|timeout=%.0f s|%d Hz|n=%d|" +
                            "LOST at %.3f to %.3f s|ALIGNED again at %.3f to %.3f s|" +
                            "sigma at LOST: mean=%.3f deg|sigma at the last LOST sample: mean=%.3f deg|" +
                            "sigma growth while LOST: mean=%.4f deg/s|smallest step of the sigma=%.3e rad|" +
                            "largest change of the heading correction while LOST=%.3e rad|" +
                            "tilt of the attitude correction: max=%.3e rad|tilt applied while LOST: " +
                            "max=%.3e rad|change / (tilt x applied tilt): max=%.3f|" +
                            "yaw error at the last LOST sample: rms=%.2f deg|at the end: rms=%.2f deg").format(
                        case.config.timeoutSeconds, rate, runs.size, runs.minOf { it.lostTime },
                        runs.maxOf { it.lostTime }, runs.minOf { it.realignedTime },
                        runs.maxOf { it.realignedTime }, deg(runs.map { it.lostSigma }.average()),
                        deg(runs.map { it.lostLastSigma }.average()),
                        deg(runs.map { (it.lostLastSigma - it.lostSigma) / (it.lostLastTime - it.lostTime) }.average()),
                        -runs.maxOf { it.lostSigmaDecrease }, runs.maxOf { it.lostCorrectionChange },
                        runs.maxOf { it.lostMaxTilt }, runs.maxOf { it.lostTiltPath },
                        runs.maxOf { it.lostCorrectionChange / (it.lostMaxTilt * it.lostTiltPath) },
                        deg(rms(runs.map { it.lostLastYawError })), deg(rms(runs.map { it.end.yawError }))
                    )
                )
                for (run in runs) {
                    assertEquals(HeadingAidingState.ALIGNED, run.at30.state)
                    // the first sample more than the timeout after the timestamp of the last fix
                    assertTrue("$rate Hz: LOST at ${run.lostTime} s", run.lostTime > case.lostSeconds)
                    assertTrue(
                        "$rate Hz: LOST at ${run.lostTime} s",
                        run.lostTime <= case.lostSeconds + SAMPLE_SLACK / rate
                    )
                    assertTrue("$rate Hz: LOST for ${run.lostSamples} samples", run.lostSamples > 1)
                    assertTrue(
                        "$rate Hz: sigma decreased ${run.lostSigmaDecrease} rad while LOST",
                        run.lostSigmaDecrease <= 0.0
                    )
                    assertTrue("$rate Hz: sigma grew", run.lostLastSigma > run.lostSigma)
                    // no fix and no zero update: only the removal of the tilt drift acts, which
                    // leaves the same second-order twist as the zero updates of a stop
                    assertTrue(
                        "$rate Hz: heading correction moved ${run.lostCorrectionChange} rad while LOST",
                        run.lostCorrectionChange <= run.lostMaxTilt * run.lostTiltPath
                    )
                    // the first fix delivered again
                    assertTrue(
                        "$rate Hz: ALIGNED at ${run.realignedTime} s",
                        run.realignedTime >= case.resumeSeconds
                    )
                    assertTrue(
                        "$rate Hz: ALIGNED at ${run.realignedTime} s",
                        run.realignedTime <= case.resumeSeconds + SAMPLE_SLACK / rate
                    )
                    assertEquals(HeadingAidingState.ALIGNED, run.end.state)
                }
            }
        }
    }

    /**
     * Measures the coarse initialisation over 40 seeds (Task 9.5 of the plan of #58): time of
     * the alignment and yaw error at that moment, for every source, start yaw and rate, and
     * whether each combination passes the decision rule (yaw error below 45° in at least 95% of
     * the seeds). The rule itself is asserted by the `initialisation_..._isBelow45Degrees...`
     * tests.
     */
    @Test
    fun initialisation_overFortySeeds_alwaysAlignsBefore30s() {
        println(HEADER)
        for (noise in FixNoise.entries) {
            for (ideal in booleanArrayOf(false, true)) {
                for (source in IDEAL_SOURCES) {
                    for (yaw in if (ideal) doubleArrayOf(IDEAL_START_YAW_DEG) else START_YAWS_DEG) {
                        for (rate in ScenarioSupport.RATES_HZ) {
                            val config = Config(source, yaw, idealSensors = ideal, fixNoise = noise)
                            val runs = alignmentResults(rate, config)
                            println(initialisationLine(config, rate, runs))
                            assertTrue(
                                "$config, $rate Hz: every seed aligned before 30 s",
                                runs.all { it.alignTime < CHECKPOINT_SECONDS }
                            )
                        }
                    }
                }
            }
        }
        for (noise in FixNoise.entries) {
            for (source in IDEAL_SOURCES) {
                val failing = decisionRuleFailures(source, noise)
                println(
                    "HEADING|initialisation|decision rule (below 45 deg in 95%% of 40 seeds)|%s|%s|%s|failing combinations=%d of %d"
                        .format(
                            noise.label, source.label, if (failing.isEmpty()) "PASS" else "FAIL",
                            failing.size, START_YAWS_DEG.size * ScenarioSupport.RATES_HZ.size
                        )
                )
            }
        }
    }

    @Ignore(
        "Decision rule of Task 9.5 (#58) FAILS with the true attitude: the yaw error at the " +
                "moment of alignment is below 45 degrees in 37 of 40 seeds (0.925, 0.95 needed) " +
                "for every start yaw and rate (36 of 40 with the fixes of the fixture seeds). The " +
                "initialisation is accepted with a predicted yaw sigma of 24 degrees (the " +
                "threshold is 0.5 rad), for which 45 degrees is under 2 sigma, and its first-order " +
                "sigma is optimistic at that size; with ideal sensors it is accepted one fix " +
                "earlier (9.5 s) and the share is 0.825."
    )
    @Test
    fun initialisation_trueAttitude_yawErrorAtAlignmentIsBelow45DegreesInAtLeast95PercentOfTheSeeds() {
        assertNone(decisionRuleFailures(Source.TRUE, FixNoise.INDEPENDENT))
    }

    @Ignore(
        "Decision rule of Task 9.5 (#58) FAILS with the Kalman attitude: the yaw error at the " +
                "moment of alignment is below 45 degrees in 0.55 (50 Hz), 0.55 (200 Hz) and 0.825 " +
                "(500 Hz) of 40 seeds (0.95 needed), for every start yaw. The inertial track of the " +
                "12.5 to 15.5 s before the alignment is wrong by 9 to 17 m, because the attitude " +
                "filter takes the accelerations of the walk as tilt, and the rigid fit is taken " +
                "from it (mean yaw error of -23 to -44 degrees). Measured in #81: the tilt pause does not " +
                "arm before the first stop of the walk (no change before the alignment) and armed after " +
                "2 s of convergence the share below 45 degrees is 0.125 to 0.650; shorter " +
                "initialisation windows do not help (see the convergence test of this source)."
    )
    @Test
    fun initialisation_kalmanAttitude_yawErrorAtAlignmentIsBelow45DegreesInAtLeast95PercentOfTheSeeds() {
        assertNone(decisionRuleFailures(Source.KALMAN, FixNoise.INDEPENDENT))
    }

    /**
     * The geo-reference places the map x axis along true north (bearing 0, so that
     * [MapGeoReference.trueNorthYawRad] is zero; a map x axis off true north is covered by a unit
     * test of `LocalPoseProcessorHeadingAidingTest`, not here). The map of the scenario is then
     * read as x north and y west, so the true-north heading of a direction is minus its map heading, and the heading
     * error of the frame is minus the map yaw error.
     */
    @Test
    fun geoReferencedMap_nedFrameIsValidOnceAlignedAndItsHeadingErrorIsTheMapYawError() {
        println(HEADER)
        val geoReference = MapGeoReference.fromDegrees(GEO_LATITUDE_DEG, GEO_LONGITUDE_DEG, GEO_HEIGHT)
        for (rate in ScenarioSupport.RATES_HZ) {
            val streams = streams(rate, GEO_SEED, false)
            val run = run(streams, Config(Source.TRUE, GEO_START_YAW_DEG), geoReference = geoReference)
            println(
                ("HEADING|geo-referenced|true|start yaw=%.0f deg|%d Hz|seed=%d|" +
                        "NED frame before alignment=%s|aligned at %.2f s|" +
                        "30 s: map yaw error=%.4f deg NED heading error=%.4f deg|" +
                        "60 s: map yaw error=%.4f deg NED heading error=%.4f deg|" +
                        "largest |NED heading error + map yaw error|=%.2e rad").format(
                    GEO_START_YAW_DEG, rate, GEO_SEED, run.nedFrameWhileUnaligned, run.alignTime,
                    deg(run.at30.yawError), deg(run.at30.nedHeadingError), deg(run.end.yawError),
                    deg(run.end.nedHeadingError), run.nedHeadingMismatch
                )
            )
            assertFalse("$rate Hz: no frame before the alignment", run.nedFrameWhileUnaligned)
            assertTrue("$rate Hz: aligned", run.alignTime < CHECKPOINT_SECONDS)
            assertTrue("$rate Hz: frame valid at 30 s", run.at30.nedFrameValid)
            assertTrue("$rate Hz: frame valid at the end", run.end.nedFrameValid)
            assertTrue("$rate Hz: frame valid in every aligned sample", run.nedFrameAlwaysValid)
            // the map heading grows counter-clockwise and the NED heading clockwise
            assertEquals(-run.at30.yawError, run.at30.nedHeadingError, GEO_HEADING_TOLERANCE_RAD)
            assertEquals(-run.end.yawError, run.end.nedHeadingError, GEO_HEADING_TOLERANCE_RAD)
            assertTrue(
                "$rate Hz: mismatch ${run.nedHeadingMismatch} rad",
                run.nedHeadingMismatch < GEO_HEADING_TOLERANCE_RAD
            )
        }
    }

    /**
     * Prints the table of a source (one line per start yaw and rate) and returns what does not
     * hold of the convergence criteria of Task 9.2 of the plan of #58.
     *
     * @param stepLengthC0 constant term of the step length of the pedestrian dead reckoning, in
     * meters, or `NaN` to run without it.
     */
    private fun convergence(
        source: Source,
        idealSensors: Boolean = false,
        noise: FixNoise = FixNoise.INDEPENDENT,
        defaultGate: Boolean = false,
        stepLengthC0: Double = Double.NaN
    ): Verdict {
        println(HEADER)
        val bound30 = bound(CHECKPOINT_SECONDS)
        val bound60 = bound(Double.POSITIVE_INFINITY)
        println(
            ("HEADING|bound|information bound of the yaw (1 sigma): 30 s=%.4f rad (%.2f deg)|" +
                    "60 s=%.4f rad (%.2f deg)").format(bound30, deg(bound30), bound60, deg(bound60))
        )
        val sensors = (if (idealSensors) "ideal sensors" else "TYPICAL_PHONE") + "|" + noise.label +
                (if (defaultGate) "|default gate of the fixes" else "") +
                if (stepLengthC0.isNaN()) "" else "|step model c0=%.2f m".format(stepLengthC0)
        val verdict = Verdict()
        var withinFive = 0
        var total = 0
        for (yaw in if (idealSensors) doubleArrayOf(IDEAL_START_YAW_DEG) else START_YAWS_DEG) {
            for (rate in ScenarioSupport.RATES_HZ) {
                val runs =
                    results(
                        rate,
                        Config(
                            source, yaw, idealSensors = idealSensors, fixNoise = noise,
                            defaultGate = defaultGate, stepLengthC0 = stepLengthC0
                        )
                    )
                val label = "${source.label}, $sensors, start yaw $yaw, $rate Hz"
                println(
                    line("convergence", "%s|%s|start yaw=%.0f deg".format(sensors, source.label, yaw), rate, runs)
                )
                withinFive += runs.count { abs(it.at30.yawError) <= FIVE_DEGREES_RAD }
                total += runs.size
                if (runs.any { !(it.alignTime < CHECKPOINT_SECONDS) || it.at30.state != HeadingAidingState.ALIGNED }) {
                    verdict.notAligned.add("$label: not ALIGNED before 30 s")
                }
                val max30 = runs.maxOf { abs(it.at30.yawError) }
                val max60 = runs.maxOf { abs(it.end.yawError) }
                if (!(max30 < BOUND_FACTOR * bound30)) {
                    verdict.aboveBound.add("$label: ${deg(max30)} deg at 30 s above 3 x ${deg(bound30)} deg")
                }
                if (!(max60 < BOUND_FACTOR * bound60)) {
                    verdict.aboveBound.add("$label: ${deg(max60)} deg at 60 s above 3 x ${deg(bound60)} deg")
                }
                for (checkpoint in CHECKPOINTS) {
                    val share = shareWithin(runs.map { checkpoint.of(it) })
                    if (share < MIN_CONSISTENT_SHARE) {
                        verdict.inconsistent.add("$label: $share within 2 sigma at ${checkpoint.label}")
                    }
                }
                val rms30 = rms(runs.map { it.at30.yawError })
                val rms60 = rms(runs.map { it.end.yawError })
                if (!(rms30 < BOUND_FACTOR * bound30 && rms60 < BOUND_FACTOR * bound60)) {
                    verdict.rmsAboveBound.add(
                        "$label: rms ${deg(rms30)} deg at 30 s and ${deg(rms60)} deg at 60 s above 3 x " +
                                "${deg(bound30)} and ${deg(bound60)} deg"
                    )
                }
                if (!(rms60 < rms30)) {
                    verdict.notImproving.add("$label: rms ${deg(rms30)} deg at 30 s, ${deg(rms60)} deg at 60 s")
                }
            }
        }
        println(
            ("HEADING|5 degrees|%s|%s|yaw error within 5 deg at 30 s in %d of %d runs (%.3f)|" +
                    "issue criterion \"within 5 deg after 30 s\": %s").format(
                sensors, source.label, withinFive, total, withinFive.toDouble() / total,
                if (withinFive == total) "MET" else "NOT MET"
            )
        )
        return verdict
    }

    /** Fails with the messages, one per line, unless there is none. */
    private fun assertNone(failures: List<String>) {
        assertTrue(failures.joinToString("\n", "\n"), failures.isEmpty())
    }

    /** Combinations of a source that do not pass the decision rule of the initialisation. */
    private fun decisionRuleFailures(source: Source, noise: FixNoise): List<String> {
        val failures = ArrayList<String>()
        for (yaw in START_YAWS_DEG) {
            for (rate in ScenarioSupport.RATES_HZ) {
                val runs = alignmentResults(rate, Config(source, yaw, fixNoise = noise))
                val share = belowDecisionYaw(runs).toDouble() / runs.size
                if (share < DECISION_SHARE) {
                    failures.add("${source.label}, ${noise.label}, start yaw $yaw, $rate Hz: $share below 45 deg")
                }
            }
        }
        return failures
    }

    /** Runs aligned with a yaw error below 45°; a run that did not align does not count. */
    private fun belowDecisionYaw(runs: List<RunResult>) =
        runs.count { abs(it.alignYawError) < DECISION_YAW_RAD }

    /**
     * One line of the initialisation table of a combination at a rate: when the runs align, the
     * yaw error, the reported sigma and the inertial track error at alignment, and whether the
     * decision rule passes.
     */
    private fun initialisationLine(config: Config, rate: Int, runs: List<RunResult>): String {
        val aligned = runs.filter { !it.alignTime.isNaN() }
        val errors = aligned.map { abs(it.alignYawError) }
        val times = aligned.map { it.alignTime }
        val below = belowDecisionYaw(runs)
        val share = below.toDouble() / runs.size
        return ("HEADING|initialisation|%s|%s|%s|start yaw=%.0f deg|%d Hz|seeds=%d|" +
                "aligned=%d|aligned at: min=%.2f s median=%.2f s max=%.2f s|" +
                "yaw error at alignment: rms=%.2f deg mean=%.2f deg " +
                "median abs=%.2f deg p95 abs=%.2f deg max abs=%.2f deg|" +
                "reported sigma at alignment: mean=%.2f deg|" +
                "within 2 sigma=%.3f|inertial track error at alignment: " +
                "mean=%.2f m max=%.2f m|below 45 deg: %d of %d (%.3f)|%s").format(
            if (config.idealSensors) "ideal sensors" else "TYPICAL_PHONE", config.fixNoise.label,
            config.source.label, config.startYawDeg, rate, runs.size, aligned.size, times.min(),
            median(times), times.max(), deg(rms(errors)),
            deg(aligned.map { it.alignYawError }.average()), deg(median(errors)),
            deg(Metrics.percentile(errors.toDoubleArray(), P95)), deg(errors.max()),
            deg(aligned.map { it.alignSigma }.average()),
            aligned.count { abs(it.alignYawError) <= CONSISTENCY_SIGMAS * it.alignSigma }
                .toDouble() / runs.size,
            aligned.map { it.alignTrackError }.average(), aligned.maxOf { it.alignTrackError },
            below, runs.size, share, if (share >= DECISION_SHARE) "PASS" else "FAIL"
        )
    }

    /** One line of the table of a combination: alignment, and the metrics at 30 s and 60 s. */
    private fun line(test: String, label: String, rate: Int, runs: List<RunResult>): String {
        val builder = StringBuilder()
        val aligned = runs.filter { !it.alignTime.isNaN() }
        builder.append(
            "HEADING|%s|%s|%d Hz|n=%d|aligned=%d at %.2f/%.2f/%.2f s (min/mean/max)|".format(
                test, label, rate, runs.size, aligned.size, aligned.minOfOrNull { it.alignTime } ?: Double.NaN,
                aligned.map { it.alignTime }.average(), aligned.maxOfOrNull { it.alignTime } ?: Double.NaN
            )
        )
        builder.append(
            ("yaw error at alignment: rms=%.2f deg mean=%.2f deg max=%.2f deg, sigma=%.2f deg, " +
                    "inertial track error=%.2f m|").format(
                deg(rms(aligned.map { it.alignYawError })),
                deg(aligned.map { it.alignYawError }.average()),
                deg(aligned.maxOfOrNull { abs(it.alignYawError) } ?: Double.NaN),
                deg(aligned.map { it.alignSigma }.average()),
                aligned.map { it.alignTrackError }.average()
            )
        )
        for (checkpoint in CHECKPOINTS) {
            val points = runs.map { checkpoint.of(it) }
            val errors = points.map { it.yawError }
            builder.append(
                ("%s: yaw error rms=%.2f deg mean=%.2f deg std=%.2f deg max=%.2f deg, " +
                        "sigma=%.2f deg, within 2 sigma=%.2f, within 5 deg=%.2f, " +
                        "position error mean=%.2f m max=%.2f m, |formula - yaw error| max=%.3f deg|").format(
                    checkpoint.label, deg(rms(errors)), deg(errors.average()), deg(std(errors)),
                    deg(errors.maxOf { abs(it) }), deg(points.map { it.sigma }.average()),
                    shareWithin(points),
                    errors.count { abs(it) <= FIVE_DEGREES_RAD }.toDouble() / errors.size,
                    points.map { it.positionError }.average(), points.maxOf { it.positionError },
                    deg(points.maxOf { abs(Metrics.angleDifferenceRad(it.formulaError, it.yawError)) })
                )
            )
        }
        builder.append("filter faults=%d".format(runs.sumOf { it.filterFaults }))
        return builder.toString()
    }

    /** Share of the points whose yaw error is within twice the reported standard deviation. */
    private fun shareWithin(points: List<Point>): Double =
        points.count { abs(it.yawError) <= CONSISTENCY_SIGMAS * it.sigma }.toDouble() / points.size

    /** Results of a combination at a rate, one per seed of [SEEDS], in order. */
    private fun results(rate: Int, config: Config): List<RunResult> =
        checkNotNull(campaign()[Key(rate, config)]) { "no runs of $config at $rate Hz" }

    /** Runs until the alignment of a combination at a rate, one per seed of [DECISION_SEEDS]. */
    private fun alignmentResults(rate: Int, config: Config): List<RunResult> =
        checkNotNull(alignmentCampaign()[Key(rate, config)]) { "no runs of $config at $rate Hz" }

    /**
     * Runs every combination the tests of this class use, for each rate and seed of [SEEDS]. The
     * streams of a rate and seed are simulated once, used by all its combinations and released.
     */
    private fun campaign(): Map<Key, List<RunResult>> {
        campaign?.let { return it }
        val start = System.nanoTime()
        val configs = LinkedHashSet<Config>()
        for (source in HEADING_AIDING_SOURCES) {
            for (yaw in START_YAWS_DEG) {
                configs.add(Config(source, yaw))
            }
        }
        for (drift in DRIFTS_DEG_PER_MIN) {
            configs.add(Config(Source.TRUE, DRIFT_START_YAW_DEG, drift, aided = false))
            configs.add(Config(Source.TRUE, DRIFT_START_YAW_DEG, drift))
            configs.add(Config(Source.TRUE, DRIFT_START_YAW_DEG, drift, estimateDrift = true))
        }
        configs.add(Config(Source.KALMAN, DRIFT_START_YAW_DEG, estimateDrift = true))
        configs.add(Config(Source.TRUE, STOP_START_YAW_DEG, fixes = FixPolicy.WITHHELD_IN_STOP))
        configs.add(
            Config(
                Source.TRUE, STOP_START_YAW_DEG, fixes = FixPolicy.WITHHELD_IN_STOP,
                estimateDrift = true
            )
        )
        LOSS_CASES.forEach { configs.add(it.config) }

        // the convergence runs also with the step model of #62 (default step length)
        for (source in HEADING_AIDING_SOURCES) {
            for (yaw in START_YAWS_DEG) {
                configs.add(Config(source, yaw, stepLengthC0 = StepLengthSettings.DEFAULT_C0))
                configs.add(
                    Config(source, yaw, stepLengthC0 = StepLengthSettings.DEFAULT_C0, defaultGate = true)
                )
            }
        }

        // the convergence runs also with the default gate of the position fixes
        for (source in IDEAL_SOURCES) {
            for (yaw in START_YAWS_DEG) {
                configs.add(Config(source, yaw, defaultGate = true))
            }
        }

        for (source in IDEAL_SOURCES) {
            configs.add(Config(source, IDEAL_START_YAW_DEG, idealSensors = true))
        }

        // the convergence runs also with the fixes of the fixture as they are
        for (source in IDEAL_SOURCES) {
            for (yaw in START_YAWS_DEG) {
                configs.add(Config(source, yaw, fixNoise = FixNoise.FIXTURE))
            }
        }
        configs.add(
            Config(Source.TRUE, IDEAL_START_YAW_DEG, idealSensors = true, fixNoise = FixNoise.FIXTURE)
        )

        val table = gather(SEEDS) { rate, seed ->
            val results = ArrayList<Pair<Key, RunResult>>()
            for (ideal in booleanArrayOf(false, true)) {
                val streams = streams(rate, seed, ideal)
                for (config in configs) {
                    if (config.idealSensors == ideal) {
                        results.add(Key(rate, config) to run(streams, config))
                    }
                }
            }
            results
        }
        println(
            "HEADING|campaign|%d runs of %d combinations|%.1f s".format(
                table.values.sumOf { it.size }, configs.size, (System.nanoTime() - start) * 1e-9
            )
        )
        campaign = table
        return table
    }

    /**
     * Runs the convergence combinations of the true and Kalman attitudes until the alignment
     * only, for the seeds of [DECISION_SEEDS].
     */
    private fun alignmentCampaign(): Map<Key, List<RunResult>> {
        alignmentCampaign?.let { return it }
        val start = System.nanoTime()
        val table = gather(DECISION_SEEDS) { rate, seed ->
            val results = ArrayList<Pair<Key, RunResult>>()
            val streams = streams(rate, seed, false, ALIGNMENT_RUN_SECONDS)
            val ideal = streams(rate, seed, true, ALIGNMENT_RUN_SECONDS)
            for (noise in FixNoise.entries) {
                for (source in IDEAL_SOURCES) {
                    for (yaw in START_YAWS_DEG) {
                        val config = Config(source, yaw, fixNoise = noise)
                        results.add(Key(rate, config) to run(streams, config, untilAligned = true))
                    }
                    val config =
                        Config(source, IDEAL_START_YAW_DEG, idealSensors = true, fixNoise = noise)
                    results.add(Key(rate, config) to run(ideal, config, untilAligned = true))
                }
            }
            results
        }
        println("HEADING|initialisation campaign|%.1f s".format((System.nanoTime() - start) * 1e-9))
        alignmentCampaign = table
        return table
    }

    /**
     * Runs one task per rate and seed on a few threads and gathers their results in the order of
     * the tasks, so the table does not depend on the scheduling. Each task simulates its own
     * streams and creates its own processors; nothing is shared between tasks.
     */
    private fun gather(
        seeds: LongRange,
        task: (rate: Int, seed: Long) -> List<Pair<Key, RunResult>>
    ): Map<Key, List<RunResult>> {
        val threads = (Runtime.getRuntime().availableProcessors() / 2).coerceIn(1, MAX_THREADS)
        val executor = Executors.newFixedThreadPool(threads)
        try {
            val futures = ScenarioSupport.RATES_HZ.flatMap { rate ->
                seeds.map { seed -> executor.submit(Callable { task(rate, seed) }) }
            }
            val table = LinkedHashMap<Key, MutableList<RunResult>>()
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
     * Feeds one realisation of the scenario to a new processor.
     *
     * @param streams streams of a rate and seed.
     * @param config combination to run.
     * @param untilAligned `true` to stop at the sample where the state becomes
     * [HeadingAidingState.ALIGNED].
     * @param geoReference geo-reference of the map, or `null` for a map without one.
     * @return metrics of the run.
     */
    private fun run(
        streams: Streams,
        config: Config,
        untilAligned: Boolean = false,
        geoReference: MapGeoReference? = null
    ): RunResult {
        val attitudes = streams.attitudes(config.source)
        val fixes = streams.fixes(config.fixNoise)
        val first = attitudes.indexOfFirst { it != null }
        val startYaw = Math.toRadians(config.startYawDeg)
        val driftRate = Math.toRadians(config.driftDegPerMin) / SECONDS_PER_MINUTE
        val yaw0 = HeadingOffsets.driftingYaw(startYaw, driftRate, streams.times[first])
        // the local frame of the processor is the true NED frame turned by the yaw offset
        val vn = streams.startVelocityNed[0]
        val ve = streams.startVelocityNed[1]
        val processor = LocalPoseProcessor(
            initialVelocity = NEDVelocity(
                vn * cos(yaw0) - ve * sin(yaw0), vn * sin(yaw0) + ve * cos(yaw0),
                streams.startVelocityNed[2]
            ),
            // the scenarios characterise the heading aiding without the gate of #59 (practically open, no re-initialisation,
            // no inflation and no rate limit: the defaults of #59 are chosen for another scenario), except the ones that
            // measure it with the default settings
            filterSettings = if (config.defaultGate) {
                PoseFilterSettings()
            } else {
                PoseFilterSettings(
                    positionFixGateConfidence = 0.999999999,
                    positionFixReinitialisationCount = 0,
                    positionFixNoiseInflation = 1.0,
                    minPositionFixIntervalSeconds = 0.0
                )
            },
            externalSettings = ExternalMeasurementSettings(),
            headingAidingSettings = if (config.aided) {
                HeadingAidingSettings(
                    initDistanceMeters = config.initDistanceMeters,
                    maxInitialYawStandardDeviationRad = config.maxInitialYawStandardDeviationRad,
                    initBufferCapacity = config.initBufferCapacity,
                    aidingTimeoutSeconds = config.timeoutSeconds,
                    estimateHeadingDrift = config.estimateDrift
                )
            } else {
                null
            },
            pedestrianSettings = if (config.stepLengthC0.isNaN()) {
                null
            } else {
                PedestrianSettings(stepLength = StepLengthSettings(c0 = config.stepLengthC0))
            }
        )
        processor.mapFrame = MapFrame(geoReference = geoReference)
        if (!config.aided) {
            // without aiding the alignment is an input: the true one at the start
            processor.mapAlignment.set(
                streams.trueMapX[first], streams.trueMapY[first], streams.startHeight,
                TRUE_NED_ALIGNMENT_YAW_RAD + yaw0
            )
        }

        // private: the accumulated attitude correction, to compare the change of its twist about
        // down (the heading correction) with its tilt part
        val attitudeCorrection: Quaternion =
            checkNotNull(processor.getPrivateProperty("attitudeCorrection"))
        var previousTiltB = 0.0
        var previousTiltC = 0.0

        val result = RunResult()
        val injected = Quaternion()
        val position = DoubleArray(3)
        val nedFrame = NEDFrame()
        var nextFix = 0
        var previousState = HeadingAidingState.UNALIGNED
        var previousSigma = Double.NaN
        var lostCorrection = 0.0
        var lostEnded = false
        var checkpointDone = false
        val last = attitudes.size - 1

        // closed loop: the attitude is advanced here, sample by sample, so that its accelerometer
        // correction can be paused while the processor is not stationary
        val closedLoop = config.tiltPauseSeconds > 0.0
        val kalman = KalmanAbsoluteAttitudeProcessor(useMagnetometer = true)
        val closedLoopAdapter = if (!closedLoop) {
            null
        } else {
            when (config.source) {
                Source.KALMAN -> AttitudeRunner.kalmanAbsolute(kalman)
                Source.COMPLEMENTARY, Source.TRUE ->
                    error("the tilt pause applies to the Kalman attitude only")
            }
        }
        val pause = TiltCorrectionPause()
        if (closedLoop) {
            // samples before the first output only warm the filter up
            for (i in 0 until first) {
                checkNotNull(closedLoopAdapter).process(streams.simulatedSamples[i])
            }
        }
        var fixDelivered = false

        for (i in first..last) {
            val attitude = if (closedLoopAdapter != null) {
                // a rest before the walk also lets the filter converge: pausing from its first sample
                // leaves the large initial covariance, and the magnetometer then corrupts the tilt
                val warmingUp = config.pauseArmedAtStart &&
                        streams.times[i] - streams.times[first] < PAUSE_WARM_UP_SECONDS
                val paused = pause.update(
                    processor.isStationary || warmingUp, streams.timestamps[i],
                    config.tiltPauseSeconds
                )
                kalman.isAccelerometerCorrectionEnabled = !paused
                closedLoopAdapter.process(streams.simulatedSamples[i])
                    ?.let { ENUtoNEDConverter.convertAndReturnNew(it) } ?: continue
            } else {
                attitudes[i] ?: continue
            }
            val time = streams.times[i]
            while (nextFix < fixes.size && fixes[nextFix].deliveryNs <= streams.timestamps[i]) {
                val fix = fixes[nextFix]
                if (config.aided && i > first && config.fixes.delivers(fix.deliverySeconds, streams)) {
                    assertTrue("fix not queued at $time s", processor.enqueue(fix.measurement))
                    fixDelivered = true
                }
                nextFix++
            }
            val yawOffset = HeadingOffsets.driftingYaw(startYaw, driftRate, time)
            HeadingOffsets.rotateAboutDown(attitude, yawOffset, injected)
            processor.process(injected, streams.accelerometer[i], streams.gyroscope[i], streams.timestamps[i])

            val state = processor.headingAidingState
            if (fixDelivered) {
                fixDelivered = false
                if (config.aided && state == HeadingAidingState.UNALIGNED) {
                    // error of the inertial track at the delivery of a fix before the alignment
                    processor.getNedDisplacement(position)
                    val north = position[0] * cos(yawOffset) + position[1] * sin(yawOffset)
                    val east = -position[0] * sin(yawOffset) + position[1] * cos(yawOffset)
                    val error = hypot(
                        north - (streams.trueMapY[i] - streams.trueMapY[first]),
                        east - (streams.trueMapX[i] - streams.trueMapX[first])
                    )
                    result.preTrackSumSquares += error * error
                    result.preTrackCount++
                    result.preTrackMax = max(result.preTrackMax, error)
                }
            }
            val aligned = !config.aided || state != HeadingAidingState.UNALIGNED
            val yawError = if (aligned) {
                Metrics.angleDifferenceRad(
                    processor.getMapHeading(), TRUE_NED_ALIGNMENT_YAW_RAD - streams.trueHeading[i]
                )
            } else {
                Double.NaN
            }
            val correction = processor.headingCorrectionRad
            val sigma = processor.mapYawStandardDeviation
            val tilt = 2.0 * atan2(
                hypot(attitudeCorrection.b, attitudeCorrection.c),
                hypot(attitudeCorrection.a, attitudeCorrection.d)
            )
            val tiltStep = 2.0 * hypot(
                attitudeCorrection.b - previousTiltB, attitudeCorrection.c - previousTiltC
            )
            previousTiltB = attitudeCorrection.b
            previousTiltC = attitudeCorrection.c

            if (geoReference != null) {
                val valid = processor.getNedFrame(nedFrame)
                if (state == HeadingAidingState.UNALIGNED) {
                    result.nedFrameWhileUnaligned = result.nedFrameWhileUnaligned || valid
                } else {
                    result.nedFrameAlwaysValid = result.nedFrameAlwaysValid && valid
                    // map x is true north and y is west: true-north heading = −(map heading)
                    // the heading as the twist about down, the definition of the map heading
                    val body = nedFrame.coordinateTransformation.asRotation().toQuaternion()
                    val heading = atan2(2.0 * body.a * body.d, body.a * body.a - body.d * body.d)
                    val nedError = Metrics.angleDifferenceRad(
                        heading, streams.trueHeading[i] - TRUE_NED_ALIGNMENT_YAW_RAD
                    )
                    result.lastNedHeadingError = nedError
                    result.lastNedFrameValid = valid
                    result.nedHeadingMismatch = max(
                        result.nedHeadingMismatch,
                        abs(Metrics.angleDifferenceRad(nedError, -yawError))
                    )
                }
            }

            if (state == HeadingAidingState.ALIGNED && previousState == HeadingAidingState.UNALIGNED &&
                result.alignTime.isNaN()
            ) {
                result.alignTime = time
                result.alignYawError = yawError
                result.alignSigma = sigma
                // error of the inertial track the initialisation used, with the yaw offset removed
                processor.getNedDisplacement(position)
                val north = position[0] * cos(yawOffset) + position[1] * sin(yawOffset)
                val east = -position[0] * sin(yawOffset) + position[1] * cos(yawOffset)
                result.alignTrackError = hypot(
                    north - (streams.trueMapY[i] - streams.trueMapY[first]),
                    east - (streams.trueMapX[i] - streams.trueMapX[first])
                )
                if (untilAligned) {
                    break
                }
            }

            if (streams.isStop(i)) {
                if (result.stopSamples == 0) {
                    result.stopFirstCorrection = correction
                    result.stopState = state
                } else {
                    result.stopTiltPath += tiltStep
                }
                result.stopMaxTilt = max(result.stopMaxTilt, tilt)
                result.stopSamples++
                result.stopLastCorrection = correction
                result.stopMaxDeviation =
                    max(result.stopMaxDeviation, abs(correction - result.stopFirstCorrection))
                if (processor.isStationary) {
                    result.stopStationarySamples++
                }
            }

            if (state == HeadingAidingState.LOST && !lostEnded) {
                if (result.lostSamples == 0) {
                    result.lostTime = time
                    result.lostSigma = sigma
                    lostCorrection = correction
                } else {
                    result.lostSigmaDecrease = max(result.lostSigmaDecrease, previousSigma - sigma)
                    result.lostTiltPath += tiltStep
                }
                result.lostMaxTilt = max(result.lostMaxTilt, tilt)
                result.lostSamples++
                result.lostLastTime = time
                result.lostLastSigma = sigma
                result.lostLastYawError = yawError
                result.lostCorrectionChange =
                    max(result.lostCorrectionChange, abs(correction - lostCorrection))
            } else if (previousState == HeadingAidingState.LOST && !lostEnded) {
                lostEnded = true
                result.realignedTime = time
            }

            if ((!checkpointDone && time >= CHECKPOINT_SECONDS) || i == last) {
                val point = if (i == last) result.end else result.at30
                checkpointDone = true
                processor.getMapPosition(position)
                point.time = time
                point.state = state
                point.yawError = yawError
                point.sigma = sigma
                point.positionError =
                    hypot(position[0] - streams.trueMapX[i], position[1] - streams.trueMapY[i])
                point.formulaError = Metrics.angleDifferenceRad(
                    processor.mapAlignment.yawRad - correction,
                    TRUE_NED_ALIGNMENT_YAW_RAD + yawOffset
                )
                point.nedHeadingError = result.lastNedHeadingError
                point.nedFrameValid = result.lastNedFrameValid
            }
            previousState = state
            previousSigma = sigma
        }
        result.filterFaults = processor.filterFaultCount
        result.steps = processor.stepCount
        result.stepUpdates = processor.pedestrianUpdateCount
        result.rejectedStepUpdates = processor.rejectedPedestrianUpdateCount
        return result
    }

    /** Information bound of the yaw with the fixes of the scenario taken up to a time. */
    private fun bound(upToSeconds: Double): Double {
        val fixes = WalkingWifiScenario.standard(ScenarioSupport.RATES_HZ.first()).syntheticFixes
        return HeadingOffsets.yawInformationBound(
            // divided, not multiplied by 1e-9, so that the fix taken at 30 s is at exactly 30.0
            DoubleArray(fixes.size) {
                (fixes[it].timestampNs - SensorStreamSimulator.START_TIMESTAMP_NS) / NANOS_PER_SECOND
            },
            fixes.map { it.truePositionMap },
            WalkingWifiScenario.syntheticFixSettings().horizontalStdMeters,
            upToSeconds
        )
    }

    /** Converts radians to degrees. */
    private fun deg(radians: Double) = Math.toDegrees(radians)

    /** Root mean square of the values. */
    private fun rms(values: List<Double>) = sqrt(values.sumOf { it * it } / values.size)

    /** Sample standard deviation of the values (divided by their number minus one). */
    private fun std(values: List<Double>): Double {
        val mean = values.average()
        return sqrt(values.sumOf { (it - mean) * (it - mean) } / (values.size - 1))
    }

    /** Median of the values; the mean of the two middle ones when their number is even. */
    private fun median(values: List<Double>): Double {
        val sorted = values.sorted()
        val middle = sorted.size / 2
        return if (sorted.size % 2 == 1) sorted[middle] else 0.5 * (sorted[middle - 1] + sorted[middle])
    }

    /** Which fixes of the scenario are delivered to the processor. */
    private enum class FixPolicy {
        /** Every fix. */
        ALL,

        /** Every fix but those delivered while the walker is at the stop. */
        WITHHELD_IN_STOP,

        /** No fix delivered after 30 s and before 57.25 s: only the last one of the scenario. */
        STOPPED_30_TO_57,

        /** No fix delivered after 30 s and before 50 s. */
        STOPPED_30_TO_50;

        /**
         * Whether a fix is delivered to the processor.
         *
         * @param deliverySeconds delivery time of the fix from the start of the scenario, in
         * seconds.
         * @param streams streams of the run, for the times of the stop.
         * @return `true` if the fix is delivered.
         */
        fun delivers(deliverySeconds: Double, streams: Streams): Boolean = when (this) {
            ALL -> true
            WITHHELD_IN_STOP ->
                deliverySeconds < streams.stopStartSeconds - STOP_MARGIN_SECONDS ||
                        deliverySeconds > streams.stopEndSeconds + STOP_MARGIN_SECONDS
            STOPPED_30_TO_57 ->
                deliverySeconds <= CHECKPOINT_SECONDS || deliverySeconds >= RESUME_57_SECONDS - 0.25
            STOPPED_30_TO_50 ->
                deliverySeconds <= CHECKPOINT_SECONDS || deliverySeconds >= SHORT_RESUME_FROM_SECONDS
        }
    }

    /**
     * One combination.
     *
     * @property source attitude source.
     * @property startYawDeg yaw offset of the injected attitude at the start, in degrees.
     * @property driftDegPerMin drift rate of that offset, in degrees per minute.
     * @property aided `false` for a processor without heading aiding that is given the true
     * alignment of the start and receives no fix.
     * @property estimateDrift value of [HeadingAidingSettings.estimateHeadingDrift].
     * @property fixes fixes that are delivered.
     * @property timeoutSeconds value of [HeadingAidingSettings.aidingTimeoutSeconds].
     * @property idealSensors `true` for inertial sensors without errors ([ImuErrorModel.NONE])
     * instead of [ImuErrorModel.TYPICAL_PHONE].
     * @property fixNoise seeds of the error of the fixes.
     * @property defaultGate `true` to gate the position fixes with the default
     * [PoseFilterSettings] (#59) instead of the practically open gate of the other runs.
     * @property tiltPauseSeconds `0.0` to take the attitude of [source] computed beforehand; a
     * positive value (with [Source.KALMAN]) advances that attitude
     * inside the run and pauses its accelerometer correction up to that long after the last rest
     * while the processor is not stationary (`TiltCorrectionPause`, as
     * `LocalPoseEstimator.maxTiltCorrectionPauseSeconds`).
     * @property pauseArmedAtStart `true` to start the pause after [PAUSE_WARM_UP_SECONDS] as if the device
     * had been at rest until then. The walk of the scenario starts moving at once, so the detector
     * is never stationary before the first stop (20 to 35 s) and without this the pause does
     * nothing before the alignment.
     * @property initDistanceMeters value of [HeadingAidingSettings.initDistanceMeters].
     * @property maxInitialYawStandardDeviationRad value of
     * [HeadingAidingSettings.maxInitialYawStandardDeviationRad].
     * @property initBufferCapacity value of [HeadingAidingSettings.initBufferCapacity].
     * @property stepLengthC0 constant term of the step length of the pedestrian dead reckoning
     * (`PedestrianSettings`), in meters, or `NaN` to run without it.
     */
    private data class Config(
        val source: Source,
        val startYawDeg: Double,
        val driftDegPerMin: Double = 0.0,
        val aided: Boolean = true,
        val estimateDrift: Boolean = false,
        val fixes: FixPolicy = FixPolicy.ALL,
        val timeoutSeconds: Double = HeadingAidingSettings.DEFAULT_AIDING_TIMEOUT_SECONDS,
        val idealSensors: Boolean = false,
        val fixNoise: FixNoise = FixNoise.INDEPENDENT,
        val defaultGate: Boolean = false,
        val tiltPauseSeconds: Double = 0.0,
        val pauseArmedAtStart: Boolean = false,
        val initDistanceMeters: Double = HeadingAidingSettings.DEFAULT_INIT_DISTANCE_METERS,
        val maxInitialYawStandardDeviationRad: Double =
            HeadingAidingSettings.DEFAULT_MAX_INITIAL_YAW_STANDARD_DEVIATION_RAD,
        val initBufferCapacity: Int = HeadingAidingSettings.DEFAULT_INIT_BUFFER_CAPACITY,
        val stepLengthC0: Double = Double.NaN
    )

    /**
     * Key of the runs of a campaign.
     *
     * @property rate sampling rate, in Hz.
     * @property config combination.
     */
    private data class Key(val rate: Int, val config: Config)

    /** Metrics at one time of a run. Angles in radians, distances in meters. */
    private class Point {
        /** Time of the sample from the start of the scenario, in seconds. */
        var time = Double.NaN
        /** State of the heading aiding. */
        var state = HeadingAidingState.UNALIGNED
        /**
         * Map heading of the processor minus the true heading of the device in the map; `NaN`
         * while an aided processor is not aligned.
         */
        var yawError = Double.NaN
        /** Standard deviation of the map yaw the processor reports. */
        var sigma = Double.NaN
        /** Horizontal distance between the map position of the processor and the truth. */
        var positionError = Double.NaN
        /**
         * Yaw of the map alignment minus the heading correction, against 90° plus the yaw offset
         * of the injected attitude: the yaw error with the true attitude.
         */
        var formulaError = Double.NaN
        /**
         * Heading of the NED frame of the processor minus the true one at the last sample that
         * was not unaligned; `NaN` without a geo-referenced map.
         */
        var nedHeadingError = Double.NaN
        /**
         * Whether the processor gave a NED frame at the last sample that was not unaligned;
         * `false` without a geo-referenced map.
         */
        var nedFrameValid = false
    }

    /** Metrics of one run. Times in seconds from the start, angles in radians. */
    private class RunResult {
        /** Metrics at the first sample at or after 30 s. */
        val at30 = Point()
        /** Metrics at the last sample. */
        val end = Point()
        /** Steps counted at the end of the run (0 without the step model). */
        var steps = 0
        /** Step velocity updates applied at the end of the run. */
        var stepUpdates = 0
        /** Step velocity updates the gate rejected at the end of the run. */
        var rejectedStepUpdates = 0
        /** Time of the sample where the state first becomes aligned; `NaN` if it never does. */
        var alignTime = Double.NaN
        /** Yaw error at that sample. */
        var alignYawError = Double.NaN
        /** Reported standard deviation of the map yaw at that sample. */
        var alignSigma = Double.NaN
        /**
         * Horizontal error at that sample of the displacement of the processor since the first
         * sample, with the yaw offset removed, against the true one, in meters.
         */
        var alignTrackError = Double.NaN
        /** Filter faults the processor counts at the end of the run. */
        var filterFaults = 0
        /** Sum of the squares of the track errors at the fixes delivered before the alignment. */
        var preTrackSumSquares = 0.0
        /** Number of fixes delivered before the alignment (or in the whole run if never aligned). */
        var preTrackCount = 0
        /** Largest track error at those fixes, in meters. */
        var preTrackMax = 0.0
        /** Root mean square of the track error at those fixes, in meters; `NaN` without fixes. */
        val preTrackRms: Double
            get() = if (preTrackCount == 0) Double.NaN else sqrt(preTrackSumSquares / preTrackCount)

        /** Number of samples at the stop of the scenario. */
        var stopSamples = 0
        /** Number of samples at the stop in which the processor reports that it is stationary. */
        var stopStationarySamples = 0
        /** State of the heading aiding at the first sample of the stop. */
        var stopState = HeadingAidingState.UNALIGNED
        /** Heading correction of the processor at the first sample of the stop. */
        var stopFirstCorrection = Double.NaN
        /** Heading correction of the processor at the last sample of the stop. */
        var stopLastCorrection = Double.NaN
        /** Largest absolute difference of the heading correction from [stopFirstCorrection]. */
        var stopMaxDeviation = 0.0
        /**
         * Largest tilt during the stop of the accumulated attitude correction: the angle of its
         * rotation about the horizontal axes.
         */
        var stopMaxTilt = 0.0
        /**
         * Tilt applied during the stop: the sum of the changes of the tilt part of the attitude
         * correction between consecutive samples.
         */
        var stopTiltPath = 0.0

        /** Number of samples of the first interval in which the state is lost. */
        var lostSamples = 0
        /** Time of the first sample in which the state is lost. */
        var lostTime = Double.NaN
        /** Reported standard deviation of the map yaw at that sample. */
        var lostSigma = Double.NaN
        /** Time of the last sample of that interval. */
        var lostLastTime = Double.NaN
        /** Reported standard deviation of the map yaw at the last sample of that interval. */
        var lostLastSigma = Double.NaN
        /** Yaw error at the last sample of that interval. */
        var lostLastYawError = Double.NaN
        /**
         * Largest decrease of the reported standard deviation between two consecutive samples of
         * that interval; negative when it grows in every sample.
         */
        var lostSigmaDecrease = Double.NEGATIVE_INFINITY
        /**
         * Largest absolute difference of the heading correction during that interval from its
         * value at [lostTime].
         */
        var lostCorrectionChange = 0.0
        /** Largest tilt of the accumulated attitude correction during that interval. */
        var lostMaxTilt = 0.0
        /** Tilt applied during that interval, as [stopTiltPath] is for the stop. */
        var lostTiltPath = 0.0
        /** Time of the first sample after that interval, in which the state is no longer lost. */
        var realignedTime = Double.NaN

        /**
         * Whether the processor gave a NED frame in a sample in which it was not aligned yet.
         * This and the members below are only filled with a geo-referenced map.
         */
        var nedFrameWhileUnaligned = false
        /** Whether the processor gave a NED frame in every sample that was not unaligned. */
        var nedFrameAlwaysValid = true
        /** Whether the processor gave a NED frame at the last sample that was not unaligned. */
        var lastNedFrameValid = false
        /**
         * Heading of the NED frame (its twist about down) minus the true heading from true north
         * at the last sample that was not unaligned.
         */
        var lastNedHeadingError = Double.NaN
        /**
         * Largest absolute sum of the heading error of the NED frame and the map yaw error, which
         * have opposite signs.
         */
        var nedHeadingMismatch = 0.0
    }

    /** What does not hold of the convergence criteria, one message per combination. */
    private class Verdict {
        /** Combinations with a run that is not aligned before 30 s and at the first checkpoint. */
        val notAligned = ArrayList<String>()
        /**
         * Combinations whose largest yaw error over the seeds, at 30 s or at 60 s, is not below
         * [BOUND_FACTOR] times the information bound.
         */
        val aboveBound = ArrayList<String>()
        /**
         * Combinations whose yaw error over the seeds (rms), at 30 s or at 60 s, is not below
         * [BOUND_FACTOR] times the information bound.
         */
        val rmsAboveBound = ArrayList<String>()
        /**
         * Combinations with less than [MIN_CONSISTENT_SHARE] of the yaw errors of a checkpoint
         * within [CONSISTENCY_SIGMAS] reported sigmas.
         */
        val inconsistent = ArrayList<String>()
        /** Combinations whose rms yaw error over the seeds is not smaller at 60 s than at 30 s. */
        val notImproving = ArrayList<String>()
    }

    /**
     * A run with a loss of aiding.
     *
     * @property config combination.
     * @property lostSeconds time after which the state must be [HeadingAidingState.LOST]: the
     * timestamp of the last fix delivered plus the timeout, in seconds.
     * @property resumeSeconds delivery time of the first fix delivered again, in seconds.
     */
    private class LossCase(val config: Config, val lostSeconds: Double, val resumeSeconds: Double)

    /**
     * Selects one of the two times at which the metrics are taken.
     *
     * @property label name of the time in the printed tables.
     * @property of returns the metrics of a run at that time.
     */
    private class Checkpoint(val label: String, val of: (RunResult) -> Point)

    /** Constants of the runs and the results of the campaigns, shared by the tests. */
    private companion object {
        /** First line every test prints: the scenario of the figures that follow. */
        const val HEADER = "HEADING|=== heading aiding: WalkingWifiScenario.standard, " +
                "TYPICAL_PHONE, synthetic fixes sigma 4 m every 3 s (latency 0.5 s) ==="

        /** Seeds of the convergence, drift, stop and loss runs. */
        val SEEDS = 1L..10L

        /** Seeds of the decision rule of the initialisation. */
        val DECISION_SEEDS = 1L..40L

        /** Yaw offsets of the injected attitude at the start, in degrees. */
        val START_YAWS_DEG = doubleArrayOf(0.0, 90.0, 179.0, -135.0)

        /** Attitude sources that are also run with ideal inertial sensors. */
        val IDEAL_SOURCES = listOf(Source.TRUE, Source.KALMAN)

        /** Attitude sources that heading aiding supports (the complementary one is rejected). */
        val HEADING_AIDING_SOURCES = listOf(Source.TRUE, Source.KALMAN)

        /** Start yaw of the runs with ideal inertial sensors, in degrees. */
        const val IDEAL_START_YAW_DEG = 0.0

        /** Drift rates of the yaw offset, in degrees per minute. */
        val DRIFTS_DEG_PER_MIN = doubleArrayOf(0.0, 3.0, 10.0)

        /** The two times at which the metrics are taken: 30 s and the last sample ("60 s"). */
        val CHECKPOINTS = listOf(
            Checkpoint("30 s") { it.at30 },
            Checkpoint("60 s") { it.end }
        )

        /** Results of [campaign], computed by the first test that needs them. */
        var campaign: Map<Key, List<RunResult>>? = null

        /** Results of [alignmentCampaign], computed by the first test that needs them. */
        var alignmentCampaign: Map<Key, List<RunResult>>? = null

        /** Seconds in a minute, to convert a drift in degrees per minute to a rate per second. */
        const val SECONDS_PER_MINUTE = 60.0

        /** Time of the first checkpoint, in seconds. */
        const val CHECKPOINT_SECONDS = 30.0

        /** The yaw error must be below this many times the information bound. */
        const val BOUND_FACTOR = 3.0

        /** Number of reported standard deviations of the consistency check. */
        const val CONSISTENCY_SIGMAS = 2.0

        /** Smallest share of the seeds within [CONSISTENCY_SIGMAS] reported sigmas. */
        const val MIN_CONSISTENT_SHARE = 0.9

        /** Accuracy the issue asks for after 30 s, in radians (5°). */
        const val FIVE_DEGREES_RAD = 5.0 * PI / 180.0

        /** Yaw error at alignment the decision rule accepts, in radians (45°). */
        const val DECISION_YAW_RAD = PI / 4.0

        /** Smallest share of the seeds below [DECISION_YAW_RAD] for the rule to pass. */
        const val DECISION_SHARE = 0.95

        /**
         * Fraction of the percentile of the absolute yaw error at alignment printed in the
         * initialisation table.
         */
        const val P95 = 0.95

        /**
         * Tolerance of the heading error without aiding against the accumulated drift, in
         * radians: the twist about down of the small tilt corrections of the filter on a device
         * held at 30°.
         */
        const val UNAIDED_TOLERANCE_RAD = 0.5 * PI / 180.0

        /** Start yaw of the runs with a drifting source, in degrees. */
        const val DRIFT_START_YAW_DEG = 0.0

        /** Start yaw of the stop and loss runs, in degrees. */
        const val STOP_START_YAW_DEG = 90.0

        /** Margin around the stop within which a fix is withheld, in seconds. */
        const val STOP_MARGIN_SECONDS = 0.1

        /** Timestamp of the last fix delivered before 30 s (delivered at 27.5 s), in seconds. */
        const val LAST_FIX_BEFORE_30_SECONDS = 27.0

        /** Delivery time of the last fix of the scenario (taken at 57 s), in seconds. */
        const val RESUME_57_SECONDS = 57.5

        /** Timeout of the run with a long loss, in seconds. */
        const val SHORT_TIMEOUT_SECONDS = 10.0

        /** Fixes are delivered again from this time in the run with a long loss, in seconds. */
        const val SHORT_RESUME_FROM_SECONDS = 50.0

        /** Delivery time of the first fix after [SHORT_RESUME_FROM_SECONDS] (taken at 51 s). */
        const val RESUME_50_SECONDS = 51.5

        /** Sample periods allowed between an event and the sample that shows it. */
        const val SAMPLE_SLACK = 1.5

        /** Scenario seed of the run with a geo-referenced map. */
        const val GEO_SEED = 1L

        /** Start yaw of the run with a geo-referenced map, in degrees. */
        const val GEO_START_YAW_DEG = 90.0

        /** Latitude of the map origin in the run with a geo-referenced map, in degrees. */
        const val GEO_LATITUDE_DEG = 41.4

        /** Longitude of the map origin in the run with a geo-referenced map, in degrees. */
        const val GEO_LONGITUDE_DEG = 2.2

        /**
         * Height of the map origin above the ellipsoid in the run with a geo-referenced map, in
         * meters.
         */
        const val GEO_HEIGHT = 30.0

        /**
         * Tolerance between the heading error of the NED frame and the map yaw error, in radians:
         * the frame is geodetic at the position of the device, whose north differs from that of
         * the map origin by the convergence of the meridians over the size of the office.
         */
        const val GEO_HEADING_TOLERANCE_RAD = 1e-5

        /** Threads of the campaigns, at most. */
        const val MAX_THREADS = 4

        /**
         * Length of the runs that stop at the alignment, in seconds; a run that is not aligned
         * by then counts as not aligned.
         */
        const val ALIGNMENT_RUN_SECONDS = 31.0

        /** Time for which the attitude filter converges before an armed tilt pause starts, in seconds. */
        const val PAUSE_WARM_UP_SECONDS = 2.0

        /** Runs in which no fix is delivered for a while after 30 s. */
        val LOSS_CASES = listOf(
            LossCase(
                Config(Source.TRUE, STOP_START_YAW_DEG, fixes = FixPolicy.STOPPED_30_TO_57),
                LAST_FIX_BEFORE_30_SECONDS + HeadingAidingSettings.DEFAULT_AIDING_TIMEOUT_SECONDS,
                RESUME_57_SECONDS
            ),
            LossCase(
                Config(
                    Source.TRUE, STOP_START_YAW_DEG, fixes = FixPolicy.STOPPED_30_TO_50,
                    timeoutSeconds = SHORT_TIMEOUT_SECONDS
                ),
                LAST_FIX_BEFORE_30_SECONDS + SHORT_TIMEOUT_SECONDS,
                RESUME_50_SECONDS
            )
        )
    }
}
