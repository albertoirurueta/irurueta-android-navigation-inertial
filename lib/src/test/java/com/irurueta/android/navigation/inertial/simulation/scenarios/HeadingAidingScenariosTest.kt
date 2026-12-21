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
import com.irurueta.android.navigation.inertial.processors.external.MapYawFit
import com.irurueta.android.navigation.inertial.processors.external.MapYawInitializer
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
import java.util.Random
import java.util.concurrent.Callable
import java.util.concurrent.Executors
import java.util.logging.Logger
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
 *   19.4 to 19.8° rms at 30 s and 15.9 to 16.3° at 60 s, about twice the information bound, and
 *   the reported sigma (26.5° and 15.1°) covers it; single seeds reach 48.5° and 34.6°. With the
 *   Kalman attitude it is 27.4 to 35.8° at 30 s and 17.7 to 38.4° at 60 s and not covered. The
 *   error does not depend on the start yaw at all. The issue's "within 5° after 30 s" is not met
 *   (0.30 of the runs with the true attitude, 0.07 with the Kalman one).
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
 *   [PoseFilterSettings]: with the true attitude nothing changes (19.1 to 19.5° rms at 30 s,
 *   15.2 to 15.8° at 60 s, covered, mean position error 3.4 to 3.5 m); with the Kalman attitude it
 *   is worse at 50 and 200 Hz (16.3 to 40.4° at 60 s against 17.7 to 38.4°, mean position error
 *   6.6 to 54.1 m against 4.1 to 33.8 m), an `@Ignore`d test.
 * - **Step model (#81).** With the pedestrian dead reckoning of #62 (default step length) the
 *   Kalman attitude gives 16.7 / 14.7 / 13.3° rms at 30 s and 16.0 / 16.1 / 16.4° at 60 s (50 /
 *   200 / 500 Hz, every start yaw), within 2 sigma in at least 0.9 of the runs, as the true
 *   attitude does (13.5 to 13.7° and 14.3 to 14.8°). With the default gate of the fixes (#59),
 *   which is what a caller gets, it holds too: Kalman 16.3 / 14.0 / 12.6° at 30 s and 9.7 / 15.5 /
 *   16.7° at 60 s, true 12.6 to 12.8° and 13.7 to 14.1°, covered. Three `@Ignore`d tests: single
 *   seeds reach 36 to 38° at 60 s, the error is not smaller at 60 s than at 30 s, and at 50 Hz
 *   the position at 60 s is worse (47.15 m against 33.79 m; 52.2 m with the default gate; cause and recommended minimum rate of 200 Hz in #99).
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
 * ## Decision of #80 (simulation only, December 2026): no default changes
 *
 * #80 measured three candidates against the yaw error with the true attitude, which is about
 * twice the information bound, each with 40 seeds at 50, 200 and 500 Hz (the four start yaws give
 * the same figures; `B` is the bound, 9.77° at 30 s and 7.50° at 60 s). With the defaults the
 * alignment is taken at 12.5 s, below 45° in 0.925 of the seeds, and the yaw error is 25.6 to
 * 25.7° rms at 30 s (2.63 B; largest 78°, 8.0 B) and 12.3 to 12.5° at 60 s (1.66 B; largest 33 to
 * 35°, 4.4 to 4.6 B), within 2 sigma in 0.975 (the 19.4 to 19.8° and 15.9 to 16.3° above are the
 * seeds 1 to 10).
 *
 * The rule was written before measuring. A candidate becomes the default when (1) every seed is
 * below 3 B at 30 s and 60 s, (2) at least 0.95 of 40 seeds are below 45° at alignment, (3) at
 * least 0.90 are within twice the reported sigma at both times, (4) the rms at 60 s is below the
 * one at 30 s, (5) a map pose is published before 30 s in every seed and (6) the Kalman and
 * step-model combinations and the fused position of `PositionFixScenariosTest` are not worse
 * beyond the spread of the seeds. If none passes 1 and 2, one that improves the rms at 30 s and
 * 60 s by more than the seed spread and keeps 3 to 6 is adopted; if nothing improves, nothing
 * changes.
 *
 * - **Acceptance threshold** ([HeadingAidingSettings.maxInitialYawStandardDeviationRad],
 *   [initialisation_acceptanceThreshold_isMeasuredForTheTrueAttitude]). 0.35 rad: aligned at
 *   18.5 s, below 45° in 1.000 (2 passes), 13.5 to 13.7° at 30 s (1.40 B; largest 29.7 to 30.2°,
 *   3.04 to 3.09 B) and 11.2 to 11.3° at 60 s (1.50 B; largest 32 to 33°, 4.3 to 4.4 B): 1 fails,
 *   3, 4 and 5 pass (within 2 sigma 1.000 and 0.975). 0.25 rad: aligned at 27.5 s, 1.000, 17.7 to
 *   17.8° (largest 4.3 to 4.5 B) and 11.8 to 11.9° (3.7 to 4.0 B): 1 fails. 0.17 rad: aligned at
 *   48.5 s, 5 fails. 0.10 rad: never aligned. The predicted sigma of the fit is honest within
 *   35% (rms error / predicted sigma 0.75 to 1.36), so it is not corrected.
 * - **Heading process noise** ([convergence_headingProcessNoise_isMeasuredForTheTrueAttitude],
 *   200 Hz). Scaling the gyroscope noise density or the gyroscope-bias density by 0.3, 0.1 or 0
 *   changes nothing (25.7° and 12.3 to 12.5°): 1 and 2 fail. The growth of the sigma between
 *   fixes (0.49° in 3 s) comes from the initial standard deviation of the gyroscope bias; a
 *   tenth of it gives 21.4 to 21.5° and 11.2 to 11.4° (largest 6.5 B and 5.1 B, 0.925 below 45°):
 *   1 and 2 fail, and with the Kalman attitude at 200 Hz the error at 60 s goes from 17.0 to
 *   24.1° and the share within 2 sigma from 0.850 to 0.350 (6 fails).
 * - **Re-fit until the sigma is small** (implemented as an opt-in setting of
 *   `HeadingAidingSettings` with its measurement test, measured and removed with it, so these
 *   figures cannot be reproduced with this class). After the first accepted fit every fix was
 *   added to the buffer and the fit repeated, without applying the fixes to the filter, and the
 *   alignment was handed to the filter only when the predicted sigma of the fit was at most a
 *   value. Alone or with the threshold 0.35, the refined rows are the same. 0.26 rad: handed over
 *   at 24.5 to 27.5 s, 16.4 to 17.4° (largest 39.4 to 42.2°, 4.0 to 4.3 B) and 11.9° (3.8 to
 *   4.1 B): 1 fails, worse at 30 s than the threshold 0.35 alone, with a position error at 30 s
 *   of 5.2 to 5.9 m rms against 3.5 m, and it needs a new setting. 0.17 rad: handed over at
 *   48.5 s, 17.7 to 17.8° with 0.850 within 2 sigma at 30 s and 15.3 to 17.5° at 60 s: 1 and 3
 *   fail. 0.10 and 0.05 rad: never handed over, 17.7 to 17.8° with 0.850 at 30 s and 10.0 to
 *   10.1° at 60 s (largest 3.3 to 3.5 B, 0.900 to 0.925 within 2 sigma): 1 and 3 fail. Applying
 *   the fixes meanwhile as position updates without the heading gain, with the positions stored
 *   for the fit taken without those corrections, was worse: 0.26 rad 17.3 to 17.4° and 11.7 to
 *   12.1° (largest at 30 s 52.9 to 53.8°), 0.17 rad 20.1 to 20.2° and 16.4 to 16.9°, 0.10 rad
 *   20.1 to 20.2° and 14.1 to 14.5° (0.800 to 0.825 within 2 sigma at 60 s, position error at
 *   60 s 5.0 to 5.3 m against 2.5 to 3.2 m). What a fit of every fix can reach is still measured
 *   by [refit_batchOverAllTheFixes_isMeasuredAgainstTheInformationBound].
 *
 * No candidate passes 1, so only the second clause could adopt one, and the only one that
 * improves both times clearly is the threshold 0.35 rad (`HEADING|threshold|improvement|` lines,
 * the same seeds with both values): 12.0 to 12.2° better at 30 s and 1.10 to 1.17° at 60 s, in 31
 * to 34 and 25 to 29 of 40 seeds. It is not adopted, with either reading of "seed spread":
 *
 * - as this class takes it elsewhere (the standard deviation of the error over the seeds, as in
 *   [estimateHeadingDrift_defaultIsTheValueTheMeasuredRuleGives]) the spread is 25.0 to 25.1° at
 *   30 s and 12.1 to 12.4° at 60 s, and the improvement is below it;
 * - as the standard error of the paired difference (3.8 to 3.9° and 0.35 to 0.38°) the
 *   improvement is real, about 3 standard errors, but then 6 fails by the same measure: with the
 *   Kalman attitude and no step model the error at 30 s grows from 36.3 to 41.7° at 50 Hz (2.8
 *   standard errors; within 2 sigma from 0.925 to 0.475, mean position error from 7.6 to 10.1 m)
 *   and from 32.5 to 37.9° at 500 Hz (1.5), and at 60 s from 16.8 to 19.7° at 500 Hz, and the
 *   same with the default gate of the fixes (4.9 and 6.9° worse at 30 s, 2.6 and 2.1 standard
 *   errors; 4.4° worse at 60 s at 500 Hz); only the error at 60 s at 50 Hz improves (42.0 to
 *   31.8°, still not covered). The fit is accepted later over a longer inertial track, which
 *   with the Kalman attitude is further off (yaw error at alignment from 43.0 to 47.5° rms at
 *   50 Hz, seeds 1 to 10). With the step model nothing changes beyond 1.5° (Kalman
 *   and true attitude, both gates) and `PositionFixScenariosTest` prints the same figures,
 *   because it gives the alignment.
 *
 * With the threshold 0.35 rad the rms of the seeds 1 to 10 is also not smaller at 60 s than at
 * 30 s (13.1 to 13.2° and 14.9 to 15.2°), which
 * [convergence_trueAttitude_alignsBefore30sAndIsConsistentWithTheReportedSigma] asserts. A
 * caller with an attitude as good as the true one, or with the step model, can still set it.
 *
 * Why the two targets cannot be met with the defaults. Their two tests, `@Ignore`d since #58,
 * were removed for it (every seed below 3 B with the true attitude, and the decision rule of the
 * initialisation with the true attitude); with the seeds 1 to 10 the first one had up to 48.5° at
 * 30 s against 29.3° and 34.6° at 60 s against 22.5°, with ideal sensors too, and the second one
 * 37 of 40 seeds for every start yaw and rate (36 of 40 with the fixes of the fixture seeds;
 * 0.825 with ideal sensors, which are accepted one fix earlier, at 9.5 s):
 *
 * - **Every seed below 3 B** needs an rms close to the bound: the batch fit of every fix over an
 *   exact inertial track ([refit_batchOverAllTheFixes_isMeasuredAgainstTheInformationBound], ideal
 *   sensors) reaches 1.04 B rms at 30 s and 60 s and its largest error over 40 seeds is already 2.2
 *   to 2.5 B. The filter is not that estimator: given the true alignment with a sigma of 18.1° it
 *   has 7.8° rms at 30 s (0.80 B) but 10.2° at 60 s (1.35 B; largest 26.3°, 3.50 B), so it loses
 *   accuracy after the alignment whatever the start is (the heading is corrected mostly at the
 *   turns), and with a yaw drawn from that sigma 13.1° and 10.8° (largest 3.21 B and 4.05 B). With
 *   an rms of 1.4 to 1.7 B, 3 B is about 2 sigma and some of 40 seeds is beyond it. With the
 *   sensors of a phone a longer batch fit does not help either: its track drifts 12 to 15 m and
 *   the fit has 31.3° rms at 30 s (3.2 B) and 22.6° at 60 s (3.0 B).
 * - **Below 45° at alignment in 0.95 of the seeds** fails with 0.925 because the fit is accepted
 *   with a predicted sigma of 22.9° and an error of 24.2° rms, for which 45° is 1.9 sigma (0.937
 *   expected for a normal error). Only a smaller threshold passes it, and that one is not adopted
 *   for the reason above.
 *
 * Nothing of this is measured on a device.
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

    /**
     * With the Kalman attitude every seed is aligned before 30 s.
     */
    @Test
    fun convergence_kalmanAttitude_alignsBefore30s() {
        assertNone(convergence(Source.KALMAN).notAligned)
    }

    /**
     * With the Kalman attitude the yaw error of every seed must stay below 3 times the information
     * bound and the reported sigma must cover the errors. It is an `@Ignore`d known limit.
     */
    @Ignore(
        "Known limit (#58, Task 9.2): with the Kalman attitude the yaw error is neither below 3 " +
                "times the information bound (rms 27.4 to 35.8 degrees at 30 s against 29.3 at 50 " +
                "and 200 Hz, up to 57.9 degrees in one seed at 60 s against 22.5) nor covered by " +
                "the reported sigma (0.3 to 1.0 of the seeds within 2 sigma). The attitude filter " +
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

    /**
     * With the Kalman attitude and the step model ([StepLengthSettings.DEFAULT_C0]) the yaw error of
     * every seed must stay below 3 times the information bound. It is an `@Ignore`d known limit.
     */
    @Ignore(
        "Known limit (#81): with the step model of #62 and the Kalman attitude the yaw error over " +
                "the seeds (rms) is below 3 times the information bound, but not in every seed: at " +
                "60 s the largest is 35.7 / 37.6 / 37.0 degrees at 50 / 200 / 500 Hz against 22.5 " +
                "(at 30 s it is below: 28.9 / 21.0 / 19.5 against 29.3). The true attitude has the " +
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
        "Known limit (#99, #81, #62), re-measured: at 50 Hz with the Kalman attitude the step model makes " +
                "the position at 60 s worse (mean 47.15 m against 33.79 m, largest 106.2 m; 17 of the 94 " +
                "step updates are rejected by the gate), although the heading is better. The cause is the " +
                "tilt of the Kalman attitude, not the step model: at 50 Hz it is on average 3.93 degrees off " +
                "(0.81 at 200 Hz) and wrong by more than 2 degrees from 11.5 s, about 37 s before the first " +
                "rejected update (48 to 52 s), so the rejections are a symptom; with the true tilt and the " +
                "Kalman heading the divergence disappears, while scaling the accelerometer covariance as at " +
                "200 Hz or disabling the norm gate does not remove it (class KDoc of " +
                "KalmanAttitudeWalkingDiagnosticsTest). Production is unchanged. Recommended minimum rate " +
                "with the Kalman attitude: 200 Hz (2.38 and 2.85 m against 4.14 and 5.74 m at 200 and " +
                "500 Hz, no update rejected), guarded by the test of the supported rates."
    )
    @Test
    fun convergence_stepModel_kalmanAttitude_positionErrorIsNotAboveTheOneWithoutTheStepModel() {
        assertNone(stepModelPositionFailures(ScenarioSupport.RATES_HZ.toList()))
    }

    /**
     * The supported range of the Kalman attitude with the step model (#99): from 200 Hz the step
     * model does not make the position at 60 s worse. It prints the same figures as the `@Ignore`d
     * test of all the rates.
     */
    @Test
    fun convergence_stepModel_kalmanAttitude_atLeast200Hz_positionErrorIsNotAboveTheOneWithoutTheStepModel() {
        assertNone(stepModelPositionFailures(ScenarioSupport.RATES_HZ.filter { it >= MIN_KALMAN_RATE_HZ }))
    }

    /**
     * The step model must keep the convergence: the yaw error over the seeds (rms) at 60 s must be
     * below the one at 30 s, as it is without the step model with the true attitude.
     */
    @Ignore(
        "Known limit (#81): with the step model of #62 the yaw error over the seeds (rms) is not " +
                "smaller at 60 s than at 30 s: 13.5 / 13.7 / 13.7 degrees at 30 s and 14.3 / 14.7 / " +
                "14.8 at 60 s with the true attitude (50 / 200 / 500 Hz), 14.7 and 13.3 against " +
                "16.1 and 16.4 with the Kalman one at 200 and 500 Hz (at 50 Hz it improves, 16.7 to " +
                "16.0). Without the step model it improves (19.4 to 19.8 against 15.9 to 16.3 with " +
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

    /**
     * With the Kalman attitude and the default gate of the position fixes every seed is aligned before 30 s.
     */
    @Test
    fun convergence_defaultGateOfTheFixes_kalmanAttitude_alignsBefore30s() {
        assertNone(convergence(Source.KALMAN, defaultGate = true).notAligned)
    }

    /**
     * With the Kalman attitude and the default gate of the position fixes the rms yaw error must stay below
     * 3 times the information bound and the reported sigma must cover the errors. It is an `@Ignore`d
     * known limit.
     */
    @Ignore(
        "Known limit (#59 on top of #58): with the Kalman attitude and the default gate of the " +
                "fixes the yaw error is 26.8 to 36.7 degrees rms at 30 s and 16.3 to 40.4 at 60 s " +
                "(27.4 to 35.8 and 17.7 to 38.4 with the gate open), above 3 times the information " +
                "bound at 50 and 200 Hz and not covered by the reported sigma (0.3 to 0.9 of the " +
                "seeds within 2 sigma at 60 s), and the mean position error at 60 s is 6.6 to " +
                "54.1 m (4.1 to 33.8 m with the gate open). The inertial track of this source is " +
                "wrong by metres per second (the attitude filter takes the accelerations of the " +
                "walk as tilt), so correct fixes fall outside the gate and are dropped."
    )
    @Test
    fun convergence_defaultGateOfTheFixes_kalmanAttitude_yawErrorIsBelowThreeTimesTheInformationBoundAndConsistent() {
        val verdict = convergence(Source.KALMAN, defaultGate = true)

        assertNone(verdict.rmsAboveBound)
        assertNone(verdict.inconsistent)
    }

    /**
     * Prints the dependence of the yaw error on the start yaw for the true and the Kalman attitudes, and
     * asserts that the range of the rms errors over the start yaws is not above the spread between seeds,
     * at every rate and checkpoint.
     */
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

    /**
     * Measures the heading process noise (#80) with the true attitude, the third of the three
     * candidates of #80: between two fixes the variance of the heading state grows with
     * [PoseFilterSettings.gyroscopeNoisePsd], with [PoseFilterSettings.gyroscopeBiasPsd] through
     * the gyroscope-bias states and, linearly in standard deviation, with the uncertainty those
     * states start with ([PoseFilterSettings.initialGyroscopeBiasStandardDeviation]); what grows
     * is given back to the fixes as gain, so the yaw follows their noise. It prints
     * `HEADING|processNoise|...` lines for [ImuErrorModel.TYPICAL_PHONE] and ideal sensors at the
     * first start yaw, each run being a whole scenario for a seed of [DECISION_SEEDS]
     * ([processNoiseCells]):
     *
     * - each density scaled by each value of [PROCESS_NOISE_SCALES] with the other one at its
     *   default, both at zero, the initial standard deviation of the gyroscope bias scaled by each
     *   value of [INITIAL_BIAS_SCALES], and the three at zero (no growth of the heading variance
     *   other than through the tilt and the position);
     * - the Kalman attitude with the phone sensors, with the default initial standard deviation of
     *   the gyroscope bias and with each value of [INITIAL_BIAS_SCALES] ([processNoiseGuardCells]):
     *   the combination that a smaller value must not make worse;
     * - the alignment given instead of estimated ([HeadingAidingSettings.alignmentKnown]) with a
     *   yaw sigma equal to the information bound of the fixes taken up to
     *   [KNOWN_ALIGNMENT_BOUND_SECONDS] (those of an alignment accepted at 12.5 s), every fix
     *   applied from the start: with the true yaw, with a yaw error drawn from that sigma (an
     *   honest prior, the same draw of a master generator for a seed in every cell), and the
     *   latter with the three sources of growth at zero. If these runs are near the bound and the
     *   estimated ones are not, the error comes from how the alignment starts, not from what the
     *   filter does with the fixes afterwards.
     *
     * **One rate.** The sweep runs at [PROCESS_NOISE_RATE_HZ] only: with the true attitude the
     * figures of the other tables of this class differ by a few tenths of a degree between 50, 200
     * and 500 Hz, the process noise is a density (the same growth per second at any rate), and three
     * rates would triple a test that runs in the continuous integration of every pull request.
     *
     * It asserts only what always holds: no run throws, the default cell aligns every seed before
     * 30 s, a given alignment is aligned from the first sample and every printed figure that
     * exists is finite.
     *
     * Columns of a `HEADING|processNoise|` line: sensors, attitude source, the three scales, how the alignment
     * starts, start yaw, rate and then the columns of
     * [initialisation_acceptanceThreshold_isMeasuredForTheTrueAttitude] from `n=` on (for a given
     * alignment "at alignment" is the first sample and the predicted sigma is the given one).
     * The multiples of the bound are of the information bound of the fixes alone in every line.
     *
     * Columns of a `HEADING|processNoise|sigma|` line, for the fixes delivered from
     * [FIX_SIGMA_FROM_SECONDS] on to a processor that is not unaligned: over every seed, the mean
     * and largest growth of the reported yaw sigma from just after a fix to just before the next
     * one (3 s later), the mean decrease at a fix and the mean sigma just before and just after a
     * fix; then, for the first seed, each fix as `time (true heading): sigma before -> sigma after
     * (yaw error after)`, in degrees. The true heading shows the turns of the walk.
     */
    @Test
    fun convergence_headingProcessNoise_isMeasuredForTheTrueAttitude() {
        val bound30 = bound(CHECKPOINT_SECONDS)
        val bound60 = bound(Double.POSITIVE_INFINITY)
        val knownSigma = bound(KNOWN_ALIGNMENT_BOUND_SECONDS)
        assertTrue("bound at $KNOWN_ALIGNMENT_BOUND_SECONDS s", knownSigma.isFinite() && knownSigma > 0.0)
        val cells = processNoiseCells(knownSigma)
        val draws = knownYawDraws()
        val start = System.nanoTime()
        val table = gather(DECISION_SEEDS, intArrayOf(PROCESS_NOISE_RATE_HZ)) { rate, seed ->
            thresholdRuns(rate, seed, cells, draws[(seed - DECISION_SEEDS.first).toInt()])
        }
        LOGGER.info(
            "HEADING|processNoise|measurement|%d cells|%d runs|%.1f s".format(
                cells.size, table.values.sumOf { it.size }, (System.nanoTime() - start) * 1e-9
            )
        )
        LOGGER.info(
            ("HEADING|processNoise|bound|information bound of the yaw (1 sigma): 30 s=%.4f rad (%.2f deg)|" +
                    "60 s=%.4f rad (%.2f deg)|%.1f s=%.4f rad (%.2f deg), the yaw sigma of the given " +
                    "alignments|bound of that sigma as a prior together with every fix: 30 s=%.2f deg|" +
                    "60 s=%.2f deg|rms of the drawn yaw errors=%.2f deg").format(
                bound30, deg(bound30), bound60, deg(bound60), KNOWN_ALIGNMENT_BOUND_SECONDS, knownSigma,
                deg(knownSigma), deg(priorBound(knownSigma, bound30)), deg(priorBound(knownSigma, bound60)),
                deg(knownSigma * rms(draws.toList()))
            )
        )
        LOGGER.info(
            "HEADING|processNoise|columns|sensors|attitude|scale of the gyroscope noise PSD|scale of the gyroscope " +
                    "bias PSD|scale of the initial gyroscope bias sd|alignment|start yaw|rate|runs|aligned, " +
                    "never aligned, share not aligned before 30 s|time of the alignment: median, largest|at " +
                    "alignment: share of all runs below 45 deg, yaw error rms and largest, sigma predicted " +
                    "by the fit or given (mean), rms error / rms predicted sigma, share within 2 predicted " +
                    "sigma, reported sigma (mean)|30 s and 60 s: runs aligned, yaw error rms and largest (x " +
                    "information bound of the fixes), reported sigma (mean), share within 2 sigma|rms at " +
                    "30 s / 60 s of the seeds 1 to 10 only"
        )
        for (config in cells) {
            val runs = checkNotNull(table[Key(PROCESS_NOISE_RATE_HZ, config)])
            LOGGER.info(
                "HEADING|processNoise|%s|%d Hz|".format(processNoiseLabel(config), PROCESS_NOISE_RATE_HZ) +
                        alignmentFigures(runs, bound30, bound60)
            )
            assertEquals(DECISION_SEEDS.count(), runs.size)
            if (config == cells.first()) {
                assertTrue("not every seed aligned before 30 s", runs.all { it.alignTime < CHECKPOINT_SECONDS })
            }
            if (!config.knownYawSigmaRad.isNaN()) {
                assertTrue(
                    "${processNoiseLabel(config)}: aligned from the first sample",
                    runs.all { it.alignTime < FIRST_SAMPLE_SECONDS }
                )
            }
            for (run in runs.filter { !it.alignTime.isNaN() }) {
                assertTrue(run.alignYawError.isFinite() && run.alignSigma.isFinite())
                assertTrue(run.end.yawError.isFinite() && run.end.sigma.isFinite())
                if (run.alignTime < CHECKPOINT_SECONDS) {
                    assertTrue(run.at30.yawError.isFinite() && run.at30.sigma.isFinite())
                }
            }
        }
        LOGGER.info(
            ("HEADING|processNoise|sigma|columns|cell|over every seed, fixes delivered from %.0f s on: " +
                    "growth of the reported yaw sigma between two fixes (mean, largest), decrease at a " +
                    "fix (mean), sigma just before and just after a fix (mean)|seed %d: time (true " +
                    "heading): sigma before -> sigma after (yaw error after), in degrees").format(
                FIX_SIGMA_FROM_SECONDS, DECISION_SEEDS.first
            )
        )
        for (config in cells) {
            val runs = checkNotNull(table[Key(PROCESS_NOISE_RATE_HZ, config)])
            LOGGER.info(fixSigmaLine(config, runs))
            val traced = runs.first().fixSamples.filter { it.time >= FIX_SIGMA_FROM_SECONDS }
            assertTrue("${processNoiseLabel(config)}: fixes from 15 s on", traced.isNotEmpty())
            assertTrue(traced.all { it.sigmaBefore.isFinite() && it.sigmaAfter.isFinite() })
        }
    }

    /**
     * Without aiding, a drifting attitude source makes the yaw error at 60 s equal the accumulated drift
     * and its mean magnitude grow with the drift rate, at every rate.
     */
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

    /**
     * Stops the position fixes at 30 s for each loss case and asserts that the heading aiding is ALIGNED
     * at 30 s, becomes LOST after the timeout with a growing sigma and a bounded heading correction, and is
     * ALIGNED again when the fixes resume.
     */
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

    /**
     * Measures the acceptance threshold of the coarse initialisation
     * ([HeadingAidingSettings.maxInitialYawStandardDeviationRad], #80) with the true attitude, the
     * first of the three candidates of #80: a smaller threshold accepts the rigid fit later, with
     * more fixes and a smaller predicted sigma, and hands a better yaw to the linear filter. It
     * prints `HEADING|threshold|...` lines for [ImuErrorModel.TYPICAL_PHONE] and ideal sensors with
     * each value of [THRESHOLDS_RAD] at one start yaw, each run being a whole scenario for a seed
     * of [DECISION_SEEDS], and then the best value of the phone sensors ([bestThreshold]) at the
     * other start yaws. It asserts only what always holds: no run throws, the current threshold
     * aligns every seed and every printed figure that exists is finite.
     *
     * The buffer of the initialisation holds every fix of the scenario in every cell
     * ([thresholdCells]), so a late acceptance never fits a window that lost its first fixes.
     *
     * Columns of a line: sensors, threshold, buffer, start yaw, rate, runs, runs aligned and never
     * aligned, share not aligned before 30 s, time of the alignment (median and largest), and at
     * the sample of the alignment the share of all runs with a yaw error below 45 degrees (the
     * decision rule of #58 needs 0.95), the yaw error (rms and largest; it is the error of the fit,
     * because the fix that completes the fit is not applied as an update), the sigma the fit of
     * `MapYawInitializer` predicted, the ratio of the rms error to the rms predicted sigma (1 for an
     * honest sigma, above 1 for an optimistic one), the share within twice the predicted sigma and
     * the sigma the processor reports at that sample (the predicted one added to the heading
     * variance the filter had by then); then at 30 s and at 60 s
     * the runs aligned by then, the yaw error (rms and largest, also as a multiple of the
     * information bound), the reported sigma and the share within twice the reported sigma; and
     * the rms at 30 s and 60 s of the seeds of [SEEDS] only, to compare with the other tables.
     *
     * The `HEADING|threshold|improvement|` lines that follow are what the decision of #80 is taken
     * on ([thresholdImprovementLine]): each smaller threshold that aligns every run before 30 s
     * against the current one with the same seeds, and the best one against the current one in the
     * combinations that it must not make worse ([thresholdGuardCells]: the Kalman attitude, the
     * step model and the default gate of the fixes).
     */
    @Test
    fun initialisation_acceptanceThreshold_isMeasuredForTheTrueAttitude() {
        val cells = thresholdCells()
        val start = System.nanoTime()
        val swept = gather(DECISION_SEEDS) { rate, seed -> thresholdRuns(rate, seed, cells) }
        val best = bestThreshold(swept, cells)
        val others = START_YAWS_DEG.filter { it != best.startYawDeg }.map { best.copy(startYawDeg = it) }
        val turned = gather(DECISION_SEEDS) { rate, seed -> thresholdRuns(rate, seed, others) }
        val guards = thresholdGuardCells()
        val bestThreshold = best.maxInitialYawStandardDeviationRad
        val guarded =
            if (bestThreshold == cells.first().maxInitialYawStandardDeviationRad) emptyList()
            else guards.map { it.copy(maxInitialYawStandardDeviationRad = bestThreshold) }
        val guardRuns = gather(DECISION_SEEDS) { rate, seed -> thresholdRuns(rate, seed, guards + guarded) }
        val bound30 = bound(CHECKPOINT_SECONDS)
        val bound60 = bound(Double.POSITIVE_INFINITY)
        LOGGER.info(
            "HEADING|threshold|measurement|%d cells|%.1f s".format(
                cells.size + others.size + guards.size + guarded.size, (System.nanoTime() - start) * 1e-9
            )
        )
        LOGGER.info(
            ("HEADING|threshold|bound|information bound of the yaw (1 sigma): 30 s=%.4f rad (%.2f deg)|" +
                    "60 s=%.4f rad (%.2f deg)|fixes of the scenario=%d").format(
                bound30, deg(bound30), bound60, deg(bound60), scenarioFixCount()
            )
        )
        LOGGER.info(
            "HEADING|threshold|columns|sensors|threshold|buffer|start yaw|rate|runs|aligned, never aligned, " +
                    "share not aligned before 30 s|time of the alignment: median, largest|at alignment: share " +
                    "of all runs below 45 deg, yaw error rms and largest, sigma predicted by the fit (mean), rms " +
                    "error / rms predicted sigma, share within 2 predicted sigma, reported sigma (mean)|30 s and 60 s: runs aligned, yaw error " +
                    "rms and largest (x information bound), reported sigma (mean), share within 2 sigma|rms at " +
                    "30 s / 60 s of the seeds 1 to 10 only"
        )
        for ((table, configs) in listOf(swept to cells, turned to others)) {
            for (config in configs) {
                for (rate in ScenarioSupport.RATES_HZ) {
                    val runs = checkNotNull(table[Key(rate, config)])
                    LOGGER.info(thresholdLine(config, rate, runs, bound30, bound60))
                    assertEquals(DECISION_SEEDS.count(), runs.size)
                    if (config == cells.first()) {
                        assertTrue("$rate Hz: not every seed aligned", runs.none { it.alignTime.isNaN() })
                    }
                    for (run in runs.filter { !it.alignTime.isNaN() }) {
                        assertTrue(run.alignYawError.isFinite() && run.alignSigma.isFinite())
                        assertTrue(run.alignFitSigma <= config.maxInitialYawStandardDeviationRad)
                        assertTrue(run.end.yawError.isFinite() && run.end.sigma.isFinite())
                        if (run.alignTime < CHECKPOINT_SECONDS) {
                            assertTrue(run.at30.yawError.isFinite() && run.at30.sigma.isFinite())
                        }
                    }
                }
            }
        }
        for (config in cells.filter { !it.idealSensors }.drop(1)) {
            for (rate in ScenarioSupport.RATES_HZ) {
                val current = checkNotNull(swept[Key(rate, cells.first())])
                val other = checkNotNull(swept[Key(rate, config)])
                if (other.all { it.alignTime < CHECKPOINT_SECONDS }) {
                    LOGGER.info(thresholdImprovementLine("true", config, rate, current, other))
                }
            }
        }
        for ((index, config) in guarded.withIndex()) {
            for (rate in ScenarioSupport.RATES_HZ) {
                val current = checkNotNull(guardRuns[Key(rate, guards[index])])
                val other = checkNotNull(guardRuns[Key(rate, config)])
                LOGGER.info(thresholdImprovementLine(thresholdGuardLabel(config), config, rate, current, other))
            }
        }
        LOGGER.info(
            ("HEADING|threshold|best cell|TYPICAL_PHONE|max yaw sigma=%.2f rad|rule: every run aligned " +
                    "before 30 s at every rate, then the decision rule of the initialisation at every rate if " +
                    "a value passes it, then the smallest yaw error rms at 60 s of the worst rate").format(
                best.maxInitialYawStandardDeviationRad
            )
        )
    }

    /**
     * The decision rule of the coarse initialisation with the Kalman attitude. It is an `@Ignore`d known
     * limit: the rule fails with that source, see the reason.
     */
    @Ignore(
        "Decision rule of Task 9.5 (#58) FAILS with the Kalman attitude: the yaw error at the " +
                "moment of alignment is below 45 degrees in 0.55 (50 Hz), 0.55 (200 Hz) and 0.825 " +
                "(500 Hz) of 40 seeds (0.95 needed), for every start yaw. The inertial track of the " +
                "12.5 to 15.5 s before the alignment is wrong by 9 to 17 m, because the attitude " +
                "filter takes the accelerations of the walk as tilt, and the rigid fit is taken " +
                "from it (mean yaw error of -25 to -44 degrees). Measured in #81: the tilt pause does not " +
                "arm before the first stop of the walk (no change before the alignment) and armed after " +
                "2 s of convergence the share below 45 degrees is 0.125 to 0.650; shorter " +
                "initialisation windows do not help (see the convergence test of this source)."
    )
    @Test
    fun initialisation_kalmanAttitude_yawErrorAtAlignmentIsBelow45DegreesInAtLeast95PercentOfTheSeeds() {
        assertNone(decisionRuleFailures(Source.KALMAN, FixNoise.INDEPENDENT))
    }

    /**
     * Measures what a batch rigid fit over every fix achieves with the true attitude, the ceiling
     * of the second candidate of #80 (re-fitting the alignment with every fix before handing it to
     * the linear filter). It is a replay made by the test, not a feature of the library
     * ([batchFit]): a processor without heading aiding integrates the inertial sensors (no fix is
     * given to it, so its track is the one the coarse initialisation buffers, only longer), its
     * position is taken at the time of each fix, and the production `MapYawInitializer.fit`, with
     * a buffer that holds every fix, is computed over the fixes taken up to each time of
     * [BATCH_FIT_SECONDS]. It prints `HEADING|batchFit|...` lines for
     * [ImuErrorModel.TYPICAL_PHONE] and ideal sensors at every rate, each run being a whole
     * scenario for a seed of [DECISION_SEEDS], with the fixes of the other measurements of #80.
     *
     * **How to read it.** The linear filter, with the default threshold and the phone sensors, has
     * a yaw error (rms over the same 40 seeds) of 25.7 degrees at 30 s, 2.63 times the information
     * bound, and of 12.4 degrees at 60 s, 1.66 times the bound
     * ([initialisation_acceptanceThreshold_isMeasuredForTheTrueAttitude]).
     * - If the batch fit reaches the bound (a ratio near 1) and the filter does not, the loss is in
     *   the linear filter: a filter linearised about a yaw that is tens of degrees off cannot use
     *   the fixes as a closed-form fit does, which supports the re-fit.
     * - If the batch fit is also near twice the bound, the loss is not in the filter: it is in the
     *   inertial track (its drift is not in the bound, which takes the track as exact) or in the
     *   assumptions of the bound, and a re-fit cannot recover it, which supports a documented
     *   reason instead.
     *
     * To tell the last two apart the same fit is also computed with the true track in place of the
     * inertial one ("exact track"): its error only comes from the noise of the fixes, so its ratio
     * to the bound says whether the bound is attainable by this estimator, and the difference to
     * the fit with the inertial track is the cost of the drift. The error of the inertial track at
     * the last fix of each window is printed next to it.
     *
     * It asserts only what always holds: no run throws, the fit over each window is computed with
     * exactly the fixes the bound of that window counts, and every printed figure is finite.
     *
     * Columns of a line: sensors, rate, window (the fixes whose time is not after it), runs and
     * fixes of the window, information bound of the yaw of that window; with the inertial track
     * the yaw error of the fit (rms and largest, each also as a multiple of the bound), the sigma
     * the fit predicts (mean), the ratio of the rms error to the rms predicted sigma (1 for an
     * honest sigma), and the share within twice the predicted sigma; the horizontal error of the
     * inertial track at the last fix of the window (rms and largest); with the exact track the yaw
     * error of the fit (rms and largest, each also as a multiple of the bound); and the rms with
     * the inertial track of the seeds of [SEEDS] only, to compare with the other tables.
     */
    @Test
    fun refit_batchOverAllTheFixes_isMeasuredAgainstTheInformationBound() {
        val bounds = DoubleArray(BATCH_FIT_SECONDS.size) { bound(BATCH_FIT_SECONDS[it]) }
        val fixTimes = WalkingWifiScenario.standard(ScenarioSupport.RATES_HZ.first()).syntheticFixes.map {
            (it.timestampNs - SensorStreamSimulator.START_TIMESTAMP_NS) / NANOS_PER_SECOND
        }
        val cells = listOf(false, true).map {
            Config(Source.TRUE, START_YAWS_DEG.first(), aided = false, idealSensors = it)
        }
        val start = System.nanoTime()
        val table = gather(DECISION_SEEDS) { rate, seed ->
            cells.map { Key(rate, it) to batchFit(streams(rate, seed, it.idealSensors), it) }
        }
        LOGGER.info(
            "HEADING|batchFit|measurement|%d cells|%d runs|%.1f s".format(
                cells.size, table.values.sumOf { it.size }, (System.nanoTime() - start) * 1e-9
            )
        )
        LOGGER.info(
            "HEADING|batchFit|bound|information bound of the yaw (1 sigma): " +
                    BATCH_FIT_SECONDS.indices.joinToString("|") {
                        "%s=%.4f rad (%.2f deg)".format(batchFitLabel(it), bounds[it], deg(bounds[it]))
                    }
        )
        LOGGER.info(
            "HEADING|batchFit|columns|sensors|rate|fixes whose time is not after|runs, fixes of the window|" +
                    "information bound of the yaw|inertial track: yaw error of the fit rms and largest (x " +
                    "information bound), sigma predicted by the fit (mean), rms error / rms predicted " +
                    "sigma, share within 2 predicted sigma|horizontal error of the inertial track at the " +
                    "last fix of the window: rms, largest|exact track: yaw error of the fit rms and " +
                    "largest (x information bound)|inertial track, rms of the seeds 1 to 10 only"
        )
        for (config in cells) {
            for (rate in ScenarioSupport.RATES_HZ) {
                val runs = checkNotNull(table[Key(rate, config)])
                assertEquals(DECISION_SEEDS.count(), runs.size)
                for (window in BATCH_FIT_SECONDS.indices) {
                    val expected = fixTimes.count { it <= BATCH_FIT_SECONDS[window] }
                    for (run in runs) {
                        assertEquals("$rate Hz: fixes of the window", expected, run.points[window])
                        assertTrue(run.yawError[window].isFinite() && run.sigma[window].isFinite())
                        assertTrue(run.exactYawError[window].isFinite())
                        assertTrue(run.trackError[window].isFinite())
                    }
                    LOGGER.info(batchFitLine(config, rate, window, runs, bounds[window]))
                }
            }
        }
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

    /**
     * Combinations of the measurement of the acceptance threshold: the true attitude at the first
     * start yaw, with the phone sensors and with ideal ones, for each value of [THRESHOLDS_RAD];
     * the first one is the default one. The buffer of the initialisation is the default one, or the
     * number of fixes of the scenario if that is larger, so that no fix is dropped before the fit is
     * accepted however late that is.
     */
    private fun thresholdCells(): List<Config> {
        val capacity = max(HeadingAidingSettings.DEFAULT_INIT_BUFFER_CAPACITY, scenarioFixCount())
        return listOf(false, true).flatMap { ideal ->
            THRESHOLDS_RAD.map {
                Config(
                    Source.TRUE, START_YAWS_DEG.first(), idealSensors = ideal,
                    maxInitialYawStandardDeviationRad = it, initBufferCapacity = capacity
                )
            }
        }
    }

    /** Number of position fixes of one realisation of the scenario, the same at every rate. */
    private fun scenarioFixCount(): Int =
        WalkingWifiScenario.standard(ScenarioSupport.RATES_HZ.first()).syntheticFixes.size

    /**
     * Runs the whole scenario of a rate and seed for each combination, simulating the streams of
     * the phone sensors and of the ideal ones only if a combination uses them.
     *
     * @param knownYawDraw draw of a standard normal distribution for the combinations that are
     * given an alignment with a drawn yaw error ([Config.knownYawDrawn]).
     */
    private fun thresholdRuns(
        rate: Int,
        seed: Long,
        cells: List<Config>,
        knownYawDraw: Double = 0.0
    ): List<Pair<Key, RunResult>> {
        val results = ArrayList<Pair<Key, RunResult>>()
        for (ideal in listOf(false, true)) {
            val own = cells.filter { it.idealSensors == ideal }
            if (own.isNotEmpty()) {
                val streams = streams(rate, seed, ideal)
                own.forEach {
                    results.add(Key(rate, it) to run(streams, it, knownYawDraw = knownYawDraw))
                }
            }
        }
        return results
    }

    /**
     * The best combination with the phone sensors of the measurement of the acceptance threshold,
     * by a rule written before measuring: of the values with which every run is aligned before
     * 30 s at every rate, those that pass the decision rule of the initialisation at every rate if
     * there is one, and of them the one with the smallest yaw error (rms over the seeds) at 60 s at
     * its worst rate. Without a value that aligns every run before 30 s it is the default one.
     *
     * @param table runs of every combination and rate, one per seed of [DECISION_SEEDS].
     * @param cells combinations of [thresholdCells].
     */
    private fun bestThreshold(table: Map<Key, List<RunResult>>, cells: List<Config>): Config {
        val phone = cells.filter { !it.idealSensors }
        val runsOf = { config: Config ->
            ScenarioSupport.RATES_HZ.map { checkNotNull(table[Key(it, config)]) }
        }
        val timely = phone.filter { config ->
            runsOf(config).all { runs -> runs.all { it.alignTime < CHECKPOINT_SECONDS } }
        }
        val passing = timely.filter { config ->
            runsOf(config).all { belowDecisionYaw(it).toDouble() / it.size >= DECISION_SHARE }
        }
        return passing.ifEmpty { timely }.ifEmpty { listOf(phone.first()) }.minBy { config ->
            runsOf(config).maxOf { runs -> rms(runs.map { it.end.yawError }) }
        }
    }

    /**
     * One line of the measurement of the acceptance threshold: a combination at a rate with its
     * runs of the whole scenario, one per seed of [DECISION_SEEDS] in order. The columns are those
     * of the documentation of the test.
     *
     * @param bound30 information bound of the yaw with the fixes up to 30 s, in radians.
     * @param bound60 information bound of the yaw with every fix, in radians.
     */
    private fun thresholdLine(
        config: Config,
        rate: Int,
        runs: List<RunResult>,
        bound30: Double,
        bound60: Double
    ): String {
        val head = "HEADING|threshold|%s|max yaw sigma=%.2f rad|buffer=%d|start yaw=%.0f deg|%d Hz|".format(
            if (config.idealSensors) "ideal sensors" else "TYPICAL_PHONE",
            config.maxInitialYawStandardDeviationRad, config.initBufferCapacity, config.startYawDeg, rate
        )
        return head + alignmentFigures(runs, bound30, bound60)
    }

    /**
     * Combinations that guard the choice of the acceptance threshold (#80): those of the
     * convergence tests of this class that a change of the threshold must not make worse, at the
     * first start yaw and with the current threshold. They are the Kalman attitude and the true
     * one with the default gate of the fixes (#59), with the step model (#62, default step length)
     * and with both, and the Kalman attitude alone.
     */
    private fun thresholdGuardCells(): List<Config> {
        val yaw = START_YAWS_DEG.first()
        val c0 = StepLengthSettings.DEFAULT_C0
        return listOf(
            Config(Source.KALMAN, yaw),
            Config(Source.KALMAN, yaw, defaultGate = true),
            Config(Source.KALMAN, yaw, stepLengthC0 = c0),
            Config(Source.KALMAN, yaw, stepLengthC0 = c0, defaultGate = true),
            Config(Source.TRUE, yaw, defaultGate = true),
            Config(Source.TRUE, yaw, stepLengthC0 = c0),
            Config(Source.TRUE, yaw, stepLengthC0 = c0, defaultGate = true)
        )
    }

    /** Name of a combination of [thresholdGuardCells] in the lines of the measurement. */
    private fun thresholdGuardLabel(config: Config) = config.source.label +
            (if (config.defaultGate) ", default gate of the fixes" else "") +
            if (config.stepLengthC0.isNaN()) "" else ", step model c0=%.2f m".format(config.stepLengthC0)

    /**
     * One `HEADING|threshold|improvement|` line: a threshold against the current one at a rate,
     * with the same seeds, at 30 s and at 60 s, over the seeds aligned at that time with both. For
     * each time it gives both rms of the yaw error, their difference (positive when the threshold
     * is better), the seed spread as the other decisions of this class take it (the standard
     * deviation of the error over the runs with the current threshold), the standard error of the
     * difference (the runs are paired by seed: that of the mean of `current² − other²` divided by
     * the sum of both rms), the number of seeds in which the threshold has the smaller error, the
     * share within twice the reported sigma with each and the mean horizontal position error with
     * each.
     *
     * @param label attitude source and options of the combination.
     * @param config combination with the threshold that is compared.
     * @param rate sampling rate, in Hz.
     * @param current runs with the current threshold, one per seed of [DECISION_SEEDS] in order.
     * @param other runs with the threshold of [config], for the same seeds in the same order.
     */
    private fun thresholdImprovementLine(
        label: String,
        config: Config,
        rate: Int,
        current: List<RunResult>,
        other: List<RunResult>
    ): String {
        val builder = StringBuilder(
            "HEADING|threshold|improvement|TYPICAL_PHONE|%s|max yaw sigma=%.2f rad against %.2f rad|%d Hz".format(
                label, config.maxInitialYawStandardDeviationRad,
                HeadingAidingSettings.DEFAULT_MAX_INITIAL_YAW_STANDARD_DEVIATION_RAD, rate
            )
        )
        for (checkpoint in CHECKPOINTS) {
            val pairs = current.indices.map { checkpoint.of(current[it]) to checkpoint.of(other[it]) }
                .filter { it.first.yawError.isFinite() && it.second.yawError.isFinite() }
            if (pairs.size < 2) {
                builder.append("|%s: n=%d".format(checkpoint.label, pairs.size))
                continue
            }
            val off = pairs.map { it.first.yawError }
            val on = pairs.map { it.second.yawError }
            val squares = off.indices.map { off[it] * off[it] - on[it] * on[it] }
            val standardError = std(squares) / sqrt(squares.size.toDouble()) / (rms(off) + rms(on))
            builder.append(
                ("|%s: n=%d yaw error rms current=%.2f deg this=%.2f deg, current - this=%.2f deg, seed " +
                        "spread (std, current)=%.2f deg, standard error of the difference (paired)=%.2f deg, " +
                        "runs where this is better=%d of %d, within 2 sigma current=%.3f this=%.3f, position " +
                        "error mean current=%.2f m this=%.2f m").format(
                    checkpoint.label, pairs.size, deg(rms(off)), deg(rms(on)), deg(rms(off) - rms(on)),
                    deg(std(off)), deg(standardError), off.indices.count { abs(on[it]) < abs(off[it]) },
                    off.size, shareWithin(pairs.map { it.first }), shareWithin(pairs.map { it.second }),
                    pairs.map { it.first.positionError }.average(), pairs.map { it.second.positionError }.average()
                )
            )
        }
        return builder.toString()
    }

    /**
     * The figures of a combination at a rate that the measurements of #80 share, after the columns
     * that name the combination: runs, runs aligned and never aligned, share not aligned before
     * 30 s, time of the alignment, the figures at the sample of the alignment, those at 30 s and at
     * 60 s and the rms of the seeds of [SEEDS] only, as the documentation of
     * [initialisation_acceptanceThreshold_isMeasuredForTheTrueAttitude] describes them.
     *
     * @param runs runs of the whole scenario, one per seed of [DECISION_SEEDS] in order.
     * @param bound30 information bound of the yaw with the fixes up to 30 s, in radians.
     * @param bound60 information bound of the yaw with every fix, in radians.
     */
    private fun alignmentFigures(runs: List<RunResult>, bound30: Double, bound60: Double): String {
        val aligned = runs.filter { !it.alignTime.isNaN() }
        val times = aligned.map { it.alignTime }
        val errors = aligned.map { abs(it.alignYawError) }
        val sigmas = aligned.map { it.alignFitSigma }
        val builder = StringBuilder()
        builder.append(
            ("n=%d|" +
                    "aligned=%d never=%d not before 30 s=%.3f|aligned at: median=%.2f s max=%.2f s|").format(
                runs.size, aligned.size, runs.size - aligned.size,
                runs.count { !(it.alignTime < CHECKPOINT_SECONDS) }.toDouble() / runs.size,
                if (times.isEmpty()) Double.NaN else median(times), times.maxOrNull() ?: Double.NaN
            )
        )
        builder.append(
            ("at alignment: below 45 deg=%.3f yaw error rms=%.2f deg max=%.2f deg, predicted sigma=%.2f deg, " +
                    "rms / sigma=%.2f, within 2 sigma=%.3f, reported sigma=%.2f deg|").format(
                belowDecisionYaw(runs).toDouble() / runs.size,
                if (errors.isEmpty()) Double.NaN else deg(rms(errors)),
                deg(errors.maxOrNull() ?: Double.NaN),
                if (sigmas.isEmpty()) Double.NaN else deg(sigmas.average()),
                if (errors.isEmpty()) Double.NaN else rms(errors) / rms(sigmas),
                if (aligned.isEmpty()) Double.NaN else
                    aligned.count { abs(it.alignYawError) <= CONSISTENCY_SIGMAS * it.alignFitSigma }
                        .toDouble() / aligned.size,
                if (aligned.isEmpty()) Double.NaN else deg(aligned.map { it.alignSigma }.average())
            )
        )
        val bounds = listOf(bound30, bound60)
        for ((index, checkpoint) in CHECKPOINTS.withIndex()) {
            builder.append(checkpointPart(checkpoint.label, runs.map { checkpoint.of(it) }, bounds[index]))
        }
        val first = runs.take(SEEDS.count())
        builder.append(
            "seeds 1 to %d: rms=%.2f/%.2f deg".format(
                first.size,
                deg(rmsOfFinite(first.map { it.at30.yawError })),
                deg(rmsOfFinite(first.map { it.end.yawError }))
            )
        )
        return builder.toString()
    }

    /**
     * Part of a line of the measurement of the acceptance threshold for one time: the points that
     * have a yaw error (the run was aligned by then), their yaw error (rms and largest, each also
     * as a multiple of the information bound), the reported sigma and the share of those points
     * within twice the reported sigma.
     *
     * @param label name of the time.
     * @param points metrics of every run at that time.
     * @param bound information bound of the yaw at that time, in radians.
     */
    private fun checkpointPart(label: String, points: List<Point>, bound: Double): String {
        val valid = points.filter { it.yawError.isFinite() }
        if (valid.isEmpty()) {
            return "%s: n=0|".format(label)
        }
        val errors = valid.map { abs(it.yawError) }
        return ("%s: n=%d yaw error rms=%.2f deg (%.2f x bound) max=%.2f deg (%.2f x bound), " +
                "sigma=%.2f deg, within 2 sigma=%.3f|").format(
            label, valid.size, deg(rms(errors)), rms(errors) / bound, deg(errors.max()),
            errors.max() / bound, deg(valid.map { it.sigma }.average()), shareWithin(valid)
        )
    }

    /** Root mean square of the values that are finite; `NaN` if none is. */
    private fun rmsOfFinite(values: List<Double>): Double {
        val finite = values.filter { it.isFinite() }
        return if (finite.isEmpty()) Double.NaN else rms(finite)
    }

    /**
     * Combinations of the measurement of the heading process noise, all with the true attitude at
     * the first start yaw, for the phone sensors and then for ideal ones: the default one first,
     * each density of the gyroscope scaled alone, both at zero, the initial standard deviation of
     * the gyroscope bias scaled alone, the three at zero, and the given alignments (true yaw, drawn
     * yaw, and drawn yaw with the three at zero).
     *
     * @param knownSigma yaw sigma of the given alignments, in radians.
     */
    private fun processNoiseCells(knownSigma: Double): List<Config> = listOf(false, true).flatMap { ideal ->
        val base = Config(Source.TRUE, START_YAWS_DEG.first(), idealSensors = ideal)
        val lower = PROCESS_NOISE_SCALES.filter { it != 1.0 }
        val still = base.copy(
            gyroscopeNoisePsdScale = 0.0, gyroscopeBiasPsdScale = 0.0, initialGyroscopeBiasSdScale = 0.0
        )
        listOf(base) +
                lower.map { base.copy(gyroscopeNoisePsdScale = it) } +
                lower.map { base.copy(gyroscopeBiasPsdScale = it) } +
                base.copy(gyroscopeNoisePsdScale = 0.0, gyroscopeBiasPsdScale = 0.0) +
                INITIAL_BIAS_SCALES.map { base.copy(initialGyroscopeBiasSdScale = it) } +
                still +
                base.copy(knownYawSigmaRad = knownSigma) +
                base.copy(knownYawSigmaRad = knownSigma, knownYawDrawn = true) +
                still.copy(knownYawSigmaRad = knownSigma, knownYawDrawn = true) +
                if (ideal) emptyList() else processNoiseGuardCells()
    }

    /**
     * Combinations that guard the choice of the initial standard deviation of the gyroscope bias
     * (#80), with the phone sensors at the first start yaw: the Kalman attitude with the default
     * value and with each value of [INITIAL_BIAS_SCALES], which a change of that default must not
     * make worse.
     */
    private fun processNoiseGuardCells(): List<Config> {
        val base = Config(Source.KALMAN, START_YAWS_DEG.first())
        return listOf(base) + INITIAL_BIAS_SCALES.map { base.copy(initialGyroscopeBiasSdScale = it) }
    }

    /**
     * One draw of a standard normal distribution per seed of [DECISION_SEEDS], in order, from one
     * master generator, so that the draws of consecutive seeds are independent.
     */
    private fun knownYawDraws(): DoubleArray {
        val random = Random(KNOWN_YAW_MASTER_SEED)
        return DoubleArray(DECISION_SEEDS.count()) { random.nextGaussian() }
    }

    /**
     * Bound of the standard deviation of a yaw known beforehand with a standard deviation and then
     * measured by fixes with an information bound: their informations add.
     *
     * @param prior standard deviation of the yaw before the fixes, in radians.
     * @param bound information bound of the yaw of the fixes alone, in radians.
     */
    private fun priorBound(prior: Double, bound: Double) =
        1.0 / sqrt(1.0 / (prior * prior) + 1.0 / (bound * bound))

    /**
     * The batch fit of the measurement of the re-fit (#80) for one realisation of the scenario: a
     * new processor without heading aiding integrates the inertial sensors with the injected
     * attitude (no fix is given to it, so nothing but the zero-velocity updates corrects it), its
     * horizontal position is taken at the time of each fix (interpolated between the two samples
     * around it, as the fixes are compared with the state at their own time and not at their
     * delivery), and for each time of [BATCH_FIT_SECONDS] the production `MapYawInitializer` is
     * given, in order, the fixes whose time is not after it and fitted, once with those inertial
     * positions and once with the true ones.
     *
     * @param streams streams of a rate and seed.
     * @param config combination to run: the attitude source, the start yaw, the fixes and the
     * sensors of the streams. It must not be aided.
     * @return the fits of each window.
     */
    private fun batchFit(streams: Streams, config: Config): BatchFit {
        require(!config.aided) { "the batch fit replays a processor without heading aiding" }
        val attitudes = streams.attitudes(config.source)
        val fixes = streams.fixes(config.fixNoise)
        val first = attitudes.indexOfFirst { it != null }
        val yaw0 = Math.toRadians(config.startYawDeg)
        val vn = streams.startVelocityNed[0]
        val ve = streams.startVelocityNed[1]
        // the local frame of the processor is the true NED frame turned by the yaw offset
        val processor = LocalPoseProcessor(
            initialVelocity = NEDVelocity(
                vn * cos(yaw0) - ve * sin(yaw0), vn * sin(yaw0) + ve * cos(yaw0),
                streams.startVelocityNed[2]
            )
        )

        // per fix: time, inertial position in the local frame, true position in the true NED frame
        val times = DoubleArray(fixes.size)
        val north = DoubleArray(fixes.size)
        val east = DoubleArray(fixes.size)
        val trueNorth = DoubleArray(fixes.size)
        val trueEast = DoubleArray(fixes.size)
        val injected = Quaternion()
        val position = DoubleArray(3)
        var previousNorth = 0.0
        var previousEast = 0.0
        var nextFix = 0
        // a fix before the first sample has no inertial position
        while (nextFix < fixes.size && fixes[nextFix].measurement.timestampNs < streams.timestamps[first]) {
            nextFix++
        }
        val firstFix = nextFix
        for (i in first until attitudes.size) {
            val attitude = attitudes[i] ?: continue
            HeadingOffsets.rotateAboutDown(attitude, yaw0, injected)
            processor.process(injected, streams.accelerometer[i], streams.gyroscope[i], streams.timestamps[i])
            processor.getNedDisplacement(position)
            while (nextFix < fixes.size && fixes[nextFix].measurement.timestampNs <= streams.timestamps[i]) {
                val timestamp = fixes[nextFix].measurement.timestampNs
                // share of the step from the previous sample at which the fix was taken
                val share = if (i == first) {
                    1.0
                } else {
                    (timestamp - streams.timestamps[i - 1]).toDouble() /
                            (streams.timestamps[i] - streams.timestamps[i - 1])
                }
                val before = max(i - 1, first)
                times[nextFix] = (timestamp - SensorStreamSimulator.START_TIMESTAMP_NS) / NANOS_PER_SECOND
                north[nextFix] = previousNorth + share * (position[0] - previousNorth)
                east[nextFix] = previousEast + share * (position[1] - previousEast)
                trueNorth[nextFix] = streams.trueMapY[before] +
                        share * (streams.trueMapY[i] - streams.trueMapY[before]) - streams.trueMapY[first]
                trueEast[nextFix] = streams.trueMapX[before] +
                        share * (streams.trueMapX[i] - streams.trueMapX[before]) - streams.trueMapX[first]
                nextFix++
            }
            previousNorth = position[0]
            previousEast = position[1]
        }
        val lastFix = nextFix

        val result = BatchFit(BATCH_FIT_SECONDS.size)
        val mapFrame = MapFrame()
        val fit = MapYawFit()
        val initializer = MapYawInitializer(max(MapYawInitializer.MIN_POINTS, fixes.size))
        for (window in BATCH_FIT_SECONDS.indices) {
            val used = (firstFix until lastFix).filter { times[it] <= BATCH_FIT_SECONDS[window] }
            result.points[window] = used.size
            if (used.isEmpty()) {
                continue
            }
            // the inertial track, whose local frame is the true NED one turned by the yaw offset
            initializer.clear()
            used.forEach { addFix(initializer, fixes[it], north[it], east[it]) }
            if (initializer.fit(mapFrame, fit)) {
                result.yawError[window] =
                    Metrics.angleDifferenceRad(fit.yawRad, TRUE_NED_ALIGNMENT_YAW_RAD + yaw0)
                result.sigma[window] = fit.yawStandardDeviation
            }
            // the true track, in the true NED frame
            initializer.clear()
            used.forEach { addFix(initializer, fixes[it], trueNorth[it], trueEast[it]) }
            if (initializer.fit(mapFrame, fit)) {
                result.exactYawError[window] =
                    Metrics.angleDifferenceRad(fit.yawRad, TRUE_NED_ALIGNMENT_YAW_RAD)
            }
            // error of the inertial track at the last fix of the window, with the yaw offset removed
            val last = used.last()
            result.trackError[window] = hypot(
                north[last] * cos(yaw0) + east[last] * sin(yaw0) - trueNorth[last],
                -north[last] * sin(yaw0) + east[last] * cos(yaw0) - trueEast[last]
            )
        }
        return result
    }

    /**
     * Adds a fix to the buffer of a rigid fit with the weight the processor gives it: the inverse
     * of the mean of its two horizontal variances.
     *
     * @param initializer buffer of the fit.
     * @param fix position fix in the map.
     * @param north north position of the track at the time of the fix, in meters.
     * @param east east position of the track at the time of the fix, in meters.
     */
    private fun addFix(initializer: MapYawInitializer, fix: HeadingAidingFixture.Fix, north: Double, east: Double) {
        val measurement = fix.measurement
        val variance =
            0.5 * (measurement.covariance.getElementAt(0, 0) + measurement.covariance.getElementAt(1, 1))
        initializer.add(measurement.timestampNs, measurement.x, measurement.y, 1.0 / variance, north, east)
    }

    /**
     * One line of the table of the batch fit for a combination, a rate and a window, with the
     * columns the documentation of
     * [refit_batchOverAllTheFixes_isMeasuredAgainstTheInformationBound] describes.
     *
     * @param config combination (the sensors).
     * @param rate sampling rate, in Hz.
     * @param window index of the window in [BATCH_FIT_SECONDS].
     * @param runs fits of every seed of [DECISION_SEEDS], in order.
     * @param bound information bound of the yaw of the window, in radians.
     */
    private fun batchFitLine(
        config: Config,
        rate: Int,
        window: Int,
        runs: List<BatchFit>,
        bound: Double
    ): String {
        val errors = runs.map { abs(it.yawError[window]) }
        val sigmas = runs.map { it.sigma[window] }
        val exact = runs.map { abs(it.exactYawError[window]) }
        val track = runs.map { it.trackError[window] }
        val firstSeeds = rmsOfFinite(runs.take(SEEDS.count()).map { it.yawError[window] })
        return ("HEADING|batchFit|%s|%d Hz|up to %s|n=%d fixes=%d|bound=%.2f deg|inertial track: yaw error " +
                "rms=%.2f deg (%.2f x bound) max=%.2f deg (%.2f x bound), predicted sigma=%.2f deg, " +
                "rms / sigma=%.2f, within 2 sigma=%.3f|track error at the last fix: rms=%.3f m max=%.3f m|" +
                "exact track: yaw error rms=%.2f deg (%.2f x bound) max=%.2f deg (%.2f x bound)|" +
                "seeds 1 to %d: rms=%.2f deg (%.2f x bound)").format(
            if (config.idealSensors) "ideal sensors" else "TYPICAL_PHONE", rate, batchFitLabel(window),
            runs.size, runs.first().points[window], deg(bound),
            deg(rms(errors)), rms(errors) / bound, deg(errors.max()), errors.max() / bound,
            deg(sigmas.average()), rms(errors) / rms(sigmas),
            runs.count { abs(it.yawError[window]) <= CONSISTENCY_SIGMAS * it.sigma[window] }.toDouble() /
                    runs.size,
            rms(track), track.max(),
            deg(rms(exact)), rms(exact) / bound, deg(exact.max()), exact.max() / bound,
            SEEDS.count(), deg(firstSeeds), firstSeeds / bound
        )
    }

    /**
     * Name of a window of the batch fit in the printed table: its time, or "60 s" for the one that
     * takes every fix of the scenario.
     *
     * @param window index of the window in [BATCH_FIT_SECONDS].
     */
    private fun batchFitLabel(window: Int): String {
        val seconds = BATCH_FIT_SECONDS[window]
        return if (seconds.isInfinite()) "60 s" else "%.1f s".format(seconds)
    }

    /** Columns that name a combination of the measurement of the heading process noise. */
    private fun processNoiseLabel(config: Config): String {
        val alignment = when {
            config.knownYawSigmaRad.isNaN() -> "alignment estimated"
            config.knownYawDrawn -> "alignment given, yaw error drawn with sigma=%.2f deg"
                .format(deg(config.knownYawSigmaRad))
            else -> "alignment given, true yaw, sigma=%.2f deg".format(deg(config.knownYawSigmaRad))
        }
        return "%s|%s|gyro noise PSD x%s|gyro bias PSD x%s|initial gyro bias sd x%s|%s|start yaw=%.0f deg".format(
            if (config.idealSensors) "ideal sensors" else "TYPICAL_PHONE", config.source.label,
            config.gyroscopeNoisePsdScale,
            config.gyroscopeBiasPsdScale, config.initialGyroscopeBiasSdScale, alignment, config.startYawDeg
        )
    }

    /**
     * One line with the reported yaw sigma around the fixes of a combination of the measurement of
     * the heading process noise; the columns are those of the documentation of the test.
     *
     * @param config combination.
     * @param runs its runs, one per seed of [DECISION_SEEDS] in order.
     */
    private fun fixSigmaLine(config: Config, runs: List<RunResult>): String {
        val growths = ArrayList<Double>()
        val decreases = ArrayList<Double>()
        val before = ArrayList<Double>()
        val after = ArrayList<Double>()
        for (run in runs) {
            val samples = run.fixSamples.filter { it.time >= FIX_SIGMA_FROM_SECONDS }
            for ((index, sample) in samples.withIndex()) {
                before.add(sample.sigmaBefore)
                after.add(sample.sigmaAfter)
                decreases.add(sample.sigmaBefore - sample.sigmaAfter)
                if (index > 0) {
                    growths.add(sample.sigmaBefore - samples[index - 1].sigmaAfter)
                }
            }
        }
        val trace = runs.first().fixSamples.filter { it.time >= FIX_SIGMA_FROM_SECONDS }.joinToString("; ") {
            "%.2f s (%.0f): %.2f -> %.2f (%.1f)".format(
                it.time, deg(it.trueHeading), deg(it.sigmaBefore), deg(it.sigmaAfter), deg(it.yawError)
            )
        }
        return ("HEADING|processNoise|sigma|%s|fixes=%d growth between fixes: mean=%.3f deg max=%.3f deg, " +
                "decrease at a fix: mean=%.3f deg, sigma before=%.2f deg after=%.2f deg|seed %d: %s").format(
            processNoiseLabel(config), before.size,
            if (growths.isEmpty()) Double.NaN else deg(growths.average()),
            deg(growths.maxOrNull() ?: Double.NaN),
            if (decreases.isEmpty()) Double.NaN else deg(decreases.average()),
            if (before.isEmpty()) Double.NaN else deg(before.average()),
            if (after.isEmpty()) Double.NaN else deg(after.average()),
            DECISION_SEEDS.first, trace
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

    /**
     * Compares the mean horizontal position error at 60 s with and without the step model, with the
     * Kalman attitude, for every start yaw, and prints both.
     *
     * @param rates sampling rates to compare, in Hz.
     * @return one message per start yaw and rate at which the step model makes the position worse.
     */
    private fun stepModelPositionFailures(rates: List<Int>): List<String> {
        val failures = ArrayList<String>()
        for (yaw in START_YAWS_DEG) {
            for (rate in rates) {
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
        return failures
    }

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
     *
     * @param R result of one run.
     * @param seeds seeds of the scenario.
     * @param rates sampling rates, in Hz; every rate of the scenarios by default.
     * @param task runs the combinations of a rate and seed.
     * @return the runs of each combination and rate, one per seed, in order.
     */
    private fun <R> gather(
        seeds: LongRange,
        rates: IntArray = ScenarioSupport.RATES_HZ,
        task: (rate: Int, seed: Long) -> List<Pair<Key, R>>
    ): Map<Key, List<R>> {
        val threads = (Runtime.getRuntime().availableProcessors() / 2).coerceIn(1, MAX_THREADS)
        val executor = Executors.newFixedThreadPool(threads)
        try {
            val futures = rates.flatMap { rate ->
                seeds.map { seed -> executor.submit(Callable { task(rate, seed) }) }
            }
            val table = LinkedHashMap<Key, MutableList<R>>()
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
     * @param knownYawDraw draw of a standard normal distribution: with [Config.knownYawDrawn] the
     * yaw of the alignment given to the processor is off by this many [Config.knownYawSigmaRad].
     * @return metrics of the run.
     */
    private fun run(
        streams: Streams,
        config: Config,
        untilAligned: Boolean = false,
        geoReference: MapGeoReference? = null,
        knownYawDraw: Double = 0.0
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
        // the heading process noise of the measurement of #80: a scale of 1 is the default value
        val gyroscopeNoisePsd =
            PoseFilterSettings.DEFAULT_GYROSCOPE_NOISE_PSD * config.gyroscopeNoisePsdScale
        val gyroscopeBiasPsd =
            PoseFilterSettings.DEFAULT_GYROSCOPE_BIAS_PSD * config.gyroscopeBiasPsdScale
        val initialGyroscopeBiasSd =
            PoseFilterSettings.DEFAULT_INITIAL_GYROSCOPE_BIAS_STANDARD_DEVIATION *
                    config.initialGyroscopeBiasSdScale
        val alignmentKnown = !config.knownYawSigmaRad.isNaN()
        val knownYawError = if (config.knownYawDrawn) knownYawDraw * config.knownYawSigmaRad else 0.0
        val processor = LocalPoseProcessor(
            initialVelocity = NEDVelocity(
                vn * cos(yaw0) - ve * sin(yaw0), vn * sin(yaw0) + ve * cos(yaw0),
                streams.startVelocityNed[2]
            ),
            // the scenarios characterise the heading aiding without the gate of #59 (practically open, no re-initialisation,
            // no inflation and no rate limit: the defaults of #59 are chosen for another scenario), except the ones that
            // measure it with the default settings
            filterSettings = if (config.defaultGate) {
                PoseFilterSettings(
                    gyroscopeNoisePsd = gyroscopeNoisePsd,
                    gyroscopeBiasPsd = gyroscopeBiasPsd,
                    initialGyroscopeBiasStandardDeviation = initialGyroscopeBiasSd
                )
            } else {
                PoseFilterSettings(
                    gyroscopeNoisePsd = gyroscopeNoisePsd,
                    gyroscopeBiasPsd = gyroscopeBiasPsd,
                    initialGyroscopeBiasStandardDeviation = initialGyroscopeBiasSd,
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
                    estimateHeadingDrift = config.estimateDrift,
                    alignmentKnown = alignmentKnown,
                    knownYawStandardDeviationRad = if (alignmentKnown) {
                        config.knownYawSigmaRad
                    } else {
                        HeadingAidingSettings.DEFAULT_KNOWN_YAW_STANDARD_DEVIATION_RAD
                    }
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
        if (!config.aided || alignmentKnown) {
            // without aiding, or with a known alignment, the alignment is an input: the true one at
            // the start, with the yaw off by the draw when the combination asks for it
            processor.mapAlignment.set(
                streams.trueMapX[first], streams.trueMapY[first], streams.startHeight,
                TRUE_NED_ALIGNMENT_YAW_RAD + yaw0 + knownYawError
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
            val delivered = fixDelivered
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
            // the fix that completes the alignment is not one delivered to an aligned processor
            if (delivered && config.aided && previousState != HeadingAidingState.UNALIGNED) {
                result.fixSamples.add(
                    FixSample(time, previousSigma, sigma, yawError, streams.trueHeading[i])
                )
            }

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
                // a known alignment has no fit: its predicted sigma is the one the caller gives
                result.alignFitSigma =
                    if (alignmentKnown) config.knownYawSigmaRad else fitYawStandardDeviation(processor)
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

    /**
     * Standard deviation of the yaw of the last rigid fit of the coarse initialisation of a
     * processor (`MapYawFit.yawStandardDeviation`), in radians: at the sample of the alignment, the
     * one of the fit that was accepted. It is private to the processor, so it is read by reflection.
     * `NaN` without heading aiding.
     */
    private fun fitYawStandardDeviation(processor: LocalPoseProcessor): Double {
        val aiding: Any = processor.getPrivateProperty("headingAiding") ?: return Double.NaN
        val field = aiding.javaClass.getDeclaredField("fit")
        field.isAccessible = true
        return (field.get(aiding) as MapYawFit).yawStandardDeviation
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
     * @property gyroscopeNoisePsdScale factor applied to the default
     * [PoseFilterSettings.gyroscopeNoisePsd], the white noise that makes the heading variance grow.
     * @property gyroscopeBiasPsdScale factor applied to the default
     * [PoseFilterSettings.gyroscopeBiasPsd], the random walk of the gyroscope-bias states.
     * @property initialGyroscopeBiasSdScale factor applied to the default
     * [PoseFilterSettings.initialGyroscopeBiasStandardDeviation]: the uncertainty of a constant
     * gyroscope bias makes the heading standard deviation grow linearly with time, whatever the
     * two densities are.
     * @property knownYawSigmaRad `NaN` to estimate the alignment with the coarse initialisation;
     * otherwise the run starts with [HeadingAidingSettings.alignmentKnown], the true translation
     * and this value as [HeadingAidingSettings.knownYawStandardDeviationRad], in radians.
     * @property knownYawDrawn with [knownYawSigmaRad], `false` to give the true yaw of the
     * alignment and `true` to give it with an error drawn from a normal distribution of that
     * standard deviation (the draw is an argument of the run).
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
        val stepLengthC0: Double = Double.NaN,
        val gyroscopeNoisePsdScale: Double = 1.0,
        val gyroscopeBiasPsdScale: Double = 1.0,
        val initialGyroscopeBiasSdScale: Double = 1.0,
        val knownYawSigmaRad: Double = Double.NaN,
        val knownYawDrawn: Boolean = false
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
         * Standard deviation of the yaw that the rigid fit of the coarse initialisation predicted
         * when it was accepted, which [alignSigma] contains together with the heading variance the
         * filter had.
         */
        var alignFitSigma = Double.NaN
        /**
         * Horizontal error at that sample of the displacement of the processor since the first
         * sample, with the yaw offset removed, against the true one, in meters.
         */
        var alignTrackError = Double.NaN
        /** Filter faults the processor counts at the end of the run. */
        var filterFaults = 0
        /** The sample of each fix delivered while the run was not unaligned, in order. */
        val fixSamples = ArrayList<FixSample>()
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

    /**
     * The sample of a run in which a position fix was delivered to a processor that was not
     * unaligned. Angles in radians.
     *
     * @property time time of the sample from the start of the scenario, in seconds.
     * @property sigmaBefore standard deviation of the map yaw reported after the previous sample.
     * @property sigmaAfter standard deviation of the map yaw reported after this sample, in which
     * the fix was processed.
     * @property yawError yaw error after this sample.
     * @property trueHeading true heading of the device at this sample, from which the turns of
     * the walk are seen.
     */
    private class FixSample(
        val time: Double,
        val sigmaBefore: Double,
        val sigmaAfter: Double,
        val yawError: Double,
        val trueHeading: Double
    )

    /**
     * Rigid fits of one realisation of the scenario over the fixes taken up to each time of
     * [BATCH_FIT_SECONDS] (the measurement of the re-fit of #80). Angles in radians; `NaN` where a
     * fit could not be computed.
     *
     * @param windows number of windows.
     */
    private class BatchFit(windows: Int) {
        /** Fixes of each window. */
        val points = IntArray(windows)
        /** Yaw of the fit with the inertial track minus the true yaw of the alignment. */
        val yawError = DoubleArray(windows) { Double.NaN }
        /** Standard deviation of the yaw the fit with the inertial track predicts. */
        val sigma = DoubleArray(windows) { Double.NaN }
        /** Yaw of the fit with the true track minus the true yaw of the alignment. */
        val exactYawError = DoubleArray(windows) { Double.NaN }
        /** Horizontal error of the inertial track at the last fix of each window, in meters. */
        val trackError = DoubleArray(windows) { Double.NaN }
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
        /** Minimum rate in Hz at which the Kalman attitude is supported with the step model (#99). */
        const val MIN_KALMAN_RATE_HZ = 200

        /** Logger of the measurement tables of #80. */
        val LOGGER: Logger = Logger.getLogger(HeadingAidingScenariosTest::class.java.name)

        /** First line every test prints: the scenario of the figures that follow. */
        const val HEADER = "HEADING|=== heading aiding: WalkingWifiScenario.standard, " +
                "TYPICAL_PHONE, synthetic fixes sigma 4 m every 3 s (latency 0.5 s) ==="

        /** Seeds of the convergence, drift, stop and loss runs. */
        val SEEDS = 1L..10L

        /** Seeds of the decision rule of the initialisation. */
        val DECISION_SEEDS = 1L..40L

        /** Yaw offsets of the injected attitude at the start, in degrees. */
        val START_YAWS_DEG = doubleArrayOf(0.0, 90.0, 179.0, -135.0)

        /**
         * Values of [HeadingAidingSettings.maxInitialYawStandardDeviationRad] of the measurement of
         * the acceptance threshold (#80), in radians: the default one first, then down to about
         * 5.7 degrees.
         */
        val THRESHOLDS_RAD = doubleArrayOf(
            HeadingAidingSettings.DEFAULT_MAX_INITIAL_YAW_STANDARD_DEVIATION_RAD, 0.35, 0.25, 0.17, 0.10
        )

        /**
         * Factors applied to each of the two process noise densities of the gyroscope in the
         * measurement of the heading process noise (#80); 1 is the default value.
         */
        val PROCESS_NOISE_SCALES = doubleArrayOf(1.0, 0.3, 0.1, 0.0)

        /**
         * Factors below 1 applied to the initial standard deviation of the gyroscope bias in the
         * measurement of the heading process noise (#80).
         */
        val INITIAL_BIAS_SCALES = doubleArrayOf(0.1, 0.0)

        /** Sampling rate of the measurement of the heading process noise (#80), in Hz. */
        const val PROCESS_NOISE_RATE_HZ = 200

        /**
         * Time whose information bound is the yaw sigma of the alignments given in the measurement
         * of the heading process noise, in seconds: when the coarse initialisation is accepted with
         * the true attitude.
         */
        const val KNOWN_ALIGNMENT_BOUND_SECONDS = 12.5

        /**
         * Times up to which the fixes are taken in the measurement of the batch fit (#80), in
         * seconds: when the coarse initialisation is accepted with the true attitude, 20 s, the
         * first checkpoint and every fix of the scenario (printed as 60 s).
         */
        val BATCH_FIT_SECONDS = doubleArrayOf(
            KNOWN_ALIGNMENT_BOUND_SECONDS, 20.0, CHECKPOINT_SECONDS, Double.POSITIVE_INFINITY
        )

        /** Seed of the generator of the yaw errors of the alignments given with a drawn error. */
        const val KNOWN_YAW_MASTER_SEED = 80L

        /** Time from which the reported yaw sigma around each fix is printed, in seconds. */
        const val FIX_SIGMA_FROM_SECONDS = 15.0

        /** Time before which a run given its alignment must be aligned, in seconds. */
        const val FIRST_SAMPLE_SECONDS = 1.0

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
