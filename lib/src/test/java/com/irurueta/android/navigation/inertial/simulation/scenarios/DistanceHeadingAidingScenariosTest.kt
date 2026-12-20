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

import org.junit.Assert.assertTrue
import org.junit.Ignore
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import kotlin.math.abs
import kotlin.math.max

/**
 * Measurement of what position fixes do to the distance between two marked points while the
 * distance is in progress (issue #82, follow-up of #53 and #58). It records the figures
 * and asserts the criteria of the issue: with exact sensors the fixes change neither the distance
 * nor the path length, and with `TYPICAL_PHONE` sensors the reported standard deviation covers
 * the error for fixes of 0.5 m and 2 m (an ignored test records that it does not for 0.05 m).
 *
 * The walk is the one of [DistanceFixWalk]: 30 s north at 1.5 m/s, the start of the distance
 * marked at 0.2 s (before the alignment exists), a fix every second with 0.1 s of latency, at
 * 50, 200 and 500 Hz, with `HeadingAidingSettings()`. For each fix error (0.05, 0.5 and 2 m per
 * axis) it runs the first [SEEDS] seeds of `HeadingAidingFixture.INDEPENDENT_FIX_SEEDS` (all 40
 * with the environment variable `DISTANCE_HEADING_SEEDS=40`). The same walk is run without
 * heading aiding, which ignores the fixes, so the change caused by the fixes is
 * `aided - unaided` ([DistanceFixWalk.Result.change]), and it is split into (north components,
 * the direction of the walk):
 *
 * - **position**: what the fixes correct of the current position at the sample at which each is
 *   applied (read from `getNedDisplacement` before and after each fix, against the unaided
 *   processor) plus what reaches the start mark through the filter (the difference of the marks);
 * - **heading**: the growth of the difference between the current positions between the fixes,
 *   that is, what the corrected heading (and velocity and tilt) do afterwards. The map heading
 *   change at each fix and the error of the alignment yaw are reported too.
 *
 * The criteria of the issue: with exact sensors the change below 1 cm, and with
 * [com.irurueta.android.navigation.inertial.simulation.ImuErrorModel.TYPICAL_PHONE] the reported
 * standard deviation covering the error as before.
 *
 * Every line is printed as `DISTANCE_HEADING|...`.
 *
 * Figures of 10 seeds, the same at 50, 200 and 500 Hz to the digits given. Means of the absolute
 * value, in meters.
 *
 * Exact sensors, a filter told that they are exact. Change of the distance caused by the fixes
 * (largest), before #82 and now:
 *
 * | fix error | before | now |
 * | 0.05 m | 0.0091 (0.019) | 0.0000 |
 * | 0.5 m | 0.103 (0.192) | 0.0000 |
 * | 2 m | 0.727 (1.82) | 0.0000 |
 *
 * Before #82 the start mark took none of the correction of the fixes (it did not share the
 * uncertainty of the alignment), and the heading correction was added to the velocity, which
 * lengthened it at every fix. The reported standard deviation of this walk is now zero to the
 * digits printed (every error left is the turn of the chord), so the shares printed for it say
 * nothing.
 *
 * `TYPICAL_PHONE` sensors with the default filter settings (`PoseFilterSettings()`), the true
 * attitude, the accelerometer only. The unaided processor has no zero-velocity update and its
 * error is 8.7 m with a reported standard deviation of 498 m, so it is no reference. Error of the
 * horizontal distance (largest), mean reported standard deviation, share of runs inside `1.96 σ`
 * of the distance (`d`) and inside the 95% region of the displacement (`Δ`), before #82 and now:
 *
 * | fix error | error before | error now | σ now | share d | share Δ |
 * | 0.05 m | 0.196 (0.28) | 0.195 (0.27) | 0.094 | 0.40, 0.40 | 0.00, 0.00 |
 * | 0.5 m | 0.46 (0.95) | 0.44 (0.88) | 0.70 | 1.00, 1.00 | 0.50, 0.60 |
 * | 2 m | 1.31 (3.04) | 1.26 (2.82) | 2.63 | 1.00, 1.00 | 0.60, 0.70 |
 *
 * Variants measured with this harness and not kept (200 Hz):
 *
 * - leaving the position correction of the fixes out of the displacement: exact 0.0003 / 0.028 /
 *   0.43, `TYPICAL_PHONE` 0.56 / 2.48 / 7.7 m;
 * - turning the whole track (position, velocity and marks) about the pivot of the alignment by
 *   the heading correction, with the covariance rotated: exact 0.0000, `TYPICAL_PHONE` unchanged,
 *   but the heading no longer converges after a turn (two tests of
 *   `LocalPoseProcessorHeadingAidingTest` fail);
 * - taking every correction across the velocity and the chord as a turn: exact 0.0000 / 0.0000 /
 *   0.0058, `TYPICAL_PHONE` 0.198 / 0.47 / 2.00 m;
 * - the kept one without the rotation of the covariance: exact 0.0004 / 0.043 / 0.73; without the
 *   turn of the velocity: 0.0003 / 0.035 / 0.56; without the turn of the chord: 0.0002 / 0.025 /
 *   0.40; without sharing the alignment with the marks: 0.0091 / 0.090 / 0.41.
 */
@RunWith(RobolectricTestRunner::class)
class DistanceHeadingAidingScenariosTest {

    @Test
    fun exactSensors_fixesDoNotChangeTheDistanceNorThePathLength() {
        for (sigma in FIX_SIGMAS) {
            for (rate in ScenarioSupport.RATES_HZ) {
                val s = Stats()
                for (seed in 0 until SEEDS) {
                    s.add(
                        DistanceFixWalk.run(
                            sigma, HeadingAidingFixture.INDEPENDENT_FIX_SEEDS[seed], rate
                        )
                    )
                }
                println(
                    ("DISTANCE_HEADING|exact|fix=%.2f m|%d Hz|n=%d|aligned=%d|" +
                            "changeMean=%.4f|changeMax=%.4f|changeBias=%.4f|" +
                            "position=%.4f|positionJump=%.4f|clone=%.4f|heading=%.4f|" +
                            "secondOrder=%.4f|positionEast=%.4f|headingEast=%.4f|" +
                            "headingJumpDeg=%.3f|alignYawErrDeg=%.2f|errMean=%.4f|sigma=%.4f|" +
                            "insideD=%.2f|insideDelta=%.2f|fixes=%.1f|pathMean=%.4f|pathMax=%.4f").format(
                        sigma, rate, s.count, s.aligned, s.change.mean, s.change.max,
                        s.change.bias, s.position.mean, s.positionJump.mean, s.clone.mean,
                        s.heading.mean, s.secondOrder.mean, s.positionEast.mean,
                        s.headingEast.mean, Math.toDegrees(s.headingJump.mean),
                        Math.toDegrees(s.alignYaw.mean), s.error.mean, s.sigma.mean,
                        s.inside.share, s.insideDelta.share, s.fixes.mean, s.path.mean, s.path.max
                    )
                )
                assertTrue("fix $sigma, $rate Hz: ${s.count} walks", s.count == SEEDS)
                assertTrue("fix $sigma, $rate Hz: change ${s.change.max}", s.change.max < 1e-6)
                assertTrue("fix $sigma, $rate Hz: path ${s.path.max}", s.path.max < 1e-6)
            }
        }
    }

    @Test
    fun typicalPhoneSensors_reportedSigmaOfTheDistance_coversTheError() {
        for (sigma in FIX_SIGMAS) {
            for (rate in ScenarioSupport.RATES_HZ) {
                val s = typicalPhone(sigma, rate)
                assertTrue("fix $sigma, $rate Hz: ${s.count} walks", s.count == SEEDS)
                assertTrue("fix $sigma, $rate Hz: error ${s.error.mean}", s.error.mean.isFinite())
                // with accurate fixes the error is the one of the inertial sensors and is not
                // covered: see the ignored test below
                if (sigma >= COVERED_FIX_SIGMA) {
                    assertTrue(
                        "fix $sigma, $rate Hz: share ${s.inside.share}",
                        s.inside.share >= COVERED_SHARE
                    )
                }
            }
        }
    }

    @Ignore(
        "Known limit (#82): with TYPICAL_PHONE sensors and fixes of 0.05 m per axis the reported " +
                "standard deviation of a distance in progress (0.094 m) does not cover its error " +
                "(0.195 m, largest 0.27 m): inside 1.96 sigma in 0.40 of 10 runs, before and after " +
                "#82. The error is the one of the inertial sensors, which the filter takes for " +
                "corrected by fixes this accurate."
    )
    @Test
    fun typicalPhoneSensors_withAccurateFixes_reportedSigmaOfTheDistance_coversTheError() {
        for (rate in ScenarioSupport.RATES_HZ) {
            val s = typicalPhone(FIX_SIGMAS[0], rate)

            assertTrue("$rate Hz: share ${s.inside.share}", s.inside.share >= COVERED_SHARE)
        }
    }

    /**
     * Runs the walks of one fix error and rate with `TYPICAL_PHONE` sensors and prints their line.
     *
     * @param sigma standard deviation of the error of the fixes per axis, in meters.
     * @param rate sampling rate, in Hz.
     * @return the statistics of the [SEEDS] walks.
     */
    private fun typicalPhone(sigma: Double, rate: Int): Stats {
        val s = Stats()
        for (seed in 0 until SEEDS) {
            s.add(
                DistanceFixWalk.run(
                    sigma,
                    HeadingAidingFixture.INDEPENDENT_FIX_SEEDS[seed],
                    rate,
                    DistanceFixWalk.Sensors.TYPICAL_PHONE,
                    seed + 1L
                )
            )
        }
        println(
            ("DISTANCE_HEADING|typical|fix=%.2f m|%d Hz|n=%d|aligned=%d|" +
                    "errMean=%.4f|errMax=%.4f|sigma=%.4f|insideD=%.2f|insideDelta=%.2f|" +
                    "unaidedErrMean=%.4f|unaidedSigma=%.4f|unaidedInsideD=%.2f|" +
                    "unaidedInsideDelta=%.2f|changeMean=%.4f|position=%.4f|" +
                    "heading=%.4f|alignYawErrDeg=%.2f").format(
                sigma, rate, s.count, s.aligned, s.error.mean, s.error.max,
                s.sigma.mean, s.inside.share, s.insideDelta.share,
                s.unaidedError.mean, s.unaidedSigma.mean, s.unaidedInside.share,
                s.unaidedInsideDelta.share, s.change.mean, s.position.mean,
                s.heading.mean, Math.toDegrees(s.alignYaw.mean)
            )
        )
        return s
    }

    /** Running mean, mean absolute value, maximum absolute value and signed mean of a series. */
    private class Series {
        private var sum = 0.0
        private var sumAbs = 0.0
        private var n = 0

        var max = 0.0
            private set

        val mean: Double
            get() = if (n == 0) 0.0 else sumAbs / n

        val bias: Double
            get() = if (n == 0) 0.0 else sum / n

        fun add(value: Double) {
            sum += value
            sumAbs += abs(value)
            max = max(max, abs(value))
            n++
        }
    }

    /** Count of runs whose error was inside the region. */
    private class Share {
        private var inside = 0
        private var total = 0

        val share: Double
            get() = if (total == 0) 0.0 else inside.toDouble() / total

        fun add(isInside: Boolean) {
            total++
            if (isInside) {
                inside++
            }
        }
    }

    /** Series and shares of the walks of one combination. */
    private class Stats {
        val change = Series()
        val position = Series()
        val positionJump = Series()
        val clone = Series()
        val heading = Series()
        val secondOrder = Series()
        val positionEast = Series()
        val headingEast = Series()
        val headingJump = Series()
        val alignYaw = Series()
        val error = Series()
        val sigma = Series()
        val unaidedError = Series()
        val unaidedSigma = Series()
        val fixes = Series()
        val path = Series()
        val inside = Share()
        val insideDelta = Share()
        val unaidedInside = Share()
        val unaidedInsideDelta = Share()
        var count = 0
            private set
        var aligned = 0
            private set

        fun add(result: DistanceFixWalk.Result) {
            count++
            if (result.aligned) {
                aligned++
            }
            change.add(result.change)
            position.add(result.positionPart)
            positionJump.add(result.positionJump)
            clone.add(result.cloneFeedback)
            heading.add(result.headingPart)
            secondOrder.add(result.secondOrder)
            positionEast.add(result.positionPartEast)
            headingEast.add(result.headingPartEast)
            headingJump.add(result.headingJumpRad)
            alignYaw.add(result.alignmentYawErrorRad)
            error.add(result.error)
            sigma.add(result.sigma)
            unaidedError.add(result.unaidedError)
            unaidedSigma.add(result.unaidedSigma)
            fixes.add(result.appliedFixes.toDouble())
            path.add(result.pathChange)
            inside.add(result.inside)
            insideDelta.add(result.insideDisplacement)
            unaidedInside.add(result.unaidedInside)
            unaidedInsideDelta.add(result.unaidedInsideDisplacement)
        }
    }

    private companion object {
        /** Standard deviations of the error of the fixes per axis, in meters. */
        val FIX_SIGMAS = doubleArrayOf(0.05, 0.5, 2.0)

        /** Smallest fix error, in meters, for which the reported sigma covers the error. */
        const val COVERED_FIX_SIGMA = 0.5

        /**
         * Smallest share of the runs with the error of the distance inside `1.96 σ` accepted
         * (measured: 1.00 of 10 runs).
         */
        const val COVERED_SHARE = 0.9

        /** Number of seeds of the fixes per combination: `DISTANCE_HEADING_SEEDS` or 10. */
        val SEEDS = (System.getenv("DISTANCE_HEADING_SEEDS")?.toIntOrNull() ?: 10)
            .coerceIn(1, HeadingAidingFixture.SEED_COUNT)
    }
}
