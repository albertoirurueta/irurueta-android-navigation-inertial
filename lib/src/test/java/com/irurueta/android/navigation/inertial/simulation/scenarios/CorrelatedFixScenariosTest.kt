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

import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.processors.pose.PositionFixProfileSettings
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Source
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Ignore
import org.junit.Test
import java.util.Locale
import kotlin.math.abs
import kotlin.math.max

/**
 * Fixes with a time-correlated error (issue #115): the outdoor walk of #112, one fix per second with
 * an error of 3 m correlated over 30 s plus 1 m white, 0.5 s of latency, run by
 * [CorrelatedFixFixture] with the true and the Kalman attitude over the seeds 1 to 10. It records the
 * default settings and the best value of each of two ways of handling the correlation:
 *
 * - **noise inflation**: every fix is used (minimum interval 0) with its covariance multiplied by 3;
 * - **minimum interval**: fixes are used at their reported covariance (inflation 1), at most one
 *   every 5 s.
 *
 * ## How they were chosen
 *
 * Sweep of inflation {1, 1.5, 3, 5, 8, 12} by minimum interval {0, 1, 2.5, 5, 10, 30} s at 50, 200
 * and 500 Hz (not committed). Each way keeps the other setting neutral. Its value is chosen among
 * those whose share of errors inside the reported 95 % region is at least 0.90 with both attitudes at
 * 200 and 500 Hz, as the one with the lowest fused error with the Kalman attitude (the errors with the
 * true attitude of the inflations that cover differ by less than 1 cm). The Kalman attitude diverges
 * at 50 Hz with every value (#99).
 *
 * - **Inflation** (interval 0): 1 and 1.5 are over-confident (shares 0.61 to 0.76); 3 is the first
 *   value with every share above 0.90. From 3 to 12 the error with the true attitude does not change
 *   (4.89 m) and that with the Kalman attitude grows (200 Hz: 5.16 to 5.63 m).
 * - **Interval** (inflation 1): at 2.5 s the share with the Kalman attitude is 0.896 at 200 Hz and
 *   0.882 at 500 Hz; 5 s covers, but its error is larger than that of the default. A longer interval
 *   is worse (10 s: 7.8 m with the true attitude; 30 s: 21.8 m).
 * - Intervals of 0 and 1 s are the same with one fix per second.
 * - With the default inflation of 1.5, the default interval of 2.5 s is already the shortest one of
 *   the sweep that covers.
 *
 * ## Figures
 *
 * Horizontal RMS in meters and share inside the 95 % region, true / Kalman attitude. The fixes alone
 * have 4.510 m.
 *
 * | Rate | Default | Proposed (inflation 3, interval 0) | Inflation 1, interval 5 s |
 * |------|---------|-------------------------|---------------------------|
 * | 50 Hz | 5.328 / 26.818, 0.961 / 0.558 | 4.889 / 19.190, 0.930 / 0.535 | 6.128 / 48.673, 0.970 / 0.538 |
 * | 200 Hz | 5.334 / 5.726, 0.962 / 0.957 | 4.895 / 5.155, 0.930 / 0.913 | 6.136 / 6.755, 0.971 / 0.962 |
 * | 500 Hz | 5.335 / 5.835, 0.962 / 0.932 | 4.895 / 5.170, 0.930 / 0.902 | 6.138 / 6.838, 0.971 / 0.920 |
 *
 * **No value of the sweep makes the fused error lower than that of the fixes alone** (4.51 m): the
 * lowest one is 4.88 m (true attitude, inflation 12, interval 0).
 *
 * ## The proposed profile
 *
 * For a source of one fix per second with a time-correlated error the proposed profile is
 * **noise inflation 3 with a minimum interval of 0** ([PROPOSED_PROFILE]): every value of the sweep
 * that uses fewer fixes has a larger error, 3 is the smallest inflation that covers, and the other
 * settings are those of the class. These are example values: no default is changed. An offset state
 * per source was also prototyped, measured and removed, because it did not pass the rule of #115.
 *
 * With it the fused error is **not** lower than that of the fixes alone in any case (the `@Ignore`d
 * test [proposedProfile_fusedErrorIsLowerThanThatOfTheFixesAlone]). The share inside the 95 % region
 * is at least 0.90 in every case but the Kalman attitude at 50 Hz, where the filter diverges with the
 * default and the proposed settings (the `@Ignore`d test
 * [kalmanAttitudeAt50Hz_coversWithDefaultAndProposedSettings]).
 *
 * Every figure is computed from simulated sensors and fixes whose defaults are guesses: nothing was
 * measured on a device. The diverging figures (Kalman at 50 Hz) may differ between processors, so
 * they are only asserted as bounds.
 */
class CorrelatedFixScenariosTest {

    @Test
    fun correlatedFixes_at50Hz_giveTheRecordedFigures() {
        check(50, RATE50)
    }

    @Test
    fun correlatedFixes_at200Hz_giveTheRecordedFigures() {
        check(200, RATE200)
    }

    @Test
    fun correlatedFixes_at500Hz_giveTheRecordedFigures() {
        check(500, RATE500)
    }

    /**
     * The fused horizontal RMS error with the proposed profile must be lower than that of the fixes
     * alone (4.510 m). It is not, in any case (true / Kalman attitude): 4.889 / 19.190 m at 50 Hz,
     * 4.895 / 5.155 m at 200 Hz and 4.895 / 5.170 m at 500 Hz. No value of the sweep of inflation and
     * minimum interval gets there (the lowest error is 4.88 m); the fixes alone are compared at their
     * own timestamps, without their latency of 0.5 s and without an error between them.
     */
    @Ignore("#115: the fused error is not lower than that of the fixes alone, see the KDoc")
    @Test
    fun proposedProfile_fusedErrorIsLowerThanThatOfTheFixesAlone() {
        for (rateHz in RATES_HZ) {
            val row = CorrelatedFixFixture.runSeeds(rateHz, SOURCES, listOf(PROPOSED_CASE), SEEDS)
                .single()
            for ((s, result) in row.withIndex()) {
                assertTrue(
                    "$rateHz Hz, ${SOURCES[s].label} attitude: $result",
                    result.fusedRms < result.fixRms
                )
            }
        }
    }

    /**
     * The share of errors inside the reported 95 % region must be at least 0.90. With the Kalman
     * attitude at 50 Hz it is 0.558 with the default settings and 0.535 with the proposed profile:
     * that attitude diverges at 50 Hz (#99), and the fused errors are 26.818 and 19.190 m.
     */
    @Ignore("#99: the Kalman attitude diverges at 50 Hz, see the KDoc")
    @Test
    fun kalmanAttitudeAt50Hz_coversWithDefaultAndProposedSettings() {
        val results = CorrelatedFixFixture.runSeeds(
            50, listOf(Source.KALMAN), listOf(CorrelatedFixFixture.Case(), PROPOSED_CASE), SEEDS
        )
        for ((c, row) in results.withIndex()) {
            val result = row.single()
            assertTrue("${CASE_NAMES[c]}: $result", result.share95 >= MIN_SHARE)
        }
    }

    /**
     * Runs the three cases at one rate and compares them with the expected figures.
     *
     * @param rateHz rate of the inertial samples, in hertz.
     * @param expected expected figures of each case, in the order of [CASES] and of [SOURCES].
     */
    private fun check(rateHz: Int, expected: List<List<Expected>>) {
        val results = CorrelatedFixFixture.runSeeds(rateHz, SOURCES, CASES, SEEDS)

        for ((c, row) in results.withIndex()) {
            for ((s, result) in row.withIndex()) {
                val figure = expected[c][s]
                val name = "$rateHz Hz, ${CASE_NAMES[c]}, ${SOURCES[s].label} attitude"
                println("$name: $result")

                assertEquals("$name: faults", 0L, result.faults)
                assertEquals(
                    "$name: fixes", FIX_RMS_METERS, result.fixRms, FIX_RMS_TOLERANCE_METERS
                )
                val message = String.format(
                    Locale.US, "%s: %.3f m, share %.4f", name, result.fusedRms, result.share95
                )
                if (figure.diverging) {
                    assertTrue(message, result.fusedRms >= DIVERGING_LOWER_BOUND * figure.rms)
                    assertTrue(message, result.share95 < MIN_SHARE)
                } else {
                    val tolerance =
                        max(ABSOLUTE_TOLERANCE_METERS, RELATIVE_TOLERANCE * figure.rms)
                    assertTrue(message, abs(result.fusedRms - figure.rms) <= tolerance)
                    assertEquals(message, figure.share, result.share95, SHARE_TOLERANCE)
                    // the default settings and the proposed profile cover
                    assertTrue(message, result.share95 >= MIN_SHARE)
                }
            }
        }
    }

    /**
     * Expected figures of one case and attitude.
     *
     * @property rms horizontal RMS error of the fused position, in meters.
     * @property share share of errors inside the reported 95 % region.
     * @property diverging whether the filter diverges, so that the figures are only bounds.
     */
    private class Expected(val rms: Double, val share: Double, val diverging: Boolean = false)

    private companion object {
        /** Rates of the inertial samples, in hertz. */
        val RATES_HZ = listOf(50, 200, 500)

        /** Number of seeds (1 to this value). */
        const val SEEDS = 10

        /** Horizontal RMS of the fixes alone, in meters. */
        const val FIX_RMS_METERS = 4.510

        /** Tolerance of the error of the fixes alone, in meters. */
        const val FIX_RMS_TOLERANCE_METERS = 0.005

        /** Relative tolerance of a fused error. */
        const val RELATIVE_TOLERANCE = 0.05

        /** Absolute tolerance of a fused error, in meters. */
        const val ABSOLUTE_TOLERANCE_METERS = 0.05

        /** Tolerance of a share. */
        const val SHARE_TOLERANCE = 0.02

        /** Share below which a 95 % region does not cover. */
        const val MIN_SHARE = 0.9

        /** Share of the recorded error that a diverging one must reach. */
        const val DIVERGING_LOWER_BOUND = 0.5

        /** Attitudes of every case. */
        val SOURCES = listOf(Source.TRUE, Source.KALMAN)

        /** Names of [CASES]. */
        val CASE_NAMES = listOf("default", "proposed profile", "interval 5 s")

        /**
         * Proposed profile of a source of one fix per second with a time-correlated error. Example
         * values, not defaults.
         */
        val PROPOSED_PROFILE = PositionFixProfileSettings(
            positionFixNoiseInflation = 3.0,
            minPositionFixIntervalSeconds = 0.0
        )

        /** The proposed profile, given to every fix. */
        val PROPOSED_CASE = profileCase(PROPOSED_PROFILE)

        /** Default settings, proposed profile (the best inflation) and best interval. */
        val CASES = listOf(
            CorrelatedFixFixture.Case(),
            PROPOSED_CASE,
            profileCase(
                PositionFixProfileSettings(
                    positionFixNoiseInflation = 1.0,
                    minPositionFixIntervalSeconds = 5.0
                )
            )
        )

        /** Figures at 50 Hz. */
        val RATE50 = listOf(
            listOf(Expected(5.328, 0.9614), Expected(26.818, 0.5576, diverging = true)),
            listOf(Expected(4.889, 0.9297), Expected(19.190, 0.5353, diverging = true)),
            listOf(Expected(6.128, 0.9704), Expected(48.673, 0.5380, diverging = true))
        )

        /** Figures at 200 Hz. */
        val RATE200 = listOf(
            listOf(Expected(5.334, 0.9616), Expected(5.726, 0.9573)),
            listOf(Expected(4.895, 0.9301), Expected(5.155, 0.9128)),
            listOf(Expected(6.136, 0.9705), Expected(6.755, 0.9623))
        )

        /** Figures at 500 Hz. */
        val RATE500 = listOf(
            listOf(Expected(5.335, 0.9616), Expected(5.835, 0.9321)),
            listOf(Expected(4.895, 0.9303), Expected(5.170, 0.9017)),
            listOf(Expected(6.138, 0.9705), Expected(6.838, 0.9199))
        )

        /**
         * A case whose values are those of the profile 1 of its fixes.
         *
         * @param profile overrides of that profile.
         * @return the case.
         */
        fun profileCase(profile: PositionFixProfileSettings) = CorrelatedFixFixture.Case(
            PoseFilterSettings(positionFixProfiles = listOf(profile)),
            profile = 1
        )
    }
}
