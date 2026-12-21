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
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.processors.uncertainty.ConfidenceFactor
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionFrame
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Source
import com.irurueta.android.navigation.inertial.simulation.scenarios.HeadingAidingFixture.Streams
import com.irurueta.android.navigation.inertial.simulation.scenarios.HistoricMapPositionFixture.Aiding
import com.irurueta.android.navigation.inertial.simulation.scenarios.HistoricMapPositionFixture.COMPONENTS
import com.irurueta.android.navigation.inertial.simulation.scenarios.HistoricMapPositionFixture.Replay
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Ignore
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import java.util.concurrent.Callable
import java.util.concurrent.Executors
import java.util.logging.Logger
import kotlin.math.abs
import kotlin.math.max
import kotlin.math.roundToInt
import kotlin.math.sqrt

/**
 * Covariance of the map position at a past time ([LocalPoseProcessor.getMapPositionAt], #94):
 * which 3x3 matrix describes the real error of a queried past position, and what the later
 * corrections do to a position that was already read, at 50, 200 and 500 Hz.
 *
 * ## The two options
 *
 * - **A, current.** The position block the filter has at the time of the query, rotated to the
 *   map: what [LocalPoseProcessor.getPositionCovariance] gives. It costs nothing.
 * - **B, stored.** The position block the filter had at the queried time, kept with every state of
 *   the history (6 doubles per state, 48 kB with the 1002 states of the defaults) and interpolated.
 *   It is not smoothed: later corrections move the stored position and not its matrix. It was an
 *   opt-in setting of the external measurements (`historyStoresCovariance`, off by default) and
 *   **it was removed by the rule below**: the library has option A only.
 *
 * Option B is measured here with a **copy kept by the test**: the map covariance
 * [LocalPoseProcessor.getPositionCovariance] reports right after each sample, which is the block
 * the library stored for that sample (the alignment is known and constant in these runs). Before
 * the setting was removed the copy was compared with what the query of the library returned with
 * it: equal bit for bit (largest difference 0 m²) in 8 794, 35 170 and 87 925 queries at 50, 200
 * and 500 Hz for each kind of aiding, with the Kalman attitude. So the figures of B below are
 * those of the removed implementation, and the test keeps measuring them without it.
 *
 * ## Scenario
 *
 * That of `HistoricMapPositionScenariosTest`: [WalkingWifiScenario.standard], seeds 1 to 10,
 * `TYPICAL_PHONE` sensors, default filter and [ExternalMeasurementSettings], heading aiding with
 * the known alignment of the office, and the three kinds of aiding of [Aiding] (none, position
 * fixes of 4 m every 3 s, ranges to 5 access points every 1 s). Here with two attitude sources:
 * the true attitude and the Kalman one ([Source.KALMAN]).
 *
 * ## Measurement
 *
 * After every sample `j` the position of the sample `i` that is 0.5, 1.0 and 1.9 s older is asked
 * for at the timestamp of that sample (a **pair**). Only pairs whose `i` is at least
 * [WARM_UP_SECONDS] after the start are counted (the start position is given exactly, so the
 * first matrices are close to singular). For each pair:
 *
 * - the **error** `e` is the queried position minus the true position of the device at the
 *   queried time `t_i`, in the map (x, y, height);
 * - the **NEES** of an option is `eᵀ Σ⁻¹ e` with its matrix `Σ` (A: the one of `t_j`; B: the one
 *   of `t_i`), expected 3 for a consistent covariance; the error is **inside the 95 % region**
 *   when the NEES is at most `k²`, `k =` [ConfidenceFactor.joint] of 0.95 and 3 dimensions
 *   (2.80), as in `UncertaintyScenariosTest`. A matrix that is not positive definite counts as
 *   outside and is left out of the mean NEES;
 * - the **reference** is the same for the current position: the error of the position reported
 *   at `j` against the truth at `t_j` with the matrix of `t_j`;
 * - the **shift** `δ` is the queried position minus the one reported at `i`: what the later
 *   corrections moved a position already read. Its NEES against the matrix of B, `δᵀ Σ_i⁻¹ δ`,
 *   says how large the shift is for the uncertainty B reports, and the error before the shift
 *   (reported at `i` minus truth) against the error after it says what the corrections did, which
 *   the matrix of B cannot follow because it is not changed by them.
 *
 * ## Decision rule (written before any figure was read)
 *
 * Option B is kept, as a documented opt-in setting that is off by default, **only if at 3 of the
 * 3 rates** its share of errors inside the 95 % region is **closer to 0.95** than the share of
 * option A (`|share_B - 0.95| < |share_A - 0.95|`, strictly), **without being over-confident**:
 * `share_B >= share_A - 0.05`. The share of a rate pools every pair of that rate: the 10 seeds,
 * the three delays, the three kinds of aiding and the two attitude sources, which all have the
 * same number of pairs. If the rule fails at any rate, the setting, the storage and the stored
 * branch of the query are deleted in the same change and only option A stays. The rule is
 * evaluated by `decision` and its outcome is asserted, so a change of behaviour is seen.
 *
 * The share per case (attitude, aiding, rate, delay) is recorded as well, and the number of cases
 * in which B is closer, but they are not part of the rule.
 *
 * ## Criteria (written before any figure was read)
 *
 * 1. Every pair is [HistoricPositionStatus.AVAILABLE] and the covariance the query returns is
 *    the current one, bit for bit ([HistoricCovarianceSource.CURRENT]).
 * 2. *The covariance is consistent with the real error wherever the current one is* (acceptance
 *    criterion of #94): in every case (attitude, aiding, rate) in which the reference share is
 *    at least [MIN_COVERAGE] (0.80, the bound of `UncertaintyScenariosTest`: only
 *    over-confidence is a defect), the share of the returned covariance is at least
 *    [MIN_COVERAGE] at the three delays. Cases that fail are `@Ignore`d tests.
 * 3. Without that condition: the share of the returned covariance is at least [MIN_COVERAGE] in
 *    every case. Where the current covariance is itself over-confident this cannot hold, and the
 *    case is an `@Ignore`d test that asserts it.
 * 4. The shift of a position already read is recorded per rate (rms and largest), with the error
 *    before and after it and its size for the matrix of B; with the true attitude the queried
 *    position is closer to the truth than the one that was read.
 *
 * ## Results
 *
 * **Decision: option B fails the rule and was removed.** Pooled shares inside the 95 % region
 * (482 640, 1 930 200 and 4 825 500 pairs):
 *
 * | Rate | A, current | B, stored | B closer to 0.95 | B not over-confident | B passes | Cases with B closer |
 * |------|------------|-----------|------------------|----------------------|----------|---------------------|
 * | 50 Hz | 0.8070 | 0.8099 | yes | yes | yes | 7 of 18 |
 * | 200 Hz | 0.8654 | 0.8664 | yes | yes | yes | 7 of 18 |
 * | 500 Hz | 0.8956 | 0.8935 | no | yes | **no** | 3 of 18 |
 *
 * B passes at 2 of the 3 rates and the rule asks for 3. The two options differ by 0.1 to 0.3
 * points of share: neither is materially more consistent, and B is closer in a minority of the
 * cases at every rate.
 *
 * **Share inside the 95 % region / mean NEES**, A then B, per case. *Reference* is the share of
 * the current position with the current covariance (range over the delays).
 *
 * | Attitude | Aiding | Rate | Reference | 0.5 s: A, B | 1.0 s: A, B | 1.9 s: A, B |
 * |----------|--------|------|-----------|-------------|-------------|-------------|
 * | true | none | 50 Hz | 1.000 | 1.000 / 0.083, 1.000 / 0.084 | 1.000 / 0.080, 1.000 / 0.082 | 1.000 / 0.089, 1.000 / 0.079 |
 * | true | none | 200 Hz | 1.000 | 1.000 / 0.057, 1.000 / 0.059 | 1.000 / 0.055, 1.000 / 0.057 | 1.000 / 0.064, 1.000 / 0.055 |
 * | true | none | 500 Hz | 1.000 | 1.000 / 0.057, 1.000 / 0.059 | 1.000 / 0.055, 1.000 / 0.057 | 1.000 / 0.064, 1.000 / 0.055 |
 * | true | fixes | 50 Hz | 1.000 | 1.000 / 1.872, 1.000 / 1.913 | 1.000 / 1.757, 1.000 / 1.808 | 0.999 / 1.630, 1.000 / 1.646 |
 * | true | fixes | 200 Hz | 0.998 | 0.998 / 1.826, 0.998 / 1.863 | 0.998 / 1.717, 1.000 / 1.762 | 0.997 / 1.599, 1.000 / 1.608 |
 * | true | fixes | 500 Hz | 1.000 | 1.000 / 1.809, 1.000 / 1.847 | 1.000 / 1.698, 1.000 / 1.745 | 0.999 / 1.576, 1.000 / 1.590 |
 * | true | ranges | 50 Hz | 0.996 | 0.998 / 0.803, 0.996 / 0.819 | 1.000 / 0.719, 0.999 / 0.698 | 1.000 / 0.688, 0.999 / 0.694 |
 * | true | ranges | 200 Hz | 0.996 | 0.998 / 0.787, 0.996 / 0.805 | 1.000 / 0.703, 0.999 / 0.685 | 1.000 / 0.670, 0.999 / 0.681 |
 * | true | ranges | 500 Hz | 0.997 to 0.998 | 0.999 / 0.759, 0.998 / 0.778 | 1.000 / 0.677, 1.000 / 0.665 | 1.000 / 0.649, 1.000 / 0.672 |
 * | Kalman | none | 50 Hz | 0.358 to 0.374 | 0.373 / 57.19, 0.382 / 57.98 | 0.366 / 55.94, 0.385 / 57.54 | 0.355 / 53.91, 0.389 / 56.89 |
 * | Kalman | none | 200 Hz | 0.388 to 0.404 | 0.404 / 17.34, 0.411 / 17.95 | 0.398 / 16.75, 0.413 / 17.90 | 0.388 / 15.84, 0.418 / 17.75 |
 * | Kalman | none | 500 Hz | 0.587 to 0.598 | 0.597 / 8.444, 0.595 / 7.721 | 0.592 / 8.509, 0.589 / 7.412 | 0.584 / 8.612, 0.604 / 7.174 |
 * | Kalman | fixes | 50 Hz | 0.473 to 0.487 | 0.497 / 20.37, 0.494 / 21.48 | 0.503 / 18.64, 0.498 / 20.58 | 0.515 / 16.18, 0.512 / 18.98 |
 * | Kalman | fixes | 200 Hz | 0.726 to 0.733 | 0.762 / 5.258, 0.757 / 5.456 | 0.788 / 4.812, 0.782 / 5.119 | 0.854 / 4.179, 0.829 / 4.491 |
 * | Kalman | fixes | 500 Hz | 0.748 to 0.755 | 0.781 / 5.332, 0.762 / 5.382 | 0.795 / 5.117, 0.767 / 5.172 | 0.808 / 4.848, 0.792 / 4.741 |
 * | Kalman | ranges | 50 Hz | 0.942 to 0.944 | 0.974 / 1.536, 0.965 / 1.657 | 0.981 / 1.247, 0.984 / 1.187 | 0.966 / 1.779, 0.977 / 1.616 |
 * | Kalman | ranges | 200 Hz | 0.994 | 0.996 / 0.897, 0.996 / 0.913 | 0.999 / 0.806, 0.999 / 0.778 | 0.999 / 0.781, 0.999 / 0.783 |
 * | Kalman | ranges | 500 Hz | 0.984 | 0.986 / 0.939, 0.988 / 0.956 | 0.989 / 0.845, 0.992 / 0.816 | 0.992 / 0.808, 0.995 / 0.802 |
 *
 * - **Criterion 1** holds: every pair is available and the returned covariance is the current
 *   one bit for bit; no matrix of the test copy is singular after the warm-up.
 * - **Criterion 2** holds in the 36 cases with a consistent current covariance (the true attitude
 *   with any aiding, the Kalman one with ranges): the share of a past position is 0.966 to 1.000
 *   and never below the reference by more than 0.001. The covariance is conservative there (mean
 *   NEES 0.06 to 1.9 against an expected 3; without measurements the reported standard deviation
 *   is about 114 m for an error of 5 m).
 * - **Criterion 3** fails with the Kalman attitude without measurements (0.355 to 0.597) and with
 *   position fixes (0.497 to 0.854): 2 `@Ignore`d tests. The current position has the same
 *   defect there (reference 0.358 to 0.755), which is the known limit of the position covariance
 *   with an estimated attitude (#51, #59), not of the query; option B does not fix it (0.382 to
 *   0.829).
 * - **Shift of a position already read** (criterion 4), 3D rms / largest in meters for the
 *   delays of 0.5, 1.0 and 1.9 s, pairs after the warm-up of 5 s:
 *
 * | Attitude | Aiding | 50 Hz | 200 Hz | 500 Hz |
 * |----------|--------|-------|--------|--------|
 * | true | none | 1.250 / 13.17, 1.797 / 14.43, 2.578 / 15.73 | 1.216 / 12.74, 1.758 / 13.44, 2.535 / 14.97 | 1.211 / 12.62, 1.754 / 13.26, 2.542 / 14.79 |
 * | true | fixes | 2.396 / 20.15, 3.405 / 20.15, 4.677 / 20.15 | 2.394 / 20.16, 3.401 / 20.16, 4.671 / 20.16 | 2.393 / 20.16, 3.401 / 20.16, 4.671 / 20.16 |
 * | true | ranges | 0.873 / 4.79, 1.235 / 4.79, 1.551 / 4.79 | 0.873 / 5.25, 1.235 / 5.25, 1.541 / 5.25 | 0.873 / 5.28, 1.234 / 5.28, 1.534 / 5.28 |
 * | Kalman | none | 6.80 / 67.2, 9.81 / 86.9, 11.77 / 93.4 | 5.33 / 60.8, 7.73 / 62.5, 11.23 / 69.2 | 7.22 / 64.6, 10.54 / 64.6, 12.59 / 64.6 |
 * | Kalman | fixes | 3.07 / 51.2, 4.43 / 51.2, 6.19 / 51.2 | 2.57 / 21.6, 3.66 / 21.6, 5.06 / 21.6 | 2.58 / 21.4, 3.74 / 21.4, 5.21 / 21.4 |
 * | Kalman | ranges | 1.200 / 5.73, 1.698 / 5.73, 2.443 / 7.62 | 0.878 / 4.70, 1.241 / 4.70, 1.566 / 4.70 | 0.886 / 4.86, 1.252 / 4.86, 1.578 / 4.86 |
 *
 *   **What a stored covariance does not know about it: all of it.** The matrix of B is the same
 *   before and after the shift, while the shift takes the position closer to the truth. With the
 *   true attitude at 50 Hz (the other rates are within 2 %) the rms error of the position goes,
 *   from as it was read to as it is queried 0.5 / 1.0 / 1.9 s later, from 5.03 to 4.84 / 4.67 /
 *   4.36 m without measurements (4 / 8 / 14 % less), from 5.40 to 4.91 / 4.51 / 3.99 m with fixes
 *   (9 / 17 / 27 % less) and from 2.13 to 2.01 / 1.93 / 1.84 m with ranges (6 / 10 / 14 % less).
 *   The rms standard deviation of B stays at 113.5 to 115.0 m, 7.08 to 7.12 m and 4.04 m; that of
 *   A is within 0.2 % of it without measurements and with ranges and 0.4 / 1.2 / 2.6 % smaller
 *   with fixes (7.05 / 7.01 / 6.94 m), so A follows a tenth of the improvement and B none. The
 *   shift is small for the matrix of B: its mean NEES against it is 0.002 to 0.010 without
 *   measurements, 0.14 / 0.31 / 0.68 with fixes and 0.18 / 0.50 / 0.77 with ranges (3 would be an
 *   error of its own size), and at most 0.1 % of the shifts are outside its 95 % region. With the
 *   Kalman attitude the shifts are larger for it: up to 10.4 % of them are outside (ranges, 50 Hz,
 *   1.9 s, mean NEES 3.1) and up to 5.6 % without measurements (500 Hz).
 *
 * Every figure is logged with the prefix `HISTORIC|covariance|`. Simulation only: nothing is
 * measured on a device.
 */
@RunWith(RobolectricTestRunner::class)
class HistoricMapPositionCovarianceScenariosTest {

    @Test
    fun everyPair_isAvailableWithTheCurrentCovariance() {
        log()
        for (cell in CELLS.values) {
            assertTrue(cell.label(), cell.pairs > 0)
            assertEquals(cell.label(), 0, cell.unavailable)
            assertEquals(cell.label(), 0, cell.notQueued)
            assertEquals(cell.label(), 0, cell.notCurrent)
            assertEquals(cell.label(), 0.0, cell.currentMismatch, 0.0)
        }
    }

    @Test
    fun currentCovariance_coversThePastPositionWhereItCoversTheCurrentOne() {
        var checked = 0
        for (cell in CELLS.values) {
            if (cell.referenceShare < MIN_COVERAGE) {
                continue
            }
            checked++
            assertTrue(
                "%s: %.3f of the errors inside the region of the current covariance, %.3f for the "
                    .format(cell.label(), cell.currentShare, cell.referenceShare) +
                        "current position, expected at least $MIN_COVERAGE",
                cell.currentShare >= MIN_COVERAGE
            )
        }
        LOGGER.info(
            "HISTORIC|covariance|criterion 2|%d of %d cases have a consistent current covariance"
                .format(checked, CELLS.size)
        )
        // the true attitude with any aiding and the Kalman attitude with ranges
        assertEquals(CONSISTENT_CASES, checked)
    }

    @Test
    fun trueAttitude_covarianceOfThePastPositionIsNotOverConfident() {
        for (aiding in Aiding.entries) {
            assertNotOverConfident(Source.TRUE, aiding)
        }
    }

    @Test
    fun kalmanAttitude_ranges_covarianceOfThePastPositionIsNotOverConfident() {
        assertNotOverConfident(Source.KALMAN, Aiding.RANGES)
    }

    /**
     * Known limit, not met today: asserts the correct behaviour. Measured share of errors inside
     * the 95 % region: 0.355 to 0.373 at 50 Hz, 0.388 to 0.404 at 200 Hz and 0.584 to 0.597 at
     * 500 Hz (mean NEES 54 to 57, 16 to 17 and 8.4 to 8.6), the same as for the current position
     * (0.358 to 0.374, 0.388 to 0.404 and 0.587 to 0.598).
     */
    @Ignore(
        "Known limit (#94, #51): with the Kalman attitude and no measurements the covariance of a " +
                "past position contains the error in 0.36 to 0.60 of the pairs (50, 200 and 500 Hz), " +
                "as that of the current position does: the heading error of the attitude source " +
                "(error of 20 to 54 m over the walk) is not in the position covariance."
    )
    @Test
    fun kalmanAttitude_noMeasurements_covarianceOfThePastPositionIsNotOverConfident() {
        assertNotOverConfident(Source.KALMAN, Aiding.NONE)
    }

    /**
     * Known limit, not met today: asserts the correct behaviour. Measured share of errors inside
     * the 95 % region: 0.497 to 0.515 at 50 Hz, 0.762 to 0.854 at 200 Hz and 0.781 to 0.808 at
     * 500 Hz (mean NEES 16 to 20, 4.2 to 5.3 and 4.8 to 5.3), against 0.473 to 0.487, 0.726 to
     * 0.733 and 0.748 to 0.755 for the current position.
     */
    @Ignore(
        "Known limit (#94, #59): with the Kalman attitude and position fixes the covariance of a " +
                "past position contains the error in 0.50 to 0.85 of the pairs (50, 200 and 500 Hz), " +
                "a little more than that of the current position (0.47 to 0.76): the fixes lock out " +
                "with an estimated attitude and the covariance does not include it."
    )
    @Test
    fun kalmanAttitude_fixes_covarianceOfThePastPositionIsNotOverConfident() {
        assertNotOverConfident(Source.KALMAN, Aiding.FIXES)
    }

    @Test
    fun decisionRule_storedCovarianceIsNotCloserToTheConfidenceLevelAtTheThreeRates() {
        var passed = 0
        for (rate in RATES) {
            val decision = decision(rate)
            LOGGER.info(decision.line())
            assertTrue(decision.pairs > 0)
            // the stored covariance is not over-confident with respect to the current one
            assertTrue(decision.line(), decision.notOverConfident)
            if (decision.storedPasses) {
                passed++
            }
        }
        // the rule asks for 3 of 3 rates: it fails, which is why the library keeps option A only
        assertTrue("option B passes at $passed of ${RATES.size} rates", passed < RATES.size)
    }

    @Test
    fun trueAttitude_laterCorrectionsMoveAPositionAlreadyReadTowardsTheTruth() {
        for (aiding in Aiding.entries) {
            for (rate in RATES) {
                for (delay in DELAYS_SECONDS) {
                    val cell = cell(Source.TRUE, aiding, rate, delay)
                    // the position already read is moved by decimeters or more
                    assertTrue(cell.shiftLine(), cell.shiftRms > MIN_SHIFT_METERS)
                    // and it is closer to the truth after the corrections than as it was read,
                    // which no matrix kept from the time of the sample can reflect
                    assertTrue(cell.shiftLine(), cell.queriedErrorRms < cell.reportedErrorRms)
                }
            }
        }
    }

    /**
     * Asserts that the covariance returned with a past position is not over-confident for one
     * attitude source and kind of aiding: at the three rates and delays at least [MIN_COVERAGE]
     * of the errors are inside its 95 % region.
     *
     * @param source attitude given to the processor.
     * @param aiding kind of measurements submitted.
     */
    private fun assertNotOverConfident(source: Source, aiding: Aiding) {
        for (rate in RATES) {
            for (delay in DELAYS_SECONDS) {
                val cell = cell(source, aiding, rate, delay)
                assertTrue(cell.label(), cell.pairs > 0)
                assertTrue(
                    "%s: %.3f of the errors inside the region, expected at least %.2f".format(
                        cell.label(), cell.currentShare, MIN_COVERAGE
                    ),
                    cell.currentShare >= MIN_COVERAGE
                )
            }
        }
    }

    /**
     * Logs the figures of every case and the outcome of the decision rule.
     */
    private fun log() {
        LOGGER.info(HEADER)
        for (cell in CELLS.values) {
            LOGGER.info(cell.line())
            LOGGER.info(cell.shiftLine())
        }
        for (rate in RATES) {
            LOGGER.info(decision(rate).line())
        }
    }

    /**
     * Pairs of one attitude source, kind of aiding, rate and delay.
     *
     * @property source attitude given to the processor.
     * @property aiding kind of measurements submitted.
     * @property rate sampling rate, in Hz.
     * @property delaySeconds time from the queried sample to the query, in seconds.
     */
    private class Cell(val source: Source, val aiding: Aiding, val rate: Int, val delaySeconds: Double) {
        /** Number of counted pairs. */
        var pairs = 0

        /** Number of pairs whose query was not available. */
        var unavailable = 0

        /** Number of measurements the queue did not take, over the runs. */
        var notQueued = 0

        /** Number of queries whose covariance was not reported as the current one. */
        var notCurrent = 0

        /** Largest difference of a value of the returned covariance to the current one, in m². */
        var currentMismatch = 0.0

        /** Pairs whose error is inside the 95 % region of the current covariance (A). */
        var currentInside = 0

        /** Pairs whose error is inside the 95 % region of the stored covariance (B). */
        var storedInside = 0

        /** Pairs whose current position is inside the 95 % region of the current covariance. */
        var referenceInside = 0

        /** Pairs whose position, as reported at its time, is inside the region of B. */
        var reportedInside = 0

        /** Pairs whose shift is outside the 95 % region of the stored covariance (B). */
        var shiftOutside = 0

        /** Sum of the finite NEES of the error against the current covariance (A). */
        var currentNeesSum = 0.0

        /** Number of pairs with a finite NEES against the current covariance (A). */
        var currentNeesCount = 0

        /** Sum of the finite NEES of the error against the stored covariance (B). */
        var storedNeesSum = 0.0

        /** Number of pairs with a finite NEES against the stored covariance (B). */
        var storedNeesCount = 0

        /** Sum of the finite NEES of the shift against the stored covariance (B). */
        var shiftNeesSum = 0.0

        /** Number of pairs with a finite NEES of the shift. */
        var shiftNeesCount = 0

        /** Sum of the squared shifts, in m². */
        var shiftSumSquares = 0.0

        /** Largest shift, in meters. */
        var shiftLargest = 0.0

        /** Sum of the squared errors of the position as reported at its time, in m². */
        var reportedErrorSumSquares = 0.0

        /** Sum of the squared errors of the queried position, in m². */
        var queriedErrorSumSquares = 0.0

        /** Sum of the traces of the current covariance (A), in m². */
        var currentTraceSum = 0.0

        /** Sum of the traces of the stored covariance (B), in m². */
        var storedTraceSum = 0.0

        /** Share of the errors inside the 95 % region of the current covariance (A). */
        val currentShare: Double
            get() = currentInside.toDouble() / pairs

        /** Share of the errors inside the 95 % region of the stored covariance (B). */
        val storedShare: Double
            get() = storedInside.toDouble() / pairs

        /** Share of the current positions inside the 95 % region of the current covariance. */
        val referenceShare: Double
            get() = referenceInside.toDouble() / pairs

        /** Root mean square of the shift of a position already read, in meters. */
        val shiftRms: Double
            get() = sqrt(shiftSumSquares / pairs)

        /** Root mean square of the error of the position as reported at its time, in meters. */
        val reportedErrorRms: Double
            get() = sqrt(reportedErrorSumSquares / pairs)

        /** Root mean square of the error of the queried position, in meters. */
        val queriedErrorRms: Double
            get() = sqrt(queriedErrorSumSquares / pairs)

        /**
         * Adds the pairs of another cell of the same case.
         *
         * @param other pairs of one run.
         */
        fun add(other: Cell) {
            pairs += other.pairs
            unavailable += other.unavailable
            notQueued += other.notQueued
            notCurrent += other.notCurrent
            currentMismatch = max(currentMismatch, other.currentMismatch)
            currentInside += other.currentInside
            storedInside += other.storedInside
            referenceInside += other.referenceInside
            reportedInside += other.reportedInside
            shiftOutside += other.shiftOutside
            currentNeesSum += other.currentNeesSum
            currentNeesCount += other.currentNeesCount
            storedNeesSum += other.storedNeesSum
            storedNeesCount += other.storedNeesCount
            shiftNeesSum += other.shiftNeesSum
            shiftNeesCount += other.shiftNeesCount
            shiftSumSquares += other.shiftSumSquares
            shiftLargest = max(shiftLargest, other.shiftLargest)
            reportedErrorSumSquares += other.reportedErrorSumSquares
            queriedErrorSumSquares += other.queriedErrorSumSquares
            currentTraceSum += other.currentTraceSum
            storedTraceSum += other.storedTraceSum
        }

        /**
         * Name of the case in the messages.
         *
         * @return attitude, aiding, rate and delay.
         */
        fun label() = "${source.label}, ${aiding.label}, $rate Hz, $delaySeconds s"

        /**
         * Line of the table of the consistency of both options.
         *
         * @return the shares and the mean NEES of the case.
         */
        fun line() = ("HISTORIC|covariance|%s|%s|%d Hz|delay=%.1f s|pairs=%d|reference=%.3f|" +
                "A share=%.3f|A nees=%.3f|B share=%.3f|B nees=%.3f|B singular=%d").format(
            source.label, aiding.label, rate, delaySeconds, pairs, referenceShare,
            currentShare, currentNeesSum / currentNeesCount,
            storedShare, storedNeesSum / storedNeesCount, pairs - storedNeesCount
        )

        /**
         * Line of the table of the shift of a position already read.
         *
         * @return the figures of the shift of the case.
         */
        fun shiftLine() = ("HISTORIC|covariance|shift|%s|%s|%d Hz|delay=%.1f s|rms=%.3f|largest=%.3f|" +
                "errorBefore=%.3f|errorAfter=%.3f|sigmaB=%.3f|sigmaA=%.3f|shareBefore=%.3f|" +
                "shareAfter=%.3f|shiftOutsideB=%.3f|shiftNees=%.3f").format(
            source.label, aiding.label, rate, delaySeconds,
            shiftRms, shiftLargest, reportedErrorRms, queriedErrorRms,
            sqrt(storedTraceSum / pairs), sqrt(currentTraceSum / pairs),
            reportedInside.toDouble() / pairs, storedShare,
            shiftOutside.toDouble() / pairs, shiftNeesSum / shiftNeesCount
        )
    }

    /**
     * Outcome of the decision rule of the class at one rate.
     *
     * @property rate sampling rate, in Hz.
     * @property pairs pairs pooled over the seeds, the delays, the aidings and the attitudes.
     * @property currentShare share of the errors inside the 95 % region of option A.
     * @property storedShare share of the errors inside the 95 % region of option B.
     * @property casesStoredCloser cases (attitude, aiding, delay) in which B is closer to 0.95.
     * @property cases number of cases of the rate.
     */
    private class Decision(
        val rate: Int,
        val pairs: Int,
        val currentShare: Double,
        val storedShare: Double,
        val casesStoredCloser: Int,
        val cases: Int
    ) {
        /** Whether the share of B is strictly closer to the confidence level than that of A. */
        val closer: Boolean
            get() = abs(storedShare - CONFIDENCE) < abs(currentShare - CONFIDENCE)

        /** Whether B is not over-confident: its share is not below that of A by more than 0.05. */
        val notOverConfident: Boolean
            get() = storedShare >= currentShare - OVER_CONFIDENCE_MARGIN

        /** Whether option B passes the rule at this rate. */
        val storedPasses: Boolean
            get() = closer && notOverConfident

        /**
         * Line of the printed table.
         *
         * @return the outcome of the rule at the rate.
         */
        fun line() = ("HISTORIC|covariance|decision|%d Hz|pairs=%d|A share=%.4f|B share=%.4f|" +
                "B closer=%b|B not over-confident=%b|B passes=%b|cases with B closer=%d of %d").format(
            rate, pairs, currentShare, storedShare, closer, notOverConfident, storedPasses,
            casesStoredCloser, cases
        )
    }

    /** Constants and the shared campaign of the runs. */
    private companion object {
        /** Logger of the measurement tables of #94. */
        val LOGGER: Logger = Logger.getLogger(HistoricMapPositionCovarianceScenariosTest::class.java.name)

        /** First line the table logs: the scenario of the figures that follow. */
        const val HEADER = "HISTORIC|covariance|=== covariance of the map position at a past time: " +
                "WalkingWifiScenario.standard, seeds 1 to 10, known alignment; A current, B stored; " +
                "shares inside the 95 % region, lengths in meters ==="

        /** Sampling rates of the scenarios, in Hz. */
        val RATES = intArrayOf(50, 200, 500)

        /** Seeds of the scenario. */
        val SEEDS = 1L..10L

        /** Attitude sources of the runs. */
        val SOURCES = listOf(Source.TRUE, Source.KALMAN)

        /** Times from a sample to the query of its position, in seconds. */
        val DELAYS_SECONDS = doubleArrayOf(0.5, 1.0, 1.9)

        /** Time from the start before which the queried samples are not counted, in seconds. */
        const val WARM_UP_SECONDS = 5.0

        /** Confidence level of the regions. */
        const val CONFIDENCE = ConfidenceFactor.DEFAULT_CONFIDENCE

        /** How much below the share of A the share of B may be without being over-confident. */
        const val OVER_CONFIDENCE_MARGIN = 0.05

        /** Minimum share of errors inside the region for a covariance that is not over-confident. */
        const val MIN_COVERAGE = 0.80

        /**
         * Cases (attitude, aiding, rate and delay) in which the covariance of the current
         * position is consistent: the true attitude with every aiding and the Kalman one with
         * ranges, at the three rates and delays.
         */
        const val CONSISTENT_CASES = 36

        /** A shift of a position already read that is certainly not rounding, in meters. */
        const val MIN_SHIFT_METERS = 0.1

        /** Squared factor of the joint 95 % region of 3 dimensions. */
        val REGION = ConfidenceFactor.joint(CONFIDENCE, COMPONENTS).let { it * it }

        /** Values kept per covariance: the upper triangle of a symmetric 3x3 matrix. */
        const val TRIANGLE = 6

        /** Largest number of threads of the campaign. */
        const val MAX_THREADS = 4

        /**
         * Pairs of every case, measured the first time a test asks for them: every test of the
         * class reads the same runs.
         */
        val CELLS: Map<String, Cell> by lazy { campaign() }

        /**
         * Gets the pairs of a case.
         *
         * @param source attitude given to the processor.
         * @param aiding kind of measurements submitted.
         * @param rate sampling rate, in Hz.
         * @param delaySeconds time from the queried sample to the query, in seconds.
         * @return the pairs of the case.
         */
        fun cell(source: Source, aiding: Aiding, rate: Int, delaySeconds: Double) =
            checkNotNull(CELLS[key(source, aiding, rate, delaySeconds)])

        /**
         * Evaluates the decision rule of the class at one rate.
         *
         * @param rate sampling rate, in Hz.
         * @return the pooled shares of both options and the outcome.
         */
        fun decision(rate: Int): Decision {
            var pairs = 0
            var current = 0
            var stored = 0
            var closer = 0
            var cases = 0
            for (cell in CELLS.values) {
                if (cell.rate != rate) {
                    continue
                }
                pairs += cell.pairs
                current += cell.currentInside
                stored += cell.storedInside
                cases++
                if (abs(cell.storedShare - CONFIDENCE) < abs(cell.currentShare - CONFIDENCE)) {
                    closer++
                }
            }
            return Decision(
                rate, pairs, current.toDouble() / pairs, stored.toDouble() / pairs, closer, cases
            )
        }

        /**
         * Runs every attitude source and kind of aiding for every rate and seed on a few threads
         * and pools the pairs of the seeds. Each task simulates its own streams.
         *
         * @return the pairs of each attitude, aiding, rate and delay.
         */
        fun campaign(): Map<String, Cell> {
            val threads = (Runtime.getRuntime().availableProcessors() / 2).coerceIn(1, MAX_THREADS)
            val executor = Executors.newFixedThreadPool(threads)
            try {
                val table = LinkedHashMap<String, Cell>()
                for (source in SOURCES) {
                    for (aiding in Aiding.entries) {
                        for (rate in RATES) {
                            for (delay in DELAYS_SECONDS) {
                                table[key(source, aiding, rate, delay)] = Cell(source, aiding, rate, delay)
                            }
                        }
                    }
                }
                val futures = RATES.flatMap { rate ->
                    SEEDS.map { seed ->
                        executor.submit(Callable {
                            val data = WalkingWifiScenario.standard(rate, seed)
                            val streams = Streams(data, Double.POSITIVE_INFINITY)
                            SOURCES.flatMap { source ->
                                Aiding.entries.flatMap { measure(data, streams, source, it) }
                            }
                        })
                    }
                }
                for (future in futures) {
                    for (cell in future.get()) {
                        checkNotNull(table[key(cell.source, cell.aiding, cell.rate, cell.delaySeconds)])
                            .add(cell)
                    }
                }
                return table
            } finally {
                executor.shutdown()
            }
        }

        /**
         * Feeds one realisation of the scenario to a new processor and, after every sample, asks
         * for the position of the samples that are each delay older and compares its error with
         * the current covariance and with the one kept for the queried sample.
         *
         * @param data realisation of the scenario.
         * @param streams streams of [data].
         * @param source attitude given to the processor.
         * @param aiding kind of measurements submitted.
         * @return the pairs of the run, one cell per delay.
         */
        fun measure(
            data: WalkingWifiScenario.Data,
            streams: Streams,
            source: Source,
            aiding: Aiding
        ): List<Cell> {
            val processor = HistoricMapPositionFixture.processor(streams, aiding)
            val replay = Replay(
                streams, processor, HistoricMapPositionFixture.pending(data, streams, aiding), source
            )
            val heights = HistoricMapPositionFixture.trueHeights(data, streams)
            val cells = DELAYS_SECONDS.map { Cell(source, aiding, data.rateHz, it) }
            val lags = IntArray(DELAYS_SECONDS.size) { (DELAYS_SECONDS[it] * data.rateHz).roundToInt() }
            val warmUp = (WARM_UP_SECONDS * data.rateHz).roundToInt()
            // test copy of option B: the map covariance reported after each sample
            val stored = DoubleArray(replay.size * TRIANGLE)
            val covariance = PositionCovariance()
            val result = HistoricMapPosition()
            val reported = DoubleArray(COMPONENTS)
            val current = DoubleArray(COMPONENTS)
            while (replay.count < replay.size) {
                val j = replay.step()
                if (replay.first < 0 || !processor.getPositionCovariance(covariance, PositionFrame.MAP)) {
                    continue
                }
                val values = covariance.covariance
                val at = j * TRIANGLE
                stored[at] = values[0]
                stored[at + 1] = values[1]
                stored[at + 2] = values[2]
                stored[at + 3] = values[4]
                stored[at + 4] = values[5]
                stored[at + 5] = values[8]
                replay.reported(j, current)
                for ((d, lag) in lags.withIndex()) {
                    val i = j - lag
                    if (i < warmUp || i < replay.first) {
                        continue
                    }
                    val cell = cells[d]
                    cell.pairs++
                    val status = processor.getMapPositionAt(replay.timestampNs(i), result)
                    if (status != HistoricPositionStatus.AVAILABLE) {
                        cell.unavailable++
                        continue
                    }
                    if (result.covarianceSource != HistoricCovarianceSource.CURRENT) {
                        cell.notCurrent++
                    }
                    for (c in values.indices) {
                        cell.currentMismatch = max(
                            cell.currentMismatch, abs(result.covariance.covariance[c] - values[c])
                        )
                    }
                    replay.reported(i, reported)
                    addPair(
                        cell, stored, i * TRIANGLE, at,
                        result.position[0] - streams.trueMapX[i],
                        result.position[1] - streams.trueMapY[i],
                        result.position[2] - heights[i],
                        reported[0] - streams.trueMapX[i],
                        reported[1] - streams.trueMapY[i],
                        reported[2] - heights[i],
                        current[0] - streams.trueMapX[j],
                        current[1] - streams.trueMapY[j],
                        current[2] - heights[j]
                    )
                }
            }
            for (cell in cells) {
                cell.notQueued = replay.notQueued
            }
            return cells
        }

        /**
         * Adds an available pair to its cell.
         *
         * @param cell pairs of the case.
         * @param stored covariances kept by the test, 6 values per sample.
         * @param then offset in [stored] of the covariance of the queried sample (option B).
         * @param now offset in [stored] of the covariance of the last sample (option A).
         * @param ex x error of the queried position, in meters.
         * @param ey y error of the queried position, in meters.
         * @param ez height error of the queried position, in meters.
         * @param rx x error of the position reported at the queried sample, in meters.
         * @param ry y error of the position reported at the queried sample, in meters.
         * @param rz height error of the position reported at the queried sample, in meters.
         * @param cx x error of the current position, in meters.
         * @param cy y error of the current position, in meters.
         * @param cz height error of the current position, in meters.
         */
        @Suppress("LongParameterList")
        fun addPair(
            cell: Cell,
            stored: DoubleArray,
            then: Int,
            now: Int,
            ex: Double,
            ey: Double,
            ez: Double,
            rx: Double,
            ry: Double,
            rz: Double,
            cx: Double,
            cy: Double,
            cz: Double
        ) {
            val currentNees = nees(stored, now, ex, ey, ez)
            if (currentNees <= REGION) {
                cell.currentInside++
            }
            if (currentNees.isFinite()) {
                cell.currentNeesSum += currentNees
                cell.currentNeesCount++
            }
            val storedNees = nees(stored, then, ex, ey, ez)
            if (storedNees <= REGION) {
                cell.storedInside++
            }
            if (storedNees.isFinite()) {
                cell.storedNeesSum += storedNees
                cell.storedNeesCount++
            }
            if (nees(stored, now, cx, cy, cz) <= REGION) {
                cell.referenceInside++
            }
            if (nees(stored, then, rx, ry, rz) <= REGION) {
                cell.reportedInside++
            }
            val sx = ex - rx
            val sy = ey - ry
            val sz = ez - rz
            val shiftNees = nees(stored, then, sx, sy, sz)
            if (shiftNees > REGION) {
                cell.shiftOutside++
            }
            if (shiftNees.isFinite()) {
                cell.shiftNeesSum += shiftNees
                cell.shiftNeesCount++
            }
            val shift = sx * sx + sy * sy + sz * sz
            cell.shiftSumSquares += shift
            cell.shiftLargest = max(cell.shiftLargest, sqrt(shift))
            cell.reportedErrorSumSquares += rx * rx + ry * ry + rz * rz
            cell.queriedErrorSumSquares += ex * ex + ey * ey + ez * ez
            cell.currentTraceSum += stored[now] + stored[now + 3] + stored[now + 5]
            cell.storedTraceSum += stored[then] + stored[then + 3] + stored[then + 5]
        }

        /**
         * Normalised estimation error squared `eᵀ Σ⁻¹ e` of a symmetric 3x3 covariance given by
         * its upper triangle `c00, c01, c02, c11, c12, c22`, through the adjugate. A covariance
         * that is not positive definite gives infinity: the error is never inside its region.
         *
         * @param m array that holds the upper triangle.
         * @param at offset of the upper triangle in [m].
         * @param x first component of the error.
         * @param y second component of the error.
         * @param z third component of the error.
         * @return the NEES, or infinity.
         */
        fun nees(m: DoubleArray, at: Int, x: Double, y: Double, z: Double): Double {
            val a = m[at]
            val b = m[at + 1]
            val c = m[at + 2]
            val d = m[at + 3]
            val e = m[at + 4]
            val f = m[at + 5]
            val c00 = d * f - e * e
            val c01 = c * e - b * f
            val c02 = b * e - c * d
            val c22 = a * d - b * b
            val det = a * c00 + b * c01 + c * c02
            if (!(det > 0.0) || a <= 0.0 || c22 <= 0.0) {
                return Double.POSITIVE_INFINITY
            }
            val c11 = a * f - c * c
            val c12 = b * c - a * e
            return (x * x * c00 + y * y * c11 + z * z * c22 +
                    2.0 * (x * y * c01 + x * z * c02 + y * z * c12)) / det
        }

        /**
         * Key of a case in the table of the campaign.
         *
         * @param source attitude given to the processor.
         * @param aiding kind of measurements submitted.
         * @param rate sampling rate, in Hz.
         * @param delaySeconds time from the queried sample to the query, in seconds.
         * @return the key.
         */
        fun key(source: Source, aiding: Aiding, rate: Int, delaySeconds: Double) =
            "${source.label}|${aiding.label}|$rate|$delaySeconds"
    }
}
