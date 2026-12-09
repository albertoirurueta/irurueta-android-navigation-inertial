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
import com.irurueta.android.navigation.inertial.processors.distance.DistanceEstimate
import com.irurueta.android.navigation.inertial.processors.distance.DistanceSettings
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.processors.uncertainty.ConfidenceFactor
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionFrame
import com.irurueta.android.navigation.inertial.simulation.AttitudeRunner
import com.irurueta.android.navigation.inertial.simulation.AttitudeRunnerAdapter
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.PathTrajectory
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.Trajectories
import com.irurueta.android.navigation.inertial.simulation.toSyncedAccelerometerGyroscope
import org.junit.Assert.assertTrue
import org.junit.Assume.assumeTrue
import org.junit.Ignore
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import kotlin.math.abs
import kotlin.math.max
import kotlin.math.sqrt

/**
 * Error and consistency of the distance and path length between two marked points (issue #53),
 * on the simulation fixture.
 *
 * For each scenario (a rest, a move along a known path, a rest) the start is marked at rest
 * shortly before the move and the end shortly after it; the estimate is read a few seconds
 * later (several times for the long rest). The ground truth is analytic
 * ([PathTrajectory]). Over [RUNS] runs with different noise seeds ([SEEDS]) of consumer-grade
 * sensors ([ImuErrorModel.TYPICAL_PHONE]) at 50, 200 and 500 Hz, with the true, the Kalman and
 * the complementary attitude, the tests measure:
 *
 * - the error of the straight-line distance `d̂ − d` and of the path length `ŝ − s`;
 * - the share of estimates with `|d̂ − d| ≤ k σ_d` and `|ŝ − s| ≤ k σ_s`, with `k` =
 *   [ConfidenceFactor.perAxis] at 95% (1.96);
 * - the share with the normalised error squared of the displacement `Δ` inside the 95% region
 *   of the cloned covariance `Σ_Δ` (`k` = [ConfidenceFactor.joint] with 3 dimensions);
 * - for comparison, the share of `|d̂ − d| ≤ k σ_d` when `σ_d` is derived without the
 *   cross-covariance of the clones: from `P₁₁ + P₂₂` (start and end positions assumed
 *   independent) and from `P₂₂` alone, `P_ii` being the position covariance at the mark.
 *
 * **Bounds.** As in `UncertaintyScenariosTest`, a share of at least [MIN_COVERAGE] (80%) is
 * required, which checks over-confidence only. Every figure is printed by
 * [coverageTable_printsEveryCombination], [tremor_printsPathLengthPerInterval] and
 * [pathLengthDefaults_printBiasPerIntervalAndMinimumSpeed] as `DISTANCE|` lines, with 20 runs,
 * only when the environment variable `DISTANCE_TABLES` is `true`: it is too slow for every run. Cases that are genuinely inconsistent are `@Ignore`d tests asserting the
 * correct behaviour.
 */
@RunWith(RobolectricTestRunner::class)
class DistanceScenariosTest {

    @Test
    fun coverageTable_printsEveryCombination() {
        assumeTrue(TABLES_REASON, TABLES)
        for (case in CASES) {
            for (rate in ScenarioSupport.RATES_HZ) {
                for (source in SOURCES) {
                    val s = stats(case, rate, source)
                    println(
                        ("DISTANCE|%s|%d Hz|%s|n=%d|dErrMean=%.4f|dErrMax=%.4f|dBias=%.4f|" +
                                "sErrMean=%.4f|sErrMax=%.4f|sBias=%.4f|sigmaD=%.4f|sigmaS=%.4f|" +
                                "shareD=%.3f|shareS=%.3f|shareDelta=%.3f|" +
                                "naiveP11P22=%.3f|naiveP22=%.3f|sigmaNaiveP11P22=%.4f|" +
                                "sigmaNaiveP22=%.4f").format(
                            case.name, rate, source, s.count, s.dError.mean, s.dError.max,
                            s.dError.bias, s.sError.mean, s.sError.max, s.sError.bias,
                            s.sigmaD.mean, s.sigmaS.mean, s.d.share, s.s.share, s.delta.share,
                            s.naiveSum.share, s.naiveEnd.share, s.sigmaNaiveSum.mean, s.sigmaNaiveEnd.mean
                        )
                    )
                    assertTrue(s.count > 0)
                }
            }
        }
    }

    @Test
    fun tremor_printsPathLengthPerInterval() {
        assumeTrue(TABLES_REASON, TABLES)
        for (case in TREMOR_CASES) {
            for (source in TREMOR_SOURCES) {
                for (interval in TREMOR_INTERVALS) {
                    val s = stats(case, TREMOR_RATE_HZ, source, interval)
                    println(
                        ("DISTANCE|tremor|%s|%d Hz|%s|interval=%.2f s|n=%d|dErrMean=%.4f|" +
                                "sErrMean=%.4f|sErrMax=%.4f|sBias=%.4f|sigmaS=%.4f|shareD=%.3f|" +
                                "shareS=%.3f|shareDelta=%.3f").format(
                            case.name, TREMOR_RATE_HZ, source, interval, s.count, s.dError.mean,
                            s.sError.mean, s.sError.max, s.sError.bias, s.sigmaS.mean, s.d.share,
                            s.s.share, s.delta.share
                        )
                    )
                    assertTrue(s.count > 0)
                }
            }
        }
    }

    @Test
    fun pathLengthDefaults_printBiasPerIntervalAndMinimumSpeed() {
        assumeTrue(TABLES_REASON, TABLES)
        for (minimumSpeed in SWEEP_MINIMUM_SPEEDS) {
            for (interval in SWEEP_INTERVALS) {
                for (case in SWEEP_CASES) {
                    for (source in TREMOR_SOURCES) {
                        val s = stats(case, SWEEP_RATE_HZ, source, interval, minimumSpeed)
                        println(
                            ("DISTANCE|sweep|%s|%s|%d Hz|interval=%.2f s|minimumSpeed=%.3f|n=%d|" +
                                    "sBias=%.4f|sErrMean=%.4f|sErrMax=%.4f|sigmaS=%.4f|shareS=%.3f").format(
                                case.name, source, SWEEP_RATE_HZ, interval, minimumSpeed, s.count,
                                s.sError.bias, s.sError.mean, s.sError.max, s.sigmaS.mean, s.s.share
                            )
                        )
                        assertTrue(s.count > 0)
                    }
                }
            }
        }
    }

    @Test
    fun trueAttitude_everyScenario_distanceAndPathLengthAreInsideTheMargins() {
        for (case in CASES) {
            for (rate in ScenarioSupport.RATES_HZ) {
                val label = "${case.name}, $rate Hz, trueAttitude"
                val s = stats(case, rate, TRUE_ATTITUDE)
                assertConsistent(label, s)
                assertTrue("$label: mean distance error ${s.dError.mean}", s.dError.mean <= MAX_MEAN_ERROR)
                assertTrue("$label: mean path error ${s.sError.mean}", s.sError.mean <= MAX_MEAN_PATH_ERROR)
            }
        }
    }

    @Test
    fun kalmanAttitude_moveAndStop_distanceAndPathLengthAreInsideTheMargins() {
        for (case in listOf(MOVE_AND_STOP, LONG_REST)) {
            for (rate in ScenarioSupport.RATES_HZ) {
                val label = "${case.name}, $rate Hz, kalman"
                val s = stats(case, rate, KALMAN)
                assertConsistent(label, s)
                assertTrue("$label: mean distance error ${s.dError.mean}", s.dError.mean <= MAX_MEAN_ERROR)
                assertTrue("$label: mean path error ${s.sError.mean}", s.sError.mean <= MAX_MEAN_ERROR)
            }
        }
    }

    @Test
    fun kalmanAttitude_lShapeAndOutAndBack_distanceAndDisplacementAreInsideTheMargins() {
        for (case in listOf(L_SHAPE, OUT_AND_BACK)) {
            for (rate in ScenarioSupport.RATES_HZ) {
                val label = "${case.name}, $rate Hz, kalman"
                val s = stats(case, rate, KALMAN)
                assertCoverage("$label, d", s.d)
                assertCoverage("$label, Delta", s.delta)
                assertTrue("$label: mean distance error ${s.dError.mean}", s.dError.mean <= MAX_MEAN_ERROR_KALMAN_PATH)
            }
        }
    }

    @Test
    fun longRest_distanceAndPathLengthDoNotDriftAfterTheEndMark() {
        for (source in listOf(TRUE_ATTITUDE, KALMAN)) {
            for (rate in ScenarioSupport.RATES_HZ) {
                val label = "long rest, $rate Hz, $source"
                val s = stats(LONG_REST, rate, source)
                assertTrue("$label: ${s.count} estimates", s.count == RUNS * LONG_REST.queryOffsets.size)
                assertTrue("$label: max distance error ${s.dError.max}", s.dError.max <= MAX_MEAN_ERROR)
                assertTrue("$label: max path error ${s.sError.max}", s.sError.max <= MAX_MEAN_ERROR)
            }
        }
    }

    @Test
    fun clonedMargin_isTighterThanTheNaiveOneWithoutCrossCovariance() {
        for (case in CASES) {
            for (rate in ScenarioSupport.RATES_HZ) {
                for (source in listOf(TRUE_ATTITUDE, KALMAN)) {
                    val s = stats(case, rate, source)
                    val label = "${case.name}, $rate Hz, $source"
                    assertTrue(
                        "$label: cloned ${s.sigmaD.mean}, naive P22 ${s.sigmaNaiveEnd.mean}",
                        s.sigmaD.mean < s.sigmaNaiveEnd.mean
                    )
                    assertTrue(
                        "$label: naive P22 ${s.sigmaNaiveEnd.mean}, naive P11+P22 ${s.sigmaNaiveSum.mean}",
                        s.sigmaNaiveEnd.mean < s.sigmaNaiveSum.mean
                    )
                }
            }
        }
    }

    @Test
    fun tremor_pathLengthIsAccurateForEveryInterval() {
        for (source in TREMOR_SOURCES) {
            for (interval in TREMOR_INTERVALS) {
                val label = "tremor, $source, interval $interval"
                val move = stats(TREMOR_MOVE, TREMOR_RATE_HZ, source, interval)
                assertConsistent("$label, move", move)
                assertTrue("$label: path error ${move.sError.mean}", move.sError.mean <= MAX_MEAN_ERROR)
                val hold = stats(TREMOR_REST, TREMOR_RATE_HZ, source, interval)
                assertCoverage("$label, hold, d", hold.d)
                assertTrue("$label: hold path ${hold.sError.max}", hold.sError.max <= MAX_HOLD_PATH)
            }
        }
    }

    /**
     * Known limit, not met today: asserts the correct behaviour. Measured shares of estimates
     * inside the margin: 0.000 for the distance, the path length and the displacement in every
     * scenario and rate (errors of 0.24 to 0.42 m in the distance against a margin of 0.01 m).
     */
    @Ignore(
        "Known limit (#17): with the complementary attitude source the attitude filter reads the " +
                "linear acceleration as tilt, an error of 0.24 to 0.42 m in the distance and 0.04 " +
                "to 0.19 m in the path length that neither covariance includes (shares of 0.000 " +
                "at 50, 200 and 500 Hz)."
    )
    @Test
    fun complementaryAttitude_everyScenario_distanceAndPathLengthAreInsideTheMargins() {
        for (case in CASES) {
            for (rate in ScenarioSupport.RATES_HZ) {
                assertConsistent("${case.name}, $rate Hz, complementary", stats(case, rate, COMPLEMENTARY))
            }
        }
    }

    /**
     * Known limit, not met today: asserts the correct behaviour. Measured share of estimates with
     * the path length inside the margin: 0.00 to 0.10 (L shape), 0.00 (arc), 0.30 to 0.50 (out
     * and back); the path length is 0.8 to 2 cm (L, out and back) and 3 to 8 cm (arc) short.
     */
    @Ignore(
        "Known limit (#53): with the Kalman attitude the path length of the L shape, the arc and " +
                "the out and back is shorter than the truth by 0.8 to 7.7 cm against margins of " +
                "0.4 to 0.9 cm (shares 0.00 to 0.50). A tilt error of the attitude source " +
                "(about 1 to 2 degrees with TYPICAL_PHONE) leaks gravity into the horizontal " +
                "acceleration while moving, and it grows with the move time (3 s here); the " +
                "attitude is injected, so the covariance does not include it."
    )
    @Test
    fun kalmanAttitude_curvedAndReturnPaths_pathLengthIsInsideTheMargin() {
        for (case in listOf(L_SHAPE, ARC, OUT_AND_BACK)) {
            for (rate in ScenarioSupport.RATES_HZ) {
                assertCoverage("${case.name}, $rate Hz, kalman, s", stats(case, rate, KALMAN).s)
            }
        }
    }

    /**
     * Known limit, not met today: asserts the correct behaviour. Measured shares for the arc:
     * 0.000 for the distance at 50 and 200 Hz (error 4.4 to 6.1 cm, margin 1 cm), the same for
     * the displacement ellipsoid; at 500 Hz the distance share is 0.000 and the ellipsoid 1.000.
     */
    @Ignore(
        "Known limit (#53): with the Kalman attitude the distance of the 3 s, 90 degree arc is " +
                "2.4 to 6.1 cm off against a margin of 1 cm (share 0.000 at 50, 200 and 500 Hz; " +
                "displacement ellipsoid 0.000 at 50 and 200 Hz). Cause: the constant tilt error " +
                "of the attitude source (about 1.2 and 1.9 degrees) leaks gravity into the " +
                "horizontal acceleration during the move; the covariance does not include it."
    )
    @Test
    fun kalmanAttitude_arc_distanceAndDisplacementAreInsideTheMargin() {
        for (rate in ScenarioSupport.RATES_HZ) {
            val s = stats(ARC, rate, KALMAN)
            assertCoverage("arc, $rate Hz, kalman, d", s.d)
            assertCoverage("arc, $rate Hz, kalman, Delta", s.delta)
        }
    }

    /**
     * The default minimumSpeed (0.01 m/s) keeps the slow start and end of the 3 s moves: with
     * the former 0.05 m/s the path length was about 1 cm (1.3%) short even with the true
     * attitude (Task 11).
     */
    @Test
    fun trueAttitude_curvedPaths_pathLengthHasNoBias() {
        for (case in listOf(L_SHAPE, ARC)) {
            for (rate in ScenarioSupport.RATES_HZ) {
                val s = stats(case, rate, TRUE_ATTITUDE)
                assertTrue(
                    "${case.name}, $rate Hz: path length bias ${s.sError.bias}",
                    abs(s.sError.bias) <= MAX_PATH_BIAS
                )
            }
        }
    }

    /**
     * The velocity mode (interval 0) has no bias either. It used to subtract the variance of the
     * velocity from the squared speed, which left the path length 1.2 to 1.3 cm short.
     */
    @Test
    fun trueAttitude_curvedPathsInVelocityMode_pathLengthHasNoBias() {
        for (case in listOf(L_SHAPE, ARC)) {
            for (rate in ScenarioSupport.RATES_HZ) {
                val s = stats(case, rate, TRUE_ATTITUDE, interval = 0.0)
                assertTrue(
                    "${case.name}, $rate Hz: path length bias ${s.sError.bias}",
                    abs(s.sError.bias) <= MAX_PATH_BIAS
                )
            }
        }
    }

    private fun assertCoverage(label: String, coverage: Coverage) {
        assertTrue("$label: no estimate was checked", coverage.total > 0)
        assertTrue(
            "$label: ${coverage.inside} of ${coverage.total} estimates inside (%.3f), expected at least %.2f".format(
                coverage.share, MIN_COVERAGE
            ),
            coverage.share >= MIN_COVERAGE
        )
    }

    private fun assertConsistent(label: String, s: Stats) {
        assertCoverage("$label, d", s.d)
        assertCoverage("$label, s", s.s)
        assertCoverage("$label, Delta", s.delta)
    }

    private fun stats(
        case: Case,
        rate: Int,
        source: String,
        interval: Double = DistanceSettings.DEFAULT_PATH_LENGTH_INTERVAL,
        minimumSpeed: Double = DistanceSettings.DEFAULT_MINIMUM_SPEED
    ): Stats = CACHE.getOrPut("${case.name}|$rate|$source|$interval|$minimumSpeed") {
        val stats = Stats()
        val estimate = DistanceEstimate()
        val covariance = PositionCovariance()
        val startCovariance = DoubleArray(9)
        val delta = DoubleArray(3)
        for (seed in SEEDS) {
            val path = case.build(seed)
            val samples = SensorStreamSimulator.simulate(path.trajectory, rate, ERRORS, seed = seed)
            val attitudeSource = attitudeSource(source)
            val processor = LocalPoseProcessor(
                filterSettings = PoseFilterSettings(),
                distanceSettings = DistanceSettings(
                    pathLengthInterval = interval,
                    minimumSpeed = minimumSpeed
                )
            )
            val startNs = samples.first().timestampNs
            var startMarked = false
            var endMarked = false
            var nextQuery = 0
            val d = path.distanceMeters
            val s = path.pathLengthMeters
            // displacement ENU -> NED
            val truth = doubleArrayOf(
                path.displacementEnu[1], path.displacementEnu[0], -path.displacementEnu[2]
            )
            for (sample in samples) {
                val attitude = attitudeSource.process(sample) ?: continue
                val synced = sample.toSyncedAccelerometerGyroscope()
                processor.process(
                    ENUtoNEDConverter.convertAndReturnNew(attitude),
                    checkNotNull(synced.accelerometerMeasurement),
                    checkNotNull(synced.gyroscopeMeasurement),
                    sample.timestampNs
                )
                val t = (sample.timestampNs - startNs) * 1e-9
                if (!startMarked && t >= case.startMark) {
                    startMarked = processor.markDistanceStart()
                    if (startMarked && processor.getPositionCovariance(covariance, PositionFrame.LOCAL_NED)) {
                        covariance.covariance.copyInto(startCovariance)
                    }
                } else if (startMarked && !endMarked && t >= case.endMark) {
                    endMarked = processor.markDistanceEnd()
                } else if (endMarked && nextQuery < case.queryOffsets.size &&
                    t >= case.endMark + case.queryOffsets[nextQuery]
                ) {
                    nextQuery++
                    if (!processor.getDistance(estimate) ||
                        !processor.getPositionCovariance(covariance, PositionFrame.LOCAL_NED)
                    ) {
                        continue
                    }
                    for (i in 0 until 3) {
                        delta[i] = estimate.displacement[i] - truth[i]
                    }
                    stats.add(
                        estimate, d, s, nees(estimate.displacementCovariance.covariance, delta) <=
                                K_JOINT_3D * K_JOINT_3D, startCovariance, covariance.covariance
                    )
                }
            }
        }
        stats
    }

    private fun attitudeSource(name: String): AttitudeRunnerAdapter = when (name) {
        TRUE_ATTITUDE -> AttitudeRunnerAdapter { it.truth.attitude }
        COMPLEMENTARY -> AttitudeRunner.complementary(useAccelerometer = true)
        else -> AttitudeRunner.kalmanAbsolute()
    }

    /**
     * Normalised estimation error squared `eᵀ Σ⁻¹ e` of a 3x3 row-major symmetric covariance,
     * through the adjugate. A singular or non positive definite covariance gives infinity: the
     * error is never inside the region.
     */
    private fun nees(m: DoubleArray, e: DoubleArray): Double {
        val c00 = m[4] * m[8] - m[5] * m[7]
        val c01 = m[5] * m[6] - m[3] * m[8]
        val c02 = m[3] * m[7] - m[4] * m[6]
        val det = m[0] * c00 + m[1] * c01 + m[2] * c02
        if (!(det > 0.0) || m[0] <= 0.0 || c00 <= 0.0) {
            return Double.POSITIVE_INFINITY
        }
        val c11 = m[0] * m[8] - m[2] * m[6]
        val c12 = m[1] * m[6] - m[0] * m[7]
        val c22 = m[0] * m[4] - m[1] * m[3]
        val c10 = m[2] * m[7] - m[1] * m[8]
        val c20 = m[1] * m[5] - m[2] * m[4]
        val c21 = m[2] * m[3] - m[0] * m[5]
        val x = c00 * e[0] + c10 * e[1] + c20 * e[2]
        val y = c01 * e[0] + c11 * e[1] + c21 * e[2]
        val z = c02 * e[0] + c12 * e[1] + c22 * e[2]
        return (e[0] * x + e[1] * y + e[2] * z) / det
    }

    /**
     * A scenario: how to build the trajectory for a seed, when the marks are set and when the
     * estimate is read (seconds after the end mark).
     */
    private class Case(
        val name: String,
        val startMark: Double,
        val endMark: Double,
        val queryOffsets: DoubleArray,
        val build: (Long) -> PathTrajectory
    )

    /**
     * Running mean, mean absolute value, maximum absolute value and signed mean of a series.
     */
    private class Series {
        private var sum = 0.0
        private var sumAbs = 0.0
        var max = 0.0
            private set
        private var n = 0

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

    /**
     * Count of checked estimates whose error was inside the region.
     */
    private class Coverage {
        var inside = 0
        var total = 0

        val share: Double
            get() = if (total == 0) 0.0 else inside.toDouble() / total

        fun add(isInside: Boolean) {
            total++
            if (isInside) {
                inside++
            }
        }
    }

    private class Stats {
        val dError = Series()
        val sError = Series()
        val sigmaD = Series()
        val sigmaS = Series()
        val sigmaNaiveSum = Series()
        val sigmaNaiveEnd = Series()
        val d = Coverage()
        val s = Coverage()
        val delta = Coverage()
        val naiveSum = Coverage()
        val naiveEnd = Coverage()
        var count = 0

        fun add(
            estimate: DistanceEstimate,
            trueDistance: Double,
            truePath: Double,
            deltaInside: Boolean,
            startCovariance: DoubleArray,
            endCovariance: DoubleArray
        ) {
            count++
            val dErr = estimate.distance3d - trueDistance
            val sErr = estimate.pathLength3d - truePath
            dError.add(dErr)
            sError.add(sErr)
            val sigmaD = estimate.distance3dStandardDeviation
            val sigmaS = estimate.pathLength3dStandardDeviation
            this.sigmaD.add(sigmaD)
            this.sigmaS.add(sigmaS)
            d.add(abs(dErr) <= K_AXIS * sigmaD)
            s.add(abs(sErr) <= K_AXIS * sigmaS)
            delta.add(deltaInside)

            // naive variances: u^T (P11 + P22) u and u^T P22 u, u = unit displacement
            val v = estimate.displacement
            val norm = sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
            val u = if (norm > 1e-9) {
                doubleArrayOf(v[0] / norm, v[1] / norm, v[2] / norm)
            } else {
                doubleArrayOf(1.0, 0.0, 0.0)
            }
            val varEnd = quadratic(endCovariance, u)
            val varSum = varEnd + quadratic(startCovariance, u)
            val sigmaSum = sqrt(max(varSum, 0.0))
            val sigmaEnd = sqrt(max(varEnd, 0.0))
            sigmaNaiveSum.add(sigmaSum)
            sigmaNaiveEnd.add(sigmaEnd)
            naiveSum.add(abs(dErr) <= K_AXIS * sigmaSum)
            naiveEnd.add(abs(dErr) <= K_AXIS * sigmaEnd)
        }

        private fun quadratic(m: DoubleArray, u: DoubleArray): Double {
            var result = 0.0
            for (i in 0 until 3) {
                for (j in 0 until 3) {
                    result += u[i] * m[3 * i + j] * u[j]
                }
            }
            return result
        }
    }

    private companion object {
        const val TRUE_ATTITUDE = "trueAttitude"
        const val KALMAN = "kalmanAbsolute"
        const val COMPLEMENTARY = "complementary"
        val SOURCES = listOf(TRUE_ATTITUDE, KALMAN, COMPLEMENTARY)
        val TREMOR_SOURCES = listOf(TRUE_ATTITUDE, KALMAN)

        /** Minimum share of estimates inside the region (nominal 95%). */
        const val MIN_COVERAGE = 0.80

        /** Largest mean absolute distance or path length error accepted, in meters. */
        const val MAX_MEAN_ERROR = 0.01

        /** Path length error accepted for the true attitude: the move is slow (3 s). */
        const val MAX_MEAN_PATH_ERROR = 0.02

        /** Distance error accepted with the Kalman attitude on the 3 s paths. */
        const val MAX_MEAN_ERROR_KALMAN_PATH = 0.02

        /** Path length accepted while the device is held still, in meters. */
        const val MAX_HOLD_PATH = 0.005

        /** Largest path length bias accepted, in meters. */
        const val MAX_PATH_BIAS = 0.005

        /**
         * True to print the tables of the documentation, with 20 runs per case. It takes about 15
         * minutes, so it is off unless the environment variable `DISTANCE_TABLES` is `true`.
         */
        val TABLES = System.getenv("DISTANCE_TABLES") == "true"
        const val TABLES_REASON = "set the environment variable DISTANCE_TABLES=true to print"

        /** Number of runs with different noise per case. */
        val RUNS = if (TABLES) 20 else 5
        val SEEDS = (1L..RUNS.toLong()).toList()

        const val REST_SECONDS = 10.0
        const val START_MARK_S = 9.5
        const val DURATION_S = 30.0
        const val LONG_DURATION_S = 80.0
        const val MOVE_DISTANCE = 0.5
        const val MOVE_SECONDS = 1.5
        const val PATH_MOVE_SECONDS = 3.0
        const val ARC_RADIUS = 0.5
        /** Amplitude of the hand tremor: 0.2 degrees, the largest the detector takes as rest. */
        val TREMOR_AMPLITUDE_RAD = Math.toRadians(0.2)
        const val TREMOR_FREQUENCY_HZ = 5.0
        const val TREMOR_RATE_HZ = 200
        val TREMOR_INTERVALS = doubleArrayOf(0.0, 0.05, 0.1, 0.5)

        val K_AXIS = ConfidenceFactor.perAxis(ConfidenceFactor.DEFAULT_CONFIDENCE)
        val K_JOINT_3D = ConfidenceFactor.joint(ConfidenceFactor.DEFAULT_CONFIDENCE, 3)

        val ERRORS = ImuErrorModel.TYPICAL_PHONE

        val SETTLED = doubleArrayOf(2.0)

        val MOVE_AND_STOP = Case("move 0.5 m", START_MARK_S, 12.0, SETTLED) { _ ->
            moveAndStop(DURATION_S)
        }
        val L_SHAPE = Case("L shape 0.5+0.3 m", START_MARK_S, 13.5, SETTLED) { _ ->
            val orientation = Trajectories.staticAt(ScenarioSupport.distinctStart(), DURATION_S)
            Trajectories.lShapedMove(
                0.5, 0.3, PATH_MOVE_SECONDS, REST_SECONDS, DURATION_S, orientation = orientation
            )
        }
        val ARC = Case("arc r=0.5 m 90 deg", START_MARK_S, 13.5, SETTLED) { _ ->
            val orientation = Trajectories.staticAt(ScenarioSupport.distinctStart(), DURATION_S)
            Trajectories.circularArc(
                ARC_RADIUS, Math.PI / 2.0, PATH_MOVE_SECONDS, REST_SECONDS, DURATION_S,
                orientation = orientation
            )
        }
        val OUT_AND_BACK = Case("out and back 0.5 m", START_MARK_S, 13.5, SETTLED) { _ ->
            val orientation = Trajectories.staticAt(ScenarioSupport.distinctStart(), DURATION_S)
            Trajectories.outAndBack(
                0.5, PATH_MOVE_SECONDS, REST_SECONDS, DURATION_S, orientation = orientation
            )
        }
        val LONG_REST = Case(
            "move 0.5 m, long rest", START_MARK_S, 12.0, doubleArrayOf(2.0, 10.0, 20.0, 40.0, 60.0)
        ) { _ -> moveAndStop(LONG_DURATION_S) }
        val CASES = listOf(MOVE_AND_STOP, L_SHAPE, ARC, OUT_AND_BACK, LONG_REST)

        val TREMOR_MOVE = Case("tremor, move 0.5 m", START_MARK_S, 12.0, SETTLED) { seed ->
            val tremor = Trajectories.handHeldTremor(
                seed, TREMOR_AMPLITUDE_RAD, TREMOR_FREQUENCY_HZ, ScenarioSupport.distinctStart(),
                DURATION_S
            )
            PathTrajectory(
                Trajectories.moveAndStop(
                    MOVE_DISTANCE, MOVE_SECONDS, REST_SECONDS, DURATION_S, orientation = tremor
                ),
                MOVE_DISTANCE, doubleArrayOf(MOVE_DISTANCE, 0.0, 0.0)
            )
        }
        val TREMOR_REST = Case("tremor, hold still", START_MARK_S, 12.0, SETTLED) { seed ->
            PathTrajectory(
                Trajectories.handHeldTremor(
                    seed, TREMOR_AMPLITUDE_RAD, TREMOR_FREQUENCY_HZ,
                    ScenarioSupport.distinctStart(), DURATION_S
                ),
                0.0, DoubleArray(3)
            )
        }
        val TREMOR_CASES = listOf(TREMOR_MOVE, TREMOR_REST)

        const val SWEEP_RATE_HZ = 200
        val SWEEP_INTERVALS = doubleArrayOf(0.0, 0.05, 0.1)
        val SWEEP_MINIMUM_SPEEDS = doubleArrayOf(0.0, 0.005, 0.01, 0.02, 0.05)

        /** Holds still for 80 s with the sensors of a phone, no tremor: the path length must stay at zero. */
        val PLAIN_REST = Case(
            "rest, no tremor", START_MARK_S, 12.0, doubleArrayOf(2.0, 10.0, 20.0, 40.0, 60.0)
        ) { _ ->
            PathTrajectory(
                Trajectories.staticAt(ScenarioSupport.distinctStart(), LONG_DURATION_S),
                0.0, DoubleArray(3)
            )
        }
        val SWEEP_CASES = listOf(PLAIN_REST, TREMOR_REST, TREMOR_MOVE, MOVE_AND_STOP, L_SHAPE, ARC)

        val CACHE = HashMap<String, Stats>()

        fun moveAndStop(duration: Double): PathTrajectory = PathTrajectory(
            Trajectories.moveAndStop(
                MOVE_DISTANCE, MOVE_SECONDS, REST_SECONDS, duration,
                orientation = Trajectories.staticAt(ScenarioSupport.distinctStart(), duration)
            ),
            MOVE_DISTANCE, doubleArrayOf(MOVE_DISTANCE, 0.0, 0.0)
        )
    }
}
