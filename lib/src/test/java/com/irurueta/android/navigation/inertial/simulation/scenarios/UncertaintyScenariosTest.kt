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
import com.irurueta.android.navigation.inertial.processors.pose.LocalPoseProcessor
import com.irurueta.android.navigation.inertial.processors.pose.PoseFilterSettings
import com.irurueta.android.navigation.inertial.processors.uncertainty.AttitudeCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.ConfidenceFactor
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.PositionFrame
import com.irurueta.android.navigation.inertial.simulation.AttitudeRunner
import com.irurueta.android.navigation.inertial.simulation.AttitudeRunnerAdapter
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.Metrics
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.SimulatedSample
import com.irurueta.android.navigation.inertial.simulation.Trajectories
import com.irurueta.android.navigation.inertial.simulation.Trajectory
import com.irurueta.android.navigation.inertial.simulation.toSyncedAccelerometerGyroscope
import com.irurueta.android.navigation.inertial.simulation.toSyncedAccelerometerGyroscopeMagnetometer
import com.irurueta.geometry.Quaternion
import org.junit.Assert.assertTrue
import org.junit.Ignore
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import kotlin.math.abs

/**
 * Consistency of the reported uncertainty with the true error (issue #51): are the error
 * margins and the error ellipsoid that the library reports honest, on the simulation fixture?
 *
 * A covariance is consistent when the true error falls inside the region it describes about as
 * often as the confidence level says. The tests count, over [RUNS] runs with different noise
 * seeds ([SEEDS]) of consumer-grade sensors ([ImuErrorModel.TYPICAL_PHONE]) at 50, 200 and
 * 500 Hz, the share of checked samples (one every [CHECK_PERIOD_S] seconds, after [WARM_UP_S]
 * seconds of convergence) for which:
 *
 * - *Roll, pitch and yaw margins*: the Euler angle error of the Kalman attitude is inside
 *   `k·σ` of that angle (`k` = [ConfidenceFactor.perAxis] at 95%, 1.96).
 * - *Attitude ellipsoid (NEES)*: the small rotation error `δθ` (full angle, body frame) gives
 *   `δθᵀ Σ⁻¹ δθ ≤ χ²₃(95%)` (`k` = [ConfidenceFactor.joint] with 3 dimensions, 2.80).
 * - *Position ellipsoid*: the position error `e` (NED, `LocalPoseProcessor`) gives
 *   `eᵀ Σ⁻¹ e ≤ χ²₃(95%)`, that is `e` inside the 95% error ellipsoid.
 *
 * **Bounds.** A share of at least [MIN_COVERAGE] (80%) is required: a bit below the nominal 95%
 * to tolerate the first order approximations and the finite number of runs, but far above what
 * an over-confident covariance gives. The tests check *over-confidence* only: a covariance that
 * is too large is safe, not a defect.
 *
 * **Outcome.** Every figure is printed by [coverageTable_printsEveryCombination] as `COVERAGE|`
 * lines. Cases that are genuinely inconsistent are `@Ignore`d tests asserting the correct
 * behaviour, with the measured share in the message (see the tests below).
 */
@RunWith(RobolectricTestRunner::class)
class UncertaintyScenariosTest {

    @Test
    fun kalmanAttitude_rest_rollAndPitchMarginsContainTheError() {
        for (rate in ScenarioSupport.RATES_HZ) {
            val stats = attitude(REST_ATTITUDE, rate)
            assertCoverage("rest, $rate Hz, roll", stats.roll)
            assertCoverage("rest, $rate Hz, pitch", stats.pitch)
        }
    }

    @Test
    fun kalmanAttitude_slowRotation_rollMarginContainsTheError() {
        for (rate in ScenarioSupport.RATES_HZ) {
            assertCoverage("rotation, $rate Hz, roll", attitude(ROTATION_ATTITUDE, rate).roll)
        }
    }

    /**
     * Known limit, not met today: asserts the correct behaviour. Measured share of samples with
     * the pitch error inside the 95% margin: 0.374 (50 Hz), 0.370 (200 Hz), 0.385 (500 Hz).
     */
    @Ignore(
        "Known limit (#51): during a slow rotation the pitch margin contains the error in only " +
                "0.37 to 0.39 of the samples (50, 200 and 500 Hz); the filter probably does not model " +
                "the gyroscope scale factor and cross-coupling errors that act while rotating."
    )
    @Test
    fun kalmanAttitude_slowRotation_pitchMarginContainsTheError() {
        for (rate in ScenarioSupport.RATES_HZ) {
            assertCoverage("rotation, $rate Hz, pitch", attitude(ROTATION_ATTITUDE, rate).pitch)
        }
    }

    /**
     * Known limit, not met today: asserts the correct behaviour. Measured share of samples
     * inside the 95% ellipsoid: 0.000 at rest and 0.000 with the rotation at 50, 200 and
     * 500 Hz (the true error is about 5.9 degrees, dominated by the magnetometer hard iron,
     * against a heading standard deviation of about 0.12 degrees).
     */
    @Ignore(
        "Known limit (#51): the 3x3 small-angle covariance of the Kalman attitude is " +
                "over-confident with TYPICAL_PHONE errors: 0.000 of the samples are inside the " +
                "95% ellipsoid at 50, 200 and 500 Hz, at rest and rotating. The heading error " +
                "(about 5.9 degrees, mostly magnetometer hard iron and soft iron that the filter " +
                "does not model) is 50 times larger than its standard deviation."
    )
    @Test
    fun kalmanAttitude_restAndSlowRotation_smallAngleCovarianceIsNotOverConfident() {
        for (scenario in listOf(REST_ATTITUDE, ROTATION_ATTITUDE)) {
            for (rate in ScenarioSupport.RATES_HZ) {
                assertCoverage("$scenario, $rate Hz, NEES", attitude(scenario, rate).nees)
            }
        }
    }

    /**
     * Known limit, not met today: asserts the correct behaviour. Measured share of samples with
     * the yaw error inside the 95% margin: 0.000 in every case.
     */
    @Ignore(
        "Known limit (#51): the yaw margin of the Kalman attitude contains the error in 0.000 of " +
                "the samples (rest and slow rotation, 50, 200 and 500 Hz): the true heading " +
                "error is about 5.9 degrees with TYPICAL_PHONE magnetometer errors, a bias of " +
                "about 4.3 degrees alone, and the reported margin is about 0.25 degrees."
    )
    @Test
    fun kalmanAttitude_restAndSlowRotation_yawMarginContainsTheError() {
        for (scenario in listOf(REST_ATTITUDE, ROTATION_ATTITUDE)) {
            for (rate in ScenarioSupport.RATES_HZ) {
                assertCoverage("$scenario, $rate Hz, yaw", attitude(scenario, rate).yaw)
            }
        }
    }

    @Test
    fun pose_rest_trueAttitude_errorIsInsideThePositionEllipsoid() {
        for (rate in ScenarioSupport.RATES_HZ) {
            assertCoverage("rest, $rate Hz, trueAttitude", pose(REST_POSE, rate, TRUE_ATTITUDE))
        }
    }

    @Test
    fun pose_rest_kalmanAttitude_errorIsInsideThePositionEllipsoid() {
        for (rate in ScenarioSupport.RATES_HZ) {
            assertCoverage("rest, $rate Hz, kalman", pose(REST_POSE, rate, KALMAN))
        }
    }

    @Test
    fun pose_moveAndStop_trueAttitude_errorIsInsideThePositionEllipsoid() {
        for (rate in ScenarioSupport.RATES_HZ) {
            assertCoverage(
                "move and stop, $rate Hz, trueAttitude", pose(MOVE_POSE, rate, TRUE_ATTITUDE)
            )
        }
    }

    @Test
    fun pose_moveAndStop_kalmanAttitude_errorIsInsideThePositionEllipsoid() {
        for (rate in ScenarioSupport.RATES_HZ) {
            assertCoverage("move and stop, $rate Hz, kalman", pose(MOVE_POSE, rate, KALMAN))
        }
    }

    @Test
    fun coverageTable_printsEveryCombination() {
        for (scenario in listOf(REST_ATTITUDE, ROTATION_ATTITUDE)) {
            for (rate in ScenarioSupport.RATES_HZ) {
                val s = attitude(scenario, rate)
                println(
                    "COVERAGE|kalman attitude|%s|%d Hz|roll=%.3f|pitch=%.3f|yaw=%.3f|nees=%.3f|n=%d".format(
                        scenario, rate, s.roll.share, s.pitch.share, s.yaw.share, s.nees.share,
                        s.nees.total
                    )
                )
                assertTrue(s.nees.total > 0)
            }
        }
        for (scenario in listOf(REST_POSE, MOVE_POSE)) {
            for (rate in ScenarioSupport.RATES_HZ) {
                for (source in POSE_SOURCES) {
                    val c = pose(scenario, rate, source)
                    println(
                        "COVERAGE|pose position ellipsoid|%s|%d Hz|%s|share=%.3f|n=%d".format(
                            scenario, rate, source, c.share, c.total
                        )
                    )
                    assertTrue(c.total > 0)
                }
            }
        }
    }

    /**
     * Known limit, not met today: asserts the correct behaviour. Measured share of samples inside
     * the 95% ellipsoid after the move: 0.000 at 50, 200 and 500 Hz (and 1.000 at rest).
     */
    @Ignore(
        "Known limit (#17, #51): with the complementary attitude source the position ellipsoid " +
                "contains the error in 0.000 of the samples after the move (50, 200 and 500 Hz): " +
                "the attitude filter reads the linear acceleration as tilt, an error of 0.27 to " +
                "0.30 m that the position covariance does not include."
    )
    @Test
    fun pose_moveAndStop_complementaryAttitude_errorIsInsideThePositionEllipsoid() {
        for (rate in ScenarioSupport.RATES_HZ) {
            assertCoverage("move and stop, $rate Hz, complementary", pose(MOVE_POSE, rate, COMPLEMENTARY))
        }
    }

    private fun assertCoverage(label: String, coverage: Coverage) {
        assertTrue("$label: no sample was checked", coverage.total > 0)
        assertTrue(
            "$label: ${coverage.inside} of ${coverage.total} samples inside (%.3f), expected at least %.2f".format(
                coverage.share, MIN_COVERAGE
            ),
            coverage.share >= MIN_COVERAGE
        )
    }

    private fun attitude(scenario: String, rate: Int): AttitudeStats =
        ATTITUDE_CACHE.getOrPut("$scenario|$rate") {
            val stats = AttitudeStats()
            val covariance = AttitudeCovariance()
            val margins = DoubleArray(3)
            val estimatedEuler = DoubleArray(3)
            val trueEuler = DoubleArray(3)
            val error = Quaternion()
            val delta = DoubleArray(3)
            for (seed in SEEDS) {
                val samples = SensorStreamSimulator.simulate(
                    attitudeTrajectory(scenario), rate, ERRORS, seed = seed
                )
                val processor = KalmanAbsoluteAttitudeProcessor(useMagnetometer = true)
                val checker = Checker(samples.first().timestampNs)
                for (sample in samples) {
                    if (!processor.process(sample.toSyncedAccelerometerGyroscopeMagnetometer()) ||
                        !checker.due(sample.timestampNs) ||
                        !processor.getAttitudeErrorCovariance(covariance)
                    ) {
                        continue
                    }
                    val truth = ENUtoNEDConverter.convertAndReturnNew(sample.truth.attitude)
                    covariance.getEulerAnglesMargins(K_AXIS, margins)
                    processor.bodyAttitude.toEulerAngles(estimatedEuler)
                    truth.toEulerAngles(trueEuler)
                    stats.roll.add(abs(wrap(estimatedEuler[0] - trueEuler[0])) <= margins[0])
                    stats.pitch.add(abs(wrap(estimatedEuler[1] - trueEuler[1])) <= margins[1])
                    stats.yaw.add(abs(wrap(estimatedEuler[2] - trueEuler[2])) <= margins[2])

                    // δθ (body) = 2 vec(q̂⁻¹ ⊗ q_true)
                    Quaternion.product(processor.bodyAttitude.inverseAndReturnNew(), truth, error)
                    error.normalize()
                    val sign = if (error.a < 0.0) -2.0 else 2.0
                    delta[0] = sign * error.b
                    delta[1] = sign * error.c
                    delta[2] = sign * error.d
                    stats.nees.add(nees(covariance.covariance, delta) <= K_JOINT_3D * K_JOINT_3D)
                }
            }
            stats
        }

    private fun pose(scenario: String, rate: Int, source: String): Coverage =
        POSE_CACHE.getOrPut("$scenario|$rate|$source") {
            val coverage = Coverage()
            val covariance = PositionCovariance()
            val estimated = DoubleArray(3)
            val delta = DoubleArray(3)
            for (seed in SEEDS) {
                val samples = SensorStreamSimulator.simulate(
                    poseTrajectory(scenario), rate, ERRORS, seed = seed
                )
                val attitudeSource = attitudeSource(source)
                val processor = LocalPoseProcessor(filterSettings = PoseFilterSettings())
                val checker = Checker(samples.first().timestampNs)
                var origin: DoubleArray? = null
                for (sample in samples) {
                    val attitude = attitudeSource.process(sample) ?: continue
                    val start = origin ?: sample.truth.positionEnu.copyOf().also { origin = it }
                    val synced = sample.toSyncedAccelerometerGyroscope()
                    processor.process(
                        ENUtoNEDConverter.convertAndReturnNew(attitude),
                        checkNotNull(synced.accelerometerMeasurement),
                        checkNotNull(synced.gyroscopeMeasurement),
                        sample.timestampNs
                    )
                    if (!checker.due(sample.timestampNs) ||
                        !processor.getPositionCovariance(covariance, PositionFrame.LOCAL_NED)
                    ) {
                        continue
                    }
                    processor.getNedDisplacement(estimated)
                    val position = sample.truth.positionEnu
                    delta[0] = estimated[0] - (position[1] - start[1])
                    delta[1] = estimated[1] - (position[0] - start[0])
                    delta[2] = estimated[2] + (position[2] - start[2])
                    coverage.add(nees(covariance.covariance, delta) <= K_JOINT_3D * K_JOINT_3D)
                }
            }
            coverage
        }

    private fun attitudeSource(name: String): AttitudeRunnerAdapter = when (name) {
        TRUE_ATTITUDE -> AttitudeRunnerAdapter { it.truth.attitude }
        COMPLEMENTARY -> AttitudeRunner.complementary(useAccelerometer = true)
        else -> AttitudeRunner.kalmanAbsolute()
    }

    private fun attitudeTrajectory(scenario: String): Trajectory = when (scenario) {
        REST_ATTITUDE -> Trajectories.staticAt(ScenarioSupport.distinctStart(), ATTITUDE_SECONDS)
        else -> Trajectories.rotationAboutBodyAxis(
            doubleArrayOf(0.0, 0.0, 1.0), ROTATION_RATE_RAD_S, ScenarioSupport.distinctStart(),
            ATTITUDE_SECONDS
        )
    }

    private fun poseTrajectory(scenario: String): Trajectory = when (scenario) {
        REST_POSE -> Trajectories.staticFlat(REST_SECONDS)
        else -> Trajectories.moveAndStop(
            MOVE_DISTANCE, MOVE_SECONDS, MOVE_REST_SECONDS, MOVE_TOTAL_SECONDS,
            orientation = Trajectories.staticAt(ScenarioSupport.distinctStart(), MOVE_TOTAL_SECONDS)
        )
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
        // inverse = adj / det, adj = cofactor transposed
        val x = c00 * e[0] + c10 * e[1] + c20 * e[2]
        val y = c01 * e[0] + c11 * e[1] + c21 * e[2]
        val z = c02 * e[0] + c12 * e[1] + c22 * e[2]
        return (e[0] * x + e[1] * y + e[2] * z) / det
    }

    private fun wrap(angle: Double): Double {
        var a = angle
        while (a > Math.PI) a -= 2.0 * Math.PI
        while (a <= -Math.PI) a += 2.0 * Math.PI
        return a
    }

    /**
     * Selects the samples to check: one every [CHECK_PERIOD_S] after [WARM_UP_S].
     */
    private class Checker(private val startNs: Long) {
        private var next = (WARM_UP_S * 1e9).toLong()

        fun due(timestampNs: Long): Boolean {
            val t = timestampNs - startNs
            if (t < next) {
                return false
            }
            next = t + (CHECK_PERIOD_S * 1e9).toLong()
            return true
        }
    }

    /**
     * Count of checked samples whose error was inside the region.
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

    private class AttitudeStats {
        val roll = Coverage()
        val pitch = Coverage()
        val yaw = Coverage()
        val nees = Coverage()
    }

    private companion object {
        const val REST_ATTITUDE = "rest 30 s"
        const val ROTATION_ATTITUDE = "slow rotation 30 s"
        const val REST_POSE = "rest 60 s"
        const val MOVE_POSE = "move 0.5 m and stop, 30 s"

        const val TRUE_ATTITUDE = "trueAttitude"
        const val KALMAN = "kalmanAbsolute"
        const val COMPLEMENTARY = "complementary"
        val POSE_SOURCES = listOf(TRUE_ATTITUDE, KALMAN, COMPLEMENTARY)

        /** Minimum share of samples inside the region (nominal 95%). */
        const val MIN_COVERAGE = 0.80

        /** Number of runs with different noise per case. */
        const val RUNS = 20
        val SEEDS = (1L..RUNS.toLong()).toList()

        /** Seconds before the first check. */
        const val WARM_UP_S = 10.0

        /** Seconds between two checks. */
        const val CHECK_PERIOD_S = 0.5

        const val ATTITUDE_SECONDS = 30.0
        const val REST_SECONDS = 60.0
        const val ROTATION_RATE_RAD_S = 0.0349066 // 2 °/s
        const val MOVE_DISTANCE = 0.5
        const val MOVE_SECONDS = 1.5
        const val MOVE_REST_SECONDS = 2.0
        const val MOVE_TOTAL_SECONDS = 30.0

        val K_AXIS = ConfidenceFactor.perAxis(ConfidenceFactor.DEFAULT_CONFIDENCE)
        val K_JOINT_3D = ConfidenceFactor.joint(ConfidenceFactor.DEFAULT_CONFIDENCE, 3)

        val ERRORS = ImuErrorModel.TYPICAL_PHONE

        val ATTITUDE_CACHE = HashMap<String, AttitudeStats>()
        val POSE_CACHE = HashMap<String, Coverage>()
    }
}
