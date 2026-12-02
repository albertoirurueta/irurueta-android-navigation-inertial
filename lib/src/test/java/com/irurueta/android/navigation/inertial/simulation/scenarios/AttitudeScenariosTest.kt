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

import com.irurueta.android.navigation.inertial.simulation.AttitudeRunResult
import com.irurueta.android.navigation.inertial.simulation.AttitudeRunner
import com.irurueta.android.navigation.inertial.simulation.AttitudeRunnerAdapter
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.Trajectories
import com.irurueta.android.navigation.inertial.simulation.Trajectory
import com.irurueta.android.navigation.inertial.processors.attitude.ComplementaryAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.attitude.RelativeGyroscopeAttitudeProcessor
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner

/**
 * Standard ground-truth scenarios for attitude processors, each run at 50, 200 and 500 Hz.
 *
 * Streams are synthesised from an analytic trajectory (see [SensorStreamSimulator]) without
 * sensor errors unless stated, fed to the processors through [AttitudeRunner] and compared with
 * the truth. Each run prints a `SCENARIO|...` metrics line (attitude error RMSE and maximum,
 * noise at rest).
 *
 * Tolerances are derived from the scenario:
 * - Gyroscope-only integration of noise-free data must be exact (error below 0.01°).
 * - Processors that use the accelerometer/gravity, and for which the scenario is valid, must stay
 *   below 1° (static, translation) or 2° (hand tremor). The magnetic field of the simulator is not
 *   the one of the processor's world magnetic model, which accounts for the 0.94° heading offset
 *   of the fused processors at rest, hence the tolerance.
 * - With a gyroscope bias, the error of the gyro-only processor grows no faster than the bias
 *   integrates: `error <= |b| t`.
 *
 * Cases known to be wrong in the current code are listed here and are NOT asserted (nor is the
 * buggy value asserted as correct); they appear in the printed table only:
 * - `RelativeGyroscopeAttitudeProcessor` under hand tremor shows 0.4°-1.7° of error with
 *   noise-free data, not understood yet; left for the follow-up issues.
 * - `ComplementaryAttitudeProcessor` (which replaced the removed fused processors) runs every scenario in
 *   both modes below 2° (see `ComplementaryScenariosTest` for the per-item scenarios of issue #14).
 * - Position and velocity are covered by `PoseScenariosTest` (issues #16 and #17).
 */
@RunWith(RobolectricTestRunner::class)
class AttitudeScenariosTest {
    private val axes = mapOf(
        "x" to doubleArrayOf(1.0, 0.0, 0.0),
        "y" to doubleArrayOf(0.0, 1.0, 0.0),
        "z" to doubleArrayOf(0.0, 0.0, 1.0)
    )

    @Test
    fun staticFlat_allProcessorsTrackTruth() {
        checkNonRotating("staticFlat", Trajectories.staticFlat(5.0))
    }

    @Test
    fun staticUprightPortrait_validProcessorsTrackTruth() {
        checkNonRotating("staticUpright", Trajectories.staticUprightPortrait(5.0))
    }

    @Test
    fun staticYaw90_allProcessorsTrackTruth() {
        checkNonRotating("staticYaw90", Trajectories.staticYaw(90.0, 5.0))
    }

    @Test
    fun rotationAboutEachBodyAxis_gyroscopeIntegrationIsExactAndKalmanTracks() {
        for ((name, axis) in axes) {
            val trajectory = Trajectories.rotationAboutBodyAxis(
                axis, 1.0, ScenarioSupport.distinctStart(), 3.0
            )
            val scenario = "rotation-$name"
            for (rate in ScenarioSupport.RATES_HZ) {
                assertBelow(
                    scenario, "relativeGyroscope", rate,
                    run(
                        scenario, trajectory, rate, "relativeGyroscope",
                        AttitudeRunner.relativeGyroscope()
                    ),
                    0.01
                )
                assertKalmanBelow(scenario, trajectory, rate, 1.0, absoluteOnly = true)
            }
        }
    }

    /**
     * Regression test (issue #15): with the magnetometer disabled the heading of the Kalman filter
     * drifted while the device tilted (yaw error up to 174 degrees at 50 Hz, 7 degrees at 200 Hz
     * and 3 degrees at 500 Hz in a 3 s rotation without sensor errors). The cause was the default
     * quaternion step integrator (inexact third order term) and the accelerometer update using
     * the unobservable heading to explain small residuals. Without sensor errors the filter must
     * track like exact gyroscope integration.
     */
    @Test
    fun rotationAboutEachBodyAxis_kalmanRelativeTracks() {
        for ((name, axis) in axes) {
            val trajectory = Trajectories.rotationAboutBodyAxis(
                axis, 1.0, ScenarioSupport.distinctStart(), 3.0
            )
            for (rate in ScenarioSupport.RATES_HZ) {
                assertBelow(
                    "rotation-$name", "kalmanRelative", rate,
                    run(
                        "rotation-$name", trajectory, rate, "kalmanRelative",
                        AttitudeRunner.kalmanRelative()
                    ),
                    1.0
                )
            }
        }
    }

    @Test
    fun gyroscopeBias_relativeGyroscopeErrorGrowsNoFasterThanBiasIntegrates() {
        val bias = doubleArrayOf(0.002, -0.001, 0.0015)
        val biasNorm = Math.sqrt(bias.sumOf { it * it })
        val duration = 10.0
        val errors = ImuErrorModel(gyroscopeBias = bias)
        val trajectory = Trajectories.staticAt(ScenarioSupport.distinctStart(), duration)
        for (rate in ScenarioSupport.RATES_HZ) {
            val result = run(
                "gyroBias", trajectory, rate, "relativeGyroscope",
                AttitudeRunner.relativeGyroscope(), errors
            )
            val bound = biasNorm * duration * 1.05 + Math.toRadians(0.05)
            assertTrue(
                "gyroBias $rate Hz: error ${result.max()} rad > bound $bound rad",
                result.max() <= bound
            )
            // and the bias is actually visible (the harness measures it)
            assertTrue(result.max() > 0.5 * biasNorm * duration)
        }
    }

    @Test
    fun slowTranslationAndReturn_attitudeIsConstant() {
        checkNonRotating(
            "translation", Trajectories.slowTranslationAndReturn(1.0, 4.0), checkKalman = false
        )
    }

    /**
     * Slow translation (peak acceleration 1.23 m/s^2, 0.25 Hz) with a constant attitude.
     *
     * The accelerometer is the only reference of the tilt and a slow, horizontal acceleration
     * cannot be told apart from a tilt by it (the norm of the specific force changes by only
     * 0.08 m/s^2): the apparent gravity direction deviates up to `asin(a / g)` (7.2 degrees) from
     * the true one, and a filter that trusts the accelerometer fully reaches twice that.
     *
     * Relative mode: the runner aligns the first estimate with the truth, so the error is how
     * much the filter lets the apparent tilt pull the attitude. Measured 0.95, 1.04 and 1.06
     * degrees at 50, 200 and 500 Hz, the same at every rate because the measurement covariance is
     * scaled with the sample rate (before that it was 1.7 to 7.9 degrees, growing with the rate).
     *
     * Absolute mode: the estimate is not aligned, so the error is dominated by the leveling of
     * the first sample, which already carries the peak acceleration (it passes the initialisation
     * gate because the norm barely changes). Measured 12.62 degrees at every rate, constant
     * during the run: the filter does not make the initial error worse, and corrects it slowly
     * because it distrusts the accelerometer while the acceleration lasts.
     */
    @Test
    fun slowTranslationAndReturn_kalmanAttitudeIsConstant() {
        val trajectory = Trajectories.slowTranslationAndReturn(1.0, 4.0)
        for (rate in ScenarioSupport.RATES_HZ) {
            assertBelow(
                "translation", "kalmanRelative", rate,
                run("translation", trajectory, rate, "kalmanRelative", AttitudeRunner.kalmanRelative()),
                KALMAN_RELATIVE_TRANSLATION_LIMIT_DEG
            )
            assertBelow(
                "translation", "kalmanAbsolute", rate,
                run("translation", trajectory, rate, "kalmanAbsolute", AttitudeRunner.kalmanAbsolute()),
                KALMAN_ABSOLUTE_TRANSLATION_LIMIT_DEG
            )
        }
    }

    @Test
    fun handHeldTremor_validProcessorsStayCloseToTruth() {
        val trajectory = Trajectories.handHeldTremor(1, 0.02, 8.0, duration = 5.0)
        val referenceMaxDeg = ArrayList<Double>()
        for (rate in ScenarioSupport.RATES_HZ) {
            // the processor multiplies the increment on the right (issue #14, point 2), so it
            // must stay close to the right-multiplied reference integrator at every rate
            val reference = run(
                "tremor", trajectory, rate, "referenceGyroscope",
                ScenarioSupport.referenceGyroscopeIntegrator()
            )
            val limitDeg = 1.2 * Math.toDegrees(reference.max())
            for (stepType in RelativeGyroscopeAttitudeProcessor.StepType.values()) {
                val name = "relativeGyroscope$stepType"
                val result = run(
                    "tremor", trajectory, rate, name,
                    AttitudeRunner.relativeGyroscope(
                        RelativeGyroscopeAttitudeProcessor(stepType = stepType)
                    )
                )
                val maxDeg = Math.toDegrees(result.max())
                assertTrue(
                    "$name $rate Hz: max error $maxDeg deg > $limitDeg deg", maxDeg <= limitDeg
                )
            }
            referenceMaxDeg.add(Math.toDegrees(reference.max()))
            run(
                "tremor", trajectory, rate, "leftMultipliedGyroscope",
                ScenarioSupport.referenceGyroscopeIntegrator(incrementOnLeft = true)
            )
        }
        // the reference only has the half-sample delay of using the rate at the end of each
        // interval, so its error is proportional to the sampling period
        assertTrue("reference integrator: $referenceMaxDeg", referenceMaxDeg[2] < 0.25)
        assertTrue(
            "reference integrator error is not proportional to the period: $referenceMaxDeg",
            referenceMaxDeg[0] / referenceMaxDeg[2] > 5.0
        )
        assertTrue(
            "reference integrator does not improve with rate: $referenceMaxDeg",
            referenceMaxDeg[2] < referenceMaxDeg[1] && referenceMaxDeg[1] < referenceMaxDeg[0]
        )
    }

    /**
     * Regression test (issue #15): under hand tremor, noise-free, the Kalman filter showed 3-8
     * degrees of error with the magnetometer and up to 100 degrees without it (same causes as
     * [rotationAboutEachBodyAxis_kalmanRelativeTracks]).
     */
    @Test
    fun handHeldTremor_kalmanStaysCloseToTruth() {
        val trajectory = Trajectories.handHeldTremor(1, 0.02, 8.0, duration = 5.0)
        for (rate in ScenarioSupport.RATES_HZ) {
            assertKalmanBelow("tremor", trajectory, rate, 1.0)
        }
    }

    /**
     * A field with an east component (declination) shows up as a constant heading offset in the
     * fused processors, which run without declination correction by default. This proves the
     * harness measures heading against true north; the other scenarios use a zero declination
     * field so this offset does not use up their tolerances.
     */
    @Test
    fun declination_complementaryHeadingOffsetEqualsDeclination() {
        val field = doubleArrayOf(-0.4, 24.5, -36.0)
        val declinationDeg = Math.toDegrees(Math.atan2(0.4, 24.5))
        for (rate in ScenarioSupport.RATES_HZ) {
            val samples = SensorStreamSimulator.simulate(
                Trajectories.staticFlat(5.0), rate, magneticFieldEnuMicroTesla = field
            )
            val result = AttitudeRunner.run(samples, AttitudeRunner.complementary(ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING))
            ScenarioSupport.report("declination", rate, "complementary", result)
            val finalDeg = Math.toDegrees(result.errorsRad.last())
            assertTrue(
                "declination $rate Hz: error $finalDeg deg, expected $declinationDeg deg",
                Math.abs(finalDeg - declinationDeg) < 0.05
            )
        }
    }

    /**
     * The gravity sensor reading inherits the accelerometer errors, so an accelerometer bias must
     * tilt the fused estimate: the fixture does not hand the true leveling to the processors.
     *
     * A bias `b` on a horizontal axis tilts the estimated vertical by `atan(b / g)`. The tilted
     * leveling also projects part of the vertical field onto the horizontal plane, which adds a
     * heading error of `tilt · tan(I)` (`I` = field inclination), so the total error angle is
     * about `tilt / cos(I)`.
     */
    @Test
    fun accelerometerBias_reachesComplementaryLeveling() {
        val bias = 0.2
        val field = SensorStreamSimulator.defaultField()
        val inclination = Math.atan2(-field[2], field[1])
        val expectedTiltDeg =
            Math.toDegrees(Math.atan2(bias, SensorStreamSimulator.GRAVITY)) / Math.cos(inclination)
        val errors = ImuErrorModel(accelerometerBias = doubleArrayOf(bias, 0.0, 0.0))
        for (rate in ScenarioSupport.RATES_HZ) {
            for ((name, adapter) in listOf(
                "complementary" to AttitudeRunner.complementary(
                    ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING
                )
            )) {
                val result = run(
                    "accelerometerBias", Trajectories.staticFlat(5.0), rate, name, adapter, errors
                )
                val finalDeg = Math.toDegrees(result.errorsRad.last())
                assertTrue(
                    "accelerometerBias $name $rate Hz: error $finalDeg deg, " +
                            "expected about $expectedTiltDeg deg",
                    Math.abs(finalDeg - expectedTiltDeg) < 0.3
                )
            }
        }
    }

    /**
     * Static and tremor scenarios with [ImuErrorModel.TYPICAL_PHONE], so noise at rest and
     * convergence time are measured on realistic input instead of ideal sensors.
     *
     * The bounds are those of the error model, not of a tuned algorithm: the magnetometer bias
     * (up to 1.5 µT on a 24.5 µT horizontal field) alone gives about 3.5° of heading error in
     * the fused processors, which no processor can remove without calibration, and the gyroscope
     * bias makes the relative estimate drift by about 0.15°/s.
     */
    @Test
    fun typicalPhoneErrors_staticAndTremor_reportNoiseAndConvergence() {
        val trajectories = mapOf(
            "typicalStatic" to Trajectories.staticFlat(10.0),
            "typicalTremor" to Trajectories.handHeldTremor(1, 0.02, 8.0, duration = 10.0)
        )
        for ((scenario, trajectory) in trajectories) {
            for (rate in ScenarioSupport.RATES_HZ) {
                for ((name, adapter) in listOf(
                    "kalmanRelative" to AttitudeRunner.kalmanRelative(),
                    "kalmanAbsolute" to AttitudeRunner.kalmanAbsolute(),
                    "complementary" to AttitudeRunner.complementary(
                        ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING
                    )
                )) {
                    val result =
                        run(scenario, trajectory, rate, name, adapter, ImuErrorModel.TYPICAL_PHONE)
                    val limitDeg = when (name) {
                        "kalmanAbsolute" -> KALMAN_TYPICAL_LIMIT_DEG
                        "kalmanRelative" -> KALMAN_RELATIVE_TYPICAL_LIMIT_DEG
                        else -> 6.0
                    }
                    assertBelow(scenario, name, rate, result, limitDeg)
                    val noiseDeg = Math.toDegrees(result.restNoise())
                    assertTrue(
                        "$scenario $name $rate Hz: noise $noiseDeg deg >= 1.0 deg",
                        noiseDeg < 1.0
                    )
                }
            }
        }
    }

    @Test
    fun complementary_staticFlat_tracksTruth() {
        checkComplementary("staticFlat", Trajectories.staticFlat(5.0))
    }

    @Test
    fun complementary_staticUprightPortrait_tracksTruth() {
        checkComplementary("staticUpright", Trajectories.staticUprightPortrait(5.0))
    }

    @Test
    fun complementary_staticYaw90_tracksTruth() {
        checkComplementary("staticYaw90", Trajectories.staticYaw(90.0, 5.0))
    }

    @Test
    fun complementary_translation_tracksTruth() {
        checkComplementary("translation", Trajectories.slowTranslationAndReturn(1.0, 4.0))
    }

    @Test
    fun complementary_rotationAboutEachBodyAxis_tracksTruth() {
        for ((name, axis) in axes) {
            checkComplementary(
                "rotation-$name",
                Trajectories.rotationAboutBodyAxis(axis, 1.0, ScenarioSupport.distinctStart(), 3.0)
            )
        }
    }

    @Test
    fun complementary_handHeldTremor_tracksTruth() {
        checkComplementary(
            "tremor", Trajectories.handHeldTremor(1, 0.02, 8.0, duration = 5.0)
        )
    }

    private fun run(
        scenario: String,
        trajectory: Trajectory,
        rateHz: Int,
        processor: String,
        adapter: AttitudeRunnerAdapter,
        errors: ImuErrorModel = ImuErrorModel.NONE
    ): AttitudeRunResult {
        val samples = SensorStreamSimulator.simulate(trajectory, rateHz, errors)
        val result = AttitudeRunner.run(samples, adapter)
        ScenarioSupport.report(scenario, rateHz, processor, result)
        assertTrue("$scenario $processor $rateHz Hz produced no estimate", result.size > 0)
        return result
    }

    private fun assertBelow(
        scenario: String,
        processor: String,
        rateHz: Int,
        result: AttitudeRunResult,
        thresholdDeg: Double
    ) {
        val maxDeg = Math.toDegrees(result.max())
        assertTrue(
            "$scenario $processor $rateHz Hz: max error $maxDeg deg >= $thresholdDeg deg",
            maxDeg < thresholdDeg
        )
    }

    /**
     * Runs the processors that are valid for a scenario in which the device does not rotate
     * (static, translation): all of them must track the constant attitude.
     */
    private fun checkNonRotating(
        scenario: String,
        trajectory: Trajectory,
        checkKalman: Boolean = true
    ) {
        for (rate in ScenarioSupport.RATES_HZ) {
            assertBelow(
                scenario, "relativeGyroscope", rate,
                run(scenario, trajectory, rate, "relativeGyroscope", AttitudeRunner.relativeGyroscope()),
                0.01
            )
            if (checkKalman) {
                assertKalmanBelow(scenario, trajectory, rate, 1.0)
            }
        }
    }

    /**
     * Runs the error-state Kalman processor with the magnetometer disabled (relative attitude,
     * aligned to the truth at the first estimate) and enabled (absolute attitude) and asserts that
     * both stay below the limit.
     */
    private fun assertKalmanBelow(
        scenario: String,
        trajectory: Trajectory,
        rate: Int,
        limitDeg: Double,
        absoluteOnly: Boolean = false
    ) {
        if (!absoluteOnly) {
            assertBelow(
                scenario, "kalmanRelative", rate,
                run(scenario, trajectory, rate, "kalmanRelative", AttitudeRunner.kalmanRelative()),
                limitDeg
            )
        }
        assertBelow(
            scenario, "kalmanAbsolute", rate,
            run(scenario, trajectory, rate, "kalmanAbsolute", AttitudeRunner.kalmanAbsolute()),
            limitDeg
        )
    }

    /**
     * Acceptance scenarios of [ComplementaryAttitudeProcessor] (issue #14): one default tuning,
     * both modes, every standard scenario at 50, 200 and 500 Hz, final and maximum attitude error
     * below [COMPLEMENTARY_LIMIT_DEG]. In tilt-only mode the heading is arbitrary, so the adapter
     * aligns it with the truth at the first estimate.
     */
    private fun checkComplementary(scenario: String, trajectory: Trajectory) {
        for (mode in ComplementaryAttitudeProcessor.Mode.values()) {
            for (rate in ScenarioSupport.RATES_HZ) {
                val name = "complementary$mode"
                val result = run(
                    scenario, trajectory, rate, name, AttitudeRunner.complementary(mode)
                )
                assertBelow(scenario, name, rate, result, COMPLEMENTARY_LIMIT_DEG)
                val finalDeg = Math.toDegrees(result.errorsRad.last())
                assertTrue(
                    "$scenario $name $rate Hz: final error $finalDeg deg",
                    finalDeg < COMPLEMENTARY_LIMIT_DEG
                )
            }
        }
    }

    private companion object {
        /**
         * Acceptance limit of the complementary filter in degrees.
         */
        const val COMPLEMENTARY_LIMIT_DEG = 2.0

        /**
         * Maximum attitude error in degrees of the absolute Kalman filter with
         * [ImuErrorModel.TYPICAL_PHONE]; dominated by the magnetometer bias, as for the
         * complementary filter, plus the transient of the hand tremor.
         */
        const val KALMAN_TYPICAL_LIMIT_DEG = 6.0

        /**
         * Maximum attitude error in degrees of the relative Kalman filter (no magnetometer) with
         * [ImuErrorModel.TYPICAL_PHONE] over 10 s, aligned with the truth at the first estimate:
         * it is dominated by the heading drift of the unobservable gyroscope bias about gravity
         * (0.0015 rad/s of the error model, 0.09 degrees per second, 0.86 degrees in 10 s). The
         * device lying flat showed 61-68 degrees before the fix.
         */
        const val KALMAN_RELATIVE_TYPICAL_LIMIT_DEG = 1.5

        /**
         * Maximum attitude error in degrees of the relative Kalman filter during the slow
         * translation, at any rate: measured 0.95 to 1.06 degrees, plus a 40% margin.
         */
        const val KALMAN_RELATIVE_TRANSLATION_LIMIT_DEG = 1.5

        /**
         * Maximum attitude error in degrees of the absolute Kalman filter during the slow
         * translation, at any rate: measured 12.62 degrees (leveling of the first sample), plus
         * a 5% margin. It is below the 14.5 degrees of a filter that trusts the accelerometer.
         */
        const val KALMAN_ABSOLUTE_TRANSLATION_LIMIT_DEG = 13.3
    }
}
