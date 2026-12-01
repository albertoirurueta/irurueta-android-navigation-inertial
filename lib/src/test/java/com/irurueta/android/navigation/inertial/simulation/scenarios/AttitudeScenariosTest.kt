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
        trajectory: Trajectory
    ) {
        for (rate in ScenarioSupport.RATES_HZ) {
            assertBelow(
                scenario, "relativeGyroscope", rate,
                run(scenario, trajectory, rate, "relativeGyroscope", AttitudeRunner.relativeGyroscope()),
                0.01
            )
            assertBelow(
                scenario, "kalmanRelative", rate,
                run(scenario, trajectory, rate, "kalmanRelative", AttitudeRunner.kalmanRelative()),
                1.0
            )
        }
    }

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
                assertBelow(
                    scenario, "kalmanRelative", rate,
                    run(scenario, trajectory, rate, "kalmanRelative", AttitudeRunner.kalmanRelative()),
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
            "translation", Trajectories.slowTranslationAndReturn(1.0, 4.0)
        )
    }

    @Test
    fun handHeldTremor_validProcessorsStayCloseToTruth() {
        val trajectory = Trajectories.handHeldTremor(1, 0.02, 8.0, duration = 5.0)
        val referenceMaxDeg = ArrayList<Double>()
        for (rate in ScenarioSupport.RATES_HZ) {
            assertBelow(
                "tremor", "kalmanRelative", rate,
                run("tremor", trajectory, rate, "kalmanRelative", AttitudeRunner.kalmanRelative()),
                1.0
            )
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
                    "complementary" to AttitudeRunner.complementary(
                        ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING
                    )
                )) {
                    val result =
                        run(scenario, trajectory, rate, name, adapter, ImuErrorModel.TYPICAL_PHONE)
                    assertBelow(scenario, name, rate, result, if (name == "kalmanRelative") 3.0 else 6.0)
                    val noiseDeg = Math.toDegrees(result.restNoise())
                    assertTrue("$scenario $name $rate Hz: noise $noiseDeg deg", noiseDeg < 1.0)
                }
            }
        }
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

    private companion object {
        /**
         * Acceptance limit of the complementary filter in degrees.
         */
        const val COMPLEMENTARY_LIMIT_DEG = 2.0
    }
}
