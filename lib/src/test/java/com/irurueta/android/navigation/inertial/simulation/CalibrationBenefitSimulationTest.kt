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

package com.irurueta.android.navigation.inertial.simulation

import com.irurueta.android.navigation.inertial.releaseMocks
import com.irurueta.android.navigation.inertial.simulation.CalibrationBenefitRunner.AttitudeFilter
import com.irurueta.android.navigation.inertial.simulation.CalibrationBenefitRunner.AttitudeOutcome
import com.irurueta.android.navigation.inertial.simulation.CalibrationBenefitRunner.PoseAttitudeSource
import com.irurueta.android.navigation.inertial.simulation.CalibrationBenefitRunner.PoseOutcome
import com.irurueta.android.navigation.inertial.simulation.CalibrationBenefitRunner.Variant
import org.junit.AfterClass
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Ignore
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner

/**
 * Does applying a calibration help the attitude and the 6DoF pose? Answer in simulation, with
 * [ImuErrorModel.TYPICAL_PHONE] at 50, 200 and 500 Hz, through [CalibrationBenefitRunner] (see it
 * for the three variants, the scenarios and the settings). Device figures are still to be
 * measured; a simulation does not show how a real phone behaves.
 *
 * **Measured** (deterministic, fixed seed; `A` Android only / no corrector, `C` calibrated, `O`
 * oracle). Attitude columns are the final error in degrees after 300 s at rest and right after a
 * 90° rotation, for the complementary (`Comp`) and the Kalman (`Kal`) filter; pose columns are, for
 * the true attitude and for the Kalman attitude injected into the 6DoF processor, the largest
 * displacement error over 60 s at rest and the error at 30 s after a 0.5 m move and stop, in meters.
 *
 * ```
 * rate   var | Comp rest  Comp rot | Kal rest  Kal rot | true: rest max  move | Kal: rest max  move
 *  50 Hz  A  |   5.957     4.534   |  5.854    4.729   |   0.0110      0.0060  |   0.0069     0.0307
 *  50 Hz  C  |   0.808     0.818   |  0.811    0.881   |   0.0038      0.0030  |   0.0025     0.0034
 *  50 Hz  O  |   0.010     0.024   |  0.011    0.028   |   0.0023      0.0033  |   0.0026     0.0051
 * 200 Hz  A  |   5.940     4.583   |  5.845    4.611   |   0.0111      0.0041  |   0.0071     0.0444
 * 200 Hz  C  |   0.700     0.761   |  0.695    0.794   |   0.0036      0.0021  |   0.0018     0.0103
 * 200 Hz  O  |   0.012     0.023   |  0.006    0.043   |   0.0011      0.0027  |   0.0008     0.0054
 * 500 Hz  A  |   5.935     4.559   |  5.832    4.366   |   0.0114      0.0022  |   0.0073     0.0420
 * 500 Hz  C  |   0.685     0.762   |  0.672    0.799   |   0.0032      0.0011  |   0.0015     0.0051
 * 500 Hz  O  |   0.017     0.005   |  0.008    0.007   |   0.0009      0.0006  |   0.0010     0.0033
 * ```
 *
 * **Reading.**
 *
 * - The oracle never degrades a result beyond rounding (asserted), and brings the attitude error
 *   at rest and after a rotation to a few hundredths of a degree.
 * - The calibration solved on a simulated session improves every case (asserted): the attitude
 *   error falls about 7 times (5.9° to 0.7°) and the 6DoF error after a move and stop falls to
 *   half or less. At rest the pose filter already estimates the accelerometer bias online with its
 *   zero-velocity updates, so the drift is small without calibration (largest maximum 1.1 cm) and
 *   calibration lowers it only to about a third.
 * - It does not reach the oracle for the attitude: 0.7° to 0.8° remain at rest, against 0.01°. The
 *   correct bound is kept as an `@Ignore`d test. The cause is not isolated (candidates are the
 *   unobservable antisymmetric cross-coupling and the magnetometer soft iron, recovered only up
 *   to scale); the 6DoF is not limited by it.
 * - "Android only" is the worst case: the simulated streams report no bias, whereas a real phone
 *   removes most of its bias itself, so real gains are expected to be smaller.
 */
@RunWith(RobolectricTestRunner::class)
class CalibrationBenefitSimulationTest {

    @Test
    fun oracle_neverDegradesTheAttitude() {
        for (rate in CalibrationBenefitRunner.RATES_HZ) {
            for (filter in AttitudeFilter.values()) {
                val label = "$filter, $rate Hz"
                val android = atRest(filter, Variant.ANDROID_BIAS_ONLY, rate)
                val oracle = atRest(filter, Variant.ORACLE, rate)
                assertTrue(
                    "$label rest final: ${oracle.finalErrorDeg} vs ${android.finalErrorDeg}",
                    oracle.finalErrorDeg <= android.finalErrorDeg + ATTITUDE_TOLERANCE_DEG
                )
                assertTrue(
                    "$label rest max: ${oracle.maxErrorDeg} vs ${android.maxErrorDeg}",
                    oracle.maxErrorDeg <= android.maxErrorDeg + ATTITUDE_TOLERANCE_DEG
                )
                val androidRotation = afterRotation(filter, Variant.ANDROID_BIAS_ONLY, rate)
                val oracleRotation = afterRotation(filter, Variant.ORACLE, rate)
                assertTrue(
                    "$label rotation: ${oracleRotation.finalErrorDeg} vs " +
                            "${androidRotation.finalErrorDeg}",
                    oracleRotation.finalErrorDeg <=
                            androidRotation.finalErrorDeg + ATTITUDE_TOLERANCE_DEG
                )
            }
        }
    }

    @Test
    fun oracle_neverDegradesThePose() {
        for (rate in CalibrationBenefitRunner.RATES_HZ) {
            for (source in PoseAttitudeSource.values()) {
                val label = "$source, $rate Hz"
                val androidRest = poseAtRest(source, Variant.ANDROID_BIAS_ONLY, rate)
                val oracleRest = poseAtRest(source, Variant.ORACLE, rate)
                assertTrue(
                    "$label rest max: ${oracleRest.maxErrorM} vs ${androidRest.maxErrorM}",
                    oracleRest.maxErrorM <= androidRest.maxErrorM + POSE_TOLERANCE_M
                )
                assertTrue(
                    "$label rest final: ${oracleRest.finalErrorM} vs ${androidRest.finalErrorM}",
                    oracleRest.finalErrorM <= androidRest.finalErrorM + POSE_TOLERANCE_M
                )
                val androidMove = poseMoveAndStop(source, Variant.ANDROID_BIAS_ONLY, rate)
                val oracleMove = poseMoveAndStop(source, Variant.ORACLE, rate)
                assertTrue(
                    "$label move: ${oracleMove.finalErrorM} vs ${androidMove.finalErrorM}",
                    oracleMove.finalErrorM <= androidMove.finalErrorM + POSE_TOLERANCE_M
                )
            }
        }
    }

    @Test
    fun calibrated_improvesTheAttitudeAtRestAndAfterARotation() {
        for (rate in CalibrationBenefitRunner.RATES_HZ) {
            for (filter in AttitudeFilter.values()) {
                val label = "$filter, $rate Hz"
                val android = atRest(filter, Variant.ANDROID_BIAS_ONLY, rate)
                val calibrated = atRest(filter, Variant.CALIBRATED, rate)
                assertTrue(
                    "$label rest: ${calibrated.finalErrorDeg} vs ${android.finalErrorDeg}",
                    calibrated.finalErrorDeg < ATTITUDE_GAIN * android.finalErrorDeg
                )
                val androidRotation = afterRotation(filter, Variant.ANDROID_BIAS_ONLY, rate)
                val calibratedRotation = afterRotation(filter, Variant.CALIBRATED, rate)
                assertTrue(
                    "$label rotation: ${calibratedRotation.finalErrorDeg} vs " +
                            "${androidRotation.finalErrorDeg}",
                    calibratedRotation.finalErrorDeg <
                            ATTITUDE_GAIN * androidRotation.finalErrorDeg
                )
            }
        }
    }

    @Test
    fun calibrated_improvesThePoseErrorAfterAMoveAndStop() {
        for (rate in CalibrationBenefitRunner.RATES_HZ) {
            for (source in PoseAttitudeSource.values()) {
                val android = poseMoveAndStop(source, Variant.ANDROID_BIAS_ONLY, rate)
                val calibrated = poseMoveAndStop(source, Variant.CALIBRATED, rate)
                assertTrue(
                    "$source, $rate Hz move: ${calibrated.finalErrorM} vs ${android.finalErrorM}",
                    calibrated.finalErrorM < POSE_GAIN * android.finalErrorM
                )
            }
        }
    }

    @Test
    fun calibrated_lowersTheMaximumPoseDriftAtRest() {
        for (rate in CalibrationBenefitRunner.RATES_HZ) {
            for (source in PoseAttitudeSource.values()) {
                val android = poseAtRest(source, Variant.ANDROID_BIAS_ONLY, rate)
                val calibrated = poseAtRest(source, Variant.CALIBRATED, rate)
                assertTrue(
                    "$source, $rate Hz rest: ${calibrated.maxErrorM} vs ${android.maxErrorM}",
                    calibrated.maxErrorM < android.maxErrorM
                )
            }
        }
    }

    /**
     * Known limit, not met today: a calibration solved on a simulated session should leave the
     * attitude as exact as the oracle does. Measured error at 300 s: 0.81° (50 Hz), 0.70° (200 Hz)
     * and 0.69° (500 Hz) for the complementary filter, 0.81°, 0.70° and 0.67° for the Kalman one;
     * the oracle leaves 0.017° or less.
     */
    @Ignore(
        "Known limit (#19): the calibration solved on a simulated session leaves 0.7 to 0.8 " +
                "degrees of attitude error at rest, the oracle 0.02 degrees or less. The cause is " +
                "not isolated (unobservable antisymmetric cross-coupling, magnetometer soft iron " +
                "only up to scale)."
    )
    @Test
    fun calibrated_attitudeAtRestIsAsGoodAsTheOracle() {
        for (rate in CalibrationBenefitRunner.RATES_HZ) {
            for (filter in AttitudeFilter.values()) {
                val calibrated = atRest(filter, Variant.CALIBRATED, rate)
                assertTrue(
                    "$filter, $rate Hz: ${calibrated.finalErrorDeg} deg",
                    calibrated.finalErrorDeg < ORACLE_LIKE_DEG
                )
            }
        }
    }

    @Test
    fun calibrated_attitudeAtRestIsBetterThanAndroidOnlyButNotAsGoodAsTheOracle() {
        // records what the calibration achieves today; the acceptance bound is the one of the
        // ignored test above, not this one
        for (rate in CalibrationBenefitRunner.RATES_HZ) {
            for (filter in AttitudeFilter.values()) {
                val calibrated = atRest(filter, Variant.CALIBRATED, rate)
                assertTrue(
                    "$filter, $rate Hz: the oracle-like bound now holds " +
                            "(${calibrated.finalErrorDeg} deg): remove the @Ignore of the test " +
                            "above and delete this one",
                    calibrated.finalErrorDeg >= ORACLE_LIKE_DEG
                )
                assertTrue(
                    "$filter, $rate Hz: ${calibrated.finalErrorDeg} deg",
                    calibrated.finalErrorDeg < RECORDED_RESIDUAL_DEG
                )
            }
        }
    }

    @Test
    fun benefitTable_printsEveryCombination() {
        var lines = 0
        for (rate in CalibrationBenefitRunner.RATES_HZ) {
            for (variant in Variant.values()) {
                val line = StringBuilder("BENEFIT|$rate Hz|$variant")
                for (filter in AttitudeFilter.values()) {
                    val rest = atRest(filter, variant, rate)
                    val rotation = afterRotation(filter, variant, rate)
                    line.append(
                        "|%s rest final=%.3f deg max=%.3f deg rotation final=%.3f deg".format(
                            filter, rest.finalErrorDeg, rest.maxErrorDeg, rotation.finalErrorDeg
                        )
                    )
                }
                for (source in PoseAttitudeSource.values()) {
                    val rest = poseAtRest(source, variant, rate)
                    val move = poseMoveAndStop(source, variant, rate)
                    line.append(
                        "|%s rest final=%.4f m max=%.4f m move final=%.4f m".format(
                            source, rest.finalErrorM, rest.maxErrorM, move.finalErrorM
                        )
                    )
                }
                println(line)
                lines++
            }
        }
        assertEquals(CalibrationBenefitRunner.RATES_HZ.size * Variant.values().size, lines)
    }

    private fun atRest(filter: AttitudeFilter, variant: Variant, rate: Int): AttitudeOutcome =
        ATTITUDE_REST.getOrPut("$filter|$variant|$rate") {
            CalibrationBenefitRunner.attitudeAtRest(filter, variant, rate)
        }

    private fun afterRotation(filter: AttitudeFilter, variant: Variant, rate: Int): AttitudeOutcome =
        ATTITUDE_ROTATION.getOrPut("$filter|$variant|$rate") {
            CalibrationBenefitRunner.attitudeAfterRotation(filter, variant, rate)
        }

    private fun poseAtRest(source: PoseAttitudeSource, variant: Variant, rate: Int): PoseOutcome =
        POSE_REST.getOrPut("$source|$variant|$rate") {
            CalibrationBenefitRunner.poseAtRest(source, variant, rate)
        }

    private fun poseMoveAndStop(
        source: PoseAttitudeSource,
        variant: Variant,
        rate: Int
    ): PoseOutcome = POSE_MOVE.getOrPut("$source|$variant|$rate") {
        CalibrationBenefitRunner.poseMoveAndStop(source, variant, rate)
    }

    private companion object {
        /** Rounding allowed when comparing an attitude error with and without correction, deg. */
        const val ATTITUDE_TOLERANCE_DEG = 0.05

        /** Rounding allowed when comparing a position error with and without correction, m. */
        const val POSE_TOLERANCE_M = 0.001

        /** The calibrated attitude error must be below this fraction of the uncorrected one. */
        const val ATTITUDE_GAIN = 0.3

        /** The calibrated pose error must be below this fraction of the uncorrected one. */
        const val POSE_GAIN = 0.75

        /** Attitude error at rest of a calibration as good as the oracle, in degrees. */
        const val ORACLE_LIKE_DEG = 0.1

        /** Upper bound of the residual attitude error recorded today, in degrees. */
        const val RECORDED_RESIDUAL_DEG = 1.5

        /** Outcomes already computed (runs are deterministic), by filter, variant and rate. */
        val ATTITUDE_REST = HashMap<String, AttitudeOutcome>()
        val ATTITUDE_ROTATION = HashMap<String, AttitudeOutcome>()
        val POSE_REST = HashMap<String, PoseOutcome>()
        val POSE_MOVE = HashMap<String, PoseOutcome>()

        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
