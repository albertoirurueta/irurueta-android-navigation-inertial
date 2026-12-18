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

import com.irurueta.android.navigation.inertial.processors.attitude.ComplementaryAttitudeProcessor
import com.irurueta.android.navigation.inertial.simulation.AttitudeRunner
import com.irurueta.android.navigation.inertial.simulation.AttitudeRunnerAdapter
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.Metrics
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.SimulatedSample
import com.irurueta.android.navigation.inertial.simulation.Trajectories
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import kotlin.math.abs

/**
 * Heading of the attitude sources without magnetometer (issue #50), at 50, 200 and 500 Hz.
 *
 * Without magnetometer the tilt stays absolute (gravity) but the heading is only the integral of
 * the gyroscope, so it drifts with the residual yaw gyroscope bias. These scenarios measure that
 * drift and compare it with the heading of the same sources with the magnetometer when it is
 * disturbed. The heading error is the signed yaw difference between the estimated and the true
 * attitude ([Metrics.headingErrorRad]). The sources without magnetometer are aligned to the true
 * heading at their first estimate (their heading is arbitrary and the pose is relative to the
 * start frame anyway); the sources with magnetometer are absolute.
 *
 * Sources: `complementaryTiltOnly` (`ComplementaryAttitudeProcessor` in `TILT_ONLY` mode),
 * `kalmanNoMagnetometer` (`KalmanAbsoluteAttitudeProcessor` with `useMagnetometer = false`),
 * and, with magnetometer, `complementaryHeading` (`TILT_AND_HEADING`) and `kalmanMagnetometer`.
 * All use the accelerometer + gyroscope(+ magnetometer) overloads, as `LocalPoseEstimator` does.
 *
 * **Heading drift** ([HEADING_DRIFT_SECONDS] s): the phone lies flat and still with the gyroscope
 * errors of [ImuErrorModel.TYPICAL_PHONE] (and its accelerometer errors; the magnetometer is not
 * used). Every run prints a `HEADING_DRIFT|...` line.
 *
 * **Magnetic disturbance** ([DISTURBANCE_SECONDS] s run): the same phone, with the
 * magnetometer errors of [ImuErrorModel.TYPICAL_PHONE] reduced to zero so the comparison is
 * about the disturbance, gets a hard-iron-like offset of [DISTURBANCE_MICRO_TESLA] µT on its x
 * axis between [DISTURBANCE_START_SECONDS] s and [DISTURBANCE_END_SECONDS] s
 * ([ImuErrorModel.magnetometerDisturbance]). The sources with magnetometer follow the disturbed
 * field; those without do not read it. Every run prints a `HEADING_DISTURBANCE|...` line.
 *
 * **Outcome** (deterministic, fixed seed). Heading drift after 60 s: 5.31 deg (50 Hz), 4.97 deg
 * (200 Hz) and 4.99 deg (500 Hz) for both sources, i.e. 0.083 to 0.089 deg/s, about the yaw
 * gyroscope bias of [ImuErrorModel.TYPICAL_PHONE] (0.0015 rad/s = 0.086 deg/s). Disturbance of
 * [DISTURBANCE_MICRO_TESLA] µT during 5 s in a 20 s run: without magnetometer the maximum heading
 * error is the drift alone, 1.71 to 1.75 deg; with it, `complementaryHeading` reaches 22.9 deg and
 * `kalmanMagnetometer` 2.24 deg (50 Hz), 2.31 deg (200 Hz) and 2.28 deg (500 Hz) since its
 * magnetometer covariance is scaled with the sample rate (it was 2.24, 4.97 and 9.28 deg before),
 * both back to 2.4 deg or less at the end. The disturbance is chosen inside the magnetometer norm gate: a
 * stronger one is better rejected by the Kalman filter, whose error at 50 Hz then falls below
 * the drift without magnetometer, since with an undisturbed magnetometer the heading error is
 * 0.32 to 0.34 deg at the end of the run (0.60 deg largest, start-up transient), the same at
 * every rate ([noDisturbance_kalmanWithMagnetometer_headingErrorStaysSmallAtAllRates]). The
 * advantage therefore depends on the magnitude: at [STRONG_DISTURBANCE_MICRO_TESLA] µT the Kalman
 * filter with magnetometer reaches 1.47 deg (50 Hz), 1.54 deg (200 Hz) and 1.51 deg (500 Hz), all
 * below the 1.71 to 1.75 deg without, recorded by
 * [strongDisturbance_kalmanWithMagnetometerBeatsWithoutAtAllRates].
 */
@RunWith(RobolectricTestRunner::class)
class NoMagnetometerScenariosTest {

    @Test
    fun headingDrift_complementaryTiltOnly_staysWithinMeasuredBound() {
        checkDrift(COMPLEMENTARY_TILT_ONLY) { complementaryTiltOnly() }
    }

    @Test
    fun headingDrift_kalmanNoMagnetometer_staysWithinMeasuredBound() {
        checkDrift(KALMAN_NO_MAGNETOMETER) { AttitudeRunner.kalmanRelative(headingOnly = true) }
    }

    @Test
    fun disturbance_complementary_headingErrorWithoutMagnetometerStaysBelowWithMagnetometer() {
        checkDisturbance(
            COMPLEMENTARY_TILT_ONLY, { complementaryTiltOnly() },
            COMPLEMENTARY_HEADING
        ) {
            AttitudeRunner.complementary(
                ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING, useAccelerometer = true
            )
        }
    }

    @Test
    fun disturbance_kalman_headingErrorWithoutMagnetometerStaysBelowWithMagnetometer() {
        checkDisturbance(
            KALMAN_NO_MAGNETOMETER, { AttitudeRunner.kalmanRelative(headingOnly = true) },
            KALMAN_MAGNETOMETER
        ) { AttitudeRunner.kalmanAbsolute() }
    }

    /**
     * The magnetometer measurement covariance is scaled with the sample rate (reference 50 Hz,
     * like the accelerometer one), so the largest heading error of the Kalman filter with
     * magnetometer under a [DISTURBANCE_MICRO_TESLA] µT disturbance is about the same at 50, 200
     * and 500 Hz: the ratio between the largest and the smallest is below
     * [RATE_INVARIANCE_MAX_RATIO]. Before the scaling the error grew with the rate (2.24, 4.97 and
     * 9.28 deg).
     */
    @Test
    fun disturbance_kalmanWithMagnetometer_headingErrorSimilarAtAllRates() {
        val maxima = DoubleArray(ScenarioSupport.RATES_HZ.size)
        for ((i, rate) in ScenarioSupport.RATES_HZ.withIndex()) {
            val samples = SensorStreamSimulator.simulate(
                Trajectories.staticFlat(DISTURBANCE_SECONDS), rate,
                disturbed(DISTURBANCE_MICRO_TESLA), seed = SEED
            )
            val errors = headingErrorsDeg(samples, AttitudeRunner.kalmanAbsolute())
            maxima[i] = errors.maxOf { abs(it) }
            println(
                "HEADING_DISTURBANCE|%d Hz|%s max=%.3f deg final=%.3f deg|rate invariance".format(
                    rate, KALMAN_MAGNETOMETER, maxima[i], errors.last()
                )
            )
            assertTrue(
                "$rate Hz: heading error ${maxima[i]} deg",
                maxima[i] < RATE_INVARIANCE_BOUND_DEG
            )
        }
        val ratio = maxima.max() / maxima.min()
        assertTrue("max/min heading error $ratio", ratio < RATE_INVARIANCE_MAX_RATIO)
    }

    /**
     * Without disturbance the heading error of the Kalman filter with magnetometer stays within
     * [UNDISTURBED_HEADING_BOUND_DEG] at every rate (the issue states 0.2 to 0.4 deg), so the
     * rate scaling of the covariance did not cost heading accuracy.
     */
    @Test
    fun noDisturbance_kalmanWithMagnetometer_headingErrorStaysSmallAtAllRates() {
        for (rate in ScenarioSupport.RATES_HZ) {
            val samples = SensorStreamSimulator.simulate(
                Trajectories.staticFlat(DISTURBANCE_SECONDS), rate, disturbed(0.0), seed = SEED
            )
            val errors = headingErrorsDeg(samples, AttitudeRunner.kalmanAbsolute())
            val max = errors.maxOf { abs(it) }
            println(
                "HEADING_UNDISTURBED|%d Hz|%s max=%.3f deg final=%.3f deg".format(
                    rate, KALMAN_MAGNETOMETER, max, errors.last()
                )
            )
            assertTrue("$rate Hz: heading error $max deg", max < UNDISTURBED_HEADING_BOUND_DEG)
            assertTrue(
                "$rate Hz: final heading error ${errors.last()} deg",
                abs(errors.last()) < UNDISTURBED_FINAL_HEADING_BOUND_DEG
            )
        }
    }

    /**
     * Under a [STRONG_DISTURBANCE_MICRO_TESLA] µT disturbance the Kalman filter with magnetometer
     * rejects more of the disturbed samples, and since its covariance is scaled with the sample
     * rate its maximum heading error is about the same at every rate and below the drift without
     * magnetometer. The complementary
     * filter with magnetometer is worse at every rate (36.6 deg).
     */
    @Test
    fun strongDisturbance_kalmanWithMagnetometerBeatsWithoutAtAllRates() {
        for (rate in ScenarioSupport.RATES_HZ) {
            val samples = SensorStreamSimulator.simulate(
                Trajectories.staticFlat(DISTURBANCE_SECONDS), rate,
                disturbed(STRONG_DISTURBANCE_MICRO_TESLA), seed = SEED
            )
            val maxWithout = headingErrorsDeg(
                samples, AttitudeRunner.kalmanRelative(headingOnly = true)
            ).maxOf { abs(it) }
            val maxKalman = headingErrorsDeg(samples, AttitudeRunner.kalmanAbsolute())
                .maxOf { abs(it) }
            val maxComplementary = headingErrorsDeg(
                samples,
                AttitudeRunner.complementary(
                    ComplementaryAttitudeProcessor.Mode.TILT_AND_HEADING, useAccelerometer = true
                )
            ).maxOf { abs(it) }
            println(
                ("HEADING_STRONG_DISTURBANCE|%d Hz|%s max=%.3f deg|%s max=%.3f deg|" +
                        "%s max=%.3f deg").format(
                    rate, KALMAN_NO_MAGNETOMETER, maxWithout, KALMAN_MAGNETOMETER, maxKalman,
                    COMPLEMENTARY_HEADING, maxComplementary
                )
            )
            val message = "$rate Hz: without $maxWithout deg, Kalman with $maxKalman deg"
            assertTrue(message, maxKalman < maxWithout)
            assertTrue(message, maxKalman < STRONG_DISTURBANCE_KALMAN_BOUND_DEG)
            assertTrue("$rate Hz: complementary $maxComplementary deg", maxComplementary > maxWithout)
        }
    }

    private fun complementaryTiltOnly() = AttitudeRunner.complementary(
        ComplementaryAttitudeProcessor.Mode.TILT_ONLY, useAccelerometer = true, headingOnly = true
    )

    private fun checkDrift(name: String, adapter: () -> AttitudeRunnerAdapter) {
        for (rate in ScenarioSupport.RATES_HZ) {
            val samples = SensorStreamSimulator.simulate(
                Trajectories.staticFlat(HEADING_DRIFT_SECONDS), rate, ImuErrorModel.TYPICAL_PHONE,
                seed = SEED
            )
            val errors = headingErrorsDeg(samples, adapter())
            val final = errors.last()
            val max = errors.maxOf { abs(it) }
            println(
                "HEADING_DRIFT|%s|%d Hz|%.0f s|final=%.3f deg|max=%.3f deg|rate=%.4f deg/s".format(
                    name, rate, HEADING_DRIFT_SECONDS, final, max, final / HEADING_DRIFT_SECONDS
                )
            )
            assertTrue("$name, $rate Hz: heading drift $final deg", max < DRIFT_BOUND_DEG)
            // guard against a vacuous test: the yaw gyroscope bias does make the heading drift
            assertTrue("$name, $rate Hz: heading drift $final deg", final > DRIFT_MIN_DEG)
        }
    }

    private fun checkDisturbance(
        withoutName: String,
        without: () -> AttitudeRunnerAdapter,
        withName: String,
        with: () -> AttitudeRunnerAdapter
    ) {
        for (rate in ScenarioSupport.RATES_HZ) {
            val samples = SensorStreamSimulator.simulate(
                Trajectories.staticFlat(DISTURBANCE_SECONDS), rate,
                disturbed(DISTURBANCE_MICRO_TESLA), seed = SEED
            )
            val errorsWithout = headingErrorsDeg(samples, without())
            val errorsWith = headingErrorsDeg(samples, with())
            val maxWithout = errorsWithout.maxOf { abs(it) }
            val maxWith = errorsWith.maxOf { abs(it) }
            println(
                ("HEADING_DISTURBANCE|%d Hz|%s max=%.3f deg final=%.3f deg|" +
                        "%s max=%.3f deg final=%.3f deg").format(
                    rate, withoutName, maxWithout, errorsWithout.last(),
                    withName, maxWith, errorsWith.last()
                )
            )
            assertTrue(
                "$rate Hz: heading error without magnetometer ($withoutName) $maxWithout deg, " +
                        "with ($withName) $maxWith deg",
                maxWithout < maxWith
            )
            // the error without magnetometer is the gyroscope drift alone, measured 1.71 to
            // 1.75 deg over the 20 s of the run
            assertTrue(
                "$rate Hz: heading drift of $withoutName $maxWithout deg",
                maxWithout < DISTURBANCE_RUN_DRIFT_BOUND_DEG
            )
        }
    }

    /**
     * Heading error, in degrees, after every sample for which the source has an attitude.
     */
    private fun headingErrorsDeg(
        samples: List<SimulatedSample>,
        adapter: AttitudeRunnerAdapter
    ): DoubleArray {
        val errors = ArrayList<Double>()
        for (sample in samples) {
            val attitude = adapter.process(sample) ?: continue
            errors.add(Math.toDegrees(Metrics.headingErrorRad(attitude, sample.truth.attitude)))
        }
        return errors.toDoubleArray()
    }

    private companion object {
        const val COMPLEMENTARY_TILT_ONLY = "complementaryTiltOnly"
        const val KALMAN_NO_MAGNETOMETER = "kalmanNoMagnetometer"
        const val COMPLEMENTARY_HEADING = "complementaryHeading"
        const val KALMAN_MAGNETOMETER = "kalmanMagnetometer"

        const val SEED = 17L

        /** Duration of the heading drift scenario, in seconds. */
        const val HEADING_DRIFT_SECONDS = 60.0

        /**
         * Bound of the heading drift after [HEADING_DRIFT_SECONDS] s, in degrees: measured
         * 4.97 to 5.31 deg (the yaw gyroscope bias of 0.0015 rad/s alone gives 5.2 deg), plus a
         * margin of about 13 %.
         */
        const val DRIFT_BOUND_DEG = 6.0

        /** Heading drift every run must exceed, in degrees (about 80 % of the bias alone). */
        const val DRIFT_MIN_DEG = 4.0

        /** Bound of the drift of the sources without magnetometer in the disturbance run. */
        const val DISTURBANCE_RUN_DRIFT_BOUND_DEG = 2.0

        /** Duration of the disturbance scenario, in seconds. */
        const val DISTURBANCE_SECONDS = 20.0

        const val DISTURBANCE_START_SECONDS = 5.0
        const val DISTURBANCE_END_SECONDS = 10.0

        /** Magnitude of the offset on the device x axis, in µT (the field is about 44 µT). */
        const val DISTURBANCE_MICRO_TESLA = 15.0

        /** Magnitude of the stronger disturbance, in µT, that Kalman rejects better. */
        const val STRONG_DISTURBANCE_MICRO_TESLA = 30.0

        /**
         * Bound of the maximum heading error of the Kalman filter with magnetometer under the
         * stronger disturbance, in degrees: measured 1.47 to 1.54 deg, plus a margin of about 30 %.
         */
        const val STRONG_DISTURBANCE_KALMAN_BOUND_DEG = 2.0

        /** Bound of the largest heading error under the 15 µT disturbance: measured 2.24 to 2.31 deg. */
        const val RATE_INVARIANCE_BOUND_DEG = 3.0

        /** Bound of max/min of the largest heading error over the rates: measured 1.03. */
        const val RATE_INVARIANCE_MAX_RATIO = 1.15

        /** Bound of the largest undisturbed heading error: measured 0.597 deg (start-up transient). */
        const val UNDISTURBED_HEADING_BOUND_DEG = 0.7

        /** Bound of the undisturbed heading error at the end: measured 0.324 to 0.344 deg. */
        const val UNDISTURBED_FINAL_HEADING_BOUND_DEG = 0.4

        /**
         * [ImuErrorModel.TYPICAL_PHONE] without magnetometer errors but with a disturbance of
         * [microTesla] µT on the device x axis.
         */
        fun disturbed(microTesla: Double) = ImuErrorModel.TYPICAL_PHONE.let {
            ImuErrorModel(
                accelerometerBias = it.accelerometerBias,
                accelerometerScaleFactor = it.accelerometerScaleFactor,
                accelerometerCrossCoupling = it.accelerometerCrossCoupling,
                accelerometerNoiseStd = it.accelerometerNoiseStd,
                accelerometerBiasRandomWalk = it.accelerometerBiasRandomWalk,
                gyroscopeBias = it.gyroscopeBias,
                gyroscopeScaleFactor = it.gyroscopeScaleFactor,
                gyroscopeCrossCoupling = it.gyroscopeCrossCoupling,
                gyroscopeNoiseStd = it.gyroscopeNoiseStd,
                gyroscopeBiasRandomWalk = it.gyroscopeBiasRandomWalk,
                magnetometerNoiseStd = 0.15,
                magnetometerDisturbance = doubleArrayOf(microTesla, 0.0, 0.0),
                magnetometerDisturbanceStartSeconds = DISTURBANCE_START_SECONDS,
                magnetometerDisturbanceEndSeconds = DISTURBANCE_END_SECONDS
            )
        }
    }
}
