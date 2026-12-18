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

import com.irurueta.algebra.Matrix
import com.irurueta.android.navigation.inertial.ENUtoNEDConverter
import com.irurueta.android.navigation.inertial.calibration.noise.SensorNoiseProfile
import com.irurueta.android.navigation.inertial.processors.attitude.KalmanAbsoluteAttitudeProcessor
import com.irurueta.android.navigation.inertial.processors.attitude.kalman.KalmanAccelerometerCorrector
import com.irurueta.android.navigation.inertial.processors.attitude.kalman.KalmanMagnetometerCorrector
import com.irurueta.android.navigation.inertial.processors.attitude.kalman.MagnetometerUpdateReference
import com.irurueta.android.navigation.inertial.releaseMocks
import com.irurueta.android.navigation.inertial.simulation.AttitudeRunResult
import com.irurueta.android.navigation.inertial.simulation.AttitudeRunner
import com.irurueta.android.navigation.inertial.simulation.AttitudeRunnerAdapter
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.SimulatedSample
import com.irurueta.android.navigation.inertial.simulation.Trajectories
import com.irurueta.android.navigation.inertial.simulation.Trajectory
import com.irurueta.android.navigation.inertial.simulation.toSyncedAccelerometerGyroscope
import com.irurueta.android.navigation.inertial.simulation.toSyncedAccelerometerGyroscopeMagnetometer
import com.irurueta.android.testutils.getPrivateProperty
import com.irurueta.android.testutils.setPrivateProperty
import com.irurueta.geometry.Quaternion
import io.mockk.clearMocks
import io.mockk.every
import io.mockk.spyk
import io.mockk.unmockkAll
import org.junit.After
import org.junit.AfterClass
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import kotlin.math.abs
import kotlin.math.acos
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Acceptance scenarios of the error-state Kalman attitude filter
 * ([KalmanAbsoluteAttitudeProcessor]) against ground truth, run at 50, 200 and 500 Hz with the
 * same (default) tuning:
 * - static face-up converges to the identity attitude and tilted static converges to the true
 *   roll and pitch, in relative mode (no magnetometer);
 * - the estimated gyroscope bias converges to the injected bias;
 * - with the magnetometer enabled the heading converges to the true heading (90 degree yaw);
 * - at a high magnetic dip (70 degrees) the heading converges from a 20 degree offset no slower
 *   with the library's restricted observation model than with Suh's gain projection, and a
 *   2 degree heading step after 10 s of convergence is removed no slower;
 * - over a 10-minute run the state covariance stays symmetric and positive semi-definite, at
 *   50 and 500 Hz, with and without the magnetometer.
 *
 * Every check prints a `SCENARIO|...` line, and the bias and heading checks print the measured
 * errors, so a failing acceptance criterion comes with its measurements.
 */
@RunWith(RobolectricTestRunner::class)
class KalmanScenariosTest {
    @After
    fun tearDown() {
        // the Suh-projection spies of the high-dip scenarios must not outlive their test: MockK
        // keeps every mock it creates, with its recorded calls, until it is unmocked
        unmockkAll()
    }

    @Test
    fun staticFaceUp_convergesToIdentity() {
        for (rate in ScenarioSupport.RATES_HZ) {
            val processor = KalmanAbsoluteAttitudeProcessor(useMagnetometer = false)
            val result = run("kalman-faceUp", Trajectories.staticFlat(30.0), rate, processor)
            // relative mode aligns the first estimate with the truth, hence the estimate must
            // stay on the identity throughout
            assertBelowDeg("kalman-faceUp", rate, result, 0.5)
            val finalQ = result.estimated[result.size - 1]
            assertEquals(1.0, abs(finalQ.a), 1e-3)

            // absolute filter: no alignment at all, identity is reached from a wrong start
            val absolute = KalmanAbsoluteAttitudeProcessor(useMagnetometer = true)
            val samples = withWrongFirstSample(
                Trajectories.staticYaw(90.0, 1.0), Trajectories.staticFlat(30.0), rate
            )
            val absResult = AttitudeRunner.run(samples, AttitudeRunner.kalmanAbsolute(absolute))
            val absFinalQ = absResult.estimated[absResult.size - 1]
            ScenarioSupport.report("kalman-faceUp-abs", rate, "kalman", absResult)
            assertTrue(
                "face-up absolute $rate Hz: final error ${finalErrorDeg(absResult)} deg",
                finalErrorDeg(absResult) < 1.0
            )
            assertEquals(1.0, abs(absFinalQ.a), 2e-3)
        }
    }

    @Test
    fun staticTilted_convergesToTrueRollAndPitch() {
        for (rate in ScenarioSupport.RATES_HZ) {
            val tilted = ScenarioSupport.distinctStart()
            // tilt errors are computed for a start that levels the filter 35 degrees wrong
            val wrong = Trajectories.staticAt(
                ScenarioSupport.axisAngle(doubleArrayOf(1.0, 0.0, 0.0), Math.toRadians(35.0)), 1.0
            )
            val samples = withWrongFirstSample(wrong, Trajectories.staticAt(tilted, 60.0), rate)
            val errors = relativeTiltErrorsDeg(
                KalmanAbsoluteAttitudeProcessor(useMagnetometer = false), samples
            )
            assertTiltConverges("kalman-tilted-rel", rate, errors, 5.0, 0.5)
        }
    }

    @Test
    fun staticFaceUp_gyroscopeBiasConvergesInRelativeMode() {
        val bias = doubleArrayOf(0.01, -0.006, 0.0)
        for (rate in ScenarioSupport.RATES_HZ) {
            val processor = KalmanAbsoluteAttitudeProcessor(useMagnetometer = false)
            val trajectory = Trajectories.staticFlat(120.0)
            val samples = simulate(trajectory, rate, ImuErrorModel(gyroscopeBias = bias))
            val tilt = relativeTiltErrorsDeg(processor, samples)
            val estimated = estimatedDeviceBias(processor)
            println(
                "KALMAN_BIAS|relativeFaceUp|$rate Hz|true=${bias.toList()}|" +
                        "est=${estimated.toList()}|finalTilt=${tilt.last()} deg"
            )
            // gravity is along device z, so the bias of device x and y is observable
            assertBiasWithin("relative face-up", rate, bias, estimated, intArrayOf(0, 1), 0.001)
            assertTrue("face-up bias $rate Hz: tilt ${tilt.last()} deg", tilt.last() < 0.5)
        }
    }

    @Test
    fun staticTilted_noiseFreeBias_observableBiasComponentConvergesInRelativeMode() {
        val bias = doubleArrayOf(0.01, -0.006, 0.004)
        for (rate in ScenarioSupport.RATES_HZ) {
            val processor = KalmanAbsoluteAttitudeProcessor(useMagnetometer = false)
            val attitude = ScenarioSupport.distinctStart()
            val samples = simulate(
                Trajectories.staticAt(attitude, 120.0), rate, ImuErrorModel(gyroscopeBias = bias)
            )
            val tilt = relativeTiltErrorsDeg(processor, samples)
            val estimated = estimatedDeviceBias(processor)
            val horizontalError = horizontalBiasError(bias, estimated, attitude)
            println(
                "KALMAN_BIAS|relativeTiltedNoiseFree|$rate Hz|true=${bias.toList()}|" +
                        "est=${estimated.toList()}|horizontalError=$horizontalError rad/s|" +
                        "finalTilt=${tilt.last()} deg"
            )
            assertTrue(
                "tilted $rate Hz: observable bias error $horizontalError rad/s",
                horizontalError < 0.001
            )
            assertTrue("tilted $rate Hz: final tilt ${tilt.last()} deg", tilt.last() < 0.5)
        }
    }

    @Test
    fun staticTilted_noisyBias_absoluteBiasConverges() {
        val bias = doubleArrayOf(0.01, -0.006, 0.004)
        for (rate in ScenarioSupport.RATES_HZ) {
            val processor = KalmanAbsoluteAttitudeProcessor(useMagnetometer = true)
            val errors = ImuErrorModel(
                gyroscopeBias = bias,
                gyroscopeNoiseStd = 1e-3,
                accelerometerNoiseStd = 0.02,
                magnetometerNoiseStd = 0.3
            )
            val trajectory = Trajectories.staticAt(ScenarioSupport.distinctStart(), 120.0)
            val result = run("kalman-biasAbsNoisy", trajectory, rate, processor, errors)
            val estimated = estimatedDeviceBias(processor)
            println(
                "KALMAN_BIAS|absoluteNoisy|$rate Hz|true=${bias.toList()}|" +
                        "est=${estimated.toList()}|finalErr=${finalErrorDeg(result)} deg"
            )
            assertBiasWithin("absolute noisy", rate, bias, estimated, intArrayOf(0, 1, 2), 0.002)
            assertTrue("noisy $rate Hz: final ${finalErrorDeg(result)} deg", finalErrorDeg(result) < 1.5)
        }
    }

    /**
     * With gyroscope noise 1e-3 rad/s, accelerometer noise 0.02 m/s^2 and no magnetometer, the
     * component of the bias observable through gravity converges to the injected one (bias norm
     * 1.2e-2 rad/s) and stays there: the 600 s run checks that it does not wander afterwards.
     */
    @Test
    fun staticTilted_noisyBias_observableBiasComponentConvergesInRelativeMode() {
        val bias = doubleArrayOf(0.01, -0.006, 0.004)
        val errors = ImuErrorModel(
            gyroscopeBias = bias,
            gyroscopeNoiseStd = 1e-3,
            accelerometerNoiseStd = 0.02
        )
        // 120 s at every rate, plus a 600 s run to check that the bias does not wander later
        val runs = ScenarioSupport.RATES_HZ.map { it to 120.0 } + (50 to 600.0)
        for ((rate, duration) in runs) {
            val processor = KalmanAbsoluteAttitudeProcessor(useMagnetometer = false)
            val attitude = ScenarioSupport.distinctStart()
            val samples = simulate(Trajectories.staticAt(attitude, duration), rate, errors)
            val tilt = relativeTiltErrorsDeg(processor, samples)
            val estimated = estimatedDeviceBias(processor)
            val horizontalError = horizontalBiasError(bias, estimated, attitude)
            println(
                "KALMAN_BIAS|relativeTiltedNoisy|$rate Hz|$duration s|true=${bias.toList()}|" +
                        "est=${estimated.toList()}|horizontalError=$horizontalError rad/s|" +
                        "finalTilt=${tilt.last()} deg"
            )
            assertTrue(
                "tilted noisy $rate Hz $duration s: observable bias error $horizontalError rad/s",
                horizontalError < 0.001
            )
            assertTrue(
                "tilted noisy $rate Hz $duration s: final tilt ${tilt.last()} deg",
                tilt.last() < 0.5
            )
        }
    }

    @Test
    fun gyroscopeBias_withMagnetometer_allAxesConverge() {
        val bias = doubleArrayOf(0.01, -0.006, 0.004)
        for (rate in ScenarioSupport.RATES_HZ) {
            val processor = KalmanAbsoluteAttitudeProcessor(useMagnetometer = true)
            val errors = ImuErrorModel(gyroscopeBias = bias)
            val trajectory = Trajectories.staticAt(ScenarioSupport.distinctStart(), 120.0)
            val result = run("kalman-biasAbs", trajectory, rate, processor, errors)
            val estimated = estimatedDeviceBias(processor)
            println(
                "KALMAN_BIAS|absolute|$rate Hz|true=${bias.toList()}|est=${estimated.toList()}|" +
                        "finalErr=${finalErrorDeg(result)} deg"
            )
            assertBiasWithin("absolute", rate, bias, estimated, intArrayOf(0, 1, 2), 0.002)
            assertTrue(
                "bias $rate Hz: final error ${finalErrorDeg(result)} deg",
                finalErrorDeg(result) < 1.5
            )
        }
    }

    @Test
    fun staticYaw90_withMagnetometer_headingConvergesToTruth() {
        for (rate in ScenarioSupport.RATES_HZ) {
            // the filter is leveled with a first sample taken at yaw 0 (90 degrees away from the
            // truth); the magnetometer update must pull the heading to the true 90 degrees
            val processor = KalmanAbsoluteAttitudeProcessor(useMagnetometer = true)
            val samples = withWrongFirstSample(
                Trajectories.staticYaw(0.0, 1.0), Trajectories.staticYaw(90.0, 60.0), rate
            )
            val result = AttitudeRunner.run(samples, AttitudeRunner.kalmanAbsolute(processor))
            ScenarioSupport.report("kalman-yaw90", rate, "kalman", result)
            val convergence = result.convergenceTime(Math.toRadians(1.0))
            println(
                "KALMAN_HEADING|$rate Hz|first=${Math.toDegrees(result.errorsRad[0])} deg|" +
                        "final=${finalErrorDeg(result)} deg|convergence=$convergence s"
            )
            assertTrue(
                "yaw90 $rate Hz: the start was not wrong (${Math.toDegrees(result.errorsRad[0])} deg)",
                Math.toDegrees(result.errorsRad[0]) > 45.0
            )
            assertTrue(
                "yaw90 $rate Hz: final heading error ${finalErrorDeg(result)} deg",
                finalErrorDeg(result) < 1.0
            )
            val q = result.estimated[result.size - 1]
            val yaw = Math.toDegrees(
                atan2(2.0 * (q.a * q.d + q.b * q.c), 1.0 - 2.0 * (q.c * q.c + q.d * q.d))
            )
            assertEquals("yaw90 $rate Hz: estimated heading", 90.0, yaw, 1.0)
        }
    }

    @Test
    fun staticHighDip_headingConvergesNoSlowerThanSuhGainProjection() {
        // dip of about 70 degrees, where Suh's projected gain (eqs. 21b, 22a) is shrunk the most
        // by the tilt terms of S_m; the library restricts the observation model instead (#15)
        val dip = Math.toRadians(HIGH_DIP_DEGREES)
        val field = doubleArrayOf(
            0.0,
            HIGH_DIP_FIELD_NORM_MICRO_TESLA * cos(dip),
            -HIGH_DIP_FIELD_NORM_MICRO_TESLA * sin(dip)
        )
        for (rate in ScenarioSupport.RATES_HZ) {
            // the filter is leveled with a first sample taken at yaw 0, 20 degrees away from the
            // truth; the magnetometer update must pull the heading to the true 20 degrees
            val samples = withWrongFirstSample(
                Trajectories.staticYaw(0.0, 1.0),
                Trajectories.staticYaw(HEADING_OFFSET_DEGREES, 60.0),
                rate,
                magneticFieldEnuMicroTesla = field
            )

            val library = KalmanAbsoluteAttitudeProcessor(useMagnetometer = true)
            val libraryResult =
                AttitudeRunner.run(samples, AttitudeRunner.kalmanAbsolute(library))
            ScenarioSupport.report("kalman-highDip-library", rate, "kalman", libraryResult)

            val suh = KalmanAbsoluteAttitudeProcessor(useMagnetometer = true)
            useSuhGainProjection(suh)
            val suhResult = AttitudeRunner.run(samples, AttitudeRunner.kalmanAbsolute(suh))
            ScenarioSupport.report("kalman-highDip-suh", rate, "kalman", suhResult)

            val threshold = Math.toRadians(1.0)
            val libraryConvergence = libraryResult.convergenceTime(threshold)
            val suhConvergence = suhResult.convergenceTime(threshold)
            println(
                "KALMAN_HIGH_DIP|$rate Hz|first=${Math.toDegrees(libraryResult.errorsRad[0])} deg|" +
                        "library: convergence=$libraryConvergence s, " +
                        "at 1 s=${errorAtDeg(libraryResult, 1.0)} deg, " +
                        "final=${finalErrorDeg(libraryResult)} deg|" +
                        "suh: convergence=$suhConvergence s, " +
                        "at 1 s=${errorAtDeg(suhResult, 1.0)} deg, " +
                        "final=${finalErrorDeg(suhResult)} deg"
            )
            assertTrue(
                "highDip $rate Hz: the start was not wrong (${Math.toDegrees(libraryResult.errorsRad[0])} deg)",
                Math.toDegrees(libraryResult.errorsRad[0]) > 0.5 * HEADING_OFFSET_DEGREES
            )
            assertNotNull("highDip $rate Hz: library form did not converge", libraryConvergence)
            if (suhConvergence != null && libraryConvergence != null) {
                assertTrue(
                    "highDip $rate Hz: library $libraryConvergence s slower than Suh $suhConvergence s",
                    libraryConvergence <= suhConvergence
                )
            }
            // with the large initial covariance both forms reach 1 degree after the first
            // update, so the residual error after 1 s is compared as well
            val libraryAt1s = errorAtDeg(libraryResult, 1.0)
            val suhAt1s = errorAtDeg(suhResult, 1.0)
            assertTrue(
                "highDip $rate Hz: library error at 1 s $libraryAt1s deg > Suh $suhAt1s deg",
                libraryAt1s <= suhAt1s
            )
        }
    }

    @Test
    fun convergedHeadingStep_highDip_libraryRecoversNoSlowerThanSuhGainProjection() {
        // the start-up scenario above cannot separate the two forms because the initial attitude
        // covariance is large; here the filter first converges for 10 s, then the magnetometer
        // sees the field rotated by STEP_HEADING_DEGREES about the vertical (gyroscope silent), so the
        // heading error has to be removed with a small, converged covariance
        val dip = Math.toRadians(HIGH_DIP_DEGREES)
        val field = doubleArrayOf(
            0.0,
            HIGH_DIP_FIELD_NORM_MICRO_TESLA * cos(dip),
            -HIGH_DIP_FIELD_NORM_MICRO_TESLA * sin(dip)
        )
        for (rate in ScenarioSupport.RATES_HZ) {
            val before = simulate(
                Trajectories.staticYaw(0.0, STEP_SECONDS),
                rate,
                magneticFieldEnuMicroTesla = field
            )
            val after = simulate(
                Trajectories.staticYaw(STEP_HEADING_DEGREES, STEP_SECONDS),
                rate,
                magneticFieldEnuMicroTesla = field
            )
            val periodNs = before[1].timestampNs - before[0].timestampNs
            val offsetNs = before.last().timestampNs + periodNs - after.first().timestampNs
            val samples = before + after.map { it.copy(timestampNs = it.timestampNs + offsetNs) }
            val stepNs = after.first().timestampNs + offsetNs

            val library = KalmanAbsoluteAttitudeProcessor(useMagnetometer = true)
            val libraryResult =
                AttitudeRunner.run(samples, AttitudeRunner.kalmanAbsolute(library))
            val suh = KalmanAbsoluteAttitudeProcessor(useMagnetometer = true)
            useSuhGainProjection(suh)
            val suhResult = AttitudeRunner.run(samples, AttitudeRunner.kalmanAbsolute(suh))

            val threshold = Math.toRadians(0.1 * STEP_HEADING_DEGREES)
            val libraryRecovery = recoveryTimeAfter(libraryResult, stepNs, threshold)
            val suhRecovery = recoveryTimeAfter(suhResult, stepNs, threshold)
            println(
                "KALMAN_HIGH_DIP_STEP|$rate Hz|library recovery=$libraryRecovery s, " +
                        "at 1 s=${errorAfterDeg(libraryResult, stepNs, 1.0)} deg|" +
                        "suh recovery=$suhRecovery s, " +
                        "at 1 s=${errorAfterDeg(suhResult, stepNs, 1.0)} deg"
            )
            assertNotNull("highDipStep $rate Hz: library form did not recover", libraryRecovery)
            requireNotNull(libraryRecovery)
            if (suhRecovery != null) {
                assertTrue(
                    "highDipStep $rate Hz: library $libraryRecovery s slower than Suh $suhRecovery s",
                    libraryRecovery <= suhRecovery
                )
            }
        }
    }

    @Test
    fun tenMinutes_covarianceStaysSymmetricPositiveSemiDefinite() {
        // lowest and highest rate, with the magnetometer (absolute) and without it (relative,
        // where the gain and the covariance are restricted to roll and pitch)
        for (rate in intArrayOf(ScenarioSupport.RATES_HZ.first(), ScenarioSupport.RATES_HZ.last())) {
            for (useMagnetometer in booleanArrayOf(true, false)) {
                assertCovarianceStaysSymmetricPositiveSemiDefinite(rate, useMagnetometer)
            }
        }
    }

    @Test
    fun inconsistentAccelerometerSample_afterGap_isNotWeightedMoreThanWithoutGap() {
        val rate = 50
        val dtNs = 1_000_000_000L / rate
        val injectIndex = (INJECTION_SECONDS * rate).toInt()
        for (useMagnetometer in booleanArrayOf(false, true)) {
            for (extra in INJECTED_ACCELERATIONS) {
                val errors = DoubleArray(2)
                for ((i, gapSeconds) in doubleArrayOf(0.0, GAP_SECONDS).withIndex()) {
                    val base = simulate(Trajectories.staticFlat(INJECTION_SECONDS + 3.0), rate)
                    val shiftNs = if (gapSeconds > 0.0) (gapSeconds * 1e9).toLong() - dtNs else 0L
                    val samples = base.mapIndexed { index, sample ->
                        when {
                            index == injectIndex -> sample.copy(
                                timestampNs = sample.timestampNs + shiftNs,
                                accelerometer = doubleArrayOf(
                                    sample.accelerometer[0] + extra,
                                    sample.accelerometer[1],
                                    sample.accelerometer[2]
                                )
                            )
                            index > injectIndex -> sample.copy(timestampNs = sample.timestampNs + shiftNs)
                            else -> sample
                        }
                    }
                    val processor = KalmanAbsoluteAttitudeProcessor(useMagnetometer = useMagnetometer)
                    val adapter =
                        if (useMagnetometer) AttitudeRunner.kalmanAbsolute(processor)
                        else AttitudeRunner.kalmanRelative(processor)
                    val result = AttitudeRunner.run(samples, adapter)
                    val from = result.timestampsNs.indexOfFirst {
                        it >= base[injectIndex].timestampNs + shiftNs
                    }
                    assertTrue(from >= 0)
                    errors[i] = Math.toDegrees((from until result.size).maxOf { result.errorsRad[it] })
                }
                println(
                    "KALMAN_GAP|$rate Hz|magnetometer=$useMagnetometer|extra=$extra m/s2|" +
                            "noGap=${errors[0]} deg|gap${GAP_SECONDS}s=${errors[1]} deg"
                )
                assertTrue(
                    "magnetometer=$useMagnetometer extra=$extra: error after the gap ${errors[1]} " +
                            "deg vs ${errors[0]} deg without it",
                    errors[1] <= 5.0 * errors[0] && errors[1] < 0.01
                )
            }
        }
    }

    @Test
    fun noiseProfileMeasuredAtDifferentRates_giveTheSameTiltError() {
        // the same physical white noise (PSD S, per-sample deviation sqrt(S / dt)) measured at each rate
        val psd = NOISE_PSD
        val tilt = DoubleArray(ScenarioSupport.RATES_HZ.size)
        for ((i, rate) in ScenarioSupport.RATES_HZ.withIndex()) {
            val sigma = sqrt(psd * rate)
            val profile = SensorNoiseProfile(
                accelerometerStandardDeviation = sigma,
                accelerometerPsd = sigma * sigma / rate
            )
            val parameters = profile.toKalmanNoiseParameters()
            assertEquals(sqrt(psd / 0.02), parameters.accelerometerNoiseStandardDeviation, 1e-12)
            val processor = KalmanAbsoluteAttitudeProcessor(
                useMagnetometer = false,
                accelerometerNoiseStandardDeviation = parameters.accelerometerNoiseStandardDeviation,
                gyroscopeNoisePsd = parameters.gyroscopeNoisePsd
            )
            processor.isAccelerometerNoiseMeasured = true
            val samples = simulate(
                Trajectories.staticAt(ScenarioSupport.distinctStart(), 60.0), rate,
                ImuErrorModel(accelerometerNoiseStd = sigma, gyroscopeNoiseStd = 1e-3)
            )
            val errors = relativeTiltErrorsDeg(processor, samples)
            val settled = errors.drop(errors.size / 2)
            tilt[i] = sqrt(settled.sumOf { it * it } / settled.size)
            println(
                "KALMAN_PROFILE|$rate Hz|sigma=$sigma m/s2|param=" +
                        "${parameters.accelerometerNoiseStandardDeviation}|tiltRms=${tilt[i]} deg"
            )
        }
        val lo = tilt.min()
        val hi = tilt.max()
        assertTrue("tilt rms differs between rates: ${tilt.toList()} deg", hi <= 2.0 * lo + 0.05)
    }

    @Test
    fun whiteNoiseMatchingTheProfile_rarelyTriggersTheAccelerometerGateAtAnyRate() {
        for (rate in ScenarioSupport.RATES_HZ) {
            val sigma = sqrt(NOISE_PSD * rate)
            val parameters = SensorNoiseProfile(
                accelerometerStandardDeviation = sigma,
                accelerometerPsd = NOISE_PSD
            ).toKalmanNoiseParameters()
            val processor = KalmanAbsoluteAttitudeProcessor(
                useMagnetometer = false,
                accelerometerNoiseStandardDeviation = parameters.accelerometerNoiseStandardDeviation
            )
            processor.isAccelerometerNoiseMeasured = true
            val corrector: KalmanAccelerometerCorrector =
                processor.getPrivateProperty("accelerometerCorrector")!!
            val samples = simulate(
                Trajectories.staticAt(ScenarioSupport.distinctStart(), 30.0), rate,
                ImuErrorModel(accelerometerNoiseStd = sigma, gyroscopeNoiseStd = 1e-3)
            )
            var count = 0
            var gated = 0
            for (sample in samples) {
                if (!processor.process(sample.toSyncedAccelerometerGyroscope())) continue
                count++
                val noiseScale: Double = corrector.getPrivateProperty("noiseScale")!!
                // above the rate factor only when the gate inflates the noise
                if (noiseScale > rate / 50.0 * (1.0 + 1e-3)) gated++
            }
            val share = gated.toDouble() / count
            println("KALMAN_GATE|$rate Hz|gated=${100.0 * share} %")
            // the gate is the 99% quantile, so about 1% of the samples exceed it
            assertTrue("$rate Hz: ${100.0 * share} % of the samples gated", share < 0.03)
        }
    }

    @Test
    fun whiteNoiseMatchingTheProfile_rarelyTriggersTheMagnetometerGateAtAnyRate() {
        for (rate in ScenarioSupport.RATES_HZ) {
            // white noise of 0.15 uT per sample at 50 Hz
            val sigmaMicroTesla = 0.15 * sqrt(rate / 50.0)
            val sigmaTesla = sigmaMicroTesla * 1e-6
            val parameters = SensorNoiseProfile(
                magnetometerStandardDeviation = sigmaTesla,
                magnetometerPsd = sigmaTesla * sigmaTesla / rate
            ).toKalmanNoiseParameters()
            assertEquals(0.15e-6, parameters.magnetometerNoiseStandardDeviation, 1e-15)

            val trajectory = Trajectories.staticAt(ScenarioSupport.distinctStart(), 30.0)
            // the magnetic reference is taken from the first sample, so that one has no noise
            val samples = simulate(trajectory, rate).take(1) + simulate(
                trajectory, rate,
                ImuErrorModel(
                    accelerometerNoiseStd = 0.015,
                    gyroscopeNoiseStd = 1e-3,
                    magnetometerNoiseStd = sigmaMicroTesla
                )
            ).drop(1)
            val shares = booleanArrayOf(false, true).map { noiseIsMeasured ->
                val processor = KalmanAbsoluteAttitudeProcessor(
                    useMagnetometer = true,
                    magnetometerNoiseStandardDeviation = parameters.magnetometerNoiseStandardDeviation
                )
                processor.isMagnetometerNoiseMeasured = noiseIsMeasured
                val corrector: KalmanMagnetometerCorrector =
                    processor.getPrivateProperty("magnetometerCorrector")!!
                val adapter = AttitudeRunner.kalmanAbsolute(processor)
                var count = 0
                var gated = 0
                val result = AttitudeRunner.run(samples) { sample ->
                    val attitude = adapter.process(sample)
                    if (attitude != null) {
                        count++
                        // above the rate factor only when the gate inflates the noise
                        if (corrector.noiseScale > rate / 50.0 * (1.0 + 1e-3)) gated++
                    }
                    attitude
                }
                val settled = result.errorsRad.drop(result.size / 2)
                val rms = Math.toDegrees(sqrt(settled.sumOf { it * it } / settled.size))
                val share = gated.toDouble() / count
                println(
                    "KALMAN_MAG_GATE|$rate Hz|measured=$noiseIsMeasured|" +
                            "gated=${100.0 * share} %|attitudeRms=$rms deg"
                )
                share
            }
            // the gate is the 99% quantile, so about 1% of the samples exceed it
            assertTrue("$rate Hz: ${100.0 * shares[1]} % of the samples gated", shares[1] < 0.03)
        }
    }

    private fun simulate(
        trajectory: Trajectory,
        rateHz: Int,
        errors: ImuErrorModel = ImuErrorModel.NONE,
        magneticFieldEnuMicroTesla: DoubleArray = SensorStreamSimulator.defaultField()
    ) = SensorStreamSimulator.simulate(trajectory, rateHz, errors, magneticFieldEnuMicroTesla)

    private fun run(
        scenario: String,
        trajectory: Trajectory,
        rateHz: Int,
        processor: KalmanAbsoluteAttitudeProcessor,
        errors: ImuErrorModel = ImuErrorModel.NONE,
        adapter: AttitudeRunnerAdapter =
            if (processor.useMagnetometer) AttitudeRunner.kalmanAbsolute(processor)
            else AttitudeRunner.kalmanRelative(processor)
    ): AttitudeRunResult {
        val result = AttitudeRunner.run(simulate(trajectory, rateHz, errors), adapter)
        ScenarioSupport.report(scenario, rateHz, "kalman", result)
        assertTrue("$scenario $rateHz Hz produced no estimate", result.size > 0)
        return result
    }

    private fun assertBelowDeg(scenario: String, rateHz: Int, result: AttitudeRunResult, deg: Double) {
        val maxDeg = Math.toDegrees(result.max())
        assertTrue("$scenario $rateHz Hz: max error $maxDeg deg >= $deg deg", maxDeg < deg)
    }

    /**
     * Last attitude error of a run, in degrees, once the filter had time to converge.
     */
    private fun finalErrorDeg(result: AttitudeRunResult) =
        Math.toDegrees(result.errorsRad[result.size - 1])

    /**
     * Attitude error, in degrees, of the first estimate at or after [seconds] from the start.
     */
    private fun errorAtDeg(result: AttitudeRunResult, seconds: Double): Double {
        val start = result.timestampsNs[0]
        val index = result.timestampsNs.indexOfFirst { (it - start) * 1e-9 >= seconds }
        return Math.toDegrees(result.errorsRad[if (index < 0) result.size - 1 else index])
    }

    /**
     * Time, in seconds after [stepNs], from which the attitude error stays below [thresholdRad]
     * until the end of the run, or null if it never does.
     */
    private fun recoveryTimeAfter(
        result: AttitudeRunResult,
        stepNs: Long,
        thresholdRad: Double
    ): Double? {
        val last = result.errorsRad.indexOfLast { it >= thresholdRad }
        if (last == result.size - 1) return null
        val index = if (last < 0) 0 else last + 1
        return ((result.timestampsNs[index] - stepNs) * 1e-9).coerceAtLeast(0.0)
    }

    /**
     * Attitude error, in degrees, of the first estimate at or after [seconds] after [stepNs].
     */
    private fun errorAfterDeg(result: AttitudeRunResult, stepNs: Long, seconds: Double): Double {
        val index = result.timestampsNs.indexOfFirst { (it - stepNs) * 1e-9 >= seconds }
        return Math.toDegrees(result.errorsRad[if (index < 0) result.size - 1 else index])
    }

    /**
     * Factor applied to the magnetometer covariance by the library (reference 50 Hz, #65), so the
     * reference form is compared with the same measurement covariance.
     */
    private fun rateFactor(timeIntervalSeconds: Double) =
        if (timeIntervalSeconds > 0.0 && timeIntervalSeconds.isFinite())
            KalmanAccelerometerCorrector.REFERENCE_TIME_INTERVAL_SECONDS / timeIntervalSeconds
        else 1.0

    /**
     * Replaces the magnetometer corrector of [processor] with a test-only variant that applies
     * Suh's gain projection (eqs. 21b and 22a, `K_m = (r_3 r_3' (+) 0) P_m H_m' S_m^-1` with the
     * unrestricted `H_m` in `S_m`, the residual and the Joseph update) to the same inputs, with
     * the same norm gate (run by the original correction) and innovation gate as the library.
     */
    private fun useSuhGainProjection(processor: KalmanAbsoluteAttitudeProcessor) {
        val corrector: KalmanMagnetometerCorrector? =
            processor.getPrivateProperty("magnetometerCorrector")
        val spy = spyk(requireNotNull(corrector))
        val reference = Matrix(3, 1)
        val measured = Matrix(3, 1)
        every { spy.correct() } answers {
            callOriginal()
            if (spy.isLastUpdateAccepted) {
                spy.magneticFluxDensity.getValuesAsMatrix(reference)
                spy.nedBodyMagneticFluxDensityTriad.getValuesAsMatrix(measured)
                val result = MagnetometerUpdateReference.update(
                    MagnetometerUpdateReference.Form.SUH_GAIN_PROJECTION,
                    spy.correctedBodyQ,
                    reference,
                    measured,
                    spy.kalmanStateAccelerometerCorrected,
                    spy.kalmanErrorCovAccelerometerCorrected,
                    spy.magnetometerNoiseStandardDeviation * sqrt(rateFactor(spy.timeIntervalSeconds))
                )
                spy.kalmanStateMagnetometerCorrected.copyFrom(result.state)
                spy.kalmanErrorCovMagnetometerCorrected.copyFrom(result.covariance)
            }
            // MockK records every call made on the spy (about 25 per sample, tens of thousands of
            // samples per run); nothing verifies them, so drop them to keep the heap flat
            clearMocks(
                spy,
                answers = false,
                recordedCalls = true,
                childMocks = false,
                verificationMarks = false,
                exclusionRules = false
            )
        }
        processor.setPrivateProperty("magnetometerCorrector", spy)
    }

    /**
     * Gyroscope bias estimated by the filter, expressed in the Android device frame (the filter
     * works in NED body axes: device x and y are swapped and z is negated).
     */
    private fun estimatedDeviceBias(processor: KalmanAbsoluteAttitudeProcessor) = doubleArrayOf(
        processor.bg.getElementAtIndex(1),
        processor.bg.getElementAtIndex(0),
        -processor.bg.getElementAtIndex(2)
    )

    /**
     * Stream of [trajectory] whose first sample comes from [wrongStart], so the filter, which
     * levels (and takes its heading) from the first sample, starts with a wrong attitude and has
     * to converge to the truth afterwards.
     */
    private fun withWrongFirstSample(
        wrongStart: Trajectory,
        trajectory: Trajectory,
        rateHz: Int,
        errors: ImuErrorModel = ImuErrorModel.NONE,
        magneticFieldEnuMicroTesla: DoubleArray = SensorStreamSimulator.defaultField()
    ): List<SimulatedSample> {
        val right = simulate(trajectory, rateHz, errors, magneticFieldEnuMicroTesla)
        // sensors of the wrong attitude, truth of the real one
        val wrong = simulate(wrongStart, rateHz, errors, magneticFieldEnuMicroTesla).first()
            .copy(truth = right.first().truth)
        return listOf(wrong) + right.drop(1)
    }

    /**
     * Runs the relative filter (no magnetometer) over [samples] without aligning its heading
     * (which is arbitrary) and returns the tilt error, in degrees, of every estimate: the angle
     * between the estimated and the true direction of gravity in the device frame.
     */
    private fun relativeTiltErrorsDeg(
        processor: KalmanAbsoluteAttitudeProcessor,
        samples: List<SimulatedSample>
    ): DoubleArray {
        val errors = ArrayList<Double>()
        val enu = Quaternion()
        for (sample in samples) {
            if (!processor.process(sample.toSyncedAccelerometerGyroscope())) continue
            ENUtoNEDConverter.convert(processor.bodyAttitude, enu)
            val estimated = SensorStreamSimulator.rotateToDevice(enu, doubleArrayOf(0.0, 0.0, 1.0))
            val truth =
                SensorStreamSimulator.rotateToDevice(sample.truth.attitude, doubleArrayOf(0.0, 0.0, 1.0))
            val dot = (0..2).sumOf { estimated[it] * truth[it] }.coerceIn(-1.0, 1.0)
            errors.add(Math.toDegrees(acos(dot)))
        }
        return errors.toDoubleArray()
    }

    private fun assertTiltConverges(
        scenario: String,
        rateHz: Int,
        tiltErrorsDeg: DoubleArray,
        initialAtLeastDeg: Double,
        finalBelowDeg: Double
    ) {
        println(
            "KALMAN_TILT|$scenario|$rateHz Hz|first=${tiltErrorsDeg.first()} deg|" +
                    "final=${tiltErrorsDeg.last()} deg|max after first=" +
                    "${tiltErrorsDeg.drop(1).maxOrNull()} deg"
        )
        assertTrue(
            "$scenario $rateHz Hz: the start was not wrong (${tiltErrorsDeg.first()} deg)",
            tiltErrorsDeg.first() >= initialAtLeastDeg
        )
        assertTrue(
            "$scenario $rateHz Hz: final tilt error ${tiltErrorsDeg.last()} deg >= $finalBelowDeg deg",
            tiltErrorsDeg.last() < finalBelowDeg
        )
    }

    /**
     * Norm of the bias error component perpendicular to gravity (device frame). Without a
     * magnetometer only that component is observable: a bias along the gravity direction rotates
     * the device about the vertical, which no accelerometer reading can reveal.
     */
    private fun horizontalBiasError(
        truth: DoubleArray,
        estimated: DoubleArray,
        attitude: Quaternion
    ): Double {
        val g = SensorStreamSimulator.rotateToDevice(attitude, doubleArrayOf(0.0, 0.0, 1.0))
        val e = DoubleArray(3) { estimated[it] - truth[it] }
        val along = (0..2).sumOf { e[it] * g[it] }
        return sqrt((0..2).sumOf { (e[it] - along * g[it]) * (e[it] - along * g[it]) })
    }

    private fun assertBiasWithin(
        mode: String,
        rateHz: Int,
        truth: DoubleArray,
        estimated: DoubleArray,
        axes: IntArray,
        tolerance: Double
    ) {
        for (axis in axes) {
            val error = abs(estimated[axis] - truth[axis])
            assertTrue(
                "$mode $rateHz Hz: gyro bias axis $axis estimated ${estimated[axis]} vs " +
                        "${truth[axis]} (error $error rad/s > $tolerance)",
                error <= tolerance
            )
        }
    }

    private fun assertCovarianceStaysSymmetricPositiveSemiDefinite(
        rate: Int,
        useMagnetometer: Boolean
    ) {
        val processor = KalmanAbsoluteAttitudeProcessor(useMagnetometer = useMagnetometer)
        val trajectory = Trajectories.staticAt(ScenarioSupport.distinctStart(), 600.0)
        val errors = ImuErrorModel(
            gyroscopeBias = doubleArrayOf(0.005, -0.003, 0.002),
            gyroscopeNoiseStd = 1e-3,
            accelerometerNoiseStd = 0.02,
            magnetometerNoiseStd = 0.3
        )
        val samples = simulate(trajectory, rate, errors)
        var processed = 0
        var checked = 0
        var worstAsymmetry = 0.0
        var minEigenvalue = Double.MAX_VALUE
        for (sample in samples) {
            val accepted = if (useMagnetometer) {
                processor.process(sample.toSyncedAccelerometerGyroscopeMagnetometer())
            } else {
                processor.process(sample.toSyncedAccelerometerGyroscope())
            }
            if (!accepted) continue
            processed++
            // sampled every second to keep the test fast
            if (processed % rate != 0) continue
            val p = processor.kalmanErrorCovariance
            val rows = p.rows
            for (i in 0 until rows) {
                for (j in i + 1 until rows) {
                    val asym = abs(p.getElementAt(i, j) - p.getElementAt(j, i))
                    val scale = sqrt(abs(p.getElementAt(i, i) * p.getElementAt(j, j))) + 1e-30
                    if (asym / scale > worstAsymmetry) worstAsymmetry = asym / scale
                }
            }
            val eigenvalues = symmetricEigenvalues(p)
            val scale = eigenvalues.maxOf { abs(it) }
            val min = eigenvalues.min() / scale
            if (min < minEigenvalue) minEigenvalue = min
            checked++
        }
        println(
            "KALMAN_COV|$rate Hz|magnetometer=$useMagnetometer|checked=$checked|worstRelAsymmetry=$worstAsymmetry|" +
                    "minRelEigenvalue=$minEigenvalue"
        )
        val label = "$rate Hz, magnetometer=$useMagnetometer"
        assertTrue("$label: only $checked covariance checks", checked >= 590)
        assertTrue("$label: covariance asymmetry $worstAsymmetry", worstAsymmetry < 1e-9)
        assertTrue(
            "$label: covariance not PSD, min relative eigenvalue $minEigenvalue",
            minEigenvalue > -1e-9
        )
    }

    /**
     * Eigenvalues of a symmetric matrix with the cyclic Jacobi method.
     */
    private fun symmetricEigenvalues(matrix: Matrix): DoubleArray {
        val n = matrix.rows
        val a = Array(n) { i ->
            DoubleArray(n) { j -> 0.5 * (matrix.getElementAt(i, j) + matrix.getElementAt(j, i)) }
        }
        repeat(100) {
            var off = 0.0
            for (i in 0 until n) for (j in i + 1 until n) off += a[i][j] * a[i][j]
            if (off < 1e-40) return DoubleArray(n) { a[it][it] }
            for (p in 0 until n - 1) {
                for (q in p + 1 until n) {
                    if (abs(a[p][q]) < 1e-300) continue
                    val theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q])
                    val t = Math.signum(theta).let { if (it == 0.0) 1.0 else it } /
                            (abs(theta) + sqrt(theta * theta + 1.0))
                    val c = 1.0 / sqrt(t * t + 1.0)
                    val s = t * c
                    for (k in 0 until n) {
                        val akp = a[k][p]
                        val akq = a[k][q]
                        a[k][p] = c * akp - s * akq
                        a[k][q] = s * akp + c * akq
                    }
                    for (k in 0 until n) {
                        val apk = a[p][k]
                        val aqk = a[q][k]
                        a[p][k] = c * apk - s * aqk
                        a[q][k] = s * apk + c * aqk
                    }
                }
            }
        }
        return DoubleArray(n) { a[it][it] }
    }

    private companion object {
        /**
         * Magnetic dip of the high-dip scenario, in degrees.
         */
        const val HIGH_DIP_DEGREES = 70.0

        /**
         * Magnetic field norm of the high-dip scenario, in µT.
         */
        const val HIGH_DIP_FIELD_NORM_MICRO_TESLA = 50.0

        /**
         * Initial heading error of the high-dip scenario, in degrees.
         */
        const val HEADING_OFFSET_DEGREES = 20.0

        /**
         * Duration of each half of the converged heading step scenario, in seconds.
         */
        const val STEP_SECONDS = 10.0

        /**
         * Instant of the extra accelerometer sample of the gap scenario, in seconds.
         */
        const val INJECTION_SECONDS = 5.0

        /**
         * Gap before the inconsistent accelerometer sample, in seconds.
         */
        const val GAP_SECONDS = 0.9

        /**
         * Extra horizontal accelerations of the gap scenario, in m/s².
         */
        val INJECTED_ACCELERATIONS = doubleArrayOf(0.5, 1.0, 2.0)

        /**
         * Accelerometer white noise PSD of the profile scenario, in m²/s³ (0.03 m/s² at 50 Hz).
         */
        const val NOISE_PSD = 0.03 * 0.03 * 0.02

        /**
         * Heading step of the converged heading step scenario, in degrees.
         */
        const val STEP_HEADING_DEGREES = 2.0

        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
