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

package com.irurueta.android.navigation.inertial.processors.pose.zupt

import android.location.Location
import com.irurueta.android.navigation.inertial.collectors.measurements.AccelerometerSensorMeasurement
import com.irurueta.android.navigation.inertial.collectors.measurements.GyroscopeSensorMeasurement
import com.irurueta.android.navigation.inertial.releaseMocks
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.SimulatedSample
import com.irurueta.android.navigation.inertial.simulation.Trajectories
import com.irurueta.android.navigation.inertial.simulation.Trajectory
import com.irurueta.android.navigation.inertial.simulation.TruthState
import com.irurueta.android.navigation.inertial.simulation.scenarios.ScenarioSupport
import com.irurueta.android.navigation.inertial.toNEDPosition
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.inertial.estimators.NEDGravityEstimator
import io.mockk.every
import io.mockk.mockk
import org.junit.AfterClass
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Ignore
import org.junit.Test
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Tests of [StationarityDetector] on streams synthesised by [SensorStreamSimulator] from analytic
 * trajectories, at 50, 200 and 500 Hz, with ideal sensors and with injected bias and noise.
 *
 * Times in the assertions follow from the settings: the window is valid once the samples span
 * 80 % of it and the stationary state needs the dwell time on top, so with the defaults (0.5 s
 * and 0.25 s) rest is first reported 0.65 s after the first sample.
 */
class StationarityDetectorTest {

    @Test
    fun constructor_whenDefaultSettings_isNotStationary() {
        val detector = StationarityDetector()

        assertEquals(StationarityDetectorSettings(), detector.settings)
        assertEquals(
            StationarityDetectorSettings.DEFAULT_GRAVITY_NORM, detector.expectedGravityNorm, 0.0
        )
        assertNotStationary(detector)
        assertStatisticsNotAvailable(detector)
        assertEquals(0, detector.windowSampleCount)
    }

    @Test
    fun expectedGravityNorm_followsSettings() {
        val location = mockk<Location>()
        every { location.latitude } returns 40.4
        every { location.longitude } returns -3.7
        every { location.altitude } returns 650.0
        val modelled = NEDGravityEstimator.estimateGravityAndReturnNew(location.toNEDPosition()).norm
        // the model must differ from standard gravity for the test to mean anything
        assertTrue(abs(modelled - StationarityDetectorSettings.DEFAULT_GRAVITY_NORM) > 1e-3)

        val detector = StationarityDetector(StationarityDetectorSettings(location = location))
        assertEquals(modelled, detector.expectedGravityNorm, 0.0)

        // a measured norm wins over the location
        detector.settings = StationarityDetectorSettings(location = location, gravityNorm = 9.79)
        assertEquals(9.79, detector.expectedGravityNorm, 0.0)

        detector.settings = StationarityDetectorSettings()
        assertEquals(
            StationarityDetectorSettings.DEFAULT_GRAVITY_NORM, detector.expectedGravityNorm, 0.0
        )
    }

    @Test
    fun process_whenWrongGravity_isNotStationary() {
        // the specific force magnitude test: a gravity norm off by more than the exit threshold
        val detector = StationarityDetector(StationarityDetectorSettings(gravityNorm = 8.5))
        val samples = SensorStreamSimulator.simulate(Trajectories.staticFlat(3.0), 200)
        for (sample in samples) {
            assertEquals(0.0, feed(detector, sample), 0.0)
            assertNotStationary(detector)
        }
        assertEquals(SensorStreamSimulator.GRAVITY - 8.5, detector.specificForceMagnitudeError, 1e-5)
        assertEquals(detector.specificForceMagnitudeError / 0.5, detector.worstRatio, 1e-9)
        assertTrue(detector.worstRatio > detector.settings.hysteresisRatio)
    }

    @Test
    fun process_whenRestWithIdealSensors_becomesStationaryAfterWindowAndDwell() {
        for (rate in RATES) {
            for (start in startAttitudes()) {
                val detector = StationarityDetector()
                val samples = SensorStreamSimulator.simulate(Trajectories.staticAt(start, 5.0), rate)
                for (sample in samples) {
                    val confidence = feed(detector, sample)
                    val t = seconds(sample)
                    val message = "rate $rate t $t"
                    assertEquals(message, confidence, detector.confidence, 0.0)
                    if (t < WINDOW_VALID_SECONDS + DWELL_SECONDS - 1.5 / rate) {
                        assertEquals(message, 0.0, confidence, 0.0)
                        assertNotStationary(detector)
                    } else if (t > WINDOW_VALID_SECONDS + DWELL_SECONDS + 1.5 / rate) {
                        assertTrue(message, detector.isStationary)
                        // ideal sensors: only the rounding of the measurements to float remains
                        assertTrue("$message confidence $confidence", confidence > 0.9999)
                        assertTrue(message, confidence <= 1.0)
                        assertEquals(
                            message,
                            WINDOW_VALID_SECONDS,
                            seconds(checkNotNull(detector.stationarySinceNanos)),
                            1.5 / rate
                        )
                    }
                }
                assertTrue(detector.worstRatio < 1e-3)
                // the window holds its length in time, whatever the rate
                assertEquals(rate / 2 + 1, detector.windowSampleCount)
            }
        }
    }

    @Test
    fun process_whenRestWithSensorErrors_staysStationary() {
        // the consumer-grade errors of the issue: 0.05 m/s² and 0.5 °/s of bias on every axis
        val consumerGrade = ImuErrorModel(
            accelerometerBias = doubleArrayOf(0.05, 0.05, 0.05),
            accelerometerNoiseStd = 0.01,
            gyroscopeBias = DoubleArray(3) { Math.toRadians(0.5) },
            gyroscopeNoiseStd = 0.001
        )
        val cases = listOf(
            Triple("typical phone", ImuErrorModel.TYPICAL_PHONE, 0.9),
            // the gyroscope bias uses 65 % of the gyroscope mean threshold, hence the lower value
            Triple("consumer grade", consumerGrade, 0.7)
        )
        for (rate in RATES) {
            for ((name, errors, minConfidence) in cases) {
                for (start in startAttitudes()) {
                    val detector = StationarityDetector()
                    val samples = SensorStreamSimulator.simulate(
                        Trajectories.staticAt(start, 20.0), rate, errors, timestampJitterNs = 100_000
                    )
                    for (sample in samples) {
                        val confidence = feed(detector, sample)
                        if (seconds(sample) > WINDOW_VALID_SECONDS + DWELL_SECONDS + 1.5 / rate) {
                            val message = "$name rate $rate t ${seconds(sample)} c $confidence"
                            assertTrue(message, detector.isStationary)
                            assertTrue(message, confidence > minConfidence)
                        }
                    }
                }
            }
        }
    }

    @Test
    fun process_whenUncalibratedMeasurements_subtractsReportedBias() {
        val samples = SensorStreamSimulator.simulate(Trajectories.staticFlat(3.0), 200)
        val withBias = StationarityDetector()
        val ignoringBias = StationarityDetector()
        for (sample in samples) {
            // Android: uncalibrated = calibrated + bias
            val accelerometer = AccelerometerSensorMeasurement(
                sample.accelerometer[0].toFloat() + 1.0f,
                sample.accelerometer[1].toFloat() - 0.5f,
                sample.accelerometer[2].toFloat() + 0.7f,
                1.0f, -0.5f, 0.7f, sample.timestampNs
            )
            val gyroscope = GyroscopeSensorMeasurement(
                sample.gyroscope[0].toFloat() + 0.1f,
                sample.gyroscope[1].toFloat() - 0.2f,
                sample.gyroscope[2].toFloat() + 0.05f,
                0.1f, -0.2f, 0.05f, sample.timestampNs
            )
            withBias.process(accelerometer, gyroscope, sample.timestampNs)
            ignoringBias.process(
                accelerometer.ax.toDouble(), accelerometer.ay.toDouble(), accelerometer.az.toDouble(),
                gyroscope.wx.toDouble(), gyroscope.wy.toDouble(), gyroscope.wz.toDouble(),
                sample.timestampNs
            )
        }
        assertTrue(withBias.isStationary)
        assertTrue(withBias.confidence > 0.999)
        assertNotStationary(ignoringBias)
    }

    @Test
    fun process_whenSteadyRotation_isNotStationary() {
        // The bug of the issue: a device turning steadily about the vertical on a table has a
        // constant specific force and a constant angular rate, so the magnitude test and both
        // variance tests pass. Only the mean of the gyroscope tells it from rest.
        val noisy = ImuErrorModel(accelerometerNoiseStd = 0.01, gyroscopeNoiseStd = 0.001)
        for (rate in RATES) {
            for (errors in listOf(ImuErrorModel.NONE, noisy, ImuErrorModel.TYPICAL_PHONE)) {
                for (degreesPerSecond in doubleArrayOf(3.0, 10.0, 90.0)) {
                    val rotationRate = Math.toRadians(degreesPerSecond)
                    val detector = StationarityDetector()
                    val samples = SensorStreamSimulator.simulate(
                        Trajectories.rotationAboutBodyAxis(Z_AXIS, rotationRate, IDENTITY, 5.0),
                        rate,
                        errors
                    )
                    for (sample in samples) {
                        assertEquals(0.0, feed(detector, sample), 0.0)
                        assertNotStationary(detector)
                    }
                    val settings = detector.settings
                    assertEquals(rotationRate, detector.gyroscopeMean, 0.1 * rotationRate)
                    assertTrue(detector.worstRatio >= settings.hysteresisRatio)
                    // every other test passes
                    assertTrue(detector.specificForceMagnitudeError < settings.gravityTolerance)
                    assertTrue(
                        detector.accelerometerVariance < settings.accelerometerVarianceFactor *
                                square(settings.accelerometerNoiseStandardDeviation)
                    )
                    assertTrue(
                        detector.gyroscopeVariance < settings.gyroscopeVarianceFactor *
                                square(settings.gyroscopeNoiseStandardDeviation)
                    )
                }
            }
        }
    }

    @Test
    fun process_whenRotationSlowerThanBiasTolerance_isStationaryUnlessToleranceIsLowered() {
        // Documented limit: a rotation is indistinguishable from a gyroscope bias, so rotations
        // under the gyroscope mean threshold (3 σg + bias tolerance = 0.023 rad/s by default)
        // are reported as rest. With a compensated bias the tolerance can be removed.
        val rotationRate = Math.toRadians(0.5)
        for (rate in RATES) {
            val samples = SensorStreamSimulator.simulate(
                Trajectories.rotationAboutBodyAxis(Z_AXIS, rotationRate, IDENTITY, 3.0), rate
            )
            val tolerant = StationarityDetector()
            val strict =
                StationarityDetector(StationarityDetectorSettings(gyroscopeBiasTolerance = 0.0))
            for (sample in samples) {
                feed(tolerant, sample)
                assertEquals(0.0, feed(strict, sample), 0.0)
            }
            assertTrue(tolerant.isStationary)
            assertNotStationary(strict)
        }
    }

    @Test
    fun process_whenConstantVelocity_cannotBeToldFromRest() {
        // Documented limit: an IMU measures specific force and angular rate, which are the same
        // at rest and in uniform motion. A device moving at a constant 1 m/s gives exactly the
        // stream of a device at rest and is therefore reported as stationary.
        for (rate in RATES) {
            val moving = SensorStreamSimulator.simulate(
                constantVelocity(doubleArrayOf(0.8, -0.6, 0.0), 5.0), rate, ImuErrorModel.TYPICAL_PHONE
            )
            val resting = SensorStreamSimulator.simulate(
                Trajectories.staticFlat(5.0), rate, ImuErrorModel.TYPICAL_PHONE
            )
            val movingDetector = StationarityDetector()
            val restingDetector = StationarityDetector()
            for (i in moving.indices) {
                assertEquals(1.0, speed(moving[i]), 1e-12)
                assertEquals(
                    feed(restingDetector, resting[i]), feed(movingDetector, moving[i]), 0.0
                )
                assertEquals(restingDetector.isStationary, movingDetector.isStationary)
            }
            assertTrue(movingDetector.isStationary)
            assertTrue(movingDetector.confidence > 0.9)
        }
    }

    @Test
    fun process_whenGentleMotionBetweenRests_isStationaryOnlyAtRest() {
        // rest 2 s, move 0.5 m in 1 or 2 s with a raised-cosine speed profile, rest 3 s
        for (rate in RATES) {
            for (errors in listOf(ImuErrorModel.NONE, ImuErrorModel.TYPICAL_PHONE)) {
                for (axis in 0 until 3) {
                    for (moveSeconds in doubleArrayOf(1.0, 2.0)) {
                        checkRestMoveRest(rate, errors, axis, moveSeconds)
                    }
                }
            }
        }
    }

    @Ignore(
        "Known limit of the detection rule (#17): a 0.5 m move spread over 4 s accelerates at " +
                "0.2 m/s² at most and changes slowly with respect to the 0.5 s window, so the " +
                "magnitude and variance tests pass and the device is reported stationary at up " +
                "to 0.25 m/s. Telling it apart needs more than the four windowed statistics."
    )
    @Test
    fun process_whenVerySlowMotionBetweenRests_isStationaryOnlyAtRest() {
        for (rate in RATES) {
            for (axis in 0 until 3) {
                checkRestMoveRest(rate, ImuErrorModel.TYPICAL_PHONE, axis, 4.0)
            }
        }
    }

    @Test
    fun process_whenHandHeldTremor_isStationaryOnlyWithTremorTolerance() {
        // a hand-held device wobbles by a fraction of a degree about a fixed point: its angular
        // rate is far above the sensor noise, but it has no velocity. The default tremor
        // tolerance takes it as rest; thresholds made of sensor noise only never do
        for (rate in RATES) {
            val tolerant = StationarityDetector()
            val strict =
                StationarityDetector(StationarityDetectorSettings(gyroscopeTremorTolerance = 0.0))
            val samples = SensorStreamSimulator.simulate(
                Trajectories.handHeldTremor(1, Math.toRadians(0.2), 5.0, duration = 5.0),
                rate,
                ImuErrorModel.TYPICAL_PHONE
            )
            for (sample in samples) {
                feed(tolerant, sample)
                if (seconds(sample) > 1.0) {
                    assertTrue("rate $rate t ${seconds(sample)}", tolerant.isStationary)
                }
                assertEquals(0.0, feed(strict, sample), 0.0)
                assertNotStationary(strict)
            }
            val settings = tolerant.settings
            val noiseThreshold = settings.gyroscopeVarianceFactor *
                    square(settings.gyroscopeNoiseStandardDeviation)
            // the wobble is what the tolerance is for: above the noise threshold, under the
            // threshold with the tolerance
            assertTrue(tolerant.gyroscopeVariance > 100.0 * noiseThreshold)
            assertTrue(
                tolerant.gyroscopeVariance <
                        noiseThreshold + square(settings.gyroscopeTremorTolerance)
            )
            assertTrue(tolerant.worstRatio < settings.hysteresisRatio)
            assertTrue(strict.worstRatio > strict.settings.hysteresisRatio)
        }
    }

    @Test
    fun process_whenTremorLargerThanTolerance_isNotStationary() {
        // documented limit: a wobble of 0.5° at 5 Hz (an angular rate of 0.19 rad/s in standard
        // deviation) is above the default tolerance of 0.1 rad/s, and the gravity it tilts raises the accelerometer variance
        for (rate in RATES) {
            val detector = StationarityDetector()
            val samples = SensorStreamSimulator.simulate(
                Trajectories.handHeldTremor(1, Math.toRadians(0.5), 5.0, duration = 5.0),
                rate,
                ImuErrorModel.TYPICAL_PHONE
            )
            for (sample in samples) {
                assertEquals(0.0, feed(detector, sample), 0.0)
                assertNotStationary(detector)
            }
            assertTrue(detector.worstRatio > detector.settings.hysteresisRatio)
        }
    }

    @Test
    fun process_whenStatisticHoversAroundThreshold_doesNotChatter() {
        // A 10 Hz vertical vibration whose amplitude is modulated every 4 s, so the
        // accelerometer variance swings between 0.64 and 1.44 times its enter threshold.
        val threshold = StationarityDetectorSettings.DEFAULT_ACCELEROMETER_VARIANCE_FACTOR *
                square(StationarityDetectorSettings.DEFAULT_ACCELEROMETER_NOISE_STANDARD_DEVIATION)
        // a sinusoid of amplitude A on one axis has a mean per-axis variance of A² / 6
        val amplitude = sqrt(6.0 * threshold)
        val carrier = 2.0 * PI * 10.0
        val modulation = 2.0 * PI / 4.0
        val depth = 0.2
        // A (1 + m cos Ωt) cos ωt as a sum of cosines
        val trajectory = verticalVibration(
            doubleArrayOf(amplitude, amplitude * depth / 2.0, amplitude * depth / 2.0),
            doubleArrayOf(carrier, carrier - modulation, carrier + modulation),
            40.0
        )
        val noHysteresis = StationarityDetectorSettings(
            hysteresisRatio = 1.0, minimumDwellNanoseconds = 0L
        )
        val dwellOnly = StationarityDetectorSettings(
            hysteresisRatio = 1.0, minimumDwellNanoseconds = 3_000_000_000L
        )
        for (rate in RATES) {
            val samples = SensorStreamSimulator.simulate(trajectory, rate)

            // without hysteresis the state follows every swing
            val plain = StationarityDetector(noHysteresis)
            val plainChanges = countStateChanges(plain, samples)
            assertTrue("rate $rate changes $plainChanges", plainChanges >= 16)

            // with the defaults it enters once and stays: the exit threshold is never reached
            val detector = StationarityDetector()
            var minRatio = Double.MAX_VALUE
            var maxRatio = 0.0
            val changes = countStateChanges(detector, samples) {
                if (!detector.worstRatio.isNaN()) {
                    minRatio = minOf(minRatio, detector.worstRatio)
                    maxRatio = maxOf(maxRatio, detector.worstRatio)
                }
            }
            assertEquals("rate $rate", 1, changes)
            assertTrue(detector.isStationary)
            // the swing really crosses the enter threshold and stays under the exit one
            assertTrue("rate $rate min $minRatio", minRatio < 0.8)
            assertTrue("rate $rate max $maxRatio", maxRatio > 1.2 && maxRatio < 2.0)

            // a dwell time longer than the passing phases never lets it enter
            assertEquals(0, countStateChanges(StationarityDetector(dwellOnly), samples))
        }
    }

    @Test
    fun process_confidenceIsSmoothFunctionOfWorstMargin() {
        // The gyroscope variance test is disabled so a constant angular rate sets the margin:
        // r = rate / (3 σg + bias tolerance), enter at r = 1 and exit at r = 2.
        val settings = StationarityDetectorSettings(gyroscopeVarianceFactor = 1e9)
        val threshold = 3.0 * settings.gyroscopeNoiseStandardDeviation +
                settings.gyroscopeBiasTolerance
        var previous = 1.0
        for (ratio in doubleArrayOf(0.0, 0.25, 0.5, 0.75, 0.99, 1.25, 1.5, 1.75, 1.99)) {
            val detector = StationarityDetector(settings)
            // enter the stationary state at rest, then hold the rate until it fills the window
            feedConstant(detector, 0.0, 0.0, 2.0)
            assertEquals(1.0, detector.confidence, 1e-12)
            feedConstant(detector, ratio * threshold, 2.0, 4.0)

            val x = ratio / 2.0
            val expected = 1.0 - x * x * (3.0 - 2.0 * x)
            assertTrue("ratio $ratio", detector.isStationary)
            assertEquals(ratio, detector.worstRatio, 1e-9)
            assertEquals("ratio $ratio", expected, detector.confidence, 1e-9)
            assertTrue(detector.confidence in 0.0..1.0)
            assertTrue("ratio $ratio", detector.confidence <= previous)
            previous = detector.confidence

            // between the enter and exit thresholds the state is kept but never entered
            val fresh = StationarityDetector(settings)
            feedConstant(fresh, ratio * threshold, 0.0, 4.0)
            assertEquals("ratio $ratio", ratio < 1.0, fresh.isStationary)
        }
        // continuity at the exit threshold: the confidence has reached zero
        assertTrue(previous < 1e-3)

        val detector = StationarityDetector(settings)
        feedConstant(detector, 0.0, 0.0, 2.0)
        feedConstant(detector, 2.01 * threshold, 2.0, 4.0)
        assertNotStationary(detector)
    }

    @Test
    fun reset_discardsWindowAndState() {
        for (rate in RATES) {
            val samples = SensorStreamSimulator.simulate(
                Trajectories.staticFlat(6.0), rate, ImuErrorModel.TYPICAL_PHONE
            )
            val detector = StationarityDetector()
            val half = samples.size / 2
            for (i in 0 until half) {
                feed(detector, samples[i])
            }
            assertTrue(detector.isStationary)
            assertNotNull(detector.stationarySinceNanos)

            detector.reset()

            assertNotStationary(detector)
            assertStatisticsNotAvailable(detector)
            assertEquals(0, detector.windowSampleCount)
            assertEquals(StationarityDetectorSettings(), detector.settings)

            // after a reset it behaves as a new detector: window and dwell are needed again
            val fresh = StationarityDetector()
            for (i in half until samples.size) {
                assertEquals(feed(fresh, samples[i]), feed(detector, samples[i]), 0.0)
                assertEquals(fresh.isStationary, detector.isStationary)
                assertEquals(fresh.stationarySinceNanos, detector.stationarySinceNanos)
                val elapsed = seconds(samples[i]) - seconds(samples[half])
                if (elapsed < WINDOW_VALID_SECONDS + DWELL_SECONDS - 1.5 / rate) {
                    assertNotStationary(detector)
                }
            }
            assertTrue(detector.isStationary)
        }
    }

    @Test
    fun process_whenWindowChanges_bothSensorsFollowIt() {
        // A short burst on one sensor only keeps the detector out of the stationary state until
        // the burst has left the window. The gyroscope burst (10 rad/s) is far above the tremor
        // tolerance, so that a single sample of it is enough to leave and to stay out. The old ZUPT processors changed the accelerometer
        // window only; here the recovery time must follow the window for both sensors.
        for (rate in RATES) {
            for (windowSeconds in doubleArrayOf(0.3, 1.0)) {
                for (onGyroscope in booleanArrayOf(false, true)) {
                    val settings = StationarityDetectorSettings(
                        windowNanoseconds = (windowSeconds * NANOS).toLong()
                    )
                    val detector = StationarityDetector(settings)
                    val samples = SensorStreamSimulator.simulate(Trajectories.staticFlat(5.0), rate)
                    var firstStationary = Double.NaN
                    var recovered = Double.NaN
                    for (sample in samples) {
                        val t = seconds(sample)
                        val burst = t >= BURST_START_SECONDS && t < BURST_END_SECONDS
                        detector.process(
                            sample.accelerometer[0] + if (burst && !onGyroscope) 1.0 else 0.0,
                            sample.accelerometer[1],
                            sample.accelerometer[2],
                            sample.gyroscope[0] + if (burst && onGyroscope) 10.0 else 0.0,
                            sample.gyroscope[1],
                            sample.gyroscope[2],
                            sample.timestampNs
                        )
                        if (detector.isStationary && firstStationary.isNaN()) {
                            firstStationary = t
                        }
                        // the first one or two burst samples of a long window at a high rate
                        // do not reach the exit threshold yet, hence the 20 ms
                        if (t >= BURST_START_SECONDS + 0.02 &&
                            t < BURST_END_SECONDS + windowSeconds
                        ) {
                            assertNotStationary(detector)
                        }
                        if (detector.isStationary && t >= BURST_END_SECONDS && recovered.isNaN()) {
                            recovered = t
                        }
                    }
                    val message = "rate $rate window $windowSeconds gyroscope $onGyroscope"
                    assertEquals(message, 0.8 * windowSeconds + DWELL_SECONDS, firstStationary, 1.5 / rate)
                    assertEquals(
                        message,
                        BURST_END_SECONDS + windowSeconds + DWELL_SECONDS,
                        recovered,
                        2.5 / rate
                    )
                }
            }
        }
    }

    @Test
    fun settings_whenChangedWhileRunning_applyFromNextSample() {
        for (rate in RATES) {
            val samples = SensorStreamSimulator.simulate(Trajectories.staticFlat(6.0), rate)
            val detector = StationarityDetector()
            var enlargedAt = Double.NaN
            var recovered = Double.NaN
            for (sample in samples) {
                val t = seconds(sample)
                if (t >= 2.0 && enlargedAt.isNaN()) {
                    assertTrue(detector.isStationary)
                    assertEquals(rate / 2 + 1, detector.windowSampleCount)
                    // a longer window is not filled yet: nothing is detected until it is
                    detector.settings = detector.settings.copy(windowNanoseconds = 2_000_000_000L)
                    enlargedAt = t
                    feed(detector, sample)
                    assertNotStationary(detector)
                    assertStatisticsNotAvailable(detector)
                    continue
                }
                feed(detector, sample)
                if (!enlargedAt.isNaN() && detector.isStationary && recovered.isNaN()) {
                    recovered = t
                }
            }
            // the samples already held are kept: 0.5 s were there, 1.6 s are needed, plus dwell
            assertEquals(enlargedAt + 1.1 + DWELL_SECONDS, recovered, 2.5 / rate)
            assertEquals(2 * rate + 1, detector.windowSampleCount)

            // a shorter window drops the oldest samples and keeps the state
            val since = detector.stationarySinceNanos
            detector.settings = detector.settings.copy(windowNanoseconds = 200_000_000L)
            val last = samples.last()
            detector.process(
                last.accelerometer[0], last.accelerometer[1], last.accelerometer[2],
                last.gyroscope[0], last.gyroscope[1], last.gyroscope[2],
                last.timestampNs + NANOS.toLong() / rate
            )
            assertTrue(detector.isStationary)
            assertEquals(since, detector.stationarySinceNanos)
            assertEquals(rate / 5 + 1, detector.windowSampleCount)
        }
    }

    @Test
    fun process_whenNotFiniteInput_returnsZeroAndRestarts() {
        val samples = SensorStreamSimulator.simulate(Trajectories.staticFlat(4.0), 200)
        for (component in 0 until 6) {
            for (invalid in doubleArrayOf(Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY)) {
                val detector = StationarityDetector()
                var invalidAt = Double.NaN
                for (sample in samples) {
                    val t = seconds(sample)
                    if (t >= 2.0 && invalidAt.isNaN()) {
                        assertTrue(detector.isStationary)
                        val values = sample.accelerometer + sample.gyroscope
                        values[component] = invalid
                        val confidence = detector.process(
                            values[0], values[1], values[2], values[3], values[4], values[5],
                            sample.timestampNs
                        )
                        assertEquals(0.0, confidence, 0.0)
                        assertNotStationary(detector)
                        assertStatisticsNotAvailable(detector)
                        assertEquals(0, detector.windowSampleCount)
                        invalidAt = t
                        continue
                    }
                    val confidence = feed(detector, sample)
                    assertFalse(confidence.isNaN())
                    if (!invalidAt.isNaN() &&
                        t - invalidAt < WINDOW_VALID_SECONDS + DWELL_SECONDS - 0.01
                    ) {
                        assertEquals(0.0, confidence, 0.0)
                        assertNotStationary(detector)
                    }
                }
                // it recovers once a whole window of valid samples is available
                assertTrue(detector.isStationary)
            }
        }
    }

    @Test
    fun process_whenNanMeasurement_returnsZero() {
        val detector = StationarityDetector()
        val samples = SensorStreamSimulator.simulate(Trajectories.staticFlat(2.0), 50)
        for (sample in samples) {
            feed(detector, sample)
        }
        assertTrue(detector.isStationary)

        val timestamp = samples.last().timestampNs + 20_000_000L
        val confidence = detector.process(
            AccelerometerSensorMeasurement(0.0f, 0.0f, 9.8f, timestamp = timestamp),
            GyroscopeSensorMeasurement(0.0f, Float.NaN, 0.0f, timestamp = timestamp),
            timestamp
        )

        assertEquals(0.0, confidence, 0.0)
        assertNotStationary(detector)
    }

    @Test
    fun process_whenWindowIsNotFilled_returnsZero() {
        // first sample: a window with a single sample has no variance
        val detector = StationarityDetector()
        assertEquals(0.0, detector.process(0.0, 0.0, GRAVITY, 0.0, 0.0, 0.0, 0L), 0.0)
        assertNotStationary(detector)
        assertStatisticsNotAvailable(detector)
        assertEquals(1, detector.windowSampleCount)

        // samples further apart than the window: it never holds two of them
        for (i in 1..20) {
            assertEquals(
                0.0, detector.process(0.0, 0.0, GRAVITY, 0.0, 0.0, 0.0, i * 600_000_000L), 0.0
            )
            assertNotStationary(detector)
            assertEquals(1, detector.windowSampleCount)
        }

        // a gap in an otherwise valid stream empties the window
        val samples = SensorStreamSimulator.simulate(Trajectories.staticFlat(2.0), 200)
        val gapped = StationarityDetector()
        for (sample in samples) {
            feed(gapped, sample)
        }
        assertTrue(gapped.isStationary)
        val afterGap = samples.last().timestampNs + 2_000_000_000L
        assertEquals(0.0, gapped.process(0.0, 0.0, GRAVITY, 0.0, 0.0, 0.0, afterGap), 0.0)
        assertNotStationary(gapped)
        assertEquals(1, gapped.windowSampleCount)
    }

    @Test
    fun process_whenTimestampDoesNotAdvance_ignoresOrRestarts() {
        val samples = SensorStreamSimulator.simulate(Trajectories.staticFlat(2.0), 200)
        val detector = StationarityDetector()
        for (sample in samples) {
            feed(detector, sample)
        }
        assertTrue(detector.isStationary)
        val confidence = detector.confidence
        val count = detector.windowSampleCount
        val last = samples.last().timestampNs

        // repeated timestamp: the sample is ignored, even if it shows motion
        assertEquals(confidence, detector.process(5.0, 0.0, GRAVITY, 1.0, 0.0, 0.0, last), 0.0)
        assertTrue(detector.isStationary)
        assertEquals(count, detector.windowSampleCount)

        // timestamp going back (sensor restarted): the detector starts again
        assertEquals(0.0, detector.process(0.0, 0.0, GRAVITY, 0.0, 0.0, 0.0, last - 1L), 0.0)
        assertNotStationary(detector)
        assertEquals(1, detector.windowSampleCount)
    }

    @Test
    fun process_whenRestWithLargeAccelerometerBias_isStationary() {
        // an uncalibrated accelerometer 0.3 m/s² off along gravity, in either sense: the device
        // must still be found at rest, or the filter would never correct anything on it
        for (bias in doubleArrayOf(0.3, -0.3)) {
            val errors = ImuErrorModel(
                accelerometerBias = doubleArrayOf(0.0, 0.0, bias),
                accelerometerNoiseStd = 0.015,
                gyroscopeNoiseStd = 0.001
            )
            val samples =
                SensorStreamSimulator.simulate(Trajectories.staticFlat(3.0), 200, errors, seed = 1L)
            val detector = StationarityDetector()
            for (sample in samples) {
                feed(detector, sample)
            }
            assertTrue("bias $bias", detector.isStationary)
            assertEquals("bias $bias", 0.3, detector.specificForceMagnitudeError, 0.01)
        }
    }

    private fun checkRestMoveRest(rate: Int, errors: ImuErrorModel, axis: Int, moveSeconds: Double) {
        val message = "rate $rate axis $axis move $moveSeconds s"
        val detector = StationarityDetector()
        val samples = SensorStreamSimulator.simulate(
            restMoveRest(axis, 0.5, MOVE_START_SECONDS, moveSeconds, 3.0), rate, errors
        )
        val moveEnd = MOVE_START_SECONDS + moveSeconds
        var left = Double.NaN
        var returned = Double.NaN
        for (sample in samples) {
            feed(detector, sample)
            val t = seconds(sample)
            if (t > 1.0 && t <= MOVE_START_SECONDS) {
                assertTrue("$message t $t", detector.isStationary)
            }
            if (detector.isStationary) {
                // never stationary while really moving
                assertTrue("$message t $t speed ${speed(sample)}", speed(sample) < 0.05)
            } else if (t > MOVE_START_SECONDS && left.isNaN()) {
                left = t
            }
            if (detector.isStationary && t > moveEnd && returned.isNaN()) {
                returned = t
            }
            if (!returned.isNaN()) {
                assertTrue("$message t $t", detector.isStationary)
            }
        }
        assertEquals(0.5, samples.last().truth.positionEnu[axis], 1e-9)
        assertTrue("$message left at $left", left - MOVE_START_SECONDS < 0.2)
        assertTrue("$message returned at $returned", returned - moveEnd < 1.0)
    }

    private fun feed(detector: StationarityDetector, sample: SimulatedSample): Double =
        detector.process(
            AccelerometerSensorMeasurement(
                sample.accelerometer[0].toFloat(),
                sample.accelerometer[1].toFloat(),
                sample.accelerometer[2].toFloat(),
                timestamp = sample.timestampNs
            ),
            GyroscopeSensorMeasurement(
                sample.gyroscope[0].toFloat(),
                sample.gyroscope[1].toFloat(),
                sample.gyroscope[2].toFloat(),
                timestamp = sample.timestampNs
            ),
            sample.timestampNs
        )

    /**
     * Feeds a device at rest and flat turning at a constant rate about its z axis, at 200 Hz,
     * from [fromSeconds] (inclusive) to [toSeconds] (exclusive).
     */
    private fun feedConstant(
        detector: StationarityDetector,
        angularRate: Double,
        fromSeconds: Double,
        toSeconds: Double
    ) {
        val period = 5_000_000L
        var timestamp = (fromSeconds * NANOS).toLong()
        while (timestamp < (toSeconds * NANOS).toLong()) {
            detector.process(0.0, 0.0, GRAVITY, 0.0, 0.0, angularRate, timestamp)
            timestamp += period
        }
    }

    private fun countStateChanges(
        detector: StationarityDetector,
        samples: List<SimulatedSample>,
        onSample: () -> Unit = {}
    ): Int {
        var changes = 0
        var previous = false
        for (sample in samples) {
            feed(detector, sample)
            onSample()
            if (detector.isStationary != previous) {
                changes++
            }
            previous = detector.isStationary
        }
        return changes
    }

    private fun assertNotStationary(detector: StationarityDetector) {
        assertFalse(detector.isStationary)
        assertNull(detector.stationarySinceNanos)
        assertEquals(0.0, detector.confidence, 0.0)
    }

    private fun assertStatisticsNotAvailable(detector: StationarityDetector) {
        assertTrue(detector.worstRatio.isNaN())
        assertTrue(detector.specificForceMagnitudeError.isNaN())
        assertTrue(detector.accelerometerVariance.isNaN())
        assertTrue(detector.gyroscopeMean.isNaN())
        assertTrue(detector.gyroscopeVariance.isNaN())
    }

    private fun startAttitudes(): List<Quaternion> = listOf(
        IDENTITY,
        ScenarioSupport.axisAngle(doubleArrayOf(1.0, 0.0, 0.0), PI / 2.0),
        ScenarioSupport.distinctStart()
    )

    private fun seconds(sample: SimulatedSample) = seconds(sample.timestampNs)

    private fun seconds(timestamp: Long) =
        (timestamp - SensorStreamSimulator.START_TIMESTAMP_NS) / NANOS

    private fun speed(sample: SimulatedSample): Double {
        val v = sample.truth.velocityEnu
        return sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    }

    private fun square(value: Double) = value * value

    /**
     * Flat device moving at a constant velocity (ENU, m/s): no acceleration and no rotation.
     */
    private fun constantVelocity(velocityEnu: DoubleArray, duration: Double) = object : Trajectory {
        override val durationSeconds = duration

        override fun truthAt(t: Double) = TruthState(
            IDENTITY, DoubleArray(3) { velocityEnu[it] * t }, velocityEnu.copyOf()
        )

        override fun angularRateDevice(t: Double) = doubleArrayOf(0.0, 0.0, 0.0)

        override fun accelerationEnu(t: Double) = doubleArrayOf(0.0, 0.0, 0.0)
    }

    /**
     * Flat device at rest until [startSeconds], then moving [distance] meters along one ENU axis
     * in [moveSeconds] and at rest again for [restSeconds]. The speed is the raised cosine
     * `v(τ) = V/2 (1 − cos(2π τ / D))` with `V = 2 distance / D`, so speed and acceleration are
     * continuous: `p(τ) = V/2 (τ − sin(w τ) / w)` and `a(τ) = V/2 w sin(w τ)`, `w = 2π / D`.
     */
    private fun restMoveRest(
        axis: Int,
        distance: Double,
        startSeconds: Double,
        moveSeconds: Double,
        restSeconds: Double
    ): Trajectory {
        val w = 2.0 * PI / moveSeconds
        val halfPeak = distance / moveSeconds
        fun along(value: Double) = DoubleArray(3) { if (it == axis) value else 0.0 }
        return object : Trajectory {
            override val durationSeconds = startSeconds + moveSeconds + restSeconds

            override fun truthAt(t: Double): TruthState {
                val tau = t - startSeconds
                val position = when {
                    tau <= 0.0 -> 0.0
                    tau >= moveSeconds -> distance
                    else -> halfPeak * (tau - sin(w * tau) / w)
                }
                val velocity =
                    if (tau <= 0.0 || tau >= moveSeconds) 0.0 else halfPeak * (1.0 - cos(w * tau))
                return TruthState(IDENTITY, along(position), along(velocity))
            }

            override fun angularRateDevice(t: Double) = doubleArrayOf(0.0, 0.0, 0.0)

            override fun accelerationEnu(t: Double): DoubleArray {
                val tau = t - startSeconds
                return along(
                    if (tau <= 0.0 || tau >= moveSeconds) 0.0 else halfPeak * w * sin(w * tau)
                )
            }
        }
    }

    /**
     * Flat device vibrating along the ENU up axis with acceleration `Σ A_i cos(w_i t)`, hence
     * `v = Σ A_i sin(w_i t) / w_i` and `p = Σ A_i (1 − cos(w_i t)) / w_i²`.
     */
    private fun verticalVibration(
        amplitudes: DoubleArray,
        angularFrequencies: DoubleArray,
        duration: Double
    ) = object : Trajectory {
        override val durationSeconds = duration

        private fun sum(term: (Double, Double) -> Double): Double {
            var result = 0.0
            for (i in amplitudes.indices) {
                result += term(amplitudes[i], angularFrequencies[i])
            }
            return result
        }

        override fun truthAt(t: Double) = TruthState(
            IDENTITY,
            doubleArrayOf(0.0, 0.0, sum { a, w -> a * (1.0 - cos(w * t)) / (w * w) }),
            doubleArrayOf(0.0, 0.0, sum { a, w -> a * sin(w * t) / w })
        )

        override fun angularRateDevice(t: Double) = doubleArrayOf(0.0, 0.0, 0.0)

        override fun accelerationEnu(t: Double) =
            doubleArrayOf(0.0, 0.0, sum { a, w -> a * cos(w * t) })
    }

    private companion object {
        val RATES = intArrayOf(50, 200, 500)

        val Z_AXIS = doubleArrayOf(0.0, 0.0, 1.0)

        val IDENTITY: Quaternion
            get() = Quaternion(1.0, 0.0, 0.0, 0.0)

        const val GRAVITY = SensorStreamSimulator.GRAVITY

        const val NANOS = 1.0e9

        /** Time span from which the default 0.5 s window is valid (80 % of it). */
        const val WINDOW_VALID_SECONDS = 0.4

        /** Default dwell time. */
        const val DWELL_SECONDS = 0.25

        const val MOVE_START_SECONDS = 2.0

        const val BURST_START_SECONDS = 2.0

        const val BURST_END_SECONDS = 2.1

        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
