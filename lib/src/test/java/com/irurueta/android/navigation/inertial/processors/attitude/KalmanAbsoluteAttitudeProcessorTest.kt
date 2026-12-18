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


package com.irurueta.android.navigation.inertial.processors.attitude

import android.location.Location
import com.irurueta.algebra.CholeskyDecomposer
import com.irurueta.algebra.Matrix
import com.irurueta.algebra.Utils
import com.irurueta.android.navigation.inertial.ENUtoNEDConverter
import com.irurueta.android.navigation.inertial.processors.uncertainty.AttitudeCovariance
import com.irurueta.android.navigation.inertial.processors.uncertainty.AttitudeErrorFrame
import com.irurueta.android.navigation.inertial.simulation.AttitudeRunner
import com.irurueta.android.navigation.inertial.processors.attitude.kalman.KalmanMagnetometerCorrector
import com.irurueta.android.testutils.getPrivateProperty
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.Metrics
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.SimulatedSample
import com.irurueta.android.navigation.inertial.simulation.Trajectories
import com.irurueta.android.navigation.inertial.simulation.toSyncedAccelerometerGyroscope
import com.irurueta.android.navigation.inertial.simulation.toSyncedAccelerometerGyroscopeMagnetometer
import com.irurueta.android.navigation.inertial.simulation.scenarios.ScenarioSupport
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.inertial.calibration.AccelerationTriad
import com.irurueta.navigation.inertial.wmm.WMMEarthMagneticFluxDensityEstimator
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import java.util.Date
import kotlin.math.abs

/**
 * Tests [KalmanAbsoluteAttitudeProcessor] with ground-truth streams from the simulation fixture.
 *
 * The simulator reports device attitude in an ENU world frame (Android convention), so processor
 * results (device to NED) are converted to ENU before being compared with the truth.
 */
@RunWith(RobolectricTestRunner::class)
class KalmanAbsoluteAttitudeProcessorTest {
    @Test
    fun constructor_whenDefault_hasExpectedDefaults() {
        val processor = KalmanAbsoluteAttitudeProcessor()

        assertTrue(processor.useMagnetometer)
        assertFalse(processor.isInitialized)
        assertEquals(KalmanAbsoluteAttitudeProcessor.EARTH_GRAVITY, processor.gravityNorm, 0.0)
        assertEquals(
            KalmanAbsoluteAttitudeProcessor.DEFAULT_ACCELERATION_GATE,
            processor.accelerationGate,
            0.0
        )
        assertEquals(0.0, processor.timeIntervalSeconds, 0.0)
        assertNull(processor.processorListener)
        assertNotNull(processor.eulerAngles)
        assertNotNull(processor.nedAttitudeCovariance)
    }

    @Test
    fun initialCovariance_isNonZeroSymmetricPositiveSemidefinite() {
        val processor = KalmanAbsoluteAttitudeProcessor()

        val p = processor.kalmanErrorCovariance
        for (i in 0 until 9) {
            assertTrue(p.getElementAt(i, i) > 0.0)
        }
        assertPsd(p)
    }

    @Test
    fun process_whenFirstSample_initializesAttitudeFromLeveling() {
        val start = ScenarioSupport.distinctStart()
        val samples = SensorStreamSimulator.simulate(Trajectories.staticAt(start, 1.0), 50)
        val processor = KalmanAbsoluteAttitudeProcessor()

        assertTrue(feed(processor, samples[0]))

        assertTrue(processor.isInitialized)
        // without noise, roll, pitch and heading of the first sample are exact
        assertEquals(0.0, errorDeg(processor, samples[0]), 0.05)
    }

    @Test
    fun process_whenFirstSampleAndNoMagnetometer_yawIsZeroAndTiltIsExact() {
        val start = ScenarioSupport.distinctStart()
        val samples = SensorStreamSimulator.simulate(Trajectories.staticAt(start, 1.0), 50)
        val processor = KalmanAbsoluteAttitudeProcessor(useMagnetometer = false)

        assertTrue(feed(processor, samples[0], useMagnetometer = false))

        val angles = processor.eulerAngles
        assertNotNull(angles)
        assertEquals(0.0, angles!![2], 1e-9)
        // gravity must be reproduced by the initial attitude: C_b_n * f_body = [0, 0, -g] in NED
        val expectedDown = Math.toDegrees(Metrics.attitudeErrorRad(enu(processor), start))
        // only the heading may differ
        assertTrue(expectedDown > 0.0)
        val tilt = tiltError(processor, samples[0])
        assertEquals(0.0, tilt, 0.05)
    }

    @Test
    fun process_whenStaticTiltedWithMagnetometer_convergesToTruth() {
        val start = ScenarioSupport.distinctStart()
        for (rate in intArrayOf(50, 200, 500)) {
            val samples =
                SensorStreamSimulator.simulate(Trajectories.staticAt(start, 5.0), rate)
            val processor = KalmanAbsoluteAttitudeProcessor()

            val errors = run(processor, samples)

            assertEquals("rate $rate", samples.size, errors.size)
            assertTrue("rate $rate max ${maxAfter(errors, 0)}", maxAfter(errors, 0) < 0.5)
        }
    }

    @Test
    fun process_whenStaticFlat_staysAtIdentity() {
        val samples = SensorStreamSimulator.simulate(Trajectories.staticFlat(5.0), 100)
        val processor = KalmanAbsoluteAttitudeProcessor()

        val errors = run(processor, samples)

        assertTrue(maxAfter(errors, 0) < 0.1)
        val angles = processor.eulerAngles!!
        // roll and pitch are zero when lying flat
        assertEquals(0.0, angles[0], Math.toRadians(0.1))
        assertEquals(0.0, angles[1], Math.toRadians(0.1))
    }

    @Test
    fun process_whenRotatingAboutBodyAxisWithNoise_tracksTruth() {
        val start = ScenarioSupport.distinctStart()
        val errorsModel = ImuErrorModel(
            accelerometerNoiseStd = 0.02,
            gyroscopeNoiseStd = 0.002,
            magnetometerNoiseStd = 0.3
        )
        for (axis in listOf(
            doubleArrayOf(1.0, 0.0, 0.0),
            doubleArrayOf(0.0, 1.0, 0.0),
            doubleArrayOf(0.0, 0.0, 1.0)
        )) {
            val trajectory =
                Trajectories.rotationAboutBodyAxis(axis, Math.toRadians(30.0), start, 10.0)
            val samples = SensorStreamSimulator.simulate(trajectory, 100, errorsModel)
            val processor = KalmanAbsoluteAttitudeProcessor()

            val errors = run(processor, samples)

            assertTrue("max ${maxAfter(errors, 0)}", maxAfter(errors, 0) < 3.0)
            assertTrue("final ${errors.last()}", errors.last() < 2.0)
        }
    }

    @Test
    fun process_whenRelativeMode_tracksTiltAndKeepsInitialHeadingOffset() {
        val start = ScenarioSupport.distinctStart()
        val samples = SensorStreamSimulator.simulate(Trajectories.staticAt(start, 5.0), 100)
        val processor = KalmanAbsoluteAttitudeProcessor(useMagnetometer = false)

        for (sample in samples) {
            assertTrue(feed(processor, sample, useMagnetometer = false))
            assertFalse(processor.isLastMagnetometerUpdateAccepted)
            assertEquals(0.0, tiltError(processor, sample), 0.05)
        }
        // the heading is arbitrary (zero) in relative mode, so it must stay at zero
        assertEquals(0.0, processor.eulerAngles!![2], 1e-3)
    }

    @Test
    fun process_whenGyroscopeBiasInjected_estimatedBiasConverges() {
        val start = ScenarioSupport.distinctStart()
        // device frame bias (rad/s)
        val bias = doubleArrayOf(0.01, -0.006, 0.004)
        val samples = SensorStreamSimulator.simulate(
            Trajectories.staticAt(start, 120.0), 50, ImuErrorModel(gyroscopeBias = bias)
        )
        val processor = KalmanAbsoluteAttitudeProcessor()

        val errors = run(processor, samples)

        // attitude is kept accurate despite the bias
        assertTrue("max error ${maxAfter(errors, 500)}", maxAfter(errors, 500) < 1.0)
        // NED body frame: x <-> y swapped and z negated respect to the device frame
        val expected = doubleArrayOf(bias[1], bias[0], -bias[2])
        for (i in 0 until 3) {
            assertEquals("axis $i", expected[i], processor.bg.getElementAtIndex(i), 0.003)
        }
    }

    @Test
    fun process_whenListenerProvided_isInvokedAfterEveryProcessedSampleWithOutputs() {
        val samples = SensorStreamSimulator.simulate(Trajectories.staticFlat(1.0), 50)
        var count = 0
        var lastEuler: DoubleArray? = null
        var lastBias: Matrix? = null
        var lastCovariance: Matrix? = null
        var lastEulerCovariance: Matrix? = null
        var processorInListener: KalmanAbsoluteAttitudeProcessor? = null
        val processor = KalmanAbsoluteAttitudeProcessor(
            processorListener = KalmanAbsoluteAttitudeProcessor.OnProcessedListener { p, attitude, euler, covariance, eulerCovariance, gyroscopeBias, _ ->
                count++
                processorInListener = p
                assertSame(p.bodyAttitude, attitude)
                lastEuler = euler
                lastCovariance = covariance
                lastEulerCovariance = eulerCovariance
                lastBias = gyroscopeBias
            }
        )

        var processed = 0
        for (sample in samples) {
            if (feed(processor, sample)) {
                processed++
            }
        }

        assertEquals(samples.size, processed)
        assertEquals(processed, count)
        assertSame(processor, processorInListener)
        assertNotNull(lastEuler)
        assertNotNull(lastBias)
        assertEquals(3, lastBias!!.rows)
        // covariances are real values: non-zero and symmetric
        assertTrue(Utils.normF(lastCovariance!!) > 0.0)
        assertTrue(Utils.normF(lastEulerCovariance!!) > 0.0)
        assertEquals(
            0.0,
            Utils.normF(lastCovariance!!.subtractAndReturnNew(lastCovariance!!.transposeAndReturnNew())),
            1e-12
        )
        assertEquals(
            0.0,
            Utils.normF(
                lastEulerCovariance!!.subtractAndReturnNew(lastEulerCovariance!!.transposeAndReturnNew())
            ),
            1e-12
        )
        // quaternion covariance trace is bounded by the initial attitude uncertainty
        var trace = 0.0
        for (i in 0 until 4) {
            trace += lastCovariance!!.getElementAt(i, i)
        }
        assertTrue(trace < 0.2)
    }

    @Test
    fun outputs_whenFlagsDisabled_areNull() {
        val processor = KalmanAbsoluteAttitudeProcessor(
            computeExternalAcceleration = false,
            computeEulerAngles = false,
            computeCovariances = false,
            computeEulerAnglesCovariance = false
        )
        val samples = SensorStreamSimulator.simulate(Trajectories.staticFlat(0.2), 50)
        for (sample in samples) {
            feed(processor, sample)
        }

        assertNull(processor.eulerAngles)
        assertNull(processor.nedAttitudeCovariance)
        assertNull(processor.eulerAnglesCovariance)
        assertNull(processor.nedExternalAcceleration)
        assertFalse(processor.getEulerAngles(DoubleArray(3)))
        assertFalse(processor.getAttitudeCovariance(Matrix(4, 4)))
        assertFalse(processor.getEulerAnglesCovariance(Matrix(3, 3)))
        assertFalse(processor.getNedExternalAcceleration(AccelerationTriad()))
        assertFalse(processor.getEcefExternalAcceleration(AccelerationTriad()))
        assertFalse(processor.getBodyExternalAcceleration(AccelerationTriad()))
    }

    @Test
    fun outputs_whenEnabled_canBeRetrieved() {
        val processor = KalmanAbsoluteAttitudeProcessor()
        val samples = SensorStreamSimulator.simulate(Trajectories.staticFlat(0.5), 50)
        for (sample in samples) {
            feed(processor, sample)
        }

        val euler = DoubleArray(3)
        assertTrue(processor.getEulerAngles(euler))
        assertEquals(processor.eulerAngles!![2], euler[2], 0.0)
        val covariance = Matrix(4, 4)
        assertTrue(processor.getAttitudeCovariance(covariance))
        assertTrue(covariance.equals(processor.nedAttitudeCovariance, 0.0))
        val eulerCovariance = Matrix(3, 3)
        assertTrue(processor.getEulerAnglesCovariance(eulerCovariance))
        assertTrue(eulerCovariance.equals(processor.eulerAnglesCovariance, 0.0))
        val acceleration = AccelerationTriad()
        assertTrue(processor.getNedExternalAcceleration(acceleration))
        assertTrue(processor.getEcefExternalAcceleration(acceleration))
        assertTrue(processor.getBodyExternalAcceleration(acceleration))
        assertNotNull(processor.nedExternalAcceleration)
        assertNotNull(processor.ecefExternalAcceleration)
        assertNotNull(processor.bodyExternalAcceleration)
        // static: no external acceleration
        assertEquals(0.0, acceleration.norm, 0.2)
        // outputs are consistent attitudes
        assertEquals(1.0, processor.ecefAttitude.let { Math.sqrt(it.a * it.a + it.b * it.b + it.c * it.c + it.d * it.d) }, 1e-9)
        val inverse = processor.bodyAttitude.inverseAndReturnNew()
        assertEquals(0.0, Metrics.attitudeErrorRad(inverse, processor.nedAttitude), 1e-9)
    }

    @Test
    fun reset_returnsFilterToInitialState() {
        val start = ScenarioSupport.distinctStart()
        val samples = SensorStreamSimulator.simulate(
            Trajectories.staticAt(start, 5.0), 50,
            ImuErrorModel(gyroscopeBias = doubleArrayOf(0.01, 0.0, 0.0))
        )
        val fresh = KalmanAbsoluteAttitudeProcessor()
        val processor = KalmanAbsoluteAttitudeProcessor()
        run(processor, samples)
        assertTrue(processor.isInitialized)
        assertTrue(Utils.normF(processor.bg) > 0.0)

        processor.reset()

        assertFalse(processor.isInitialized)
        assertEquals(0.0, processor.timeIntervalSeconds, 0.0)
        assertEquals(0.0, Utils.normF(processor.bg), 0.0)
        assertEquals(0.0, Utils.normF(processor.ba), 0.0)
        assertEquals(0.0, Utils.normF(processor.nedAttitudeCovariance!!), 0.0)
        assertEquals(0.0, Metrics.attitudeErrorRad(processor.bodyAttitude, Quaternion()), 1e-12)
        assertTrue(processor.kalmanErrorCovariance.equals(fresh.kalmanErrorCovariance, 0.0))

        // the processor behaves exactly like a new one afterwards (no state is leaked)
        val errorsReset = run(processor, samples)
        val errorsFresh = run(fresh, samples)
        assertEquals(errorsFresh.size, errorsReset.size)
        for (i in errorsFresh.indices) {
            assertEquals(errorsFresh[i], errorsReset[i], 1e-9)
        }
        assertTrue(processor.bg.equals(fresh.bg, 1e-12))
    }

    @Test
    fun getAttitudeErrorCovariance_whenCovariancesDisabled_stillReturnsFilterCovariance() {
        val processor = KalmanAbsoluteAttitudeProcessor(computeCovariances = false)
        val samples = SensorStreamSimulator.simulate(Trajectories.staticFlat(0.5), 50)
        for (sample in samples) {
            feed(processor, sample)
        }
        assertTrue(processor.isInitialized)

        // the filter keeps its error covariance whatever computeCovariances
        val result = AttitudeCovariance()
        assertTrue(processor.getAttitudeErrorCovariance(result))
        assertEquals(AttitudeErrorFrame.BODY, result.frame)
        val p = processor.kalmanErrorCovariance
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                assertEquals(4.0 * p.getElementAt(i, j), result.covariance[i * 3 + j], 0.0)
            }
        }
        // the per-sample quaternion covariance is still not published
        assertNull(processor.nedAttitudeCovariance)
    }

    @Test
    fun getAttitudeErrorCovariance_whenNoSampleProcessed_returnsFalse() {
        val processor = KalmanAbsoluteAttitudeProcessor()

        assertFalse(processor.isInitialized)
        assertFalse(processor.getAttitudeErrorCovariance(AttitudeCovariance()))
    }

    @Test
    fun getAttitudeErrorCovariance_returnsFourTimesAttitudeBlockInBodyFrame() {
        val processor = KalmanAbsoluteAttitudeProcessor()
        val samples = SensorStreamSimulator.simulate(Trajectories.staticFlat(0.5), 50)
        for (sample in samples) {
            feed(processor, sample)
        }

        val result = AttitudeCovariance()
        result.frame = AttitudeErrorFrame.NED
        assertTrue(processor.getAttitudeErrorCovariance(result))

        assertEquals(AttitudeErrorFrame.BODY, result.frame)
        val p = processor.kalmanErrorCovariance
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                assertEquals(4.0 * p.getElementAt(i, j), result.covariance[i * 3 + j], 0.0)
            }
        }
        assertEquals(0.0, Metrics.attitudeErrorRad(processor.bodyAttitude, result.attitude), 1e-12)
        assertTrue(result.covariance[0] > 0.0)

        // it is a copy of the attitude, not a reference
        assertTrue(result.attitude !== processor.bodyAttitude)
    }

    @Test
    fun getAttitudeErrorCovariance_derivedMatricesEqualProcessorOutputs() {
        val processor = KalmanAbsoluteAttitudeProcessor()
        val samples = SensorStreamSimulator.simulate(Trajectories.staticAt(ScenarioSupport.distinctStart(), 3.0), 50)
        for (sample in samples) {
            feed(processor, sample)
        }

        val result = AttitudeCovariance()
        assertTrue(processor.getAttitudeErrorCovariance(result))

        val quaternionCovariance = Matrix(4, 4)
        result.getQuaternionCovariance(quaternionCovariance)
        assertTrue(quaternionCovariance.equals(processor.nedAttitudeCovariance, 1e-12))
        val eulerCovariance = Matrix(3, 3)
        result.getEulerAnglesCovariance(eulerCovariance)
        assertTrue(eulerCovariance.equals(processor.eulerAnglesCovariance, 1e-12))
    }

    @Test
    fun getAttitudeErrorCovariance_afterReset_returnsFalse() {
        val processor = KalmanAbsoluteAttitudeProcessor()
        val samples = SensorStreamSimulator.simulate(Trajectories.staticFlat(0.5), 50)
        for (sample in samples) {
            feed(processor, sample)
        }
        val result = AttitudeCovariance()
        assertTrue(processor.getAttitudeErrorCovariance(result))

        processor.reset()

        assertFalse(processor.getAttitudeErrorCovariance(result))
    }

    @Test
    fun process_whenZeroTimeInterval_sampleIsIgnoredAndStateStaysFinite() {
        val samples = SensorStreamSimulator.simulate(Trajectories.staticFlat(1.0), 50)
        val processor = KalmanAbsoluteAttitudeProcessor()
        for (i in 0 until 10) {
            assertTrue(feed(processor, samples[i]))
        }
        val before = Quaternion(processor.bodyAttitude)
        val covarianceBefore = Matrix(processor.kalmanErrorCovariance)

        // same timestamp (dt == 0)
        assertFalse(feed(processor, samples[9]))

        assertEquals(0.0, Metrics.attitudeErrorRad(before, processor.bodyAttitude), 1e-12)
        assertTrue(covarianceBefore.equals(processor.kalmanErrorCovariance, 0.0))
        // and it keeps working afterwards
        for (i in 10 until samples.size) {
            assertTrue(feed(processor, samples[i]))
        }
        val angles = processor.eulerAngles!!
        assertTrue(angles.all { it.isFinite() })
        assertTrue(processor.kalmanErrorCovariance.getBuffer().all { it.isFinite() })
    }

    @Test
    fun process_whenTimestampGoesBackwards_filterIsInitializedAgainFromThatSample() {
        val start = ScenarioSupport.distinctStart()
        val samples = SensorStreamSimulator.simulate(Trajectories.staticAt(start, 2.0), 50)
        val processor = KalmanAbsoluteAttitudeProcessor()
        for (i in 0 until 50) {
            assertTrue(feed(processor, samples[i]))
        }
        assertTrue(processor.timeIntervalSeconds > 0.0)

        // a second recording replayed without calling reset: timestamps restart
        assertTrue(feed(processor, samples[0]))
        assertTrue(processor.isInitialized)
        assertEquals(0.0, processor.timeIntervalSeconds, 0.0)
        assertFalse(processor.isLastAccelerometerUpdateAccepted)
        for (i in 1 until 50) {
            assertTrue(feed(processor, samples[i]))
        }
        assertTrue(errorDeg(processor, samples[49]) < 1.0)
    }

    @Test
    fun process_whenGapIsLongerThanMaximum_filterIsInitializedAgainInsteadOfIntegratingTheGap() {
        val start = ScenarioSupport.distinctStart()
        // rotating device, so that integrating one sample over the gap would be badly wrong
        val samples = SensorStreamSimulator.simulate(
            Trajectories.rotationAboutBodyAxis(
                doubleArrayOf(0.0, 0.0, 1.0), Math.toRadians(40.0), start, 6.0
            ),
            50
        )
        val processor = KalmanAbsoluteAttitudeProcessor()
        assertEquals(
            KalmanAbsoluteAttitudeProcessor.DEFAULT_MAX_TIME_INTERVAL_SECONDS,
            processor.maxTimeIntervalSeconds,
            0.0
        )
        for (i in 0 until 50) {
            assertTrue(feed(processor, samples[i]))
        }

        // 3 seconds of samples are lost
        assertTrue(feed(processor, samples[200]))
        assertEquals(0.0, processor.timeIntervalSeconds, 0.0)
        assertTrue(errorDeg(processor, samples[200]) < 2.0)

        // a gap below the maximum is integrated
        processor.maxTimeIntervalSeconds = 5.0
        assertTrue(feed(processor, samples[250]))
        assertEquals(1.0, processor.timeIntervalSeconds, 1e-6)

        assertThrowsIae { processor.maxTimeIntervalSeconds = 0.0 }
        assertThrowsIae { processor.maxTimeIntervalSeconds = Double.NaN }
    }

    @Test
    fun process_whenTimestampIsZero_isStillInitializedByFlag() {
        val samples = SensorStreamSimulator.simulate(Trajectories.staticFlat(0.5), 50)
        val shift = samples[0].timestampNs
        val processor = KalmanAbsoluteAttitudeProcessor()

        val shifted = samples.map { it.copy(timestampNs = it.timestampNs - shift) }
        assertTrue(feed(processor, shifted[0]))
        assertTrue(feed(processor, shifted[1]))
        assertEquals(0.02, processor.timeIntervalSeconds, 1e-9)
    }

    @Test
    fun process_whenFreeFallSample_accelerometerUpdateIsGatedAndExternalAccelerationFrozen() {
        val start = ScenarioSupport.distinctStart()
        val samples = SensorStreamSimulator.simulate(Trajectories.staticAt(start, 5.0), 50)
        val processor = KalmanAbsoluteAttitudeProcessor()
        for (i in 0 until 100) {
            assertTrue(feed(processor, samples[i]))
            if (i > 0) {
                assertTrue(processor.isLastAccelerometerUpdateAccepted)
            }
        }
        val externalBefore = AccelerationTriad()
        processor.getBodyExternalAcceleration(externalBefore)
        val attitudeBefore = Quaternion(processor.bodyAttitude)

        // free fall: accelerometer reads zero
        val freeFall = samples[100].copy(accelerometer = doubleArrayOf(0.0, 0.0, 0.0))
        assertTrue(feed(processor, freeFall))

        assertFalse(processor.isLastAccelerometerUpdateAccepted)
        val externalAfter = AccelerationTriad()
        processor.getBodyExternalAcceleration(externalAfter)
        assertEquals(externalBefore.valueX, externalAfter.valueX, 0.0)
        assertEquals(externalBefore.valueY, externalAfter.valueY, 0.0)
        assertEquals(externalBefore.valueZ, externalAfter.valueZ, 0.0)
        // the garbage accelerometer sample did not rotate the attitude
        assertEquals(
            0.0,
            Math.toDegrees(Metrics.attitudeErrorRad(attitudeBefore, processor.bodyAttitude)),
            0.05
        )
        // and the filter recovers immediately
        assertTrue(feed(processor, samples[101]))
        assertTrue(processor.isLastAccelerometerUpdateAccepted)
        assertTrue(errorDeg(processor, samples[101]) < 0.5)
    }

    @Test
    fun process_whenLargeDynamicAcceleration_isGated() {
        val samples = SensorStreamSimulator.simulate(Trajectories.staticFlat(1.0), 50)
        val processor = KalmanAbsoluteAttitudeProcessor()
        feed(processor, samples[0])
        feed(processor, samples[1])

        val shaken = samples[2].copy(accelerometer = doubleArrayOf(5.0, 5.0, 20.0))
        feed(processor, shaken)
        assertFalse(processor.isLastAccelerometerUpdateAccepted)

        processor.accelerationGate = 100.0
        feed(processor, samples[3])
        assertTrue(processor.isLastAccelerometerUpdateAccepted)
    }

    @Test
    fun process_whenAccelerometerCorrectionDisabled_tiltIsNotCorrected() {
        val samples = SensorStreamSimulator.simulate(Trajectories.staticFlat(5.0), 50)
        // a horizontal acceleration of 0.1 m/s^2 for the last second: an apparent tilt of 0.6 degrees
        val moving = samples.mapIndexed { i, it ->
            if (i < 200) it else it.copy(accelerometer = doubleArrayOf(0.1, 0.0, it.accelerometer[2]))
        }
        val errors = listOf(true, false).map { enabled ->
            val processor = KalmanAbsoluteAttitudeProcessor()
            assertTrue(processor.isAccelerometerCorrectionEnabled)
            for ((i, sample) in moving.withIndex()) {
                processor.isAccelerometerCorrectionEnabled = enabled || i < 200
                assertTrue(feed(processor, sample))
            }
            assertEquals(enabled, processor.isLastAccelerometerUpdateAccepted)
            errorDeg(processor, moving.last())
        }

        assertTrue("${errors[0]} degrees", errors[0] > 0.05)
        assertTrue("${errors[1]} degrees", errors[1] < 0.01)
    }

    @Test
    fun process_whenMagnetometerNormIsWrong_magnetometerIsIgnored() {
        val start = ScenarioSupport.distinctStart()
        val samples = SensorStreamSimulator.simulate(Trajectories.staticAt(start, 5.0), 50)
        val processor = KalmanAbsoluteAttitudeProcessor()
        for (i in 0 until 100) {
            feed(processor, samples[i])
        }
        assertTrue(processor.isLastMagnetometerUpdateAccepted)
        val before = Quaternion(processor.bodyAttitude)

        // magnetometer expressed in Teslas instead of microteslas, or heavily disturbed
        val tooSmall = samples[100].copy(
            magnetometer = samples[100].magnetometer.map { it * 1e-6 }.toDoubleArray()
        )
        feed(processor, tooSmall)
        assertFalse(processor.isLastMagnetometerUpdateAccepted)

        val disturbed = samples[101].copy(
            magnetometer = samples[101].magnetometer.map { it * 10.0 }.toDoubleArray()
        )
        feed(processor, disturbed)
        assertFalse(processor.isLastMagnetometerUpdateAccepted)

        assertEquals(
            0.0,
            Math.toDegrees(Metrics.attitudeErrorRad(before, processor.bodyAttitude)),
            0.05
        )
    }

    @Test
    fun process_whenMagnetometerDipIsWrong_magnetometerIsIgnored() {
        val start = ScenarioSupport.distinctStart()
        val samples = SensorStreamSimulator.simulate(Trajectories.staticAt(start, 5.0), 50)
        val processor = KalmanAbsoluteAttitudeProcessor()
        for (i in 0 until 100) {
            feed(processor, samples[i])
        }

        // same norm but in the world frame pointing mostly horizontally instead of downwards
        val field = SensorStreamSimulator.rotateToDevice(
            start, doubleArrayOf(0.0, 43.5, 0.0)
        )
        feed(processor, samples[100].copy(magnetometer = field))

        assertFalse(processor.isLastMagnetometerUpdateAccepted)
        assertTrue(processor.isLastAccelerometerUpdateAccepted)
    }

    @Test
    fun process_whenFirstSampleIsNotDominatedByGravity_isNotInitialized() {
        val samples = SensorStreamSimulator.simulate(Trajectories.staticFlat(1.0), 50)
        val processor = KalmanAbsoluteAttitudeProcessor()

        val freeFall = samples[0].copy(accelerometer = doubleArrayOf(0.0, 0.0, 0.0))
        assertFalse(feed(processor, freeFall))
        assertFalse(processor.isInitialized)

        val shaken = samples[1].copy(accelerometer = doubleArrayOf(5.0, 5.0, 20.0))
        assertFalse(feed(processor, shaken))
        assertFalse(processor.isInitialized)

        assertTrue(feed(processor, samples[2]))
        assertTrue(processor.isInitialized)
        assertTrue(errorDeg(processor, samples[2]) < 0.5)
    }

    @Test
    fun process_whenNoLocationAndFirstMagnetometerNormIsNotEarthField_isNotInitialized() {
        val samples = SensorStreamSimulator.simulate(Trajectories.staticFlat(1.0), 50)
        val processor = KalmanAbsoluteAttitudeProcessor()

        // expressed in Teslas instead of microteslas
        val tooSmall = samples[0].copy(
            magnetometer = samples[0].magnetometer.map { it * 1e-6 }.toDoubleArray()
        )
        assertFalse(feed(processor, tooSmall))
        assertFalse(processor.isInitialized)

        // next to a magnet
        val disturbed = samples[1].copy(
            magnetometer = samples[1].magnetometer.map { it * 10.0 }.toDoubleArray()
        )
        assertFalse(feed(processor, disturbed))
        assertFalse(processor.isInitialized)

        assertTrue(feed(processor, samples[2]))
        assertTrue(processor.isInitialized)
    }

    @Test
    fun setters_whenNoLocationAndRunning_keepMagneticReferenceDerivedFromMeasurement() {
        val start = ScenarioSupport.distinctStart()
        val samples = SensorStreamSimulator.simulate(Trajectories.staticAt(start, 5.0), 50)
        val processor = KalmanAbsoluteAttitudeProcessor()
        for (i in 0 until 50) {
            feed(processor, samples[i])
        }
        assertTrue(processor.isLastMagnetometerUpdateAccepted)
        val referenceNorm = processor.magneticFluxDensity.norm
        assertTrue(referenceNorm > 0.0)

        // none of these provides a World Magnetic Model reference, the derived one is kept
        processor.currentDate = Date()
        processor.location = null
        processor.useWorldMagneticModel = false
        processor.useWorldMagneticModel = true
        processor.worldMagneticModel = null

        assertEquals(referenceNorm, processor.magneticFluxDensity.norm, 0.0)
        for (i in 50 until 100) {
            assertTrue(feed(processor, samples[i]))
            assertTrue(processor.isLastMagnetometerUpdateAccepted)
        }
        assertTrue(errorDeg(processor, samples[99]) < 1.0)

        // reset discards the derived reference
        processor.reset()
        assertEquals(0.0, processor.magneticFluxDensity.norm, 0.0)
    }

    @Test
    fun process_whenMagnetometerMissingOnFirstSample_returnsFalseUntilAvailable() {
        val samples = SensorStreamSimulator.simulate(Trajectories.staticFlat(1.0), 50)
        val processor = KalmanAbsoluteAttitudeProcessor()

        val noMagnetometer = samples[0].toSyncedAccelerometerGyroscope()
        assertFalse(processor.process(noMagnetometer))
        assertFalse(processor.isInitialized)

        assertTrue(feed(processor, samples[0]))
        // later samples can be processed without magnetometer
        assertTrue(processor.process(samples[1].toSyncedAccelerometerGyroscope()))
    }

    @Test
    fun process_whenNonFiniteValues_sampleIsIgnored() {
        val samples = SensorStreamSimulator.simulate(Trajectories.staticFlat(1.0), 50)
        val processor = KalmanAbsoluteAttitudeProcessor()

        val bad = samples[0].copy(gyroscope = doubleArrayOf(Double.NaN, 0.0, 0.0))
        assertFalse(feed(processor, bad))
        assertFalse(processor.isInitialized)

        val freeFallAtStart = samples[0].copy(accelerometer = doubleArrayOf(0.0, 0.0, 0.0))
        assertFalse(feed(processor, freeFallAtStart))
        assertFalse(processor.isInitialized)
    }

    @Test
    fun covariance_overHandHeldRun_staysSymmetricPositiveSemidefinite() {
        val trajectory = Trajectories.handHeldTremor(3L, 0.05, 2.0, ScenarioSupport.distinctStart(), 60.0)
        val samples = SensorStreamSimulator.simulate(
            trajectory, 100,
            ImuErrorModel(
                accelerometerNoiseStd = 0.02, gyroscopeNoiseStd = 0.002, magnetometerNoiseStd = 0.3
            )
        )
        val processor = KalmanAbsoluteAttitudeProcessor()

        var count = 0
        for (sample in samples) {
            feed(processor, sample)
            if (count++ % 50 == 0) {
                assertPsd(processor.kalmanErrorCovariance)
            }
        }
        assertPsd(processor.kalmanErrorCovariance)
        assertPsd(processor.nedAttitudeCovariance!!)
        assertPsd(processor.eulerAnglesCovariance!!)
    }

    @Test
    fun process_whenHighSampleRates_doesNotThrow() {
        val start = ScenarioSupport.distinctStart()
        for (rate in intArrayOf(200, 500)) {
            val samples = SensorStreamSimulator.simulate(
                Trajectories.rotationAboutBodyAxis(doubleArrayOf(0.0, 0.0, 1.0), 0.5, start, 1.0),
                rate
            )
            val processor = KalmanAbsoluteAttitudeProcessor()
            val errors = run(processor, samples)
            assertEquals(samples.size, errors.size)
            assertTrue(maxAfter(errors, 0) < 1.0)
        }
    }

    @Test
    fun process_whenLocationAndDateProvided_usesWorldMagneticModelReference() {
        val location = Location("test").apply {
            latitude = 40.4
            longitude = -3.7
            altitude = 650.0
        }
        val date = Date(1_780_000_000_000L)
        val start = ScenarioSupport.distinctStart()
        val samples = SensorStreamSimulator.simulate(Trajectories.staticAt(start, 3.0), 50)
        val processor = KalmanAbsoluteAttitudeProcessor(location = location, currentDate = date)

        // reference is expressed in Teslas
        val norm = processor.magneticFluxDensity.norm
        assertTrue("norm $norm", norm in 20e-6..70e-6)
        assertTrue(processor.magneticDip > 0.5)
        assertTrue(processor.gravityNorm in 9.78..9.83)

        val errors = run(processor, samples)

        // the simulated field is not exactly the model one (declination, dip): small offset only
        assertTrue("max ${maxAfter(errors, 0)}", maxAfter(errors, 0) < 4.0)
        assertTrue("magnetometer used", processor.isLastMagnetometerUpdateAccepted)
    }

    @Test
    fun biasSettings_whenProvided_areUsed() {
        val defaults = KalmanAbsoluteAttitudeProcessor()
        assertEquals(1e-8, defaults.gyroscopeBiasNoisePsd, 0.0)
        assertEquals(1e-8, defaults.accelerometerBiasNoisePsd, 0.0)
        assertEquals(1e-8, defaults.qbg.getElementAt(0, 0), 0.0)
        assertEquals(1e-8, defaults.qba.getElementAt(0, 0), 0.0)
        assertEquals(1e-7, defaults.initialGyroscopeBiasVariance, 0.0)
        assertEquals(1e-3, defaults.initialAccelerometerBiasVariance, 0.0)

        val processor = KalmanAbsoluteAttitudeProcessor(
            gyroscopeBiasNoisePsd = 2e-9,
            accelerometerBiasNoisePsd = 5e-7
        )
        assertEquals(2e-9, processor.qbg.getElementAt(0, 0), 0.0)
        assertEquals(5e-7, processor.qba.getElementAt(0, 0), 0.0)

        processor.initialGyroscopeBiasVariance = 4e-6
        processor.initialAccelerometerBiasVariance = 9e-4
        val samples = SensorStreamSimulator.simulate(Trajectories.staticFlat(1.0), 50)
        assertTrue(feed(processor, samples[0]))
        assertEquals(4e-6, processor.kalmanErrorCovariance.getElementAt(3, 3), 0.0)
        assertEquals(9e-4, processor.kalmanErrorCovariance.getElementAt(6, 6), 0.0)

        assertThrowsIae { processor.initialGyroscopeBiasVariance = -1.0 }
        assertThrowsIae { processor.initialAccelerometerBiasVariance = Double.NaN }
    }

    @Test
    fun useMagnetometer_whenChanged_resetsFilter() {
        val samples = SensorStreamSimulator.simulate(Trajectories.staticFlat(1.0), 50)
        val processor = KalmanAbsoluteAttitudeProcessor()
        feed(processor, samples[0])
        assertTrue(processor.isInitialized)

        processor.useMagnetometer = false

        assertFalse(processor.useMagnetometer)
        assertFalse(processor.isInitialized)
        assertTrue(processor.process(samples[0].toSyncedAccelerometerGyroscope()))
    }

    @Test
    fun useMagnetometer_whenFalse_doesNotLoadWorldMagneticModel() {
        val location = Location("test").apply {
            latitude = 40.4
            longitude = -3.7
            altitude = 650.0
        }
        val processor = KalmanAbsoluteAttitudeProcessor(
            location = location,
            currentDate = Date(1_780_000_000_000L),
            useMagnetometer = false
        )

        assertTrue(processor.useWorldMagneticModel)
        assertNull(processor.wmmEstimator())
        assertEquals(0.0, processor.magneticFluxDensity.norm, 0.0)
        assertEquals(0.0, processor.magneticDeclination, 0.0)

        processor.useMagnetometer = true
        assertNotNull(processor.wmmEstimator())
        assertTrue(processor.magneticFluxDensity.norm > 0.0)

        processor.useMagnetometer = false
        assertNull(processor.wmmEstimator())
        assertEquals(0.0, processor.magneticFluxDensity.norm, 0.0)
    }

    @Test
    fun setters_whenInvalid_throwIllegalArgumentException() {
        val processor = KalmanAbsoluteAttitudeProcessor()

        for (value in doubleArrayOf(0.0, -1.0, Double.NaN)) {
            assertThrowsIae { processor.accelerationGate = value }
            assertThrowsIae { processor.magneticDipTolerance = value }
        }
        assertThrowsIae { processor.magnetometerNormTolerance = -0.1 }

        processor.magnetometerNormTolerance = 0.2
        assertEquals(0.2, processor.magnetometerNormTolerance, 0.0)
        processor.magneticDipTolerance = 0.1
        assertEquals(0.1, processor.magneticDipTolerance, 0.0)
        processor.useYawOnlyMagnetometerGain = false
        assertFalse(processor.useYawOnlyMagnetometerGain)
    }

    @Test
    fun properties_whenWorldMagneticModelSettingsChange_areUpdated() {
        val location = Location("test").apply {
            latitude = 40.4
            longitude = -3.7
            altitude = 650.0
        }
        val processor = KalmanAbsoluteAttitudeProcessor(location = location, currentDate = Date(1_780_000_000_000L))
        assertTrue(processor.magneticFluxDensity.norm > 0.0)

        processor.useWorldMagneticModel = false
        assertEquals(0.0, processor.magneticFluxDensity.norm, 0.0)
        assertEquals(0.0, processor.magneticDip, 0.0)
        assertEquals(0.0, processor.magneticDeclination, 0.0)

        processor.useWorldMagneticModel = true
        processor.worldMagneticModel = null
        assertTrue(processor.magneticFluxDensity.norm > 0.0)

        processor.currentDate = Date(1_800_000_000_000L)
        assertTrue(processor.magneticFluxDensity.norm > 0.0)

        processor.location = null
        assertEquals(KalmanAbsoluteAttitudeProcessor.EARTH_GRAVITY, processor.gravityNorm, 0.0)
        assertEquals(0.0, processor.magneticFluxDensity.norm, 0.0)
        assertSame(location, location)
    }

    @Test
    fun process_whenRelativeModeAndRotationAboutBodyX_tracksLikeExactGyroscopeIntegration() {
        // regression: the default quaternion step integrator and the accelerometer update (which
        // used the unobservable heading to explain tiny residuals) made the heading drift up to
        // 174 degrees at 50 Hz, 7 degrees at 200 Hz and 1.6 degrees at 500 Hz without sensor errors
        val trajectory = Trajectories.rotationAboutBodyAxis(
            doubleArrayOf(1.0, 0.0, 0.0), 1.0, ScenarioSupport.distinctStart(), 3.0
        )
        for (rate in intArrayOf(50, 200, 500)) {
            val processor = KalmanAbsoluteAttitudeProcessor(useMagnetometer = false)
            val result = AttitudeRunner.run(
                SensorStreamSimulator.simulate(trajectory, rate),
                AttitudeRunner.kalmanRelative(processor)
            )

            val maxDeg = Math.toDegrees(result.max())
            assertTrue("$rate Hz: max error $maxDeg deg", maxDeg < 0.01)
        }
    }

    @Test
    fun process_whenRelativeModeAndHandTremor_staysCloseToTruthAtLowRate() {
        // regression: unobservable heading and gyroscope bias were corrected with the
        // accelerometer, producing up to 100 degrees of error at 50 Hz
        val trajectory = Trajectories.handHeldTremor(1, 0.02, 8.0, duration = 5.0)
        for (rate in intArrayOf(50, 200, 500)) {
            val result = AttitudeRunner.run(
                SensorStreamSimulator.simulate(trajectory, rate),
                AttitudeRunner.kalmanRelative()
            )

            val maxDeg = Math.toDegrees(result.max())
            assertTrue("$rate Hz: max error $maxDeg deg", maxDeg < 1.0)
        }
    }

    @Test
    fun process_whenRelativeModeAndSlowTranslation_isNotWorseThanTrustingTheAccelerometer() {
        // regression: the gyroscope bias state absorbed the apparent tilt rate caused by a slow
        // horizontal acceleration, reaching 29 degrees at 50 Hz
        val trajectory = Trajectories.slowTranslationAndReturn(1.0, 4.0)
        val peakAcceleration = 0.5 * Math.pow(2.0 * Math.PI / 4.0, 2.0)
        val boundDeg = 2.0 * Math.toDegrees(Math.asin(peakAcceleration / 9.80665))
        for (rate in intArrayOf(50, 200, 500)) {
            val result = AttitudeRunner.run(
                SensorStreamSimulator.simulate(trajectory, rate),
                AttitudeRunner.kalmanRelative()
            )

            val maxDeg = Math.toDegrees(result.max())
            assertTrue("$rate Hz: max error $maxDeg deg >= $boundDeg deg", maxDeg < boundDeg)
        }
    }

    @Test
    fun process_whenMagnetometerIsDisturbed_headingCorrectionIsOfTheSameOrderAtAllRates() {
        // hard-iron-like offset of 15 uT on the device x axis from 1 s to 4 s on a still phone:
        // the magnetometer covariance is scaled with the sample rate, so the heading pulled by
        // the disturbance does not grow with the rate
        val errorModel = ImuErrorModel(
            magnetometerDisturbance = doubleArrayOf(15.0, 0.0, 0.0),
            magnetometerDisturbanceStartSeconds = 1.0,
            magnetometerDisturbanceEndSeconds = 4.0
        )
        val maxHeadingErrorDeg = HashMap<Int, Double>()
        for (rate in intArrayOf(50, 200, 500)) {
            val samples = SensorStreamSimulator.simulate(
                Trajectories.staticFlat(5.0), rate, errorModel, seed = 17L
            )
            val processor = KalmanAbsoluteAttitudeProcessor()

            var max = 0.0
            for (sample in samples) {
                if (feed(processor, sample)) {
                    val error = Math.toDegrees(
                        Metrics.headingErrorRad(enu(processor), sample.truth.attitude)
                    )
                    max = kotlin.math.max(max, kotlin.math.abs(error))
                }
            }
            maxHeadingErrorDeg[rate] = max
        }

        val low = maxHeadingErrorDeg.values.min()
        val high = maxHeadingErrorDeg.values.max()
        assertTrue("heading errors $maxHeadingErrorDeg", low > 0.0)
        assertTrue("heading errors $maxHeadingErrorDeg", high / low < 2.0)
    }

    @Test
    fun process_whenMagnetometerIsSlowerThanTheFilter_scalesWithTheMagnetometerInterval() {
        // 500 Hz filter with a 50 Hz magnetometer (null in between): the covariance is the one of
        // a sample at 50 Hz, so the factor is 1, and not the 10 of the filter interval
        val samples = SensorStreamSimulator.simulate(
            Trajectories.staticFlat(1.0), 500, ImuErrorModel(), seed = 17L
        )
        val processor = KalmanAbsoluteAttitudeProcessor()
        val corrector: KalmanMagnetometerCorrector =
            requireNotNull(processor.getPrivateProperty("magnetometerCorrector"))

        var checked = 0
        for ((i, sample) in samples.withIndex()) {
            val synced = sample.toSyncedAccelerometerGyroscopeMagnetometer()
            val hasMagnetometer = i % 10 == 0
            processor.process(
                requireNotNull(synced.accelerometerMeasurement),
                requireNotNull(synced.gyroscopeMeasurement),
                if (hasMagnetometer) synced.magnetometerMeasurement else null,
                synced.timestamp
            )
            assertEquals(hasMagnetometer && i > 0, processor.isLastMagnetometerUpdateAccepted)
            if (hasMagnetometer && i > 0) {
                assertEquals(0.02, corrector.timeIntervalSeconds, 1e-9)
                assertEquals(1.0, corrector.noiseScale, 1e-6)
                checked++
            }
        }
        assertTrue("$checked magnetometer updates", checked > 40)
    }

    @Test
    fun process_whenMagnetometerReturnsAfterLongTime_limitsItsIntervalAndResetClearsIt() {
        val samples = SensorStreamSimulator.simulate(
            Trajectories.staticFlat(4.0), 50, ImuErrorModel(), seed = 17L
        )
        val processor = KalmanAbsoluteAttitudeProcessor()
        val corrector: KalmanMagnetometerCorrector =
            requireNotNull(processor.getPrivateProperty("magnetometerCorrector"))
        for ((i, sample) in samples.withIndex()) {
            val synced = sample.toSyncedAccelerometerGyroscopeMagnetometer()
            processor.process(
                requireNotNull(synced.accelerometerMeasurement),
                requireNotNull(synced.gyroscopeMeasurement),
                if (i == 0 || i == samples.size - 1) synced.magnetometerMeasurement else null,
                synced.timestamp
            )
        }
        assertTrue(processor.isLastMagnetometerUpdateAccepted)
        assertEquals(processor.maxTimeIntervalSeconds, corrector.timeIntervalSeconds, 0.0)

        processor.reset()
        feed(processor, samples[0])
        feed(processor, samples[1])

        assertEquals(0.02, corrector.timeIntervalSeconds, 1e-9)
    }

    @Test
    fun process_whenSampleAfterGapIsDisturbed_headingIsNotPulledMuchMoreThanWithoutGap() {
        // clean samples until 5 s, then one disturbed sample right after them or after 0.9 s
        val errorModel = ImuErrorModel(
            magnetometerDisturbance = doubleArrayOf(15.0, 0.0, 0.0),
            magnetometerDisturbanceStartSeconds = 5.01,
            magnetometerDisturbanceEndSeconds = 10.0
        )
        val samples = SensorStreamSimulator.simulate(
            Trajectories.staticFlat(8.0), 50, errorModel, seed = 17L
        )
        val start = samples[0].timestampNs
        fun seconds(sample: SimulatedSample) = (sample.timestampNs - start) * 1e-9

        val errors = doubleArrayOf(0.02, 0.9).map { gap ->
            val processor = KalmanAbsoluteAttitudeProcessor()
            samples.filter { seconds(it) < 5.005 }.forEach { feed(processor, it) }
            val disturbed = samples.first { seconds(it) > 5.0 + gap - 0.005 }
            assertTrue(feed(processor, disturbed))
            assertTrue(processor.isLastMagnetometerUpdateAccepted)
            Math.toDegrees(
                abs(Metrics.headingErrorRad(enu(processor), disturbed.truth.attitude))
            )
        }

        println("KALMAN_GAP|without gap ${errors[0]} deg|after 0.9 s ${errors[1]} deg")
        assertTrue("heading errors $errors", errors[1] < GAP_HEADING_BOUND_DEG)
    }

    private fun enu(processor: KalmanAbsoluteAttitudeProcessor): Quaternion {
        val result = Quaternion()
        ENUtoNEDConverter.convert(processor.bodyAttitude, result)
        return result
    }

    private fun errorDeg(processor: KalmanAbsoluteAttitudeProcessor, sample: SimulatedSample) =
        Math.toDegrees(Metrics.attitudeErrorRad(enu(processor), sample.truth.attitude))

    private fun feed(
        processor: KalmanAbsoluteAttitudeProcessor,
        sample: SimulatedSample,
        useMagnetometer: Boolean = true
    ): Boolean = if (useMagnetometer) {
        processor.process(sample.toSyncedAccelerometerGyroscopeMagnetometer())
    } else {
        processor.process(sample.toSyncedAccelerometerGyroscope())
    }

    /** Runs all samples and returns the error in degrees after each processed one. */
    private fun run(
        processor: KalmanAbsoluteAttitudeProcessor,
        samples: List<SimulatedSample>,
        useMagnetometer: Boolean = true
    ): DoubleArray {
        val errors = ArrayList<Double>()
        for (sample in samples) {
            if (feed(processor, sample, useMagnetometer)) {
                errors.add(errorDeg(processor, sample))
            }
        }
        return errors.toDoubleArray()
    }

    private fun KalmanAbsoluteAttitudeProcessor.wmmEstimator(): WMMEarthMagneticFluxDensityEstimator? =
        getPrivateProperty("wmmEstimator")

    private fun maxAfter(errors: DoubleArray, from: Int) = errors.drop(from).maxOrNull() ?: Double.NaN

    private fun assertPsd(matrix: Matrix) {
        val asymmetry = Utils.normF(matrix.subtractAndReturnNew(matrix.transposeAndReturnNew()))
        assertEquals(0.0, asymmetry, 1e-12)
        for (i in 0 until matrix.rows) {
            assertTrue(matrix.getElementAt(i, i) >= 0.0)
        }
        // covariances can be singular (e.g. quaternion covariance has rank 3), so a small
        // relative jitter is added before testing positive definiteness
        var maxDiagonal = 0.0
        for (i in 0 until matrix.rows) {
            maxDiagonal = Math.max(maxDiagonal, matrix.getElementAt(i, i))
        }
        // the decomposer uses absolute tolerances, so the matrix is also normalized
        val shifted = Matrix(matrix)
        shifted.multiplyByScalar(1.0 / maxDiagonal)
        for (i in 0 until matrix.rows) {
            shifted.setElementAt(i, i, shifted.getElementAt(i, i) + 1e-6)
        }
        val decomposer = CholeskyDecomposer(shifted)
        decomposer.decompose()
        assertTrue("not SPD: ${matrix.rows}x${matrix.columns} ${matrix.buffer.joinToString()}", decomposer.isSPD)
    }

    /** Angle between the estimated and the true "up" direction expressed in the world frame. */
    private fun tiltError(
        processor: KalmanAbsoluteAttitudeProcessor,
        sample: SimulatedSample
    ): Double {
        val estimated = SensorStreamSimulator.gravityInDevice(enu(processor))
        val truth = SensorStreamSimulator.gravityInDevice(sample.truth.attitude)
        var dot = 0.0
        var n1 = 0.0
        var n2 = 0.0
        for (i in 0 until 3) {
            dot += estimated[i] * truth[i]
            n1 += estimated[i] * estimated[i]
            n2 += truth[i] * truth[i]
        }
        return Math.toDegrees(Math.acos((dot / Math.sqrt(n1 * n2)).coerceIn(-1.0, 1.0)))
    }

    private fun assertThrowsIae(block: () -> Unit) {
        org.junit.Assert.assertThrows(IllegalArgumentException::class.java) { block() }
    }

    companion object {
        /**
         * Bound of the heading error after one disturbed sample that follows a gap, in degrees:
         * measured 0.0035 (0.0027 without gap, 0.156 when the gap reduces the gated covariance).
         */
        private const val GAP_HEADING_BOUND_DEG = 0.02
    }
}
