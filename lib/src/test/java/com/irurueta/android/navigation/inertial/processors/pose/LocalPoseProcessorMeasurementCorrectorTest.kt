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
package com.irurueta.android.navigation.inertial.processors.pose

import com.irurueta.android.navigation.inertial.ENUtoNEDConverter
import com.irurueta.android.navigation.inertial.processors.correction.MeasurementCorrector
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.Metrics
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.SimulatedSample
import com.irurueta.android.navigation.inertial.simulation.Trajectories
import com.irurueta.android.navigation.inertial.simulation.Trajectory
import com.irurueta.android.navigation.inertial.simulation.scenarios.ScenarioSupport
import com.irurueta.android.navigation.inertial.simulation.toSyncedAccelerometerGyroscope
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner

/**
 * Tests of the [LocalPoseProcessor.measurementCorrector] on simulated streams with
 * [ImuErrorModel.TYPICAL_PHONE] errors and the true attitude (which isolates the effect of the
 * correction from the attitude source).
 *
 * The simulated sensors report no bias of their own, so "Android bias only" is the processor
 * without corrector. The "exact" corrector is built from the very errors injected in the stream,
 * converted to the NED body frame (`P b`, `P M P` with `P` swapping x and y and negating z).
 */
@RunWith(RobolectricTestRunner::class)
class LocalPoseProcessorMeasurementCorrectorTest {

    @Test
    fun measurementCorrector_default_isNull() {
        assertEquals(null, LocalPoseProcessor().measurementCorrector)
    }

    @Test
    fun rest_exactCorrector_unfilteredDriftOverTenSecondsIsLowerThanWithoutCorrector() {
        for (rate in ScenarioSupport.RATES_HZ) {
            val samples = stream(Trajectories.staticFlat(TEN_SECONDS), rate)
            val plain = run(samples, null, null)
            val corrected = run(samples, null, exactCorrector(TYPICAL))
            val label = "rest, $rate Hz"
            // 0.05 m/s² of bias is about 2.5 m after 10 s
            assertTrue("$label: without corrector ${plain.finalError} m", plain.finalError > 1.0)
            assertTrue(
                "$label: with corrector ${corrected.finalError} m",
                corrected.finalError < 0.1 * plain.finalError
            )
            assertTrue("$label: with corrector ${corrected.finalError} m", corrected.finalError < 0.2)
        }
    }

    @Test
    fun moveAndStop_exactCorrector_unfilteredDriftOverTenSecondsIsLowerThanWithoutCorrector() {
        for (rate in ScenarioSupport.RATES_HZ) {
            val samples = stream(moveAndStop(TEN_SECONDS), rate)
            val plain = run(samples, null, null)
            val corrected = run(samples, null, exactCorrector(TYPICAL))
            val label = "move and stop, $rate Hz"
            assertTrue("$label: without corrector ${plain.finalError} m", plain.finalError > 1.0)
            assertTrue(
                "$label: with corrector ${corrected.finalError} m",
                corrected.finalError < 0.1 * plain.finalError
            )
        }
    }

    @Test
    fun rest_exactCorrectorWithFilter_driftStaysBelowFiveCentimetresAndRestIsDetected() {
        for (rate in ScenarioSupport.RATES_HZ) {
            val samples = stream(Trajectories.staticFlat(SIXTY_SECONDS), rate)
            val corrected = run(samples, PoseFilterSettings(), exactCorrector(TYPICAL))
            val label = "rest 60 s, $rate Hz"
            assertTrue("$label: maximum ${corrected.maxError} m", corrected.maxError < 0.05)
            assertTrue(
                "$label: stationary ${corrected.stationaryFraction}",
                corrected.stationaryFraction > 0.8
            )
        }
    }

    @Test
    fun moveAndStop_exactCorrectorWithFilter_positionSettlesAndErrorIsBounded() {
        for (rate in ScenarioSupport.RATES_HZ) {
            val samples = stream(moveAndStop(THIRTY_SECONDS), rate)
            val corrected = run(samples, PoseFilterSettings(), exactCorrector(TYPICAL))
            val label = "move and stop 30 s, $rate Hz"
            assertTrue("$label: settle ${corrected.settleChange} m", corrected.settleChange < 0.005)
            assertTrue("$label: error ${corrected.finalError} m", corrected.finalError < 0.1)
        }
    }

    @Test
    fun rest_gyroscopeBiasAboveDetectorTolerance_correctorLetsTheDetectorSeeRest() {
        // a raw gyroscope bias of 0.06 rad/s is more than the detector accepts (0.023 rad/s) and
        // is read as rotation; once corrected the device is recognised at rest
        val errors = ImuErrorModel(
            accelerometerNoiseStd = 0.01,
            gyroscopeBias = doubleArrayOf(0.0346, -0.0346, 0.0346),
            gyroscopeNoiseStd = 0.001
        )
        val samples = stream(Trajectories.staticFlat(TEN_SECONDS), 200, errors)
        val plain = run(samples, PoseFilterSettings(), null)
        val corrected = run(samples, PoseFilterSettings(), exactCorrector(errors))
        assertEquals(0.0, plain.stationaryFraction, 0.0)
        assertTrue("stationary ${corrected.stationaryFraction}", corrected.stationaryFraction > 0.8)
    }

    @Test
    fun neutralCorrector_matchesNoCorrector() {
        val samples = stream(moveAndStop(TEN_SECONDS), 200)
        for (settings in listOf<PoseFilterSettings?>(null, PoseFilterSettings())) {
            val plain = run(samples, settings, null)
            val neutral = run(samples, settings, MeasurementCorrector())
            assertEquals(plain.finalError, neutral.finalError, 1e-9)
            assertEquals(plain.maxError, neutral.maxError, 1e-9)
            assertEquals(plain.stationaryFraction, neutral.stationaryFraction, 0.0)
        }
    }

    @Test
    fun measurementCorrector_removedAgain_restoresThePreviousBehaviour() {
        val samples = stream(moveAndStop(TEN_SECONDS), 200)
        val plain = run(samples, PoseFilterSettings(), null)

        val processor = LocalPoseProcessor(filterSettings = PoseFilterSettings())
        processor.measurementCorrector = exactCorrector(TYPICAL)
        assertNotNull(processor.measurementCorrector)
        processor.measurementCorrector = null
        val again = feed(processor, samples)
        assertEquals(plain.finalError, again.finalError, 0.0)
    }

    private fun stream(
        trajectory: Trajectory,
        rate: Int,
        errors: ImuErrorModel = TYPICAL
    ): List<SimulatedSample> =
        SensorStreamSimulator.simulate(trajectory, rate, errors, seed = SEED)

    private fun moveAndStop(duration: Double) = Trajectories.moveAndStop(
        0.5, 1.5, 2.0, duration,
        orientation = Trajectories.staticAt(ScenarioSupport.distinctStart(), duration)
    )

    private fun run(
        samples: List<SimulatedSample>,
        filterSettings: PoseFilterSettings?,
        corrector: MeasurementCorrector?
    ): Outcome {
        val processor = LocalPoseProcessor(filterSettings = filterSettings)
        processor.measurementCorrector = corrector
        return feed(processor, samples)
    }

    private fun feed(processor: LocalPoseProcessor, samples: List<SimulatedSample>): Outcome {
        val settleStartNs = samples.last().timestampNs - SETTLE_WINDOW_NS
        val estimated = DoubleArray(3)
        val truth = DoubleArray(3)
        val origin = samples.first().truth.positionEnu.copyOf()
        var settleStart: DoubleArray? = null
        var stationary = 0
        var finalError = 0.0
        var maxError = 0.0
        var settleChange = 0.0
        for (sample in samples) {
            val synced = sample.toSyncedAccelerometerGyroscope()
            processor.process(
                ENUtoNEDConverter.convertAndReturnNew(sample.truth.attitude),
                checkNotNull(synced.accelerometerMeasurement),
                checkNotNull(synced.gyroscopeMeasurement),
                sample.timestampNs
            )
            processor.getNedDisplacement(estimated)
            val position = sample.truth.positionEnu
            truth[0] = position[1] - origin[1]
            truth[1] = position[0] - origin[0]
            truth[2] = -(position[2] - origin[2])
            finalError = Metrics.positionError(estimated, truth)
            maxError = maxOf(maxError, finalError)
            if (sample.timestampNs >= settleStartNs) {
                val reference = settleStart ?: estimated.copyOf().also { settleStart = it }
                settleChange = maxOf(settleChange, Metrics.positionError(estimated, reference))
            }
            if (processor.isStationary) {
                stationary++
            }
        }
        return Outcome(finalError, maxError, settleChange, stationary.toDouble() / samples.size)
    }

    private class Outcome(
        val finalError: Double,
        val maxError: Double,
        val settleChange: Double,
        val stationaryFraction: Double
    )

    private companion object {
        const val SEED = 17L
        const val TEN_SECONDS = 10.0
        const val THIRTY_SECONDS = 30.0
        const val SIXTY_SECONDS = 60.0
        const val SETTLE_WINDOW_NS = 10_000_000_000L

        val TYPICAL = ImuErrorModel.TYPICAL_PHONE

        /** Corrector holding exactly the errors of [errors], in the NED body frame. */
        fun exactCorrector(errors: ImuErrorModel): MeasurementCorrector {
            val corrector = MeasurementCorrector()
            val accelerometerBias = toNed(errors.accelerometerBias)
            corrector.setAccelerometer(
                accelerometerBias[0], accelerometerBias[1], accelerometerBias[2],
                toNedMatrix(errors.accelerometerScaleFactor, errors.accelerometerCrossCoupling)
            )
            val gyroscopeBias = toNed(errors.gyroscopeBias)
            corrector.setGyroscope(
                gyroscopeBias[0], gyroscopeBias[1], gyroscopeBias[2],
                toNedMatrix(errors.gyroscopeScaleFactor, errors.gyroscopeCrossCoupling)
            )
            return corrector
        }

        // device (ENU style) to NED body axes: swap x and y, negate z
        private val PERMUTATION = intArrayOf(1, 0, 2)
        private val SIGN = doubleArrayOf(1.0, 1.0, -1.0)

        fun toNed(v: DoubleArray) = DoubleArray(3) { SIGN[it] * v[PERMUTATION[it]] }

        /** `P (I + S + C) P`, row-major. */
        fun toNedMatrix(scale: DoubleArray, crossCoupling: DoubleArray): DoubleArray {
            val m = DoubleArray(9) { crossCoupling[it] }
            for (i in 0 until 3) {
                m[i * 4] += 1.0 + scale[i]
            }
            return DoubleArray(9) {
                val i = it / 3
                val j = it % 3
                SIGN[i] * SIGN[j] * m[PERMUTATION[i] * 3 + PERMUTATION[j]]
            }
        }
    }
}
