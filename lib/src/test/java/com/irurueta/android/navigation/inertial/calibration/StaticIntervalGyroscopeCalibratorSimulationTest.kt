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
package com.irurueta.android.navigation.inertial.calibration

import com.irurueta.android.navigation.inertial.releaseMocks
import com.irurueta.android.navigation.inertial.simulation.CalibrationSimulationRunner
import com.irurueta.android.navigation.inertial.simulation.CalibrationSimulationRunner.CalibrationRunResult
import com.irurueta.android.navigation.inertial.simulation.CalibrationSimulationRunner.RunOptions
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.StaticIntervalSimulator
import org.junit.AfterClass
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner

/**
 * Ground-truth simulation of [StaticIntervalGyroscopeCalibrator]: a simulated session with known
 * injected errors (see `StaticIntervalSimulator`) is fed through the real interval detection,
 * measurement generation and solve, and the estimate is compared with what was injected.
 *
 * The gyroscope-only calibrator does not estimate the accelerometer: it takes the accelerometer
 * bias and `Ma` as inputs. Without them the accelerometer errors leak into the gyroscope
 * estimate (bias error about 5e-3 rad/s against 2e-3 injected, at every rate); that is the
 * documented precondition of this calibrator, not a defect.
 *
 * `ImuErrorModel` has no gyroscope g-dependent bias, so G-dependent biases cannot be injected
 * here; only that enabling their estimation does not degrade the recovery is checked.
 */
@RunWith(RobolectricTestRunner::class)
class StaticIntervalGyroscopeCalibratorSimulationTest {

    private val context = CalibrationSimulationRunner.newContext()

    @Test
    fun gyroscope_withKnownAccelerometer_recoversBiasAndScaleAt50Hz() {
        checkKnownAccelerometer(50)
    }

    @Test
    fun gyroscope_withKnownAccelerometer_recoversBiasAndScaleAt200Hz() {
        checkKnownAccelerometer(200)
    }

    @Test
    fun gyroscope_withKnownAccelerometer_recoversBiasAndScaleAt500Hz() {
        checkKnownAccelerometer(500)
    }

    @Test
    fun gyroscope_withAccelerometerErrorsOnlyKnownThroughAndroidBias_recoversBiasWithinTolerance() {
        for (rate in RATES) {
            val simulation = StaticIntervalSimulator.simulate(rate, ImuErrorModel.TYPICAL_PHONE)

            val result = CalibrationSimulationRunner.run(
                StaticIntervalGyroscopeCalibrator(context),
                simulation,
                RunOptions(reportAndroidBias = true)
            )

            val gyroscope = requireNotNull(result.gyroscope)
            assertTrue("rate $rate", result.solved)
            // accelerometer scale and cross coupling are not corrected, so the error is above the
            // fully known case but still well below the injected 2e-3 rad/s
            assertTrue(
                "rate $rate",
                gyroscope.maxBiasError(result.truth.gyroscope) < 1e-3
            )
        }
    }

    @Test
    fun gyroscope_withoutAccelerometerCorrection_leaksAccelerometerErrorIntoBias() {
        for (rate in RATES) {
            val simulation = StaticIntervalSimulator.simulate(rate, ImuErrorModel.TYPICAL_PHONE)

            val result = CalibrationSimulationRunner.run(
                StaticIntervalGyroscopeCalibrator(context), simulation
            )

            val gyroscope = requireNotNull(result.gyroscope)
            assertTrue("rate $rate", result.solved)
            assertTrue(
                "rate $rate",
                gyroscope.maxBiasError(result.truth.gyroscope) > 2e-3
            )
        }
    }

    @Test
    fun gyroscope_withoutAccelerometerErrors_recoversBiasAndScale() {
        for (rate in RATES) {
            val simulation = StaticIntervalSimulator.simulate(rate, gyroscopeOnlyErrors())

            val result = CalibrationSimulationRunner.run(
                StaticIntervalGyroscopeCalibrator(context),
                simulation,
                RunOptions(reportAndroidBias = true)
            )

            assertRecovered(result, rate)
        }
    }

    @Test
    fun gyroscope_whenEstimatingGDependentCrossBiases_stillRecoversBias() {
        // estimating g-dependent cross biases needs more measurements than the default session
        val simulation = StaticIntervalSimulator.simulate(
            200, gyroscopeOnlyErrors(), StaticIntervalSimulator.defaultPoses(30)
        )
        val calibrator = StaticIntervalGyroscopeCalibrator(context)
        calibrator.isGDependentCrossBiasesEstimated = true

        val result = CalibrationSimulationRunner.run(
            calibrator, simulation, RunOptions(reportAndroidBias = true)
        )

        val gyroscope = requireNotNull(result.gyroscope)
        assertTrue(result.solved)
        assertTrue(gyroscope.maxBiasError(result.truth.gyroscope) < 1e-3)
    }

    private fun checkKnownAccelerometer(rate: Int) {
        val simulation = StaticIntervalSimulator.simulate(rate, ImuErrorModel.TYPICAL_PHONE)
        val calibrator = StaticIntervalGyroscopeCalibrator(context)
        val truth = CalibrationSimulationRunner.CalibrationTruth.fromErrorModel(simulation.errors).accelerometer
        calibrator.accelerometerInitialBiasX = truth.bias[0]
        calibrator.accelerometerInitialBiasY = truth.bias[1]
        calibrator.accelerometerInitialBiasZ = truth.bias[2]
        val m = truth.scaleAndCrossCoupling
        calibrator.accelerometerSx = m[0]
        calibrator.accelerometerMxy = m[1]
        calibrator.accelerometerMxz = m[2]
        calibrator.accelerometerMyx = m[3]
        calibrator.accelerometerSy = m[4]
        calibrator.accelerometerMyz = m[5]
        calibrator.accelerometerMzx = m[6]
        calibrator.accelerometerMzy = m[7]
        calibrator.accelerometerSz = m[8]

        val result = CalibrationSimulationRunner.run(
            calibrator, simulation, RunOptions(reportAndroidBias = true)
        )

        assertRecovered(result, rate)
    }

    private fun assertRecovered(result: CalibrationRunResult, rate: Int) {
        val gyroscope = requireNotNull(result.gyroscope)
        val truth = result.truth.gyroscope
        assertTrue("rate $rate", result.solved)
        assertNull("rate $rate", result.errorReason)
        val biasError = gyroscope.biasError(truth)
        for (i in 0 until 3) {
            val sd = requireNotNull(gyroscope.standardDeviation(i))
            assertTrue("rate $rate axis $i error ${biasError[i]} sd $sd",
                Math.abs(biasError[i]) < 6.0 * sd)
        }
        assertTrue("rate $rate", gyroscope.maxBiasError(truth) < 5e-4)
        // injected scale factors are 2e-3, so the error must be well below that
        assertTrue(
            "rate $rate",
            gyroscope.maxScaleAndCrossCouplingError(truth) < 1e-3
        )
    }

    private fun gyroscopeOnlyErrors(): ImuErrorModel {
        val typical = ImuErrorModel.TYPICAL_PHONE
        return ImuErrorModel(
            accelerometerNoiseStd = typical.accelerometerNoiseStd,
            gyroscopeBias = typical.gyroscopeBias,
            gyroscopeScaleFactor = typical.gyroscopeScaleFactor,
            gyroscopeCrossCoupling = typical.gyroscopeCrossCoupling,
            gyroscopeNoiseStd = typical.gyroscopeNoiseStd,
            gyroscopeBiasRandomWalk = typical.gyroscopeBiasRandomWalk
        )
    }

    private companion object {
        val RATES = listOf(50, 200, 500)

        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
