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

import com.irurueta.android.navigation.inertial.calibration.SingleSensorStaticIntervalAccelerometerCalibrator
import com.irurueta.android.navigation.inertial.calibration.SingleSensorStaticIntervalMagnetometerCalibrator
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalAccelerometerAndGyroscopeCalibrator
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalAccelerometerCalibrator
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalGyroscopeCalibrator
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalMagnetometerCalibrator
import com.irurueta.android.navigation.inertial.releaseMocks
import com.irurueta.android.navigation.inertial.simulation.CalibrationSimulationRunner.CalibrationTruth
import com.irurueta.android.navigation.inertial.simulation.CalibrationSimulationRunner.RunOptions
import org.junit.AfterClass
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner

@RunWith(RobolectricTestRunner::class)
class CalibrationSimulationRunnerTest {

    private val context = CalibrationSimulationRunner.newContext()
    private val location = CalibrationSimulationRunner.defaultLocation()

    @Test
    fun truth_isTheErrorModelInTheNedFrame() {
        val errors = ImuErrorModel(
            accelerometerBias = doubleArrayOf(1.0, 2.0, 3.0),
            accelerometerScaleFactor = doubleArrayOf(0.1, 0.2, 0.3),
            accelerometerCrossCoupling = doubleArrayOf(
                0.0, 0.01, 0.02,
                0.03, 0.0, 0.04,
                0.05, 0.06, 0.0
            ),
            gyroscopeBias = doubleArrayOf(0.1, 0.2, 0.3),
            magnetometerBias = doubleArrayOf(10.0, 20.0, 30.0)
        )

        val truth = CalibrationTruth.fromErrorModel(errors)

        // NED = (device y, device x, - device z)
        assertArrayEquals(doubleArrayOf(2.0, 1.0, -3.0), truth.accelerometer.bias, 1e-12)
        assertArrayEquals(doubleArrayOf(0.2, 0.1, -0.3), truth.gyroscope.bias, 1e-12)
        assertArrayEquals(doubleArrayOf(20e-6, 10e-6, -30e-6), truth.magnetometer.bias, 1e-15)
        // M_ned = P M P with M = S + C: (0,0) is device (1,1)
        val m = truth.accelerometer.scaleAndCrossCoupling
        assertEquals(0.2, m[0], 1e-12)
        assertEquals(0.1, m[4], 1e-12)
        assertEquals(0.3, m[8], 1e-12)
        // ned (0,1) is device (1,0) = 0.03, ned (0,2) is - device (1,2) = -0.04
        assertEquals(0.03, m[1], 1e-12)
        assertEquals(-0.04, m[2], 1e-12)
        // ned (2,0) is - device (2,1) = -0.06, ned (2,1) is - device (2,0) = -0.05
        assertEquals(-0.06, m[6], 1e-12)
        assertEquals(-0.05, m[7], 1e-12)
    }

    @Test
    fun accelerometerCalibrator_recoversInjectedBiasAndScale() {
        for (rate in StaticIntervalSimulator.RATES_HZ) {
            val simulation = StaticIntervalSimulator.simulate(rate, ACCELEROMETER_ERRORS)
            val calibrator = StaticIntervalAccelerometerCalibrator(context, location = location)

            val result = CalibrationSimulationRunner.run(calibrator, simulation)

            assertTrue("rate $rate", result.solved)
            assertNull(result.errorReason)
            assertTrue(result.readyToSolve)
            assertTrue(result.fedSamples <= simulation.samples.size)
            val estimate = requireNotNull(result.accelerometer)
            assertNull(result.gyroscope)
            assertNull(result.magnetometer)
            val truth = result.truth.accelerometer
            assertTrue("bias ${estimate.maxBiasError(truth)} at $rate Hz", estimate.maxBiasError(truth) < 0.005)
            assertTrue(
                "scale ${estimate.maxScaleAndCrossCouplingError(truth)} at $rate Hz",
                estimate.maxScaleAndCrossCouplingError(truth) < 0.005
            )
        }
    }

    @Test
    fun singleSensorAccelerometerCalibrator_isSolvedFromTheIntervalDetector() {
        val simulation = StaticIntervalSimulator.simulate(200, ACCELEROMETER_ERRORS)
        val calibrator = SingleSensorStaticIntervalAccelerometerCalibrator(context, location = location)

        val result = CalibrationSimulationRunner.run(calibrator, simulation)

        assertTrue(result.solved)
        val estimate = requireNotNull(result.accelerometer)
        assertTrue(estimate.maxBiasError(result.truth.accelerometer) < 0.005)
        assertTrue(estimate.maxScaleAndCrossCouplingError(result.truth.accelerometer) < 0.005)
    }

    @Test
    fun magnetometerCalibrator_recoversInjectedHardIron() {
        val simulation = StaticIntervalSimulator.simulate(200, MAGNETOMETER_ERRORS)
        val calibrator = StaticIntervalMagnetometerCalibrator(context, location = location)

        val result = CalibrationSimulationRunner.run(calibrator, simulation)

        assertTrue(result.solved)
        assertNull(result.accelerometer)
        val estimate = requireNotNull(result.magnetometer)
        assertTrue(
            "hard iron ${estimate.maxBiasError(result.truth.magnetometer)}",
            estimate.maxBiasError(result.truth.magnetometer) < 1e-7
        )
    }

    @Test
    fun singleSensorMagnetometerCalibrator_isSolvedFromTheIntervalDetector() {
        val simulation = StaticIntervalSimulator.simulate(200, MAGNETOMETER_ERRORS)
        val calibrator = SingleSensorStaticIntervalMagnetometerCalibrator(context, location = location)

        val result = CalibrationSimulationRunner.run(calibrator, simulation)

        assertTrue(result.solved)
        val estimate = requireNotNull(result.magnetometer)
        assertTrue(estimate.maxBiasError(result.truth.magnetometer) < 1e-7)
    }

    @Test
    fun gyroscopeAndCombinedCalibrators_receiveEverySensorAndAreSolved() {
        val simulation = StaticIntervalSimulator.simulate(200, ImuErrorModel.TYPICAL_PHONE)

        val gyroscope = CalibrationSimulationRunner.run(
            StaticIntervalGyroscopeCalibrator(context), simulation
        )
        val accelerometerAndGyroscope = CalibrationSimulationRunner.run(
            StaticIntervalAccelerometerAndGyroscopeCalibrator(context, location = location), simulation
        )
        val all = CalibrationSimulationRunner.run(
            StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator(context, location = location),
            simulation
        )

        for (result in listOf(gyroscope, accelerometerAndGyroscope, all)) {
            assertTrue(result.solved)
            assertTrue(result.readyToSolve)
            assertNull(result.errorReason)
            assertNotNull(result.gyroscope)
        }
        assertNull(gyroscope.accelerometer)
        assertNull(gyroscope.magnetometer)
        assertNotNull(accelerometerAndGyroscope.accelerometer)
        assertNull(accelerometerAndGyroscope.magnetometer)
        val estimates = requireNotNull(all.accelerometer) to requireNotNull(all.magnetometer)
        assertTrue(estimates.first.maxBiasError(all.truth.accelerometer) < 0.005)
        assertTrue(estimates.second.maxBiasError(all.truth.magnetometer) < 1e-7)
        assertTrue(requireNotNull(all.gyroscope).maxBiasError(all.truth.gyroscope) < 1e-3)
    }

    @Test
    fun run_whenNotEnoughMeasurements_isNotReadyAndNotSolved() {
        val simulation = StaticIntervalSimulator.simulate(
            200, ImuErrorModel.NONE, StaticIntervalSimulator.defaultPoses(6)
        )
        val calibrator = StaticIntervalAccelerometerCalibrator(context, location = location)

        val result = CalibrationSimulationRunner.run(calibrator, simulation)

        assertTrue(!result.solved)
        assertTrue(!result.readyToSolve)
        assertNull(result.accelerometer)
        assertEquals(simulation.samples.size, result.fedSamples)
    }

    @Test
    fun run_withReportedAndroidBias_seedsTheInitialBias() {
        val simulation = StaticIntervalSimulator.simulate(200, ACCELEROMETER_ERRORS)
        val calibrator = StaticIntervalAccelerometerCalibrator(context, location = location)

        val result = CalibrationSimulationRunner.run(calibrator, simulation, RunOptions(reportAndroidBias = true))

        assertTrue(result.solved)
        val truth = result.truth.accelerometer.bias
        assertEquals(truth[0], requireNotNull(calibrator.accelerometerInitialBiasX), 1e-5)
        assertEquals(truth[1], requireNotNull(calibrator.accelerometerInitialBiasY), 1e-5)
        assertEquals(truth[2], requireNotNull(calibrator.accelerometerInitialBiasZ), 1e-5)
    }

    private companion object {
        val ACCELEROMETER_ERRORS = ImuErrorModel(
            accelerometerBias = doubleArrayOf(0.05, -0.04, 0.06),
            accelerometerScaleFactor = doubleArrayOf(0.01, -0.008, 0.012),
            accelerometerCrossCoupling = doubleArrayOf(
                0.0, 0.004, -0.003,
                -0.002, 0.0, 0.005,
                0.003, -0.004, 0.0
            ),
            accelerometerNoiseStd = 0.01
        )

        val MAGNETOMETER_ERRORS = ImuErrorModel(
            magnetometerBias = doubleArrayOf(8.0, -6.0, 5.0),
            magnetometerScaleFactor = doubleArrayOf(0.02, -0.015, 0.01),
            magnetometerNoiseStd = 0.15
        )

        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
