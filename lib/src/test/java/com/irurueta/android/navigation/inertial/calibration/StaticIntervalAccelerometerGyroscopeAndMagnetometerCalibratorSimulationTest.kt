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

import android.location.Location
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
import kotlin.math.abs
import kotlin.math.max

/**
 * Ground-truth simulation of [StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator]: a simulated session with known injected errors is fed
 * through the real interval detection, measurement generation and solve, and the estimates are
 * compared with what was injected, at 50, 200 and 500 Hz.
 *
 * `ImuErrorModel` has no gyroscope g-dependent bias, so G-dependent biases cannot be injected;
 * the estimate with g-dependent cross biases enabled is checked not to degrade the recovery.
 */
@RunWith(RobolectricTestRunner::class)
class StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibratorSimulationTest {

    private val context = CalibrationSimulationRunner.newContext()
    private val location = standardGravityLocation()

    @Test
    fun recoversBiasAndScaleAt50Hz() {
        check(50)
    }

    @Test
    fun recoversBiasAndScaleAt200Hz() {
        check(200)
    }

    @Test
    fun recoversBiasAndScaleAt500Hz() {
        check(500)
    }

    @Test
    fun recoversBiasWhenAndroidDoesNotReportBias() {
        for (rate in RATES) {
            val result = run(rate, RunOptions(reportAndroidBias = false))

            assertRecovered(result, rate)
        }
    }

    @Test
    fun gyroscopeBiasErrorIsConsistentWithReportedCovariance() {
        for (rate in RATES) {
            val result = run(rate, RunOptions(reportAndroidBias = true))

            val gyroscope = requireNotNull(result.gyroscope)
            val error = gyroscope.biasError(result.truth.gyroscope)
            for (i in 0 until 3) {
                val sd = requireNotNull(gyroscope.standardDeviation(i))
                assertTrue("rate $rate axis $i error ${error[i]} sd $sd", abs(error[i]) < 6.0 * sd)
            }
        }
    }

    private fun check(rate: Int) {
        assertRecovered(run(rate, RunOptions(reportAndroidBias = true)), rate)
    }

    private fun run(rate: Int, options: RunOptions): CalibrationRunResult {
        val simulation = StaticIntervalSimulator.simulate(rate, ImuErrorModel.TYPICAL_PHONE)
        return CalibrationSimulationRunner.run(StaticIntervalAccelerometerGyroscopeAndMagnetometerCalibrator(context, location = location), simulation, options)
    }

    private fun assertRecovered(result: CalibrationRunResult, rate: Int) {
        assertTrue("rate $rate", result.solved)
        assertNull("rate $rate", result.errorReason)
        val accelerometer = requireNotNull(result.accelerometer)
        val gyroscope = requireNotNull(result.gyroscope)
        // accelerometer: errors consistent with the reported covariance (6 sigma) and below the
        // injected magnitude
        assertConsistent(accelerometer, result.truth.accelerometer, rate)
        assertTrue(
            "rate $rate accelerometer bias",
            accelerometer.maxBiasError(result.truth.accelerometer) < 2e-3
        )
        assertTrue(
            "rate $rate accelerometer M ${symmetricError(accelerometer, result.truth.accelerometer)}",
            symmetricError(accelerometer, result.truth.accelerometer) < 4e-4
        )
        assertTrue(
            "rate $rate gyroscope bias",
            gyroscope.maxBiasError(result.truth.gyroscope) < 5e-4
        )
        assertTrue(
            "rate $rate gyroscope M ${symmetricError(gyroscope, result.truth.gyroscope)}",
            symmetricError(gyroscope, result.truth.gyroscope) < 4e-4
        )
        val magnetometer = requireNotNull(result.magnetometer)
        // injected hard iron is 1e-6 tesla
        assertTrue(
            "rate $rate magnetometer hard iron",
            magnetometer.maxBiasError(result.truth.magnetometer) < 2e-7
        )
    }

    private fun assertConsistent(
        estimate: CalibrationSimulationRunner.SensorEstimate,
        truth: CalibrationSimulationRunner.SensorTruth,
        rate: Int
    ) {
        val biasError = estimate.biasError(truth)
        for (i in 0 until 3) {
            val sd = requireNotNull(estimate.standardDeviation(i))
            assertTrue("rate $rate bias $i", abs(biasError[i]) < 6.0 * sd)
        }
    }

    /**
     * Largest error of the symmetric part of M. Gravity (and a magnetic field) only fix the
     * symmetric part (`MᵀM`) of M: its antisymmetric part is a rotation of the body frame
     * and cannot be observed, so the injected antisymmetric cross coupling is not recoverable.
     */
    private fun symmetricError(
        estimate: CalibrationSimulationRunner.SensorEstimate,
        truth: CalibrationSimulationRunner.SensorTruth
    ): Double {
        val e = estimate.scaleAndCrossCouplingError(truth)
        var max = 0.0
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                max = max(max, abs(0.5 * (e[3 * i + j] + e[3 * j + i])))
            }
        }
        return max
    }

    private fun standardGravityLocation(): Location {
        // the simulator uses standard gravity (9.80665 m/s²), which is the local gravity of the
        // WGS84 model at 45.5 degrees latitude and sea level
        val location = Location("simulation")
        location.latitude = 45.5
        location.longitude = 0.0
        location.altitude = 0.0
        return location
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
