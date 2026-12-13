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

import com.irurueta.android.navigation.inertial.calibration.StaticIntervalAccelerometerAndGyroscopeCalibrator
import com.irurueta.android.navigation.inertial.calibration.StaticIntervalGyroscopeCalibrator
import com.irurueta.android.navigation.inertial.releaseMocks
import com.irurueta.android.navigation.inertial.simulation.CalibrationSimulationRunner.CalibrationRunResult
import org.junit.AfterClass
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import kotlin.math.abs

/**
 * Measures whether pairing each accelerometer sample with the latest gyroscope sample (as
 * `GyroscopeMeasurementGeneratorProcessor` does) instead of interpolating the gyroscope at the
 * accelerometer timestamp changes the gyroscope calibration beyond its reported uncertainty.
 *
 * The processor keeps the most recent gyroscope sample, so on a device where both sensors run at
 * the same rate but with unrelated phases the gyroscope value is stale by between 0 and one
 * sample period (half a period on average). Interpolating between the two surrounding gyroscope
 * samples would remove that staleness. The simulator gives both sensors the same timestamps,
 * which is the interpolated (aligned) case; the stale case is built by delaying the gyroscope
 * stream by one period (worst case) or by half a period (linear blend of two consecutive
 * samples, the average case).
 */
@RunWith(RobolectricTestRunner::class)
class GyroscopePairingSimulationTest {

    private val context = CalibrationSimulationRunner.newContext()
    private val location = CalibrationSimulationRunner.defaultLocation()

    @Test
    fun staleGyroscopePairing_changesGyroscopeCalibrationLessThanItsReportedUncertainty() {
        for (rate in RATES_HZ) {
            val aligned = StaticIntervalSimulator.simulate(rate, ImuErrorModel.TYPICAL_PHONE)
            val halfPeriod = delayed(aligned, 0.5)
            val fullPeriod = delayed(aligned, 1.0)

            val interpolated = gyroscopeOnly(aligned)
            val average = gyroscopeOnly(halfPeriod)
            val worst = gyroscopeOnly(fullPeriod)

            val combinedInterpolated = combined(aligned)
            val combinedWorst = combined(fullPeriod)

            for ((name, results) in listOf(
                "gyroscope only" to (interpolated to worst),
                "accelerometer and gyroscope" to (combinedInterpolated to combinedWorst)
            )) {
                val reference = requireNotNull(results.first.gyroscope)
                val stale = requireNotNull(results.second.gyroscope)
                val truth = results.first.truth.gyroscope
                val biasDifference = (0 until 3).maxOf {
                    abs(stale.bias[it] - reference.bias[it])
                }
                val matrixDifference = stale.scaleAndCrossCoupling.indices.maxOf {
                    abs(stale.scaleAndCrossCoupling[it] - reference.scaleAndCrossCoupling[it])
                }
                val sigmaBias = (0 until 3).maxOf { requireNotNull(reference.standardDeviation(it)) }
                println(
                    "PAIRING $name $rate Hz: biasErr aligned=${reference.maxBiasError(truth)} " +
                            "halfPeriod=${requireNotNull(average.gyroscope).maxBiasError(truth)} (gyroscope only) " +
                            "fullPeriod=${stale.maxBiasError(truth)} " +
                            "biasDiff=$biasDifference sigmaBias=$sigmaBias " +
                            "matrixDiff=$matrixDifference"
                )
                assertTrue("$name $rate Hz bias", biasDifference < sigmaBias)
            }
        }
    }

    private fun gyroscopeOnly(simulation: StaticIntervalSimulator.StaticIntervalSimulation): CalibrationRunResult {
        val result = CalibrationSimulationRunner.run(StaticIntervalGyroscopeCalibrator(context), simulation)
        assertTrue(result.solved)
        return result
    }

    private fun combined(simulation: StaticIntervalSimulator.StaticIntervalSimulation): CalibrationRunResult {
        val result = CalibrationSimulationRunner.run(
            StaticIntervalAccelerometerAndGyroscopeCalibrator(context, location = location), simulation
        )
        assertTrue(result.solved)
        return result
    }

    /**
     * Delays the gyroscope stream by [periods] sampling periods (0 to 1), blending the previous
     * and current samples; the accelerometer and magnetometer are untouched.
     */
    private fun delayed(
        simulation: StaticIntervalSimulator.StaticIntervalSimulation,
        periods: Double
    ): StaticIntervalSimulator.StaticIntervalSimulation {
        val samples = simulation.samples
        val shifted = samples.mapIndexed { i, sample ->
            val previous = samples[maxOf(i - 1, 0)].gyroscope
            val gyroscope = DoubleArray(3) {
                periods * previous[it] + (1.0 - periods) * sample.gyroscope[it]
            }
            sample.copy(gyroscope = gyroscope)
        }
        return StaticIntervalSimulator.StaticIntervalSimulation(
            shifted,
            simulation.trajectory,
            simulation.sampleRateHz,
            simulation.errors,
            simulation.magneticFieldEnuMicroTesla
        )
    }

    private companion object {
        val RATES_HZ = intArrayOf(50, 500)

        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
