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
import com.irurueta.android.navigation.inertial.simulation.CalibrationSimulationRunner.SensorEstimate
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.android.navigation.inertial.simulation.StaticIntervalSimulator
import com.irurueta.navigation.inertial.wmm.WMMEarthMagneticFluxDensityEstimator
import org.junit.AfterClass
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import org.robolectric.RobolectricTestRunner
import java.util.Date
import kotlin.math.abs
import kotlin.math.sqrt

/**
 * Checks, against injected ground truth, that the magnetometer calibrators recover the hard iron
 * (bias) and the soft iron (`M = S + C`).
 *
 * Findings:
 * - Hard iron is recovered to about 1e-8 T (a few standard deviations of the reported covariance)
 *   at 50, 200 and 500 Hz, with either reference norm.
 * - Soft iron is observable only when the reference norm is the true local field norm. With a
 *   world magnetic model reference that differs from the simulated field, `I + M` is estimated
 *   scaled by `true / reference` (a global scale ambiguity); with a measured reference the norm
 *   includes the hard iron and is also wrong. This is inherent to a norm-based calibration, not a
 *   defect, so absolute `M` is asserted only when the simulated field matches the model norm.
 * - The reported covariance of the `M` terms is orders of magnitude larger than their error, so
 *   `M` uses a documented absolute tolerance instead of a sigma rule.
 */
@RunWith(RobolectricTestRunner::class)
class StaticIntervalMagnetometerCalibratorSimulationTest {

    private val context = CalibrationSimulationRunner.newContext()
    private val location = CalibrationSimulationRunner.defaultLocation()

    @Test
    fun generatorCalibrator_recoversHardIron_atEveryRate() {
        for (rate in StaticIntervalSimulator.RATES_HZ) {
            val result = runGenerator(rate, true)
            assertHardIron("generator $rate Hz", result)
        }
    }

    @Test
    fun singleSensorCalibrator_recoversHardIron_atEveryRate() {
        for (rate in StaticIntervalSimulator.RATES_HZ) {
            val result = runSingleSensor(rate, true)
            assertHardIron("single sensor $rate Hz", result)
        }
    }

    @Test
    fun generatorCalibrator_recoversSoftIron_whenFieldMatchesReferenceNorm() {
        for (rate in StaticIntervalSimulator.RATES_HZ) {
            val result = runGenerator(rate, true)
            assertSoftIron("generator $rate Hz", result)
        }
    }

    @Test
    fun singleSensorCalibrator_recoversSoftIron_whenFieldMatchesReferenceNorm() {
        for (rate in StaticIntervalSimulator.RATES_HZ) {
            val result = runSingleSensor(rate, true)
            assertSoftIron("single sensor $rate Hz", result)
        }
    }

    @Test
    fun generatorCalibrator_recoversHardIronAndSoftIronShape_whenReferenceNormIsMeasured() {
        for (rate in StaticIntervalSimulator.RATES_HZ) {
            val result = runGenerator(rate, false, SensorStreamSimulator.defaultField())
            assertHardIron("generator measured $rate Hz", result)
            assertSoftIronUpToScale("generator measured $rate Hz", result)
        }
    }

    @Test
    fun singleSensorCalibrator_recoversHardIronAndSoftIronShape_whenReferenceNormIsMeasured() {
        for (rate in StaticIntervalSimulator.RATES_HZ) {
            val result = runSingleSensor(rate, false, SensorStreamSimulator.defaultField())
            assertHardIron("single sensor measured $rate Hz", result)
            assertSoftIronUpToScale("single sensor measured $rate Hz", result)
        }
    }

    @Test
    fun generatorCalibrator_whenFieldNormDiffersFromModel_scalesSoftIronByNormRatio() {
        // Diagnosis of the global scale ambiguity: the field norm is the only absolute reference,
        // so I + M is estimated multiplied by (true norm / reference norm).
        val field = SensorStreamSimulator.defaultField()
        val result = runGenerator(200, true, field)
        val estimate = requireNotNull(result.magnetometer)
        assertHardIron("generator mismatched norm", result)
        assertSoftIronUpToScale("generator mismatched norm", result)
        val ratio = norm(field) / norm(modelField())
        val scale = globalScale(estimate, result.truth.magnetometer.scaleAndCrossCoupling)
        assertEquals(ratio, scale, 0.005)
    }

    private fun runGenerator(
        rate: Int,
        useModel: Boolean,
        field: DoubleArray = modelField()
    ): CalibrationRunResult {
        val simulation = StaticIntervalSimulator.simulate(rate, ERRORS, magneticFieldEnuMicroTesla = field)
        val calibrator = StaticIntervalMagnetometerCalibrator(
            context,
            location = if (useModel) location else null,
            timestamp = TIMESTAMP
        )
        return CalibrationSimulationRunner.run(calibrator, simulation)
    }

    private fun runSingleSensor(
        rate: Int,
        useModel: Boolean,
        field: DoubleArray = modelField()
    ): CalibrationRunResult {
        val simulation = StaticIntervalSimulator.simulate(rate, ERRORS, magneticFieldEnuMicroTesla = field)
        val calibrator = SingleSensorStaticIntervalMagnetometerCalibrator(
            context,
            location = if (useModel) location else null,
            timestamp = TIMESTAMP
        )
        return CalibrationSimulationRunner.run(calibrator, simulation)
    }

    private fun assertHardIron(label: String, result: CalibrationRunResult) {
        assertTrue("$label not solved: ${result.errorReason}", result.solved)
        val estimate = requireNotNull(result.magnetometer)
        val error = estimate.biasError(result.truth.magnetometer)
        for (i in 0 until 3) {
            val sigma = estimate.standardDeviation(i) ?: Double.POSITIVE_INFINITY
            val tolerance = maxOf(SIGMAS * sigma, HARD_IRON_TOLERANCE)
            assertTrue("$label hard iron[$i] error ${error[i]} > $tolerance", abs(error[i]) <= tolerance)
        }
    }

    private fun assertSoftIron(label: String, result: CalibrationRunResult) {
        assertTrue("$label not solved: ${result.errorReason}", result.solved)
        val estimate = requireNotNull(result.magnetometer)
        val max = estimate.maxScaleAndCrossCouplingError(result.truth.magnetometer)
        assertTrue("$label soft iron error $max > $SOFT_IRON_TOLERANCE", max <= SOFT_IRON_TOLERANCE)
    }

    private fun assertSoftIronUpToScale(label: String, result: CalibrationRunResult) {
        assertTrue("$label not solved: ${result.errorReason}", result.solved)
        val estimate = requireNotNull(result.magnetometer)
        val truth = result.truth.magnetometer.scaleAndCrossCoupling
        val scale = globalScale(estimate, truth)
        for (i in 0 until 9) {
            val identity = if (i % 4 == 0) 1.0 else 0.0
            val expected = scale * (identity + truth[i]) - identity
            val error = abs(estimate.scaleAndCrossCoupling[i] - expected)
            assertTrue("$label M[$i] error $error up to scale $scale", error <= SOFT_IRON_TOLERANCE)
        }
    }

    // least squares scale k such that I + M_estimated = k (I + M_truth)
    private fun globalScale(estimate: SensorEstimate, truth: DoubleArray): Double {
        var num = 0.0
        var den = 0.0
        for (i in 0 until 9) {
            val identity = if (i % 4 == 0) 1.0 else 0.0
            val t = identity + truth[i]
            num += (identity + estimate.scaleAndCrossCoupling[i]) * t
            den += t * t
        }
        return num / den
    }

    companion object {
        private const val SIGMAS = 5.0
        private const val HARD_IRON_TOLERANCE = 1e-7
        private const val SOFT_IRON_TOLERANCE = 0.01
        private val TIMESTAMP = Date(1_800_000_000_000L)

        private val ERRORS = ImuErrorModel(
            magnetometerBias = doubleArrayOf(8.0, -6.0, 5.0),
            magnetometerScaleFactor = doubleArrayOf(0.01, 0.01, 0.005),
            magnetometerNoiseStd = 0.15
        )

        /**
         * Field with the direction of the default simulated field and the norm the world
         * magnetic model gives at the calibrator location and timestamp, in µT.
         */
        private fun norm(v: DoubleArray) = sqrt(v.sumOf { it * it })

        private fun modelField(): DoubleArray {
            val location = CalibrationSimulationRunner.defaultLocation()
            val estimator = WMMEarthMagneticFluxDensityEstimator()
            val ned = estimator.estimate(
                Math.toRadians(location.latitude),
                Math.toRadians(location.longitude),
                location.altitude,
                TIMESTAMP
            )
            val norm = sqrt(
                ned.bn * ned.bn + ned.be * ned.be + ned.bd * ned.bd
            ) * 1e6
            val base = SensorStreamSimulator.defaultField()
            val baseNorm = sqrt(base.sumOf { it * it })
            return DoubleArray(3) { base[it] / baseNorm * norm }
        }

        @JvmStatic
        @AfterClass
        fun releaseClassMocks() {
            releaseMocks()
        }
    }
}
