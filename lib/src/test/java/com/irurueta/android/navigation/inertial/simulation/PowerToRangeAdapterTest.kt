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

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Assert.fail
import org.junit.Test
import java.util.Random
import kotlin.math.sqrt

/**
 * Tests of [PowerToRangeAdapter]: the numeric figures of issue #93 for a true distance of 10 m,
 * `n = 2` and `σ = 4` dB (the linear propagation 4.6 m, the log-normal standard deviation 5.4 m with a
 * mean of 11.1 m, and the average weighted with the variance propagated at the measured distance,
 * 7.3 m), and the conversion to a measurement.
 */
class PowerToRangeAdapterTest {

    @Test
    fun constructor_defaults_areTheDocumentedOnes() {
        val adapter = PowerToRangeAdapter()

        assertEquals(PowerToRangeAdapter.Evaluation.REFERENCE, adapter.evaluation)
        assertEquals(10.0, adapter.referenceDistanceMeters, 0.0)
        assertEquals(2.0, adapter.pathLoss.pathLossExponent, 0.0)
    }

    @Test
    fun constructor_invalidReferenceDistance_throws() {
        for (value in doubleArrayOf(0.0, -1.0, Double.NaN, Double.POSITIVE_INFINITY)) {
            try {
                PowerToRangeAdapter(referenceDistanceMeters = value)
                fail("expected IllegalArgumentException for $value")
            } catch (ignore: IllegalArgumentException) {
                // expected
            }
        }
    }

    @Test
    fun sourceIdOf_isOffsetByOneThousandAndDiffersFromTheRangeOne() {
        assertEquals(1003, PowerToRangeAdapter.sourceIdOf("ap-3"))
        assertEquals(1011, PowerToRangeAdapter.sourceIdOf("ap-11"))
        assertTrue(PowerToRangeAdapter.sourceIdOf("ap-3") != 3)
    }

    @Test
    fun standardDeviationMeters_linearPropagation_isFourPointSixMetersAtTenMeters() {
        val adapter = PowerToRangeAdapter()

        val sd = adapter.standardDeviationMeters(SIGMA_DB, TRUE_DISTANCE)

        assertEquals(4.605, sd, 0.001)
    }

    @Test
    fun standardDeviationMeters_isProportionalToTheDistanceAndDependsOnTheExponent() {
        val adapter = PowerToRangeAdapter()
        val steeper = PowerToRangeAdapter(PathLossModel(pathLossExponent = 4.0))

        assertEquals(2.0 * adapter.standardDeviationMeters(SIGMA_DB, 5.0),
            adapter.standardDeviationMeters(SIGMA_DB, 10.0), 1e-12)
        assertEquals(0.5 * adapter.standardDeviationMeters(SIGMA_DB, 10.0),
            steeper.standardDeviationMeters(SIGMA_DB, 10.0), 1e-12)
    }

    @Test
    fun standardDeviationMeters_zeroPowerStd_isTheMinimum() {
        val adapter = PowerToRangeAdapter()

        assertEquals(PowerToRangeAdapter.MIN_STANDARD_DEVIATION_METERS,
            adapter.standardDeviationMeters(0.0, 10.0), 0.0)
    }

    @Test
    fun standardDeviationMeters_reference_doesNotDependOnThePower() {
        val adapter = PowerToRangeAdapter()
        val model = adapter.pathLoss

        val near = adapter.standardDeviationOfPower(model.power(2.0), SIGMA_DB)
        val far = adapter.standardDeviationOfPower(model.power(30.0), SIGMA_DB)

        assertEquals(near, far, 0.0)
        assertEquals(4.605, near, 0.001)
    }

    @Test
    fun standardDeviationMeters_measured_followsTheMeasuredDistance() {
        val adapter = PowerToRangeAdapter(evaluation = PowerToRangeAdapter.Evaluation.MEASURED)
        val model = adapter.pathLoss

        assertEquals(0.4605, adapter.standardDeviationOfPower(model.power(1.0), SIGMA_DB), 1e-3)
        assertEquals(1.3815, adapter.standardDeviationOfPower(model.power(3.0), SIGMA_DB), 1e-3)
    }

    @Test
    fun standardDeviationMeters_predicted_usesThePredictedDistanceOrTheReferenceOne() {
        val adapter = PowerToRangeAdapter(evaluation = PowerToRangeAdapter.Evaluation.PREDICTED)
        val power = adapter.pathLoss.power(30.0)

        assertEquals(0.4605 * 4.0, adapter.standardDeviationOfPower(power, SIGMA_DB, 4.0), 1e-3)
        assertEquals(4.605, adapter.standardDeviationOfPower(power, SIGMA_DB), 1e-3)
        assertEquals(4.605, adapter.standardDeviationOfPower(power, SIGMA_DB, Double.NaN), 1e-3)
        assertEquals(4.605, adapter.standardDeviationOfPower(power, SIGMA_DB, -1.0), 1e-3)
    }

    @Test
    fun distanceMeters_isTheInverseOfThePathLossModel() {
        val adapter = PowerToRangeAdapter()

        assertEquals(7.5, adapter.distanceMeters(adapter.pathLoss.power(7.5)), 1e-9)
    }

    @Test
    fun logNormalError_tenMeters_meanIsElevenAndStandardDeviationFivePointFour() {
        val distances = drawDistances(PowerToRangeAdapter())

        val mean = distances.average()
        val std = sqrt(distances.sumOf { (it - mean) * (it - mean) } / distances.size)

        assertEquals(11.1, mean, 0.1)
        assertEquals(5.4, std, 0.15)
        // the first order propagation underestimates the spread of the distances
        assertTrue(std > PowerToRangeAdapter().standardDeviationMeters(SIGMA_DB, TRUE_DISTANCE))
    }

    @Test
    fun weightedAverage_variancePropagatedAtTheMeasuredDistance_isTwentySevenPercentShort() {
        val adapter = PowerToRangeAdapter(evaluation = PowerToRangeAdapter.Evaluation.MEASURED)
        val distances = drawDistances(adapter)
        val powers = distances.map { adapter.pathLoss.power(it) }

        var numerator = 0.0
        var denominator = 0.0
        for ((i, distance) in distances.withIndex()) {
            val sd = adapter.standardDeviationOfPower(powers[i], SIGMA_DB)
            numerator += distance / (sd * sd)
            denominator += 1.0 / (sd * sd)
        }
        val weighted = numerator / denominator

        assertEquals(7.3, weighted, 0.1)
        assertEquals(0.27, 1.0 - weighted / TRUE_DISTANCE, 0.01)
    }

    @Test
    fun weightedAverage_variancePropagatedAtAFixedDistance_isTheMeanAndNotShort() {
        val adapter = PowerToRangeAdapter()
        val distances = drawDistances(adapter)

        var numerator = 0.0
        var denominator = 0.0
        for (distance in distances) {
            val sd = adapter.standardDeviationMeters(SIGMA_DB, adapter.referenceDistanceMeters)
            numerator += distance / (sd * sd)
            denominator += 1.0 / (sd * sd)
        }
        val weighted = numerator / denominator

        assertEquals(distances.average(), weighted, 1e-9)
        assertTrue(weighted > TRUE_DISTANCE)
    }

    @Test
    fun toRange_copiesTheTimeThePositionAndTheOwnSourceId() {
        val adapter = PowerToRangeAdapter()
        val accessPoint = AccessPoint("ap-4", doubleArrayOf(1.0, 14.0, 2.8))
        val power = SimulatedPower(
            "ap-4", START + 1_000L, START + 2_000L, adapter.pathLoss.power(12.0), SIGMA_DB, 12.0
        )

        val range = adapter.toRange(power, accessPoint)

        assertEquals(START + 1_000L, range.timestampNs)
        assertEquals(1004, range.sourceId)
        assertEquals(12.0, range.rangeMeters, 1e-9)
        assertEquals(4.605, range.rangeStandardDeviation, 0.001)
        assertEquals(1.0, range.x, 0.0)
        assertEquals(14.0, range.y, 0.0)
        assertEquals(2.8, range.height, 0.0)
    }

    @Test
    fun toRange_withSourceIdAndProfile_marksTheRangeAsTheSameLocatedPoint() {
        val adapter = PowerToRangeAdapter()
        val accessPoint = AccessPoint("ap-4", doubleArrayOf(1.0, 14.0, 2.8))
        val power = SimulatedPower(
            "ap-4", START + 1_000L, START + 2_000L, adapter.pathLoss.power(12.0), SIGMA_DB, 12.0
        )

        val range = adapter.toRange(power, accessPoint, sourceId = 4, profile = 1)

        assertEquals(4, range.sourceId)
        assertEquals(1, range.profile)
        assertEquals(12.0, range.rangeMeters, 1e-9)
        assertEquals(0, adapter.toRange(power, accessPoint).profile)
    }

    @Test
    fun toRange_predictedEvaluation_usesThePredictedDistance() {
        val adapter = PowerToRangeAdapter(evaluation = PowerToRangeAdapter.Evaluation.PREDICTED)
        val accessPoint = AccessPoint("ap-1", doubleArrayOf(1.0, 1.0, 2.5))
        val power = SimulatedPower("ap-1", START, START, adapter.pathLoss.power(5.0), SIGMA_DB, 5.0)

        val range = adapter.toRange(power, accessPoint, 3.0)

        assertEquals(0.4605 * 3.0, range.rangeStandardDeviation, 1e-3)
    }

    @Test
    fun toSimulatedRange_keepsTheTimesTheTrueDistanceAndTheAccessPoint() {
        val adapter = PowerToRangeAdapter()
        val power = SimulatedPower(
            "ap-2", START + 5L, START + 9L, adapter.pathLoss.power(8.0), SIGMA_DB, 7.5
        )

        val range = adapter.toSimulatedRange(power)

        assertEquals("ap-2", range.accessPointId)
        assertEquals(START + 5L, range.timestampNs)
        assertEquals(START + 9L, range.deliveryTimestampNs)
        assertEquals(8.0, range.distanceMeters, 1e-9)
        assertEquals(4.605, range.reportedStdMeters, 0.001)
        assertEquals(7.5, range.trueDistanceMeters, 0.0)
        assertFalse(range.nonLineOfSight)
        assertFalse(range.outlier)
    }

    /** Distances of [DRAWS] powers of a source at [TRUE_DISTANCE] with white shadowing of [SIGMA_DB]. */
    private fun drawDistances(adapter: PowerToRangeAdapter): List<Double> {
        val random = Random(SEED)
        val clean = adapter.pathLoss.power(TRUE_DISTANCE)
        return List(DRAWS) { adapter.distanceMeters(clean + SIGMA_DB * random.nextGaussian()) }
    }

    private companion object {
        /** True distance of the simulated source, in meters. */
        const val TRUE_DISTANCE = 10.0
        /** Standard deviation of the shadowing, in dB. */
        const val SIGMA_DB = 4.0
        /** Number of simulated powers. */
        const val DRAWS = 400_000
        /** Seed of the random generator. */
        const val SEED = 20260101L
        /** Timestamp of the first sample, in nanoseconds. */
        const val START = SensorStreamSimulator.START_TIMESTAMP_NS
    }
}
