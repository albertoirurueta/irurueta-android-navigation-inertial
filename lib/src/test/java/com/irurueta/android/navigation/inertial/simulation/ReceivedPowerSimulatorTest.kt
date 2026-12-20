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

import com.irurueta.geometry.Quaternion
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.exp
import kotlin.math.log10
import kotlin.math.roundToLong
import kotlin.math.sqrt

/**
 * Tests of [ReceivedPowerErrorModel] and [ReceivedPowerSimulator].
 *
 * The statistical tests compare the simulated shadowing with its analytic standard deviation and
 * autocorrelation, and the effect of the errors of `Pt` and `n` with the equation of
 * [PathLossModel].
 */
class ReceivedPowerSimulatorTest {

    @Test
    fun errorModel_defaults_areTheDocumentedOnes() {
        val errors = ReceivedPowerErrorModel()

        assertEquals(4.0, errors.shadowingStdDb, 0.0)
        assertEquals(5.0, errors.decorrelationDistanceMeters, 0.0)
        assertEquals(0.0, errors.transmittedPowerErrorStdDb, 0.0)
        assertEquals(0.0, errors.pathLossExponentErrorStd, 0.0)
        assertEquals(5.0, errors.scanPeriodSeconds, 0.0)
        assertEquals(1.0, errors.ageSeconds, 0.0)
        assertEquals(0.5, errors.ageJitterSeconds, 0.0)
        assertEquals(0.2, errors.latencySeconds, 0.0)
        assertEquals(0.0, errors.latencyJitterSeconds, 0.0)
        assertEquals(0.0, errors.dropoutProbability, 0.0)
        assertEquals(40.0, errors.maxRangeMeters, 0.0)
        assertEquals(1.0, errors.reportedStdFactor, 0.0)
        assertEquals(0.0, errors.quantizationDb, 0.0)
        assertEquals(4.0, errors.reportedStdDb, 0.0)
        assertEquals(6.0, ReceivedPowerErrorModel(reportedStdFactor = 1.5).reportedStdDb, 0.0)
    }

    @Test
    fun errorModel_invalidArguments_throw() {
        val invalid = listOf<() -> ReceivedPowerErrorModel>(
            { ReceivedPowerErrorModel(shadowingStdDb = -1.0) },
            { ReceivedPowerErrorModel(shadowingStdDb = Double.NaN) },
            { ReceivedPowerErrorModel(decorrelationDistanceMeters = -1.0) },
            { ReceivedPowerErrorModel(transmittedPowerErrorStdDb = -1.0) },
            { ReceivedPowerErrorModel(pathLossExponentErrorStd = Double.NaN) },
            { ReceivedPowerErrorModel(scanPeriodSeconds = 0.0) },
            { ReceivedPowerErrorModel(scanPeriodSeconds = 61.0) },
            { ReceivedPowerErrorModel(scanPeriodSeconds = Double.NaN) },
            { ReceivedPowerErrorModel(ageSeconds = -1.0) },
            { ReceivedPowerErrorModel(ageSeconds = 1.0, ageJitterSeconds = 1.5) },
            { ReceivedPowerErrorModel(latencySeconds = -0.1) },
            { ReceivedPowerErrorModel(latencySeconds = 0.1, latencyJitterSeconds = 0.2) },
            { ReceivedPowerErrorModel(dropoutProbability = 1.1) },
            { ReceivedPowerErrorModel(maxRangeMeters = 0.0) },
            { ReceivedPowerErrorModel(reportedStdFactor = 0.0) },
            { ReceivedPowerErrorModel(quantizationDb = -1.0) }
        )
        for (create in invalid) {
            assertThrows(IllegalArgumentException::class.java) { create() }
        }
    }

    @Test
    fun simulatedPower_keepsItsFields() {
        val power = SimulatedPower("ap", 1L, 2L, -50.0, 4.0, 7.0)

        assertEquals("ap", power.sourceId)
        assertEquals(1L, power.timestampNs)
        assertEquals(2L, power.deliveryTimestampNs)
        assertEquals(-50.0, power.powerDbm, 0.0)
        assertEquals(4.0, power.reportedStdDb, 0.0)
        assertEquals(7.0, power.trueDistanceMeters, 0.0)
    }

    @Test
    fun pathLength_ofAStraightLine_isSpeedTimesTime() {
        val trajectory = LineTrajectory(doubleArrayOf(2.0, 0.0, 0.0), 10.0)

        assertEquals(6.0, ReceivedPowerSimulator.pathLength(trajectory, 1.0, 4.0), 1e-9)
        assertEquals(6.0, ReceivedPowerSimulator.pathLength(trajectory, 4.0, 1.0), 1e-9)
        assertEquals(0.0, ReceivedPowerSimulator.pathLength(trajectory, 3.0, 3.0), 0.0)
        assertEquals(
            0.0,
            ReceivedPowerSimulator.pathLength(Trajectories.staticFlat(10.0), 0.0, 10.0),
            0.0
        )
    }

    @Test
    fun simulate_whiteShadowing_hasTheModelledStandardDeviation() {
        val errors = whiteErrors()
        val powers = ReceivedPowerSimulator.simulate(
            Trajectories.staticFlat(STATIC_SECONDS), FloorPlans.office(), errors
        )

        val residuals = residuals(powers)

        assertEquals(5 * (STATIC_SECONDS.toInt() + 1), residuals.size)
        assertEquals(0.0, residuals.average(), 0.15)
        assertEquals(4.0, std(residuals), 0.12)
        // lag one autocorrelation of white noise is zero
        assertEquals(0.0, autocorrelation(residuals, 5), 0.05)
    }

    @Test
    fun simulate_correlatedShadowing_followsTheTravelledDistance() {
        // 1 m per scan, so the lag in scans is the lag in meters
        val errors = ReceivedPowerErrorModel(
            decorrelationDistanceMeters = 5.0, scanPeriodSeconds = 1.0, ageSeconds = 0.0,
            ageJitterSeconds = 0.0, latencySeconds = 0.0, maxRangeMeters = 1e9
        )
        val trajectory = LineTrajectory(doubleArrayOf(1.0, 0.0, 0.0), LINE_SECONDS)
        val powers = ReceivedPowerSimulator.simulate(
            trajectory, FloorPlans.office(), errors, seed = 3
        )

        val residuals = residualsBySource(powers)

        assertEquals(4.0, std(residuals.flatten()), 0.2)
        for (lag in listOf(1, 2, 5, 10)) {
            val expected = exp(-lag / 5.0)
            assertEquals(expected, residuals.map { autocorrelation(it, lag) }.average(), 0.05)
        }
    }

    @Test
    fun simulate_staticDeviceWithCorrelatedShadowing_keepsTheShadowing() {
        val errors = ReceivedPowerErrorModel(
            decorrelationDistanceMeters = 5.0, scanPeriodSeconds = 1.0
        )
        val powers = ReceivedPowerSimulator.simulate(
            Trajectories.staticFlat(50.0), FloorPlans.office(), errors
        )

        for (source in residualsBySource(powers)) {
            assertEquals(source[0], source[source.size - 1], 1e-9)
        }
    }

    @Test
    fun simulate_noShadowingNorErrors_givesTheNominalPower() {
        val model = PathLossModel(transmittedPowerDbm = 17.0, pathLossExponent = 2.5)
        val errors = ReceivedPowerErrorModel(shadowingStdDb = 0.0)
        val powers = ReceivedPowerSimulator.simulate(
            Trajectories.staticFlat(20.0), FloorPlans.office(), errors, model
        )

        assertTrue(powers.isNotEmpty())
        for (power in powers) {
            assertEquals(model.power(power.trueDistanceMeters), power.powerDbm, 1e-9)
            assertEquals(0.0, power.reportedStdDb, 0.0)
        }
    }

    @Test
    fun simulate_transmittedPowerError_isAConstantShiftWithTheModelledSpread() {
        val errors = ReceivedPowerErrorModel(
            shadowingStdDb = 0.0, transmittedPowerErrorStdDb = 3.0, scanPeriodSeconds = 1.0
        )
        val trajectory = LineTrajectory(doubleArrayOf(0.5, 0.0, 0.0), 20.0)
        val floorPlan = singleSourcePlan()

        val shifts = ArrayList<Double>()
        for (seed in 1L..SEEDS) {
            val residuals = residuals(
                ReceivedPowerSimulator.simulate(trajectory, floorPlan, errors, seed = seed)
            )
            // the same shift at every distance
            assertEquals(residuals[0], residuals[residuals.size - 1], 1e-9)
            shifts.add(residuals[0])
        }

        assertEquals(0.0, shifts.average(), 0.4)
        assertEquals(3.0, std(shifts), 0.3)
        // a shift of e dB multiplies the estimated distance by 10^(-e / (10 n))
        val model = PathLossModel()
        val power = ReceivedPowerSimulator.simulate(
            trajectory, floorPlan, errors, seed = 1
        )[0]
        val shift = shifts[0]
        assertEquals(
            power.trueDistanceMeters * Math.pow(10.0, -shift / 20.0),
            model.distance(power.powerDbm),
            power.trueDistanceMeters * 1e-9
        )
    }

    @Test
    fun simulate_exponentError_changesTheDistanceErrorWithDistance() {
        val errors = ReceivedPowerErrorModel(
            shadowingStdDb = 0.0, pathLossExponentErrorStd = 0.3, scanPeriodSeconds = 1.0
        )
        val model = PathLossModel()
        val trajectory = LineTrajectory(doubleArrayOf(0.5, 0.0, 0.0), 30.0)
        val floorPlan = singleSourcePlan()

        val exponentErrors = ArrayList<Double>()
        for (seed in 1L..SEEDS) {
            val powers = ReceivedPowerSimulator.simulate(trajectory, floorPlan, errors, seed = seed)
            val first = powers[0]
            // residual = e_n (kdB - 10 log10(d))
            val exponentError = (first.powerDbm - model.power(first.trueDistanceMeters)) /
                    (model.kdB - 10.0 * log10(first.trueDistanceMeters))
            exponentErrors.add(exponentError)
            for (power in powers) {
                assertEquals(
                    exponentError * (model.kdB - 10.0 * log10(power.trueDistanceMeters)),
                    power.powerDbm - model.power(power.trueDistanceMeters),
                    1e-9
                )
            }
        }

        assertEquals(0.0, exponentErrors.average(), 0.06)
        assertEquals(0.3, std(exponentErrors), 0.03)
    }

    @Test
    fun simulate_exponentError_neverMakesTheExponentSmallerThanTheMinimum() {
        val errors = ReceivedPowerErrorModel(
            shadowingStdDb = 0.0, pathLossExponentErrorStd = 5.0, scanPeriodSeconds = 1.0
        )
        val model = PathLossModel(pathLossExponent = 1.0)
        val trajectory = LineTrajectory(doubleArrayOf(0.5, 0.0, 0.0), 10.0)

        for (seed in 1L..SEEDS) {
            val power = ReceivedPowerSimulator.simulate(
                trajectory, singleSourcePlan(), errors, model, seed
            )[0]
            val d = power.trueDistanceMeters
            val exponent = model.pathLossExponent +
                    (power.powerDbm - model.power(d)) / (model.kdB - 10.0 * log10(d))
            assertTrue(exponent >= ReceivedPowerErrorModel.MIN_EXPONENT - 1e-9)
        }
    }

    @Test
    fun simulate_scanPeriod_spacesTheDeliveries() {
        val errors = ReceivedPowerErrorModel(
            scanPeriodSeconds = 2.5, ageSeconds = 0.0, ageJitterSeconds = 0.0,
            latencySeconds = 0.3
        )
        val powers = ReceivedPowerSimulator.simulate(
            Trajectories.staticFlat(10.0), FloorPlans.office(), errors
        ).filter { it.sourceId == "ap-1" }

        assertEquals(5, powers.size)
        for ((k, power) in powers.withIndex()) {
            val scanNs = SensorStreamSimulator.START_TIMESTAMP_NS + (k * 2.5e9).roundToLong()
            assertEquals(scanNs, power.timestampNs)
            assertEquals(scanNs + 300_000_000L, power.deliveryTimestampNs)
        }
    }

    @Test
    fun simulate_age_makesTheTimestampOlderThanTheDelivery() {
        val errors = ReceivedPowerErrorModel(
            scanPeriodSeconds = 5.0, ageSeconds = 3.0, ageJitterSeconds = 1.0,
            latencySeconds = 0.4, latencyJitterSeconds = 0.2
        )
        val powers = ReceivedPowerSimulator.simulate(
            Trajectories.staticFlat(100.0), FloorPlans.office(), errors
        ).filter { it.sourceId == "ap-2" }

        assertEquals(21, powers.size)
        for ((k, power) in powers.withIndex()) {
            val scanNs = SensorStreamSimulator.START_TIMESTAMP_NS + (k * 5.0e9).roundToLong()
            val ageNs = scanNs - power.timestampNs
            val latencyNs = power.deliveryTimestampNs - scanNs
            assertTrue(power.deliveryTimestampNs >= power.timestampNs)
            assertTrue(latencyNs in 200_000_000L..600_000_000L)
            if (k > 0) {
                assertTrue(ageNs in 2_000_000_000L..4_000_000_000L)
            }
        }
        // the age varies
        assertTrue(powers.drop(1).map { it.timestampNs - (it.deliveryTimestampNs) }.toSet().size > 1)
    }

    @Test
    fun simulate_largeAgeJitter_canReorderTheTimestamps() {
        val errors = ReceivedPowerErrorModel(
            scanPeriodSeconds = 1.0, ageSeconds = 3.0, ageJitterSeconds = 3.0
        )
        val powers = ReceivedPowerSimulator.simulate(
            Trajectories.staticFlat(200.0), FloorPlans.office(), errors
        ).filter { it.sourceId == "ap-1" }

        assertTrue(powers.zipWithNext().any { (a, b) -> b.timestampNs < a.timestampNs })
        assertTrue(powers.all { it.deliveryTimestampNs >= it.timestampNs })
        assertTrue(powers.all { it.timestampNs >= SensorStreamSimulator.START_TIMESTAMP_NS })
    }

    @Test
    fun simulate_trueDistance_isTheOneAtTheTimeTheSourceWasSeen() {
        val errors = ReceivedPowerErrorModel(
            scanPeriodSeconds = 2.0, ageSeconds = 1.5, ageJitterSeconds = 1.0, maxRangeMeters = 1e9
        )
        val trajectory = LineTrajectory(doubleArrayOf(1.0, 0.5, 0.0), 40.0)
        val floorPlan = FloorPlans.office()
        val ap = floorPlan.accessPoints[0]

        val powers = ReceivedPowerSimulator.simulate(trajectory, floorPlan, errors)
            .filter { it.sourceId == ap.id }

        for (power in powers) {
            val t = (power.timestampNs - SensorStreamSimulator.START_TIMESTAMP_NS) / 1e9
            val p = trajectory.truthAt(t).positionEnu
            val expected = sqrt(
                (p[0] - ap.positionMap[0]) * (p[0] - ap.positionMap[0]) +
                        (p[1] - ap.positionMap[1]) * (p[1] - ap.positionMap[1]) +
                        (p[2] - ap.positionMap[2]) * (p[2] - ap.positionMap[2])
            )
            assertEquals(expected, power.trueDistanceMeters, 1e-6)
        }
    }

    @Test
    fun simulate_dropoutAndRange_removeResults() {
        val trajectory = Trajectories.staticFlat(20.0)
        val floorPlan = FloorPlans.office()

        val dropped = ReceivedPowerSimulator.simulate(
            trajectory, floorPlan, ReceivedPowerErrorModel(dropoutProbability = 1.0)
        )
        val nearOnly = ReceivedPowerSimulator.simulate(
            trajectory, floorPlan, ReceivedPowerErrorModel(maxRangeMeters = 5.0)
        )
        val half = ReceivedPowerSimulator.simulate(
            Trajectories.staticFlat(2000.0), floorPlan,
            ReceivedPowerErrorModel(dropoutProbability = 0.5, scanPeriodSeconds = 1.0)
        )

        assertTrue(dropped.isEmpty())
        assertTrue(nearOnly.isNotEmpty())
        assertTrue(nearOnly.all { it.sourceId == "ap-1" && it.trueDistanceMeters <= 5.0 })
        assertEquals(0.5, half.size / (5.0 * 2001.0), 0.03)
    }

    @Test
    fun simulate_reportedStdAndQuantization() {
        val errors = ReceivedPowerErrorModel(
            reportedStdFactor = 0.5, quantizationDb = 2.0
        )

        val powers = ReceivedPowerSimulator.simulate(
            Trajectories.staticFlat(60.0), FloorPlans.office(), errors
        )

        assertTrue(powers.isNotEmpty())
        for (power in powers) {
            assertEquals(2.0, power.reportedStdDb, 0.0)
            assertEquals(0.0, power.powerDbm / 2.0 - Math.rint(power.powerDbm / 2.0), 1e-9)
        }
    }

    @Test
    fun simulate_isDeterministicPerSeedAndIndependentOfOtherSources() {
        val errors = ReceivedPowerErrorModel(
            transmittedPowerErrorStdDb = 2.0, pathLossExponentErrorStd = 0.2,
            ageJitterSeconds = 0.5, latencyJitterSeconds = 0.1, dropoutProbability = 0.2
        )
        val trajectory = LineTrajectory(doubleArrayOf(0.5, 0.2, 0.0), 60.0)
        val floorPlan = FloorPlans.office()

        val first = ReceivedPowerSimulator.simulate(trajectory, floorPlan, errors, seed = 5)
        val second = ReceivedPowerSimulator.simulate(trajectory, floorPlan, errors, seed = 5)
        val other = ReceivedPowerSimulator.simulate(trajectory, floorPlan, errors, seed = 6)
        val reduced = ReceivedPowerSimulator.simulate(
            trajectory, FloorPlan(floorPlan.frame, floorPlan.accessPoints.drop(2)), errors,
            seed = 5
        )

        assertEquals(first.size, second.size)
        for (i in first.indices) {
            assertSame(first[i], second[i])
        }
        assertFalse(first.size == other.size && first.indices.all { sameResult(first[it], other[it]) })
        val ap3First = first.filter { it.sourceId == "ap-3" }
        val ap3Reduced = reduced.filter { it.sourceId == "ap-3" }
        assertEquals(ap3First.size, ap3Reduced.size)
        for (i in ap3First.indices) {
            assertSame(ap3First[i], ap3Reduced[i])
        }
    }

    @Test
    fun simulate_planWithoutAccessPoints_isEmpty() {
        val plan = FloorPlan(FloorPlans.office().frame, emptyList())

        assertTrue(
            ReceivedPowerSimulator.simulate(Trajectories.staticFlat(10.0), plan).isEmpty()
        )
    }

    @Test
    fun simulate_isDifferentForDifferentSources() {
        val powers = ReceivedPowerSimulator.simulate(
            Trajectories.staticFlat(10.0), FloorPlans.office(),
            ReceivedPowerErrorModel(shadowingStdDb = 4.0)
        )

        val residualsOfFirstScan = powers.take(5).map {
            it.powerDbm - PathLossModel().power(it.trueDistanceMeters)
        }
        assertEquals(5, residualsOfFirstScan.toSet().size)
    }

    /**
     * Creates an error model whose shadowing is white and whose results have no age, so that
     * every scan gives one independent result per source of a static device.
     *
     * @return the error model.
     */
    private fun whiteErrors() = ReceivedPowerErrorModel(
        decorrelationDistanceMeters = 0.0, scanPeriodSeconds = 1.0, ageSeconds = 0.0,
        ageJitterSeconds = 0.0
    )

    /**
     * Creates a plan with one access point 5 m east of the origin and 2 m up.
     *
     * @return the plan.
     */
    private fun singleSourcePlan() = FloorPlan(
        MapFrame(doubleArrayOf(0.0, 0.0, 0.0)),
        listOf(AccessPoint("ap-1", doubleArrayOf(5.0, 0.0, 2.0)))
    )

    /**
     * Gets the difference between each power and the nominal model at its true distance, that is
     * the shadowing plus the errors of the source.
     *
     * @param powers simulated powers.
     * @return the differences, in dB, in the order of [powers].
     */
    private fun residuals(powers: List<SimulatedPower>): List<Double> {
        val model = PathLossModel()
        return powers.map { it.powerDbm - model.power(it.trueDistanceMeters) }
    }

    /**
     * Gets [residuals] separately for every source, in the order of the scans.
     *
     * @param powers simulated powers.
     * @return one list of differences per source.
     */
    private fun residualsBySource(powers: List<SimulatedPower>): List<List<Double>> =
        powers.groupBy { it.sourceId }.values.map { residuals(it) }

    /**
     * Gets the standard deviation of a list.
     *
     * @param values values.
     * @return population standard deviation.
     */
    private fun std(values: List<Double>): Double {
        val mean = values.average()
        return sqrt(values.sumOf { (it - mean) * (it - mean) } / values.size)
    }

    /**
     * Gets the autocorrelation of a sequence at a lag, `Σ x_i x_(i+lag) / Σ x_i²` (a sequence
     * with zero mean).
     *
     * @param values sequence.
     * @param lag lag, in samples.
     * @return autocorrelation coefficient.
     */
    private fun autocorrelation(values: List<Double>, lag: Int): Double {
        var cross = 0.0
        var energy = 0.0
        for (i in values.indices) {
            energy += values[i] * values[i]
            if (i + lag < values.size) {
                cross += values[i] * values[i + lag]
            }
        }
        return cross / energy
    }

    /**
     * Checks that two results have the same content.
     *
     * @param a first result.
     * @param b second result.
     * @return `true` if every field is equal.
     */
    private fun sameResult(a: SimulatedPower, b: SimulatedPower) =
        a.sourceId == b.sourceId && a.timestampNs == b.timestampNs &&
                a.deliveryTimestampNs == b.deliveryTimestampNs &&
                a.powerDbm == b.powerDbm && a.trueDistanceMeters == b.trueDistanceMeters

    /**
     * Asserts that two results have exactly the same content.
     *
     * @param expected expected result.
     * @param actual actual result.
     */
    private fun assertSame(expected: SimulatedPower, actual: SimulatedPower) {
        assertTrue(sameResult(expected, actual))
        assertNotEquals(Double.NaN, actual.powerDbm, 0.0)
        assertEquals(expected.reportedStdDb, actual.reportedStdDb, 0.0)
    }

    /**
     * Trajectory at constant velocity from the origin, with identity attitude.
     *
     * @property velocityEnu velocity `[east, north, up]`, in m/s.
     * @property durationSeconds duration, in seconds.
     */
    private class LineTrajectory(
        private val velocityEnu: DoubleArray,
        override val durationSeconds: Double
    ) : Trajectory {
        override fun truthAt(t: Double) = TruthState(
            Quaternion(1.0, 0.0, 0.0, 0.0),
            doubleArrayOf(velocityEnu[0] * t, velocityEnu[1] * t, velocityEnu[2] * t),
            velocityEnu.copyOf()
        )

        override fun angularRateDevice(t: Double) = doubleArrayOf(0.0, 0.0, 0.0)

        override fun accelerationEnu(t: Double) = doubleArrayOf(0.0, 0.0, 0.0)
    }

    private companion object {
        /** Duration of the static device runs, in seconds. */
        const val STATIC_SECONDS = 4000.0
        /** Duration of the straight line runs, in seconds. */
        const val LINE_SECONDS = 4000.0
        /** Number of seeds of the statistical tests. */
        const val SEEDS = 400L
    }
}
