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
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.sqrt

/**
 * Tests of [PressureErrorModel] and [PressureSimulator]: the atmosphere against known values, the
 * round trip with its inverse, and the statistics and timing of the simulated samples.
 */
class PressureSimulatorTest {

    @Test
    fun errorModel_defaults_areTheDocumentedOnes() {
        val model = PressureErrorModel()

        assertEquals(0.01, model.noiseStdHpa, 0.0)
        assertEquals(0.0, model.driftHpaPerHour, 0.0)
        assertEquals(0.0, model.stepHpa, 0.0)
        assertEquals(0.0, model.stepStartSeconds, 0.0)
        assertEquals(0.0, model.stepDurationSeconds, 0.0)
        assertEquals(5.0, model.sampleRateHz, 0.0)
        assertEquals(1013.25, model.seaLevelPressureHpa, 0.0)
        assertEquals(0.0, model.referenceAltitudeMeters, 0.0)
    }

    @Test
    fun errorModel_invalidArguments_throw() {
        val invalid = listOf<() -> Any>(
            { PressureErrorModel(noiseStdHpa = -0.1) },
            { PressureErrorModel(noiseStdHpa = Double.NaN) },
            { PressureErrorModel(driftHpaPerHour = Double.POSITIVE_INFINITY) },
            { PressureErrorModel(stepHpa = Double.NaN) },
            { PressureErrorModel(stepStartSeconds = -1.0) },
            { PressureErrorModel(stepDurationSeconds = -1.0) },
            { PressureErrorModel(sampleRateHz = 0.09) },
            { PressureErrorModel(sampleRateHz = 101.0) },
            { PressureErrorModel(seaLevelPressureHpa = 0.0) },
            { PressureErrorModel(seaLevelPressureHpa = Double.NaN) },
            { PressureErrorModel(referenceAltitudeMeters = -1000.0) },
            { PressureErrorModel(referenceAltitudeMeters = 40000.0) }
        )
        for ((index, block) in invalid.withIndex()) {
            assertThrows("case $index", IllegalArgumentException::class.java) { block() }
        }
        PressureErrorModel(sampleRateHz = 0.1)
        PressureErrorModel(sampleRateHz = 100.0)
    }

    @Test
    fun offsetAt_combinesDriftAndRectangularStep() {
        val model = PressureErrorModel(
            driftHpaPerHour = 3.6, stepHpa = 0.5, stepStartSeconds = 10.0,
            stepDurationSeconds = 5.0
        )

        assertEquals(0.0, model.offsetAt(0.0), 0.0)
        assertEquals(0.001 * 9.0, model.offsetAt(9.0), 1e-12)
        assertEquals(0.001 * 10.0 + 0.5, model.offsetAt(10.0), 1e-12)
        assertEquals(0.001 * 14.9 + 0.5, model.offsetAt(14.9), 1e-12)
        assertEquals(0.001 * 15.0, model.offsetAt(15.0), 1e-12)
        // zero duration: never ends
        val forever = PressureErrorModel(stepHpa = -0.2, stepStartSeconds = 1.0)
        assertEquals(-0.2, forever.offsetAt(1e6), 0.0)
    }

    @Test
    fun pressureAtHeight_matchesTheStandardAtmosphere() {
        assertEquals(1013.25, PressureSimulator.pressureAtHeight(0.0), 1e-9)
        // standard atmosphere tables: 898.76 hPa at 1000 m and 795.0 hPa at 2000 m
        assertEquals(
            898.76, PressureSimulator.pressureAtHeight(
                0.0, PressureErrorModel(referenceAltitudeMeters = 1000.0)
            ), 0.01
        )
        assertEquals(
            795.0, PressureSimulator.pressureAtHeight(
                0.0, PressureErrorModel(referenceAltitudeMeters = 2000.0)
            ), 0.1
        )
        // about -0.12 hPa per metre near the floor
        val slope = PressureSimulator.pressureAtHeight(3.0) - PressureSimulator.pressureAtHeight(0.0)
        assertEquals(-0.36, slope, 0.01)
        // height reference shifts: height 1000 m above a 1000 m reference is 2000 m
        assertEquals(
            PressureSimulator.pressureAtHeight(
                1000.0, PressureErrorModel(referenceAltitudeMeters = 1000.0)
            ),
            PressureSimulator.pressureAtHeight(
                0.0, PressureErrorModel(referenceAltitudeMeters = 2000.0)
            ), 1e-9
        )
    }

    @Test
    fun heightFromPressure_isTheInverseOfPressureAtHeight() {
        val model = PressureErrorModel(referenceAltitudeMeters = 350.0, seaLevelPressureHpa = 1005.0)
        for (height in listOf(-20.0, 0.0, 1.5, 3.0, 150.0)) {
            val pressure = PressureSimulator.pressureAtHeight(height, model)
            assertEquals(height, PressureSimulator.heightFromPressure(pressure, model), 1e-6)
        }
    }

    @Test
    fun simulate_timestampsAndTruthFollowTheTrajectory() {
        val traj = stairs()
        val model = PressureErrorModel(noiseStdHpa = 0.0, sampleRateHz = 10.0)

        val samples = PressureSimulator.simulate(traj, model)

        assertEquals((traj.durationSeconds * 10.0).toInt() + 1, samples.size)
        for ((k, sample) in samples.withIndex()) {
            assertEquals(
                SensorStreamSimulator.START_TIMESTAMP_NS + k * 100_000_000L, sample.timestampNs
            )
            val height = traj.truthAt(k * 0.1).positionEnu[2]
            assertEquals(height, sample.trueHeightMeters, 0.0)
            assertEquals(PressureSimulator.pressureAtHeight(height), sample.truePressureHpa, 0.0)
            // without noise or offsets the measurement is the truth
            assertEquals(sample.truePressureHpa, sample.pressureHpa, 0.0)
        }
        // 3 m climbed: the pressure falls about 0.36 hPa
        assertEquals(
            -0.36, samples.last().pressureHpa - samples.first().pressureHpa, 0.02
        )
    }

    @Test
    fun simulate_noiseHasTheConfiguredStandardDeviationAndIsDeterministic() {
        val flat = WalkingTrajectory(
            listOf(WalkSegment.Straight(300.0)),
            WalkingParameters(verticalAmplitudeMeters = 0.0)
        )
        val model = PressureErrorModel(noiseStdHpa = 0.02, sampleRateHz = 20.0)

        val first = PressureSimulator.simulate(flat, model, seed = 7L)
        val again = PressureSimulator.simulate(flat, model, seed = 7L)
        val other = PressureSimulator.simulate(flat, model, seed = 8L)

        assertEquals(first.map { it.pressureHpa }, again.map { it.pressureHpa })
        assertTrue(first.map { it.pressureHpa } != other.map { it.pressureHpa })
        val errors = first.map { it.pressureHpa - it.truePressureHpa }
        val n = errors.size
        val mean = errors.sum() / n
        val std = sqrt(errors.sumOf { (it - mean) * (it - mean) } / (n - 1))
        assertTrue(n > 4000)
        assertEquals(0.0, mean, 5.0 * 0.02 / sqrt(n.toDouble()))
        assertEquals(0.02, std, 0.02 * 5.0 / sqrt(2.0 * n))
    }

    @Test
    fun simulate_driftAndStepAreAddedToThePressure() {
        val flat = WalkingTrajectory(
            listOf(WalkSegment.Straight(100.0)),
            WalkingParameters(verticalAmplitudeMeters = 0.0)
        )
        val model = PressureErrorModel(
            noiseStdHpa = 0.0, driftHpaPerHour = 3.6, stepHpa = 0.3, stepStartSeconds = 20.0,
            stepDurationSeconds = 10.0, sampleRateHz = 1.0
        )

        val samples = PressureSimulator.simulate(flat, model)

        for ((k, sample) in samples.withIndex()) {
            val expected = 0.001 * k + if (k in 20..29) 0.3 else 0.0
            assertEquals("k=$k", expected, sample.pressureHpa - sample.truePressureHpa, 1e-9)
        }
        assertTrue(samples.size > 60)
    }

    @Test
    fun staticBarometerReadsTheFloorHeightWithinNoiseOfPressure() {
        val flat = WalkingTrajectory(
            listOf(WalkSegment.Straight(100.0)),
            WalkingParameters(verticalAmplitudeMeters = 0.0, carryHeightMeters = 1.2)
        )
        val samples = PressureSimulator.simulate(flat, PressureErrorModel(noiseStdHpa = 0.0))
        for (sample in samples) {
            assertEquals(
                1.2, PressureSimulator.heightFromPressure(sample.pressureHpa), 1e-6
            )
        }
    }

    private fun stairs() = WalkingTrajectory(
        listOf(
            WalkSegment.Straight(4.0), WalkSegment.Climb(6.0, 3.0), WalkSegment.Straight(4.0)
        ),
        WalkingParameters(verticalAmplitudeMeters = 0.0)
    )
}
