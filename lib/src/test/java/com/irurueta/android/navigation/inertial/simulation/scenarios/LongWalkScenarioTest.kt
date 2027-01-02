/*
 * Copyright (C) 2027 Alberto Irurueta Carro (alberto@irurueta.com)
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

package com.irurueta.android.navigation.inertial.simulation.scenarios

import com.irurueta.android.navigation.inertial.processors.external.GlobalPosition
import com.irurueta.android.navigation.inertial.processors.external.GlobalPositionStatus
import com.irurueta.android.navigation.inertial.simulation.ImuErrorModel
import com.irurueta.android.navigation.inertial.simulation.SensorStreamSimulator
import com.irurueta.navigation.frames.CoordinateTransformation
import com.irurueta.navigation.frames.ECEFPosition
import com.irurueta.navigation.frames.NEDPosition
import com.irurueta.navigation.frames.converters.NEDtoECEFPositionConverter
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.hypot
import kotlin.math.sqrt

/** Tests of [LongWalkScenario]. */
class LongWalkScenarioTest {

    @Test
    fun samples_lazy_areThoseOfTheSimulatorAndTheSameOnEveryRead() {
        val data = LongWalkScenario.create(seed = 3, lengthMeters = 20.0)

        val expected = SensorStreamSimulator.simulate(
            data.truth.trajectory, LongWalkScenario.RATE_HZ, ImuErrorModel.TYPICAL_PHONE, seed = 3
        )

        repeat(2) {
            val samples = data.samples.toList()
            assertEquals(expected.size, samples.size)
            for ((a, b) in expected.zip(samples)) {
                assertEquals(a.timestampNs, b.timestampNs)
                assertArrayEquals(a.accelerometer, b.accelerometer, 0.0)
                assertArrayEquals(a.gyroscope, b.gyroscope, 0.0)
                assertArrayEquals(a.magnetometer, b.magnetometer, 0.0)
            }
        }
    }

    @Test
    fun create_defaults_walkFiveKilometersInAboutAnHour() {
        val data = LongWalkScenario.create()

        assertEquals(5000.0 / 1.4 + 1.0, data.durationSeconds, 1e-6)
        var count = 0
        var last = 0L
        for (sample in data.samples) {
            count++
            last = sample.timestampNs
        }
        assertEquals((data.durationSeconds * 50).toInt() + 1, count)
        assertEquals(data.durationSeconds, data.secondsOf(last), 0.02)
    }

    @Test
    fun fixes_oneSecondApartWithHalfASecondOfLatency() {
        val data = LongWalkScenario.create()

        assertEquals(data.durationSeconds.toInt() + 1, data.fixes.size)
        for ((i, fix) in data.fixes.withIndex()) {
            assertEquals(i.toDouble(), data.secondsOf(fix.timestampNs), 1e-9)
            assertEquals(500_000_000L, fix.deliveryTimestampNs - fix.timestampNs)
            assertEquals(10.0, fix.varianceNorth, 1e-9)
            assertEquals(10.0, fix.varianceEast, 1e-9)
            assertEquals(22.5, fix.varianceDown, 1e-9)
        }
    }

    @Test
    fun fixes_areTheTruePositionPlusTheirErrorAlongTheLocalAxes() {
        val data = LongWalkScenario.create()
        val geodetic = NEDPosition()
        val truth = ECEFPosition()
        val measured = ECEFPosition()

        for (fix in data.fixes) {
            data.truth.geodeticAt(data.secondsOf(fix.timestampNs), geodetic)
            data.truth.ecefAt(data.secondsOf(fix.timestampNs), truth)
            NEDtoECEFPositionConverter.convertNEDtoECEF(
                fix.latitudeRadians, fix.longitudeRadians, fix.heightMeters, measured
            )
            val toNed = CoordinateTransformation.ecefToNedMatrix(
                geodetic.latitude, geodetic.longitude
            )
            val chord =
                doubleArrayOf(measured.x - truth.x, measured.y - truth.y, measured.z - truth.z)
            for (row in 0 until 3) {
                val error = (0 until 3).sumOf { toNed.getElementAt(row, it) * chord[it] }
                assertEquals(fix.errorNed[row], error, 1e-4)
            }
        }
    }

    @Test
    fun fixes_overSeeds_haveTheStatisticsOfTheModel() {
        val sums = DoubleArray(3)
        val squares = DoubleArray(3)
        val lagged = DoubleArray(3)
        var count = 0
        var pairs = 0
        for (seed in 1L..SEEDS) {
            val fixes = LongWalkScenario.create(seed).fixes
            for ((i, fix) in fixes.withIndex()) {
                for (axis in 0 until 3) {
                    val e = fix.errorNed[axis]
                    sums[axis] += e
                    squares[axis] += e * e
                    if (i >= LAG) lagged[axis] += e * fixes[i - LAG].errorNed[axis]
                }
                count++
                if (i >= LAG) pairs++
            }
        }

        // 3 m correlated over 30 s plus 1 m white (1.5 times that in height)
        val std = doubleArrayOf(sqrt(10.0), sqrt(10.0), sqrt(22.5))
        for (axis in 0 until 3) {
            assertEquals(0.0, sums[axis] / count, 0.1 * std[axis])
            assertEquals(std[axis], sqrt(squares[axis] / count), 0.05 * std[axis])
            // correlation after 30 s: 0.9 / e
            assertEquals(0.331, lagged[axis] / pairs / (std[axis] * std[axis]), 0.05)
        }
    }

    @Test
    fun run_libraryCreatedMap_followsTheTruthAndReanchors() {
        val data = LongWalkScenario.create(lengthMeters = 200.0)
        val processor = data.processor(reanchoringDistanceMeters = 50.0)
        val global = GlobalPosition()
        val truth = NEDPosition()
        var worst = 0.0
        var available = 0

        val count = data.run(processor) { time, _ ->
            if (processor.getGlobalPosition(global) == GlobalPositionStatus.AVAILABLE) {
                available++
                data.truth.geodeticAt(time, truth)
                val north = (global.latitudeRadians - truth.latitude) * RADIUS
                val east = (global.longitudeRadians - truth.longitude) * RADIUS *
                        kotlin.math.cos(truth.latitude)
                worst = maxOf(worst, hypot(north, east))
            }
        }

        assertEquals((data.durationSeconds * 50).toInt() + 1, count)
        assertTrue("$available", available > count - 50)
        assertTrue("$worst m", worst < 15.0)
        assertTrue("${processor.reanchoringCount}", processor.reanchoringCount >= 2)
    }

    @Test
    fun run_until_stopsAtThatTime() {
        val data = LongWalkScenario.create(lengthMeters = 100.0)

        val count = data.run(data.processor(), untilSeconds = 10.0)

        assertEquals(501, count)
    }

    /** Constants of the tests. */
    private companion object {
        /** Number of seeds of the fix statistics. */
        const val SEEDS = 20L
        /** Lag of the correlation of the fix errors, in fixes (seconds). */
        const val LAG = 30
        /** Equatorial radius of WGS84, in meters. */
        const val RADIUS = 6378137.0
    }
}
