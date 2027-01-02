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

package com.irurueta.android.navigation.inertial.processors.external

import com.irurueta.navigation.frames.ECEFPosition
import java.lang.management.ManagementFactory
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.hypot
import kotlin.random.Random
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotSame
import org.junit.Assert.assertSame
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Assume
import org.junit.Test

/** Tests of [Reanchoring]. */
class ReanchoringTest {

    @Test
    fun constructor_keepsTheMapAndIdentity() {
        val frame = libraryFrame(45.0, 2.0)
        val reanchoring = Reanchoring(frame)

        assertSame(frame, reanchoring.newMapFrame)
        assertTrue(reanchoring.holds(frame))
        assertSame(frame, reanchoring.converter(frame).mapFrame)
        assertArrayEquals(
            doubleArrayOf(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0),
            reanchoring.rotation,
            0.0
        )
        assertArrayEquals(DoubleArray(3), reanchoring.translation, 0.0)
    }

    @Test
    fun constructor_callerMap_throws() {
        assertThrows(IllegalArgumentException::class.java) {
            Reanchoring(MapFrame(geoReference = MapGeoReference.eastNorth(0.5, 0.1)))
        }
    }

    @Test
    fun converter_otherMap_throws() {
        val reanchoring = Reanchoring(libraryFrame(45.0, 2.0))
        val other = libraryFrame(45.0, 2.0)

        assertFalse(reanchoring.holds(other))
        assertThrows(IllegalArgumentException::class.java) { reanchoring.converter(other) }
        assertThrows(IllegalArgumentException::class.java) {
            reanchoring.compute(other, MapAlignment(), 1.0, 2.0, 3.0)
        }
    }

    @Test
    fun compute_movesToTheDeviceAtTheSameHeight() = forEachCase { frame, alignment, device ->
        val reanchoring = Reanchoring(frame)
        val old = requireNotNull(frame.geoReference)
        val oldValues = doubleArrayOf(old.latitudeRadians, old.longitudeRadians, old.heightMeters)
        val expected = ecef(GeodeticMapConverter(frame), frame, alignment, device)

        assertTrue(reanchoring.compute(frame, alignment, device[0], device[1], device[2]))

        val newFrame = reanchoring.newMapFrame
        assertNotSame(frame, newFrame)
        assertTrue(newFrame.isLibraryCreated)
        val reference = requireNotNull(newFrame.geoReference)
        assertEquals(old.heightMeters, reference.heightMeters, 0.0)
        assertEquals(old.northAngleRad, reference.northAngleRad, 0.0)
        // the current map does not change
        assertArrayEquals(
            oldValues,
            doubleArrayOf(old.latitudeRadians, old.longitudeRadians, old.heightMeters),
            0.0
        )
        // the device has no horizontal displacement from the new origin, to the accuracy of the
        // inversion of ECEF into geodetic coordinates
        val moved = transform(reanchoring, device, true)
        assertEquals(0.0, moved[0], HORIZONTAL_TOLERANCE)
        assertEquals(0.0, moved[1], HORIZONTAL_TOLERANCE)
        assertArrayEquals(
            expected,
            ecef(reanchoring.converter(newFrame), newFrame, reanchoring.newAlignment, moved),
            TOLERANCE
        )
        val alignmentOut = reanchoring.newAlignment
        assertEquals(0.0, alignmentOut.x, 0.0)
        assertEquals(0.0, alignmentOut.y, 0.0)
        assertEquals(0.0, alignmentOut.height, 0.0)
    }

    @Test
    fun compute_keepsEcefOfPointsAndVectors() = forEachCase { frame, alignment, device ->
        val reanchoring = Reanchoring(frame)
        val oldConverter = GeodeticMapConverter(frame)
        val random = Random(7)
        assertTrue(reanchoring.compute(frame, alignment, device[0], device[1], device[2]))
        val newFrame = reanchoring.newMapFrame
        val newConverter = reanchoring.converter(newFrame)
        val newAlignment = reanchoring.newAlignment

        repeat(20) {
            val point = DoubleArray(3) { random.nextDouble(-2000.0, 2000.0) }
            assertArrayEquals(
                ecef(oldConverter, frame, alignment, point),
                ecef(newConverter, newFrame, newAlignment, transform(reanchoring, point, true)),
                TOLERANCE
            )
            val vector = DoubleArray(3) { random.nextDouble(-10.0, 10.0) }
            assertArrayEquals(
                ecefVector(oldConverter, frame, alignment, vector),
                ecefVector(
                    newConverter,
                    newFrame,
                    newAlignment,
                    transform(reanchoring, vector, false)
                ),
                1e-9
            )
        }
    }

    @Test
    fun compute_rotationIsATiltWithoutTwist() = forEachCase { frame, alignment, device ->
        val reanchoring = Reanchoring(frame)
        assertTrue(reanchoring.compute(frame, alignment, device[0], device[1], device[2]))
        val c = reanchoring.rotation

        for (i in 0 until 3) {
            for (j in 0 until 3) {
                var dot = 0.0
                for (k in 0 until 3) {
                    dot += c[3 * i + k] * c[3 * j + k]
                }
                assertEquals(if (i == j) 1.0 else 0.0, dot, 1e-12)
            }
        }
        assertEquals(0.0, atan2(c[3] - c[1], c[0] + c[4]), 1e-12)
        // tilted by about d / R
        val tilt = hypot(c[6], c[7])
        assertEquals(hypot(device[0], device[1]) / EARTH_RADIUS, tilt, 0.02 * tilt)
    }

    @Test
    fun compute_repeatedMoves_alternateTheBuffers() {
        val frame = libraryFrame(45.0, 2.0)
        val reanchoring = Reanchoring(frame)
        val alignment = MapAlignment().set(0.0, 0.0, 0.0, 0.3)
        var current = frame
        var local = doubleArrayOf(900.0, 300.0, -1.0)
        var expected = ecef(GeodeticMapConverter(frame), frame, alignment, local)

        repeat(4) { move ->
            assertTrue(reanchoring.compute(current, alignment, local[0], local[1], local[2]))
            val next = reanchoring.newMapFrame
            assertNotSame(current, next)
            if (move % 2 == 1) {
                assertSame(frame, next)
            }
            current = next
            // the input alignment may be replaced by the output one afterwards
            alignment.copyFrom(reanchoring.newAlignment)
            local = transform(reanchoring, local, true)
            assertArrayEquals(
                expected,
                ecef(reanchoring.converter(current), current, alignment, local),
                TOLERANCE
            )
            local[0] += 900.0
            local[1] += 300.0
            expected = ecef(reanchoring.converter(current), current, alignment, local)
        }
    }

    @Test
    fun compute_alignmentThatIsTheOutput_givesTheSameResult() {
        val alignment = MapAlignment().set(12.0, -7.0, 0.5, 1.1)
        val expected = Reanchoring(libraryFrame(45.0, 2.0))
        assertTrue(expected.compute(expected.newMapFrame, alignment, 900.0, -200.0, 2.0))
        val actual = Reanchoring(libraryFrame(45.0, 2.0))
        actual.newAlignment.copyFrom(alignment)
        assertTrue(actual.compute(actual.newMapFrame, actual.newAlignment, 900.0, -200.0, 2.0))

        assertArrayEquals(expected.rotation, actual.rotation, 0.0)
        assertArrayEquals(expected.translation, actual.translation, 0.0)
        assertEquals(expected.newAlignment.yawRad, actual.newAlignment.yawRad, 0.0)
        assertTrue(abs(actual.newAlignment.yawRad) <= Math.PI)
    }

    @Test
    fun compute_notFiniteInput_changesNothing() {
        val frame = libraryFrame(45.0, 2.0)
        val reanchoring = Reanchoring(frame)

        assertFalse(reanchoring.compute(frame, MapAlignment(), Double.NaN, 0.0, 0.0))

        assertSame(frame, reanchoring.newMapFrame)
        assertArrayEquals(DoubleArray(3), reanchoring.translation, 0.0)
    }

    @Test
    fun compute_allocatesNothing() {
        // the coverage agent instruments the code and allocates on its own
        Assume.assumeTrue(
            "coverage agent present",
            System.getProperty("jacoco-agent.destfile") == null &&
                    ManagementFactory.getRuntimeMXBean().inputArguments
                        .none { it.contains("jacoco") }
        )
        val frame = libraryFrame(45.0, 2.0)
        val reanchoring = Reanchoring(frame)
        val alignment = MapAlignment()
        val run = {
            var current = reanchoring.newMapFrame
            for (i in 0 until 1_000) {
                reanchoring.compute(current, alignment, 900.0, 200.0, -1.0)
                current = reanchoring.newMapFrame
                reanchoring.converter(current)
            }
        }
        repeat(5) { run() }

        assertEquals(0L, minAllocatedBytes { run() })
    }

    /** Runs [block] at latitudes 0, 45 and 80 and across longitude 180°. */
    private fun forEachCase(block: (MapFrame, MapAlignment, DoubleArray) -> Unit) {
        val origins = listOf(
            0.0 to 10.0,
            45.0 to -3.0,
            80.0 to 100.0,
            45.0 to 179.995,
            -45.0 to -179.995
        )
        for ((latitude, longitude) in origins) {
            for (alignment in listOf(
                MapAlignment().set(0.0, 0.0, 0.0, Math.PI / 2.0),
                MapAlignment().set(15.0, -20.0, 3.0, -2.5)
            )) {
                for (device in listOf(
                    doubleArrayOf(1200.0, 0.0, -2.0),
                    doubleArrayOf(-800.0, 900.0, 5.0),
                    doubleArrayOf(0.0, -1500.0, 0.0)
                )) {
                    block(libraryFrame(latitude, longitude), alignment, device)
                }
            }
        }
    }

    /** ECEF position of a point of the local frame of a map. */
    private fun ecef(
        converter: GeodeticMapConverter,
        frame: MapFrame,
        alignment: MapAlignment,
        local: DoubleArray
    ): DoubleArray {
        val map = DoubleArray(3)
        frame.localNedToMap(local[0], local[1], local[2], alignment, map)
        val result = ECEFPosition()
        converter.mapToEcef(map[0], map[1], map[2], result)
        return doubleArrayOf(result.x, result.y, result.z)
    }

    /** ECEF components of a vector of the local frame of a map. */
    private fun ecefVector(
        converter: GeodeticMapConverter,
        frame: MapFrame,
        alignment: MapAlignment,
        local: DoubleArray
    ): DoubleArray {
        val map = DoubleArray(3)
        frame.localNedToMapVector(local[0], local[1], local[2], alignment, map)
        val result = DoubleArray(3)
        converter.mapToEcefVelocity(map[0], map[1], map[2], result)
        return result
    }

    /** `C v + t`, or `C v` for a vector. */
    private fun transform(
        reanchoring: Reanchoring,
        value: DoubleArray,
        isPoint: Boolean
    ): DoubleArray {
        val c = reanchoring.rotation
        return DoubleArray(3) { i ->
            c[3 * i] * value[0] + c[3 * i + 1] * value[1] + c[3 * i + 2] * value[2] +
                    if (isPoint) reanchoring.translation[i] else 0.0
        }
    }

    /** Builds a library map at the given origin, in degrees. */
    private fun libraryFrame(latitudeDegrees: Double, longitudeDegrees: Double) =
        MapFrame.libraryCreated(
            MapGeoReference.eastNorth(
                Math.toRadians(latitudeDegrees),
                Math.toRadians(longitudeDegrees),
                120.0
            )
        )

    private companion object {
        /** Tolerance of positions, in meters. */
        const val TOLERANCE = 1e-6

        /** Tolerance of the horizontal position of the device after a move, in meters. */
        const val HORIZONTAL_TOLERANCE = 1e-5

        /** Mean radius of the Earth, in meters. */
        const val EARTH_RADIUS = 6_371_000.0
    }
}
