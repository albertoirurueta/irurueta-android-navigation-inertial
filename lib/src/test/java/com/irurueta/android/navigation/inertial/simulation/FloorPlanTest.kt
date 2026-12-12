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

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotSame
import org.junit.Assert.assertSame
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

class FloorPlanTest {

    @Test
    fun mapFrame_defaults_areIdentityOnGroundFloor() {
        val origin = doubleArrayOf(0.0, 0.0, 0.0)
        val frame = MapFrame(origin)

        assertSame(origin, frame.originEnu)
        assertEquals(0.0, frame.xAxisYawRad, 0.0)
        assertFalse(frame.yDown)
        assertEquals(0.0, frame.floorHeightMeters, 0.0)
        assertEquals(0, frame.floor)

        val p = doubleArrayOf(1.5, -2.5, 3.5)
        assertArrayEquals(p, frame.enuToMap(p), 0.0)
        assertArrayEquals(p, frame.mapToEnu(p), 0.0)
        assertNotSame(p, frame.enuToMap(p))
        assertNotSame(p, frame.mapToEnu(p))
    }

    @Test
    fun enuToMap_translatedFrame_matchesHandComputedPoint() {
        // d = (12, 23, 9.5) - (10, 20, 5) = (2, 3, 4.5); the floor is 3 m above the origin.
        val frame = MapFrame(doubleArrayOf(10.0, 20.0, 5.0), floorHeightMeters = 3.0, floor = 1)
        val enu = doubleArrayOf(12.0, 23.0, 9.5)
        val map = doubleArrayOf(2.0, 3.0, 1.5)

        assertEquals(1, frame.floor)
        assertArrayEquals(map, frame.enuToMap(enu), TOLERANCE)
        assertArrayEquals(enu, frame.mapToEnu(map), TOLERANCE)
    }

    @Test
    fun enuToMap_rotatedFrame_matchesHandComputedPoint() {
        // The map x axis points north and the y axis west: (e, n) = (1, 2) is x = 2, y = -1.
        val frame = MapFrame(doubleArrayOf(0.0, 0.0, 0.0), xAxisYawRad = PI / 2.0)
        val enu = doubleArrayOf(1.0, 2.0, 0.5)
        val map = doubleArrayOf(2.0, -1.0, 0.5)

        assertArrayEquals(map, frame.enuToMap(enu), TOLERANCE)
        assertArrayEquals(enu, frame.mapToEnu(map), TOLERANCE)
    }

    @Test
    fun enuToMap_yDownFrame_matchesHandComputedPoint() {
        // The map x axis points east and the y axis south; the height is not flipped.
        val frame = MapFrame(doubleArrayOf(0.0, 0.0, 0.0), yDown = true)
        val enu = doubleArrayOf(1.0, 2.0, 0.5)
        val map = doubleArrayOf(1.0, -2.0, 0.5)

        assertTrue(frame.yDown)
        assertArrayEquals(map, frame.enuToMap(enu), TOLERANCE)
        assertArrayEquals(enu, frame.mapToEnu(map), TOLERANCE)
    }

    @Test
    fun enuToMap_rotatedYDownFrame_matchesHandComputedPoint() {
        // The map x axis points north and the y axis east (to the right of x).
        val frame = MapFrame(doubleArrayOf(0.0, 0.0, 0.0), xAxisYawRad = PI / 2.0, yDown = true)
        val enu = doubleArrayOf(1.0, 2.0, 0.5)
        val map = doubleArrayOf(2.0, 1.0, 0.5)

        assertArrayEquals(map, frame.enuToMap(enu), TOLERANCE)
        assertArrayEquals(enu, frame.mapToEnu(map), TOLERANCE)
    }

    @Test
    fun mapToEnu_ofEnuToMap_isIdentity() {
        for (frame in frames()) {
            for (p in points()) {
                assertArrayEquals(p, frame.mapToEnu(frame.enuToMap(p)), TOLERANCE)
                assertArrayEquals(p, frame.enuToMap(frame.mapToEnu(p)), TOLERANCE)
            }
        }
    }

    @Test
    fun enuToMap_preservesDistances() {
        val points = points()
        for (frame in frames()) {
            for (i in points.indices) {
                for (j in i + 1 until points.size) {
                    val expected = distance(points[i], points[j])
                    assertEquals(
                        expected,
                        distance(frame.enuToMap(points[i]), frame.enuToMap(points[j])),
                        TOLERANCE
                    )
                    assertEquals(
                        expected,
                        distance(frame.mapToEnu(points[i]), frame.mapToEnu(points[j])),
                        TOLERANCE
                    )
                }
            }
        }
    }

    @Test
    fun enuHeadingToMap_changesSignWithYDown() {
        val origin = doubleArrayOf(0.0, 0.0, 0.0)
        val yUp = MapFrame(origin, xAxisYawRad = 0.3)
        val yDown = MapFrame(origin, xAxisYawRad = 0.3, yDown = true)

        assertEquals(0.7, yUp.enuHeadingToMap(1.0), TOLERANCE)
        assertEquals(-0.7, yDown.enuHeadingToMap(1.0), TOLERANCE)
        for (heading in doubleArrayOf(-2.0, -0.5, 0.0, 0.3, 1.2, 2.9)) {
            assertEquals(
                -yUp.enuHeadingToMap(heading),
                yDown.enuHeadingToMap(heading),
                TOLERANCE
            )
        }
    }

    @Test
    fun enuHeadingToMap_isWrapped() {
        val frame = MapFrame(doubleArrayOf(0.0, 0.0, 0.0), xAxisYawRad = -1.0)

        // 3 - (-1) = 4 rad, which wraps to 4 - 2π.
        assertEquals(4.0 - 2.0 * PI, frame.enuHeadingToMap(3.0), TOLERANCE)
        assertEquals(1.0, frame.enuHeadingToMap(4.0 * PI), TOLERANCE)
    }

    @Test
    fun enuHeadingToMap_matchesDirectionOfConvertedPositions() {
        // Walking 1 m along the ENU heading moves (cos θ_map, sin θ_map) in the map.
        val start = doubleArrayOf(3.0, -1.0, 1.2)
        for (frame in frames()) {
            for (heading in doubleArrayOf(-2.5, -0.4, 0.0, 0.9, 2.2)) {
                val end = doubleArrayOf(start[0] + cos(heading), start[1] + sin(heading), start[2])
                val startMap = frame.enuToMap(start)
                val endMap = frame.enuToMap(end)
                val mapHeading = frame.enuHeadingToMap(heading)

                assertEquals(cos(mapHeading), endMap[0] - startMap[0], TOLERANCE)
                assertEquals(sin(mapHeading), endMap[1] - startMap[1], TOLERANCE)
            }
        }
    }

    @Test
    fun mapFrame_invalidArguments_throw() {
        val origin = doubleArrayOf(0.0, 0.0, 0.0)

        assertThrows(IllegalArgumentException::class.java) { MapFrame(doubleArrayOf(0.0, 0.0)) }
        assertThrows(IllegalArgumentException::class.java) {
            MapFrame(doubleArrayOf(0.0, Double.NaN, 0.0))
        }
        assertThrows(IllegalArgumentException::class.java) {
            MapFrame(origin, xAxisYawRad = Double.NaN)
        }
        assertThrows(IllegalArgumentException::class.java) {
            MapFrame(origin, floorHeightMeters = Double.POSITIVE_INFINITY)
        }

        val frame = MapFrame(origin)
        assertThrows(IllegalArgumentException::class.java) { frame.enuToMap(DoubleArray(2)) }
        assertThrows(IllegalArgumentException::class.java) { frame.mapToEnu(DoubleArray(4)) }
    }

    @Test
    fun accessPoint_keepsItsValues() {
        val position = doubleArrayOf(1.0, 2.0, 2.5)
        val exact = AccessPoint("aa:bb:cc:dd:ee:ff", position)
        val surveyed = AccessPoint("ap", position, positionStdMeters = 0.1)

        assertEquals("aa:bb:cc:dd:ee:ff", exact.id)
        assertSame(position, exact.positionMap)
        assertEquals(0.0, exact.positionStdMeters, 0.0)
        assertEquals(0.1, surveyed.positionStdMeters, 0.0)
    }

    @Test
    fun accessPoint_invalidArguments_throw() {
        val position = doubleArrayOf(1.0, 2.0, 2.5)

        assertThrows(IllegalArgumentException::class.java) { AccessPoint("", position) }
        assertThrows(IllegalArgumentException::class.java) { AccessPoint("  ", position) }
        assertThrows(IllegalArgumentException::class.java) { AccessPoint("ap,1", position) }
        assertThrows(IllegalArgumentException::class.java) { AccessPoint("ap", DoubleArray(2)) }
        assertThrows(IllegalArgumentException::class.java) {
            AccessPoint("ap", doubleArrayOf(1.0, 2.0, Double.NaN))
        }
        assertThrows(IllegalArgumentException::class.java) {
            AccessPoint("ap", position, positionStdMeters = -0.1)
        }
        assertThrows(IllegalArgumentException::class.java) {
            AccessPoint("ap", position, positionStdMeters = Double.NaN)
        }
    }

    @Test
    fun floorPlan_keepsItsValues() {
        val frame = MapFrame(doubleArrayOf(0.0, 0.0, 0.0))
        val accessPoints = listOf(
            AccessPoint("a", doubleArrayOf(0.0, 0.0, 2.0)),
            AccessPoint("b", doubleArrayOf(5.0, 0.0, 2.0))
        )
        val plan = FloorPlan(frame, accessPoints)

        assertSame(frame, plan.frame)
        assertEquals(accessPoints, plan.accessPoints)
        assertTrue(FloorPlan(frame, emptyList()).accessPoints.isEmpty())
    }

    @Test
    fun floorPlan_duplicatedIds_throw() {
        val frame = MapFrame(doubleArrayOf(0.0, 0.0, 0.0))
        val accessPoints = listOf(
            AccessPoint("a", doubleArrayOf(0.0, 0.0, 2.0)),
            AccessPoint("b", doubleArrayOf(5.0, 0.0, 2.0)),
            AccessPoint("a", doubleArrayOf(5.0, 5.0, 2.0))
        )

        assertThrows(IllegalArgumentException::class.java) { FloorPlan(frame, accessPoints) }
    }

    @Test
    fun office_hasAccessPointsInsideAtCeilingHeight() {
        val plan = FloorPlans.office()

        assertEquals(20.0, FloorPlans.OFFICE_WIDTH_METERS, 0.0)
        assertEquals(15.0, FloorPlans.OFFICE_DEPTH_METERS, 0.0)
        assertTrue(plan.accessPoints.size in 3..8)
        assertEquals(5, plan.accessPoints.size)
        assertEquals(plan.accessPoints.size, plan.accessPoints.map { it.id }.toSet().size)
        for (accessPoint in plan.accessPoints) {
            val position = accessPoint.positionMap
            assertTrue(position[0] in 0.0..FloorPlans.OFFICE_WIDTH_METERS)
            assertTrue(position[1] in 0.0..FloorPlans.OFFICE_DEPTH_METERS)
            assertTrue(position[2] in 2.0..3.0)
            assertEquals(0.0, accessPoint.positionStdMeters, 0.0)
            // The office frame coincides with ENU.
            assertArrayEquals(position, plan.frame.mapToEnu(position), 0.0)
        }
        // Not all at the same height, so that a 3D solve is possible.
        assertTrue(plan.accessPoints.map { it.positionMap[2] }.toSet().size > 1)
    }

    @Test
    fun office_returnsNewInstances() {
        assertNotSame(FloorPlans.office(), FloorPlans.office())
        assertNotSame(
            FloorPlans.office().accessPoints[0].positionMap,
            FloorPlans.office().accessPoints[0].positionMap
        )
    }

    /** Frames that cover a translation, a rotation, `yDown` and all of them together. */
    private fun frames(): List<MapFrame> = listOf(
        MapFrame(doubleArrayOf(10.0, 20.0, 5.0), floorHeightMeters = 3.0),
        MapFrame(doubleArrayOf(0.0, 0.0, 0.0), xAxisYawRad = 0.7),
        MapFrame(doubleArrayOf(0.0, 0.0, 0.0), yDown = true),
        MapFrame(
            doubleArrayOf(-4.0, 7.5, 1.0),
            xAxisYawRad = -2.1,
            yDown = true,
            floorHeightMeters = 3.2,
            floor = 1
        )
    )

    /** Arbitrary positions, valid in either frame. */
    private fun points(): List<DoubleArray> = listOf(
        doubleArrayOf(0.0, 0.0, 0.0),
        doubleArrayOf(1.0, 2.0, 0.5),
        doubleArrayOf(-3.5, 8.25, 1.2),
        doubleArrayOf(12.0, -6.0, -2.0)
    )

    /** Euclidean distance between two positions. */
    private fun distance(a: DoubleArray, b: DoubleArray): Double {
        val dx = a[0] - b[0]
        val dy = a[1] - b[1]
        val dz = a[2] - b[2]
        return sqrt(dx * dx + dy * dy + dz * dz)
    }

    private companion object {
        /** Absolute tolerance of the comparisons, in meters or radians. */
        const val TOLERANCE = 1e-12
    }
}
