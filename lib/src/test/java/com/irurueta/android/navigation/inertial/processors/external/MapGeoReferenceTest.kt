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

import com.irurueta.navigation.frames.NEDPosition
import org.junit.Assert.assertEquals
import org.junit.Assert.assertSame
import org.junit.Assert.assertThrows
import org.junit.Assume
import org.junit.Test
import java.lang.management.ManagementFactory

class MapGeoReferenceTest {

    @Test
    fun constructor_storesValues() {
        val geo = MapGeoReference(0.7, -0.1, 12.0, 0.3)
        assertEquals(0.7, geo.latitudeRadians, 0.0)
        assertEquals(-0.1, geo.longitudeRadians, 0.0)
        assertEquals(12.0, geo.heightMeters, 0.0)
        assertEquals(0.3, geo.northAngleRad, 0.0)
        assertEquals(0.3, geo.trueNorthYawRad, 0.0)
        assertEquals(Math.toDegrees(0.7), geo.latitudeDegrees, 1e-12)
        assertEquals(Math.toDegrees(-0.1), geo.longitudeDegrees, 1e-12)
    }

    @Test
    fun constructor_defaults() {
        val geo = MapGeoReference(0.0, 0.0)
        assertEquals(0.0, geo.heightMeters, 0.0)
        assertEquals(0.0, geo.northAngleRad, 0.0)
    }

    @Test
    fun fromDegrees_convertsAngles() {
        val geo = MapGeoReference.fromDegrees(45.0, -90.0, 5.0, 90.0)
        assertEquals(Math.PI / 4.0, geo.latitudeRadians, 1e-12)
        assertEquals(-Math.PI / 2.0, geo.longitudeRadians, 1e-12)
        assertEquals(5.0, geo.heightMeters, 0.0)
        assertEquals(Math.PI / 2.0, geo.northAngleRad, 1e-12)
    }

    @Test
    fun eastNorth_primitives_xAxisPointsEast() {
        val geo = MapGeoReference.eastNorth(0.7, -0.1, 12.0)
        assertEquals(0.7, geo.latitudeRadians, 0.0)
        assertEquals(-0.1, geo.longitudeRadians, 0.0)
        assertEquals(12.0, geo.heightMeters, 0.0)
        assertEquals(Math.PI / 2.0, geo.northAngleRad, 0.0)
        assertEquals(Math.PI / 2.0, geo.trueNorthYawRad, 0.0)
    }

    @Test
    fun eastNorth_defaultHeight_isZero() {
        val geo = MapGeoReference.eastNorth(0.7, -0.1)
        assertEquals(0.0, geo.heightMeters, 0.0)
        assertEquals(Math.PI / 2.0, geo.northAngleRad, 0.0)
    }

    @Test
    fun eastNorth_position_xAxisPointsEast() {
        val geo = MapGeoReference.eastNorth(NEDPosition(0.7, -0.1, 12.0))
        assertEquals(0.7, geo.latitudeRadians, 0.0)
        assertEquals(-0.1, geo.longitudeRadians, 0.0)
        assertEquals(12.0, geo.heightMeters, 0.0)
        assertEquals(Math.PI / 2.0, geo.northAngleRad, 0.0)
    }

    @Test
    fun eastNorth_matchesFromDegreesWithBearing90() {
        val geo = MapGeoReference.eastNorth(Math.toRadians(45.0), Math.toRadians(-90.0), 5.0)
        val degrees = MapGeoReference.fromDegrees(45.0, -90.0, 5.0, 90.0)
        assertEquals(degrees.latitudeRadians, geo.latitudeRadians, 0.0)
        assertEquals(degrees.longitudeRadians, geo.longitudeRadians, 0.0)
        assertEquals(degrees.heightMeters, geo.heightMeters, 0.0)
        assertEquals(degrees.northAngleRad, geo.northAngleRad, 1e-15)
    }

    @Test
    fun eastNorth_invalid_throws() {
        assertThrows(IllegalArgumentException::class.java) { MapGeoReference.eastNorth(2.0, 0.0) }
        assertThrows(IllegalArgumentException::class.java) {
            MapGeoReference.eastNorth(0.0, Double.NaN)
        }
        assertThrows(IllegalArgumentException::class.java) {
            MapGeoReference.eastNorth(NEDPosition(0.0, 0.0, Double.NaN))
        }
    }

    @Test
    fun trueNorthAlignment_setsTheOriginAndTheTrueNorthYaw() {
        val geo = MapGeoReference(0.7, -0.1, 12.0, 0.3)
        val alignment = MapAlignment().set(1.0, 2.0, 3.0, 4.0)

        val result = geo.trueNorthAlignment(alignment)

        assertSame(alignment, result)
        assertEquals(0.0, alignment.x, 0.0)
        assertEquals(0.0, alignment.y, 0.0)
        assertEquals(0.0, alignment.height, 0.0)
        assertEquals(geo.trueNorthYawRad, alignment.yawRad, 0.0)
    }

    @Test
    fun update_movesTheOriginAndKeepsTheNorthAngle() {
        val geo = MapGeoReference(0.7, -0.1, 12.0, 0.3)

        geo.update(-0.2, 1.5, -7.0)

        assertEquals(-0.2, geo.latitudeRadians, 0.0)
        assertEquals(1.5, geo.longitudeRadians, 0.0)
        assertEquals(-7.0, geo.heightMeters, 0.0)
        assertEquals(0.3, geo.northAngleRad, 0.0)
    }

    @Test
    fun update_invalid_throwsAndChangesNothing() {
        val geo = MapGeoReference(0.7, -0.1, 12.0, 0.3)
        val calls = listOf<() -> Unit>(
            { geo.update(2.0, 0.0, 0.0) },
            { geo.update(Double.NaN, 0.0, 0.0) },
            { geo.update(0.0, Double.POSITIVE_INFINITY, 0.0) },
            { geo.update(0.0, 0.0, Double.NaN) }
        )
        for (call in calls) {
            assertThrows(IllegalArgumentException::class.java) { call() }
        }

        assertEquals(0.7, geo.latitudeRadians, 0.0)
        assertEquals(-0.1, geo.longitudeRadians, 0.0)
        assertEquals(12.0, geo.heightMeters, 0.0)
    }

    @Test
    fun update_allocatesNothing() {
        assumeNoCoverageAgent()
        val geo = MapGeoReference(0.7, -0.1, 12.0, 0.3)
        val run = {
            for (i in 0 until 10_000) {
                geo.update(0.7 + i * 1e-8, -0.1, 12.0)
            }
        }
        repeat(5) { run() }

        assertEquals(0L, minAllocatedBytes { run() })
        assertEquals(0.7 + 9_999 * 1e-8, geo.latitudeRadians, 0.0)
    }

    @Test
    fun constructor_invalid_throws() {
        assertThrows(IllegalArgumentException::class.java) { MapGeoReference(2.0, 0.0) }
        assertThrows(IllegalArgumentException::class.java) { MapGeoReference(Double.NaN, 0.0) }
        assertThrows(IllegalArgumentException::class.java) { MapGeoReference(0.0, Double.NaN) }
        assertThrows(IllegalArgumentException::class.java) { MapGeoReference(0.0, 0.0, Double.NaN) }
        assertThrows(IllegalArgumentException::class.java) {
            MapGeoReference(0.0, 0.0, 0.0, Double.POSITIVE_INFINITY)
        }
    }

    /**
     * Skips a test that measures allocations when the coverage agent, which allocates on its
     * own, is present.
     */
    private fun assumeNoCoverageAgent() {
        Assume.assumeTrue(
            "coverage agent present",
            System.getProperty("jacoco-agent.destfile") == null &&
                    ManagementFactory.getRuntimeMXBean().inputArguments
                        .none { it.contains("jacoco") }
        )
    }
}
