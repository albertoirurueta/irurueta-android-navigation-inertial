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

package com.irurueta.android.navigation.inertial.simulation.scenarios

import com.irurueta.android.navigation.inertial.processors.external.GeodeticMapConverter
import com.irurueta.android.navigation.inertial.simulation.FloorPlans
import com.irurueta.android.navigation.inertial.simulation.WalkingTrajectory
import com.irurueta.navigation.frames.ECEFPosition
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI
import kotlin.math.cos
import kotlin.math.sin
import com.irurueta.android.navigation.inertial.processors.external.MapFrame as ProcessorMapFrame

/**
 * Tests of the geometry of [IndoorOutdoorWalk]: the two walks, the walls, the door and the
 * geo-reference of the map.
 */
class IndoorOutdoorWalkTest {

    @Test
    fun trajectory_startsAndEndsAtTheSamePointWithTheExpectedLength() {
        val trajectory = IndoorOutdoorWalk.trajectory()

        assertPosition(trajectory, 0.0, 10.0, 2.0)
        assertPosition(trajectory, trajectory.durationSeconds, 10.0, 2.0)
        assertEquals(2.0 * (30.0 + 4.0 * PI) + 148.0 + 6.0 * PI, trajectory.pathLengthMeters, 1e-9)
        assertEquals(180.99, trajectory.durationSeconds, DURATION_TOLERANCE)
    }

    @Test
    fun trajectory_leavesAndEntersTheBuildingOnce() {
        val trajectory = IndoorOutdoorWalk.trajectory()
        val changes = ArrayList<Double>()
        var indoors = true
        forEachPosition(trajectory) { t, position ->
            if (IndoorOutdoorWalk.isIndoors(position) != indoors) {
                indoors = !indoors
                changes.add(t)
                // the walls are only crossed at the door
                assertTrue("t=$t", IndoorOutdoorWalk.doorDistance(position) < CROSSING_TOLERANCE)
            }
        }

        assertEquals(2, changes.size)
        assertEquals(31.0, changes[0], TRANSITION_TOLERANCE)
        assertEquals(150.0, changes[1], TRANSITION_TOLERANCE)
        assertTrue(indoors)
    }

    @Test
    fun trajectory_staysInsideTheWallsIndoorsAndOutsideInTheLoop() {
        val trajectory = IndoorOutdoorWalk.trajectory()
        forEachPosition(trajectory) { t, position ->
            val distance = trajectory.distanceWalkedAt(t)
            val indoorLength = 30.0 + 4.0 * PI
            val outdoors = distance > indoorLength + CROSSING_TOLERANCE &&
                distance < trajectory.pathLengthMeters - indoorLength - CROSSING_TOLERANCE
            val indoors = distance < indoorLength - CROSSING_TOLERANCE ||
                distance > trajectory.pathLengthMeters - indoorLength + CROSSING_TOLERANCE
            if (outdoors) {
                assertTrue("t=$t", position[0] > FloorPlans.OFFICE_WIDTH_METERS)
                assertFalse("t=$t", IndoorOutdoorWalk.isIndoors(position))
            } else if (indoors) {
                assertTrue("t=$t", position[0] > 0.0 && position[0] < 20.0)
                assertTrue("t=$t", position[1] > 0.0 && position[1] < 15.0)
            }
        }
    }

    @Test
    fun outdoorTrajectory_isNeverIndoorsNorNearTheDoor() {
        val trajectory = IndoorOutdoorWalk.outdoorTrajectory()
        var minimumDistance = Double.MAX_VALUE
        forEachPosition(trajectory) { t, position ->
            assertFalse("t=$t", IndoorOutdoorWalk.isIndoors(position))
            minimumDistance = minOf(minimumDistance, IndoorOutdoorWalk.doorDistance(position))
        }

        assertTrue(minimumDistance > 10.0)
        assertPosition(trajectory, 0.0, 35.0, -5.0)
        assertPosition(trajectory, trajectory.durationSeconds, 35.0, -5.0)
        assertEquals(2.0 * (2.0 * 36.0 + 2.0 * 16.0 + 4.0 * PI), trajectory.pathLengthMeters, 1e-9)
        assertEquals(167.52, trajectory.durationSeconds, DURATION_TOLERANCE)
    }

    @Test
    fun isIndoors_includesTheWalls() {
        assertTrue(IndoorOutdoorWalk.isIndoors(doubleArrayOf(20.0, 6.0, 1.2)))
        assertTrue(IndoorOutdoorWalk.isIndoors(doubleArrayOf(0.0, 15.0)))
        assertFalse(IndoorOutdoorWalk.isIndoors(doubleArrayOf(20.001, 6.0)))
        assertFalse(IndoorOutdoorWalk.isIndoors(doubleArrayOf(-0.001, 6.0)))
        assertFalse(IndoorOutdoorWalk.isIndoors(doubleArrayOf(10.0, -0.001)))
        assertFalse(IndoorOutdoorWalk.isIndoors(doubleArrayOf(10.0, 15.001)))
        assertThrows(IllegalArgumentException::class.java) {
            IndoorOutdoorWalk.isIndoors(doubleArrayOf(1.0))
        }
    }

    @Test
    fun doorDistance_isHorizontal() {
        assertEquals(0.0, IndoorOutdoorWalk.doorDistance(doubleArrayOf(20.0, 6.0, 1.2)), 0.0)
        assertEquals(5.0, IndoorOutdoorWalk.doorDistance(doubleArrayOf(23.0, 10.0)), 1e-12)
        assertThrows(IllegalArgumentException::class.java) {
            IndoorOutdoorWalk.doorDistance(doubleArrayOf(1.0))
        }
    }

    @Test
    fun geoReference_mapXPointsEast() {
        val geoReference = IndoorOutdoorWalk.geoReference()
        assertEquals(PI / 2.0, geoReference.trueNorthYawRad, 0.0)
        val converter = GeodeticMapConverter(ProcessorMapFrame(geoReference = geoReference))
        val origin = ECEFPosition()
        val point = ECEFPosition()

        converter.mapToEcef(0.0, 0.0, 0.0, origin)
        converter.mapToEcef(10.0, 0.0, 0.0, point)

        // east, north and up of the difference at the origin
        val dx = point.x - origin.x
        val dy = point.y - origin.y
        val dz = point.z - origin.z
        val latitude = geoReference.latitudeRadians
        val longitude = geoReference.longitudeRadians
        val east = -sin(longitude) * dx + cos(longitude) * dy
        val north = -sin(latitude) * (cos(longitude) * dx + sin(longitude) * dy) +
            cos(latitude) * dz
        val up = cos(latitude) * (cos(longitude) * dx + sin(longitude) * dy) + sin(latitude) * dz
        assertEquals(10.0, east, MILLIMETER)
        assertEquals(0.0, north, MILLIMETER)
        assertEquals(0.0, up, MILLIMETER)
    }

    /**
     * Asserts the horizontal ENU position of a trajectory at an instant, within [END_TOLERANCE].
     */
    private fun assertPosition(trajectory: WalkingTrajectory, t: Double, x: Double, y: Double) {
        val position = trajectory.truthAt(t).positionEnu
        assertEquals(x, position[0], END_TOLERANCE)
        assertEquals(y, position[1], END_TOLERANCE)
    }

    /**
     * Calls [action] with the time and the map position of a trajectory every [TIME_STEP] seconds.
     */
    private fun forEachPosition(
        trajectory: WalkingTrajectory,
        action: (Double, DoubleArray) -> Unit
    ) {
        val office = FloorPlans.office().frame
        var i = 0
        while (i * TIME_STEP <= trajectory.durationSeconds) {
            val t = i * TIME_STEP
            action(t, office.enuToMap(trajectory.truthAt(t).positionEnu))
            i++
        }
    }

    private companion object {
        /** Step, in seconds, at which the trajectories are sampled. */
        const val TIME_STEP = 0.01
        /** Tolerance of the end points, in meters: the gait moves 1 cm along the track. */
        const val END_TOLERANCE = 0.011
        /** Tolerance of the durations, in seconds. */
        const val DURATION_TOLERANCE = 0.02
        /** Tolerance of the times of leaving and entering the building, in seconds. */
        const val TRANSITION_TOLERANCE = 0.5
        /** Tolerance of the point where the walls are crossed, in meters. */
        const val CROSSING_TOLERANCE = 0.05
        /** One millimeter, in meters. */
        const val MILLIMETER = 1e-3
    }
}
