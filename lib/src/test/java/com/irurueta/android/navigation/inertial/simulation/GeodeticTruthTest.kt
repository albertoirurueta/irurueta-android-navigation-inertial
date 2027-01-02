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
package com.irurueta.android.navigation.inertial.simulation

import com.irurueta.navigation.frames.CoordinateTransformation
import com.irurueta.navigation.frames.ECEFPosition
import com.irurueta.navigation.frames.NEDPosition
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.hypot
import kotlin.math.pow
import kotlin.math.sin
import kotlin.math.sqrt

/** Tests of [GeodeticTruth]. */
class GeodeticTruthTest {

    @Test
    fun geodeticAt_straightWalk_coversItsDistanceAtAConstantAzimuth() {
        for (latitude in listOf(0.0, 45.0, 80.0)) {
            val truth = truth(45.0, latitude)
            val trajectory = truth.trajectory
            var distance = 0.0
            val previous = ECEFPosition()
            val current = ECEFPosition()
            val geodetic = NEDPosition()
            truth.ecefAt(0.0, previous)
            var t = 0.0
            while (t < trajectory.durationSeconds) {
                val next = minOf(t + CHECK_STEP_SECONDS, trajectory.durationSeconds)
                truth.geodeticAt((t + next) / 2.0, geodetic)
                truth.ecefAt(next, current)
                // north and east of the chord along the local axes of its middle
                val toNed = CoordinateTransformation.ecefToNedMatrix(
                    geodetic.latitude, geodetic.longitude
                )
                val chord = doubleArrayOf(
                    current.x - previous.x, current.y - previous.y, current.z - previous.z
                )
                val ned = DoubleArray(3) { row ->
                    (0 until 3).sumOf { toNed.getElementAt(row, it) * chord[it] }
                }
                distance += hypot(ned[0], ned[1])
                assertEquals(
                    "latitude $latitude, t $t",
                    45.0,
                    Math.toDegrees(atan2(ned[1], ned[0])),
                    AZIMUTH_TOLERANCE_DEGREES
                )
                current.copyTo(previous)
                t = next
            }

            val end = trajectory.truthAt(trajectory.durationSeconds).positionEnu
            assertEquals(LENGTH, hypot(end[0], end[1]), 0.02)
            assertEquals(hypot(end[0], end[1]), distance, DISTANCE_TOLERANCE)
        }
    }

    @Test
    fun geodeticAt_alongTheMeridian_changesLatitudeByTheMeridianArc() {
        val truth = truth(0.0, 45.0)
        val end = truth.geodeticAt(truth.trajectory.durationSeconds, NEDPosition())
        val north = truth.trajectory.truthAt(truth.trajectory.durationSeconds).positionEnu[1]

        val middle = (truth.originLatitudeRadians + end.latitude) / 2.0
        val radius = RADIUS * (1.0 - E2) / (1.0 - E2 * sin(middle).pow(2)).pow(1.5)
        assertEquals(
            north / (radius + end.height), end.latitude - truth.originLatitudeRadians, 1e-10
        )
        assertEquals(truth.originLongitudeRadians, end.longitude, 1e-12)
    }

    @Test
    fun geodeticAt_towardsEast_keepsItsLatitude() {
        val truth = truth(90.0, 45.0)
        val end = truth.geodeticAt(truth.trajectory.durationSeconds, NEDPosition())
        val east = truth.trajectory.truthAt(truth.trajectory.durationSeconds).positionEnu[0]

        val latitude = truth.originLatitudeRadians
        val radius = RADIUS / sqrt(1.0 - E2 * sin(latitude).pow(2))
        assertEquals(latitude, end.latitude, 1e-12)
        assertEquals(
            east / ((radius + end.height) * cos(latitude)),
            end.longitude - truth.originLongitudeRadians,
            1e-10
        )
    }

    @Test
    fun geodeticAt_anyInstant_hasTheHeightOfTheTrajectoryAndFollowsIt() {
        val truth = truth(45.0, 45.0)
        val result = NEDPosition()
        val previous = NEDPosition()
        for (t in listOf(0.0, 0.3, 100.5, 2000.25, truth.trajectory.durationSeconds)) {
            truth.geodeticAt(t, result)
            val up = truth.trajectory.truthAt(t).positionEnu[2]
            assertEquals(HEIGHT + up, result.height, 0.0)
        }
        // no jump at the border of a step of the integration
        truth.geodeticAt(100.0 - 1e-6, previous)
        truth.geodeticAt(100.0, result)
        assertTrue(abs(result.latitude - previous.latitude) < 1e-11)
        assertTrue(abs(result.longitude - previous.longitude) < 1e-11)
        // beyond the ends the time is clamped
        truth.geodeticAt(-1.0, result)
        assertEquals(truth.originLatitudeRadians, result.latitude, 1e-12)
        assertEquals(truth.originLongitudeRadians, result.longitude, 1e-12)
    }

    @Test
    fun geodeticAt_acrossTheAntimeridian_wrapsTheLongitude() {
        val truth = GeodeticTruth(
            walk(90.0), Math.toRadians(45.0), PI - 1e-5, HEIGHT
        )

        val end = truth.geodeticAt(truth.trajectory.durationSeconds, NEDPosition())

        assertTrue(end.longitude in -PI..-3.0)
    }

    @Test
    fun ecefAt_farFromTheStart_isBelowTheTangentPlaneOfTheStart() {
        val truth = truth(45.0, 45.0)
        val start = ECEFPosition()
        val end = ECEFPosition()
        truth.ecefAt(0.0, start)
        truth.ecefAt(truth.trajectory.durationSeconds, end)
        val toNed = CoordinateTransformation.ecefToNedMatrix(
            truth.originLatitudeRadians, truth.originLongitudeRadians
        )
        val chord = doubleArrayOf(end.x - start.x, end.y - start.y, end.z - start.z)
        val down = (0 until 3).sumOf { toNed.getElementAt(2, it) * chord[it] }

        // d² / 2R with d = 5 km
        assertEquals(LENGTH * LENGTH / (2.0 * RADIUS), down, 0.1)
    }

    @Test
    fun velocityEcefAt_isTheDerivativeOfTheEcefPosition() {
        val truth = truth(45.0, 45.0)
        val before = ECEFPosition()
        val after = ECEFPosition()
        val t = 1000.0
        truth.ecefAt(t - 1e-2, before)
        truth.ecefAt(t + 1e-2, after)

        val velocity = truth.velocityEcefAt(t)
        val ned = truth.velocityNedAt(t)

        assertEquals((after.x - before.x) / 2e-2, velocity[0], 1e-3)
        assertEquals((after.y - before.y) / 2e-2, velocity[1], 1e-3)
        assertEquals((after.z - before.z) / 2e-2, velocity[2], 1e-3)
        assertEquals(1.4, hypot(ned[0], ned[1]), 0.2)
        assertEquals(45.0, Math.toDegrees(atan2(ned[1], ned[0])), 1e-9)
    }

    /** Straight walk of [LENGTH] meters at an azimuth, clockwise from north. */
    private fun walk(azimuthDegrees: Double) = WalkingTrajectory(
        listOf(WalkSegment.Straight(LENGTH)),
        WalkingParameters(startHeadingRad = PI / 2.0 - Math.toRadians(azimuthDegrees))
    )

    /** Truth of [walk] starting at a latitude. */
    private fun truth(azimuthDegrees: Double, latitudeDegrees: Double) = GeodeticTruth(
        walk(azimuthDegrees), Math.toRadians(latitudeDegrees), Math.toRadians(2.0), HEIGHT
    )

    /** Constants of the tests. */
    private companion object {
        /** Length of the walks, in meters. */
        const val LENGTH = 5000.0
        /** Height of the start above the ellipsoid, in meters. */
        const val HEIGHT = 500.0
        /** Equatorial radius of WGS84, in meters. */
        const val RADIUS = 6378137.0
        /** Square of the eccentricity of WGS84. */
        const val E2 = 0.00669437999014
        /** Time between two checks, in seconds. */
        const val CHECK_STEP_SECONDS = 10.0
        /** Tolerance of the azimuth, in degrees. */
        const val AZIMUTH_TOLERANCE_DEGREES = 1e-4
        /** Tolerance of the walked distance, in meters. */
        const val DISTANCE_TOLERANCE = 0.01
    }
}
