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

import com.irurueta.android.navigation.inertial.processors.external.MapGeoReference
import com.irurueta.android.navigation.inertial.simulation.FloorPlans
import com.irurueta.android.navigation.inertial.simulation.WalkSegment
import com.irurueta.android.navigation.inertial.simulation.WalkingParameters
import com.irurueta.android.navigation.inertial.simulation.WalkingTrajectory
import kotlin.math.hypot

/**
 * Geometry of the walks that go between the inside and the outside of a building, and of the
 * building itself. It holds no measurement: only the truth, the walls, the door and where the map
 * is on Earth.
 *
 * Positions are in the map frame of [FloorPlans.office], which is equal to ENU (x east, y north,
 * height above the floor), in meters.
 *
 * ## Building
 *
 * The rectangle of [FloorPlans.office] (20 m x 15 m, `x` in `[0, 20]`, `y` in `[0, 15]`), with a
 * door at (20, 6) ([DOOR_X_METERS], [DOOR_Y_METERS]) on the east wall.
 *
 * ## Indoor and outdoor walk ([trajectory])
 *
 * It starts at (10, 2) heading east, every turn is an arc of 90° and radius 2 m
 * ([TURN_RADIUS_METERS]), there is no stop, and it has three parts (S is a straight line with its
 * length in meters, L a left turn and R a right turn):
 *
 * | Part | Segments | From, to | Length |
 * |------|----------|----------|--------|
 * | indoors, out | S6 L S7 L S5 L S3 L S9 | (10, 2) to the door | `30 + 4π ≈ 42.57 m` |
 * | outdoor loop | S12 L S10 R S40 R S24 R S40 R S10 L S12 | door to door | `148 + 6π ≈ 166.85 m` |
 * | indoors, back | S9 R S3 R S5 R S7 R S6 | door to (10, 2) | `30 + 4π ≈ 42.57 m` |
 *
 * The loop stays between 20 and 78 m east and between -8 and 20 m north. With the default
 * [WalkingParameters] (1.4 m/s, ramps of 1 s) the walk is about 251.98 m and 181 s long: the
 * walker leaves the building at about 30.9 s and enters it again at about 150.1 s.
 *
 * ## Outdoor walk ([outdoorTrajectory])
 *
 * It starts at (35, -5) heading east and goes twice, turning left, around a rounded rectangle of
 * 40 m x 20 m and corner radius 2 m (`x` in `[33, 73]`, `y` in `[-5, 15]`). It is about 233.13 m and
 * 168 s long, always outdoors and at least 13 m from the door.
 */
internal object IndoorOutdoorWalk {

    /** Map x coordinate of the door, in meters: the east wall. */
    const val DOOR_X_METERS = FloorPlans.OFFICE_WIDTH_METERS

    /** Map y coordinate of the door, in meters. */
    const val DOOR_Y_METERS = 6.0

    /** Map x coordinate of the start and end of the indoor and outdoor walk, in meters. */
    const val START_X_METERS = 10.0

    /** Map y coordinate of the start and end of the indoor and outdoor walk, in meters. */
    const val START_Y_METERS = 2.0

    /** Map x coordinate of the start and end of the outdoor walk, in meters. */
    const val OUTDOOR_START_X_METERS = 35.0

    /** Map y coordinate of the start and end of the outdoor walk, in meters. */
    const val OUTDOOR_START_Y_METERS = -5.0

    /** Radius of every turn of both walks, in meters. */
    const val TURN_RADIUS_METERS = 2.0

    /** Laps of the outdoor walk. */
    const val OUTDOOR_LAPS = 2

    /**
     * Latitude of the map origin, in degrees. Arbitrary: any place away from the poles would do.
     */
    const val ORIGIN_LATITUDE_DEGREES = 41.5

    /** Longitude of the map origin, in degrees. Arbitrary. */
    const val ORIGIN_LONGITUDE_DEGREES = 2.0

    /**
     * Path of the indoor and outdoor walk (see the table in the description of the object).
     *
     * @return a new list of segments, in the order they are walked.
     */
    fun segments(): List<WalkSegment> = listOf(
        // indoors, out to the door
        straight(6.0), left(),
        straight(7.0), left(),
        straight(5.0), left(),
        straight(3.0), left(),
        straight(9.0),
        // outdoor loop, from the door back to the door
        straight(12.0), left(),
        straight(10.0), right(),
        straight(40.0), right(),
        straight(24.0), right(),
        straight(40.0), right(),
        straight(10.0), left(),
        straight(12.0),
        // indoors, back to the start
        straight(9.0), right(),
        straight(3.0), right(),
        straight(5.0), right(),
        straight(7.0), right(),
        straight(6.0)
    )

    /**
     * Path of the outdoor walk: [OUTDOOR_LAPS] laps of the rounded rectangle.
     *
     * @return a new list of segments, in the order they are walked.
     */
    fun outdoorSegments(): List<WalkSegment> {
        val longSide = straight(OUTDOOR_WIDTH_METERS - 2.0 * TURN_RADIUS_METERS)
        val shortSide = straight(OUTDOOR_DEPTH_METERS - 2.0 * TURN_RADIUS_METERS)
        val lap = listOf(longSide, left(), shortSide, left(), longSide, left(), shortSide, left())
        return List(OUTDOOR_LAPS) { lap }.flatten()
    }

    /**
     * Ground truth of the indoor and outdoor walk: the path of [segments] from
     * ([START_X_METERS], [START_Y_METERS]) heading east, with the default [WalkingParameters].
     *
     * @return a new trajectory.
     */
    fun trajectory(): WalkingTrajectory = WalkingTrajectory(
        segments(),
        WalkingParameters(
            startPositionEnu = doubleArrayOf(START_X_METERS, START_Y_METERS, 0.0)
        )
    )

    /**
     * Ground truth of the outdoor walk: the path of [outdoorSegments] from
     * ([OUTDOOR_START_X_METERS], [OUTDOOR_START_Y_METERS]) heading east, with the default
     * [WalkingParameters].
     *
     * @return a new trajectory.
     */
    fun outdoorTrajectory(): WalkingTrajectory = WalkingTrajectory(
        outdoorSegments(),
        WalkingParameters(
            startPositionEnu =
                doubleArrayOf(OUTDOOR_START_X_METERS, OUTDOOR_START_Y_METERS, 0.0)
        )
    )

    /**
     * Tells whether a position is inside the building. The walls (and so the door) count as
     * inside; the height is ignored.
     *
     * @param positionMap position whose first two components are map x and y, in meters.
     * @return true inside the rectangle of the building.
     * @throws IllegalArgumentException if [positionMap] has fewer than 2 components.
     */
    fun isIndoors(positionMap: DoubleArray): Boolean {
        require(positionMap.size >= 2) { "positionMap must have at least 2 components" }
        return positionMap[0] >= 0.0 && positionMap[0] <= FloorPlans.OFFICE_WIDTH_METERS &&
            positionMap[1] >= 0.0 && positionMap[1] <= FloorPlans.OFFICE_DEPTH_METERS
    }

    /**
     * Horizontal distance from a position to the door.
     *
     * @param positionMap position whose first two components are map x and y, in meters.
     * @return distance in meters.
     * @throws IllegalArgumentException if [positionMap] has fewer than 2 components.
     */
    fun doorDistance(positionMap: DoubleArray): Double {
        require(positionMap.size >= 2) { "positionMap must have at least 2 components" }
        return hypot(positionMap[0] - DOOR_X_METERS, positionMap[1] - DOOR_Y_METERS)
    }

    /**
     * Geographic reference of the map: its origin at ([ORIGIN_LATITUDE_DEGREES],
     * [ORIGIN_LONGITUDE_DEGREES]) on the ellipsoid and its x axis pointing east, so that
     * [MapGeoReference.trueNorthYawRad] is `π/2`, the yaw of the known alignment between the map
     * and a true-north NED frame.
     *
     * @return a new geo-reference.
     */
    fun geoReference(): MapGeoReference = MapGeoReference.eastNorth(
        Math.toRadians(ORIGIN_LATITUDE_DEGREES),
        Math.toRadians(ORIGIN_LONGITUDE_DEGREES)
    )

    /**
     * Straight segment.
     *
     * @param lengthMeters length in meters.
     * @return a new segment.
     */
    private fun straight(lengthMeters: Double): WalkSegment = WalkSegment.Straight(lengthMeters)

    /**
     * Left turn of 90°.
     *
     * @return a new segment.
     */
    private fun left(): WalkSegment = WalkSegment.Turn(Math.PI / 2.0, TURN_RADIUS_METERS)

    /**
     * Right turn of 90°.
     *
     * @return a new segment.
     */
    private fun right(): WalkSegment = WalkSegment.Turn(-Math.PI / 2.0, TURN_RADIUS_METERS)

    /** Size of the rectangle of the outdoor walk along map x, in meters. */
    private const val OUTDOOR_WIDTH_METERS = 40.0

    /** Size of the rectangle of the outdoor walk along map y, in meters. */
    private const val OUTDOOR_DEPTH_METERS = 20.0
}
