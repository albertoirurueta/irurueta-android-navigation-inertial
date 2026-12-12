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

import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin

/**
 * Frame of a floor plan (a map of one floor of a building) and its relation to the ENU world frame
 * of the fixture.
 *
 * **Definition of the map frame.**
 * - *Origin*: the point [originEnu] of the ENU frame, at the height of the floor
 *   ([floorHeightMeters] above it).
 * - *x axis*: horizontal, rotated [xAxisYawRad] counter-clockwise (seen from above) from east:
 *   `e_x = (cos ψ, sin ψ, 0)` in ENU.
 * - *y axis*: horizontal and perpendicular to x. With [yDown] `false` it is 90° counter-clockwise
 *   from x (to its left), `e_y = (-sin ψ, cos ψ, 0)`; with [yDown] `true` it is 90° clockwise from
 *   x (to its right), `e_y = (sin ψ, -cos ψ, 0)`, which is the convention of an image whose rows
 *   grow downwards.
 * - *Third coordinate*: height above the floor, positive upwards (the ENU up axis), whatever
 *   [yDown] is.
 * - *Handedness*: `(x, y, height)` is right-handed when [yDown] is `false` and left-handed when it
 *   is `true`.
 * - *Units*: meters; angles in radians.
 *
 * **Conversion.** With `d = p_enu - originEnu`, `ψ = xAxisYawRad` and `s = +1` (`s = -1` when
 * [yDown]):
 * ```
 * x = d_e cos ψ + d_n sin ψ
 * y = s (-d_e sin ψ + d_n cos ψ)
 * h = d_u - floorHeightMeters
 * ```
 * and the inverse
 * ```
 * e = o_e + x cos ψ - s y sin ψ
 * n = o_n + x sin ψ + s y cos ψ
 * u = o_u + floorHeightMeters + h
 * ```
 * The horizontal part is a rotation (followed by a reflection when [yDown]), so distances are
 * preserved in both directions.
 *
 * Instances are immutable as long as [originEnu] is not modified by the caller, and every method
 * returns a new array.
 *
 * @property originEnu position of the map origin `[east, north, up]` in the ENU frame, in meters.
 * Its up component is the reference of [floorHeightMeters].
 * @property xAxisYawRad angle of the map x axis from east, counter-clockwise seen from above, in
 * radians.
 * @property yDown `false` for a right-handed plan (y to the left of x); `true` for a left-handed
 * plan where y grows to the right of x (image convention).
 * @property floorHeightMeters height of the floor above the up component of [originEnu], in
 * meters. Heights in the map frame are measured from this floor.
 * @property floor index of the floor that the plan represents (0 is the ground floor). It is a
 * label: it does not take part in the conversions.
 * @throws IllegalArgumentException if [originEnu] does not have 3 finite components, or
 * [xAxisYawRad] or [floorHeightMeters] is not finite.
 */
class MapFrame(
    val originEnu: DoubleArray,
    val xAxisYawRad: Double = 0.0,
    val yDown: Boolean = false,
    val floorHeightMeters: Double = 0.0,
    val floor: Int = 0
) {
    /** Cosine of [xAxisYawRad]. */
    private val cosYaw: Double

    /** Sine of [xAxisYawRad]. */
    private val sinYaw: Double

    /** Sign of the y axis: +1 when y is to the left of x, -1 when [yDown]. */
    private val ySign: Double = if (yDown) -1.0 else 1.0

    init {
        requirePosition(originEnu, "originEnu")
        require(xAxisYawRad.isFinite()) { "xAxisYawRad must be finite" }
        require(floorHeightMeters.isFinite()) { "floorHeightMeters must be finite" }
        cosYaw = cos(xAxisYawRad)
        sinYaw = sin(xAxisYawRad)
    }

    /**
     * Converts a position from the ENU frame to the map frame (see the class description for the
     * equations).
     *
     * @param positionEnu position `[east, north, up]` in meters.
     * @return new array `[x, y, height above the floor]` in meters.
     * @throws IllegalArgumentException if [positionEnu] does not have 3 components.
     */
    fun enuToMap(positionEnu: DoubleArray): DoubleArray {
        require(positionEnu.size == COMPONENTS) { "positionEnu must have 3 components" }
        val de = positionEnu[0] - originEnu[0]
        val dn = positionEnu[1] - originEnu[1]
        val du = positionEnu[2] - originEnu[2]
        return doubleArrayOf(
            de * cosYaw + dn * sinYaw,
            ySign * (-de * sinYaw + dn * cosYaw),
            du - floorHeightMeters
        )
    }

    /**
     * Converts a position from the map frame to the ENU frame. It is the exact inverse of
     * [enuToMap] (see the class description for the equations).
     *
     * @param positionMap position `[x, y, height above the floor]` in meters.
     * @return new array `[east, north, up]` in meters.
     * @throws IllegalArgumentException if [positionMap] does not have 3 components.
     */
    fun mapToEnu(positionMap: DoubleArray): DoubleArray {
        require(positionMap.size == COMPONENTS) { "positionMap must have 3 components" }
        val x = positionMap[0]
        val y = ySign * positionMap[1]
        return doubleArrayOf(
            originEnu[0] + x * cosYaw - y * sinYaw,
            originEnu[1] + x * sinYaw + y * cosYaw,
            originEnu[2] + floorHeightMeters + positionMap[2]
        )
    }

    /**
     * Converts a horizontal direction of travel from the ENU frame to the map frame.
     *
     * An ENU heading `θ` is the angle of the direction from east, counter-clockwise seen from
     * above, so the direction is `(cos θ, sin θ)`. The map heading is the angle of the same
     * direction from the map x axis, positive towards the map y axis:
     * ```
     * θ_map = s (θ - ψ)
     * ```
     * with `ψ = xAxisYawRad` and `s = -1` when [yDown] (the reflection of the y axis reverses the
     * sense of rotation), `+1` otherwise. In both cases the direction in map coordinates is
     * `(cos θ_map, sin θ_map)`.
     *
     * @param headingRad heading in the ENU frame, in radians, counter-clockwise from east.
     * @return heading in the map frame, in radians, wrapped into `[-π, π]`.
     */
    fun enuHeadingToMap(headingRad: Double): Double {
        val angle = ySign * (headingRad - xAxisYawRad)
        return atan2(sin(angle), cos(angle))
    }
}

/**
 * Wi-Fi access point (an RTT responder) at a known position of a floor plan.
 *
 * @property id identifier of the access point (for example its BSSID). It is written in
 * comma-separated recordings, so it must not be blank nor contain a comma.
 * @property positionMap position `[x, y, height above the floor]` in the [MapFrame] of the plan,
 * in meters.
 * @property positionStdMeters standard deviation of the surveyed position, per axis, in meters; 0
 * when the position is taken as exact.
 * @throws IllegalArgumentException if [id] is blank or contains a comma, [positionMap] does not
 * have 3 finite components, or [positionStdMeters] is negative or not finite.
 */
class AccessPoint(
    val id: String,
    val positionMap: DoubleArray,
    val positionStdMeters: Double = 0.0
) {
    init {
        require(id.isNotBlank()) { "id must not be blank" }
        require(!id.contains(',')) { "id must not contain a comma: $id" }
        requirePosition(positionMap, "positionMap")
        require(positionStdMeters.isFinite() && positionStdMeters >= 0.0) {
            "positionStdMeters must be finite and not negative"
        }
    }
}

/**
 * One floor of a building: its map frame and the access points installed in it.
 *
 * The positions of the access points are expressed in [frame]; use [MapFrame.mapToEnu] to get them
 * in the ENU frame of a [Trajectory].
 *
 * @property frame map frame of the plan and its relation to ENU.
 * @property accessPoints access points of the plan, with unique identifiers. It can be empty.
 * @throws IllegalArgumentException if two access points share an identifier.
 */
class FloorPlan(val frame: MapFrame, val accessPoints: List<AccessPoint>) {
    init {
        val ids = HashSet<String>()
        for (accessPoint in accessPoints) {
            require(ids.add(accessPoint.id)) { "duplicated access point id: ${accessPoint.id}" }
        }
    }
}

/**
 * Factories of the floor plans used by the scenarios.
 */
object FloorPlans {
    /** Size of the office of [office] along the map x axis, in meters. */
    const val OFFICE_WIDTH_METERS = 20.0

    /** Size of the office of [office] along the map y axis, in meters. */
    const val OFFICE_DEPTH_METERS = 15.0

    /**
     * Rectangular open office of 20 m x 15 m with 5 access points.
     *
     * The map frame coincides with ENU: origin at the ENU origin (one corner of the office, at
     * floor level), x to the east, y to the north (right-handed), ground floor. The office covers
     * `x` in `[0, 20]` and `y` in `[0, 15]`. Four access points are 1 m from the walls at the
     * corners and one is at the centre, at heights of 2.5 to 3 m. The heights differ so that
     * the access points are not coplanar, which a 3D position solve needs.
     *
     * @return a new floor plan.
     */
    fun office(): FloorPlan = FloorPlan(
        MapFrame(doubleArrayOf(0.0, 0.0, 0.0)),
        listOf(
            AccessPoint("ap-1", doubleArrayOf(1.0, 1.0, 2.5)),
            AccessPoint("ap-2", doubleArrayOf(OFFICE_WIDTH_METERS - 1.0, 1.0, 2.8)),
            AccessPoint(
                "ap-3",
                doubleArrayOf(OFFICE_WIDTH_METERS - 1.0, OFFICE_DEPTH_METERS - 1.0, 2.5)
            ),
            AccessPoint("ap-4", doubleArrayOf(1.0, OFFICE_DEPTH_METERS - 1.0, 2.8)),
            AccessPoint(
                "ap-5",
                doubleArrayOf(OFFICE_WIDTH_METERS / 2.0, OFFICE_DEPTH_METERS / 2.0, 3.0)
            )
        )
    )
}

/** Number of components of a position. */
private const val COMPONENTS = 3

/**
 * Requires [position] to have 3 finite components.
 *
 * @param position array to check.
 * @param name name of the argument, for the message.
 * @throws IllegalArgumentException if the check fails.
 */
private fun requirePosition(position: DoubleArray, name: String) {
    require(position.size == COMPONENTS) { "$name must have 3 components" }
    require(position.all { it.isFinite() }) { "$name must be finite" }
}
