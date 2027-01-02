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
import kotlin.math.abs

/**
 * Geographic reference of a [MapFrame]: where the map origin is on Earth and how the map is
 * oriented with respect to true north.
 *
 * This class only keeps the data; nothing in the conversions of [MapFrame] depends on it. The
 * geodetic NED and ECEF frames of the device are produced from it by `LocalPoseProcessor`
 * (`getNedFrame`, `getEcefFrame`) once the alignment between the filter and the map is known,
 * with the Earth model of `irurueta-navigation`. [trueNorthAlignment] gives what that needs: the
 * [MapAlignment] of the true-north NED frame at the map origin, so that the conversions of
 * [MapFrame] turn a map position or vector into true-north components.
 *
 * The values of an instance created by a caller never change. Only the library changes, in place
 * and without allocating, the origin of a geo-reference that it created itself. A
 * [GeodeticMapConverter] of a map evaluates the origin when it is created, so it has to be
 * refreshed by the library after such a change.
 *
 * @param latitudeRadians geodetic latitude of the map origin, in radians, within `[-π/2, π/2]`.
 * @param longitudeRadians geodetic longitude of the map origin, in radians.
 * @param heightMeters height of the map origin above the reference ellipsoid, in meters. The
 * floor of the map is at [MapFrame.floorHeightMeters] above it.
 * @param northAngleRad bearing of the map x axis: the angle from true north to the map x axis,
 * clockwise seen from above, in radians (`π/2` when x points east, `0` when it points north).
 * @throws IllegalArgumentException if a value is not finite or the latitude is out of range.
 */
class MapGeoReference(
    latitudeRadians: Double,
    longitudeRadians: Double,
    heightMeters: Double = 0.0,
    northAngleRad: Double = 0.0
) {
    /**
     * Geodetic latitude of the map origin, in radians.
     */
    var latitudeRadians: Double = latitudeRadians
        private set

    /**
     * Geodetic longitude of the map origin, in radians.
     */
    var longitudeRadians: Double = longitudeRadians
        private set

    /**
     * Height of the map origin above the reference ellipsoid, in meters.
     */
    var heightMeters: Double = heightMeters
        private set

    /**
     * Bearing of the map x axis from true north, clockwise seen from above, in radians.
     */
    var northAngleRad: Double = northAngleRad
        private set

    /**
     * Latitude of the map origin, in degrees.
     */
    val latitudeDegrees: Double
        get() = Math.toDegrees(latitudeRadians)

    /**
     * Longitude of the map origin, in degrees.
     */
    val longitudeDegrees: Double
        get() = Math.toDegrees(longitudeRadians)

    /**
     * Yaw that a [MapAlignment] has when the local NED frame of the filter is aligned with true
     * north, in radians. It is `+northAngleRad`, the bearing of the map x axis.
     *
     * Derivation: with [MapFrame.mapToLocalNed], a map offset `(dx, dy)` from the origin of the
     * alignment has the local components `n = dx cos α + dy sin α` and `e = dx sin α − dy cos α`,
     * with `α` the yaw of the alignment. A point one meter along the map x axis (`dx = 1`,
     * `dy = 0`) is therefore at `n = cos α`, `e = sin α`. When the local frame is true north, a
     * point on an axis of bearing `β` (clockwise from true north) is at `n = cos β`, `e = sin β`,
     * hence `α = β`. The x axis does not depend on the sense of the y axis, so this holds for
     * maps with y up and with y down ([MapFrame.yDown]).
     *
     * The geo-referenced NED and ECEF frames of `LocalPoseProcessor` and
     * `HeadingAidingSettings.useMagneticHeading` depend on this value.
     */
    val trueNorthYawRad: Double
        get() = northAngleRad

    init {
        checkOrigin(latitudeRadians, longitudeRadians, heightMeters)
        require(northAngleRad.isFinite()) { "northAngleRad must be finite" }
    }

    /**
     * Sets an alignment to that of the true-north NED frame whose origin is the map origin at
     * floor level: `x = y = height = 0` and `yawRad = trueNorthYawRad`.
     *
     * With it [MapFrame.mapToLocalNed] gives the offset of a map position from the map origin
     * along true north, east and down, and [MapFrame.mapToLocalNedVector] the true-north
     * components of a map vector. A vector given in a local NED frame whose alignment has the yaw
     * `α` is obtained in true-north components by turning it about the down axis by
     * `trueNorthYawRad − α`, clockwise seen from above (the same angle is added to a heading).
     *
     * @param result alignment that receives the values.
     * @return [result].
     */
    fun trueNorthAlignment(result: MapAlignment): MapAlignment =
        result.set(0.0, 0.0, 0.0, trueNorthYawRad)

    /**
     * Moves the map origin in place, without allocating. [northAngleRad] is kept. Nothing is
     * changed when a value is rejected.
     *
     * It is meant for a geo-reference created by the library. A [GeodeticMapConverter] of the map
     * must be refreshed afterwards. It is not thread safe.
     *
     * @param latitudeRadians geodetic latitude of the new origin, in radians, within
     * `[-π/2, π/2]`.
     * @param longitudeRadians geodetic longitude of the new origin, in radians.
     * @param heightMeters height of the new origin above the ellipsoid, in meters.
     * @throws IllegalArgumentException if a value is not finite or the latitude is out of range.
     */
    internal fun update(latitudeRadians: Double, longitudeRadians: Double, heightMeters: Double) {
        checkOrigin(latitudeRadians, longitudeRadians, heightMeters)
        this.latitudeRadians = latitudeRadians
        this.longitudeRadians = longitudeRadians
        this.heightMeters = heightMeters
    }

    /**
     * Checks the position of a map origin.
     *
     * @param latitudeRadians geodetic latitude, in radians.
     * @param longitudeRadians geodetic longitude, in radians.
     * @param heightMeters height above the ellipsoid, in meters.
     * @throws IllegalArgumentException if a value is not finite or the latitude is out of range.
     */
    private fun checkOrigin(
        latitudeRadians: Double,
        longitudeRadians: Double,
        heightMeters: Double
    ) {
        require(latitudeRadians.isFinite() && abs(latitudeRadians) <= HALF_PI) {
            "latitudeRadians must be finite and within [-π/2, π/2]"
        }
        require(longitudeRadians.isFinite()) { "longitudeRadians must be finite" }
        require(heightMeters.isFinite()) { "heightMeters must be finite" }
    }

    /**
     * Factory and constants of [MapGeoReference].
     */
    companion object {
        /**
         * Creates a geo-reference from angles in degrees.
         *
         * @param latitudeDegrees latitude of the map origin, in degrees.
         * @param longitudeDegrees longitude of the map origin, in degrees.
         * @param heightMeters height of the map origin above the ellipsoid, in meters.
         * @param northAngleDegrees bearing of the map x axis, in degrees (see [northAngleRad]).
         * @return a new geo-reference.
         * @throws IllegalArgumentException if a value is not finite or the latitude is out of range.
         */
        @JvmStatic
        fun fromDegrees(
            latitudeDegrees: Double,
            longitudeDegrees: Double,
            heightMeters: Double = 0.0,
            northAngleDegrees: Double = 0.0
        ) = MapGeoReference(
            Math.toRadians(latitudeDegrees),
            Math.toRadians(longitudeDegrees),
            heightMeters,
            Math.toRadians(northAngleDegrees)
        )

        /**
         * Creates the geo-reference of a map whose origin is one global position and whose x axis
         * points east: [northAngleRad] is `π/2`.
         *
         * With a [MapFrame] that has `yDown = false` the y axis then points north, so the map
         * coordinates are the east and north offsets from the position, in meters, on the plane
         * tangent to the ellipsoid there (see [GeodeticMapConverter] for the size of the difference
         * with the curved surface). With `yDown = true` the y axis points south. Use it when there is
         * no floor plan and any position, for example the first one known, can be the origin.
         * `fromDegrees(latitude, longitude, height, 90.0)` is the same with angles in degrees.
         *
         * @param latitudeRadians geodetic latitude of the map origin, in radians, within
         * `[-π/2, π/2]`.
         * @param longitudeRadians geodetic longitude of the map origin, in radians.
         * @param heightMeters height of the map origin above the ellipsoid, in meters.
         * @return a new geo-reference.
         * @throws IllegalArgumentException if a value is not finite or the latitude is out of range.
         */
        @JvmStatic
        fun eastNorth(
            latitudeRadians: Double,
            longitudeRadians: Double,
            heightMeters: Double = 0.0
        ) = MapGeoReference(latitudeRadians, longitudeRadians, heightMeters, HALF_PI)

        /**
         * Creates the geo-reference of a map whose origin is one global position and whose x axis
         * points east (see the overload with primitive values).
         *
         * @param position geodetic position of the map origin: latitude and longitude in radians,
         * height above the ellipsoid in meters. It is read, not kept.
         * @return a new geo-reference.
         * @throws IllegalArgumentException if a value is not finite or the latitude is out of range.
         */
        @JvmStatic
        fun eastNorth(position: NEDPosition) =
            eastNorth(position.latitude, position.longitude, position.height)

        /**
         * Largest absolute latitude, in radians.
         */
        private const val HALF_PI = Math.PI / 2.0
    }
}
