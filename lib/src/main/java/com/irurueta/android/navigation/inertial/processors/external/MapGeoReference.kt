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

import kotlin.math.abs

/**
 * Geographic reference of a [MapFrame]: where the map origin is on Earth and how the map is
 * oriented with respect to true north.
 *
 * This class only keeps the data. Producing NED or ECEF frames from it is left to the estimation
 * of the alignment between the filter and the map (#58), which needs the Earth model of
 * `irurueta-navigation`; nothing in the conversions of [MapFrame] depends on it.
 *
 * @property latitudeRadians geodetic latitude of the map origin, in radians, within `[-π/2, π/2]`.
 * @property longitudeRadians geodetic longitude of the map origin, in radians.
 * @property heightMeters height of the map origin above the reference ellipsoid, in meters. The
 * floor of the map is at [MapFrame.floorHeightMeters] above it.
 * @property northAngleRad bearing of the map x axis: the angle from true north to the map x axis,
 * clockwise seen from above, in radians (`π/2` when x points east, `0` when it points north).
 * @throws IllegalArgumentException if a value is not finite or the latitude is out of range.
 */
class MapGeoReference(
    val latitudeRadians: Double,
    val longitudeRadians: Double,
    val heightMeters: Double = 0.0,
    val northAngleRad: Double = 0.0
) {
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
     * Angle of true north measured from the map x axis, counter-clockwise seen from above, in
     * radians. It is `-northAngleRad`, and it is the yaw that a [MapAlignment] has when the local
     * NED frame of the filter is aligned with true north.
     */
    val trueNorthYawRad: Double
        get() = -northAngleRad

    init {
        require(latitudeRadians.isFinite() && abs(latitudeRadians) <= HALF_PI) {
            "latitudeRadians must be finite and within [-π/2, π/2]"
        }
        require(longitudeRadians.isFinite()) { "longitudeRadians must be finite" }
        require(heightMeters.isFinite()) { "heightMeters must be finite" }
        require(northAngleRad.isFinite()) { "northAngleRad must be finite" }
    }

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
         * Largest absolute latitude, in radians.
         */
        private const val HALF_PI = Math.PI / 2.0
    }
}
