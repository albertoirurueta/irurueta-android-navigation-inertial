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
import com.irurueta.navigation.frames.converters.NEDtoECEFPositionConverter
import com.irurueta.navigation.inertial.estimators.RadiiOfCurvatureEstimator
import kotlin.math.PI
import kotlin.math.cos

/**
 * Ground truth on the WGS84 ellipsoid of a flat [Trajectory]: the same walk, made on the surface of
 * the Earth.
 *
 * ## Definition
 *
 * The east, north and up components of the trajectory are read at every instant along the **local**
 * east, north and up axes of the point where the device is, not along those of the start. With
 * `(ve, vn)` the velocity of the trajectory,
 *
 * ```
 * dφ/dt = vn / (R_N(φ) + h),        dλ/dt = ve / ((R_E(φ) + h) cos φ),        h = h0 + up
 * ```
 *
 * with `R_N` and `R_E` the meridian and transverse radii of curvature
 * ([RadiiOfCurvatureEstimator]) and `h0` [originHeightMeters]. A straight segment of the
 * trajectory is therefore a line of constant azimuth from local north (a rhumb line, not a
 * geodesic), which is what a walker who keeps a compass bearing follows. The distance along the
 * surface at height `h` equals the horizontal distance of the flat trajectory, and the height above
 * the ellipsoid follows its up component, so the truth stays on the ellipsoid surface instead of
 * leaving it as a tangent plane does.
 *
 * The equations are integrated with the midpoint method in steps of [STEP_SECONDS]; the positions
 * of the steps are computed once, at construction, and any instant is then one step from one of
 * them. East and north of the trajectory must be small compared with the radius of the Earth and
 * the walk must stay away from the poles. Not thread safe only in that the trajectory is not.
 *
 * ## What the inertial samples of the flat trajectory do not contain
 *
 * The samples of [SensorStreamSimulator] for the same trajectory are those a device carried along
 * this truth would give **in the local level and heading of each point**, as far as the flat, local
 * level model of the filter goes: speed and distance along the surface, height above it, and the
 * attitude relative to local level and local north. Not modelled: the rotation of the local level
 * as the device moves (transport rate, about `v / R ≈ 2e-7 rad/s`), the centripetal acceleration
 * `v² / R ≈ 3e-7 m/s²` that keeps the device on the curved surface, the rotation of the Earth (gyro
 * rate `7.3e-5 rad/s` and Coriolis acceleration up to about `2e-4 m/s²` at walking speed), and the
 * change of gravity with latitude and height.
 *
 * @property trajectory flat trajectory, in ENU meters relative to the start of the truth.
 * @property originLatitudeRadians latitude of the point of zero east and north at time 0, in
 * radians.
 * @property originLongitudeRadians longitude of that point, in radians.
 * @property originHeightMeters height above the ellipsoid of the zero of the up component of the
 * trajectory, in meters.
 */
class GeodeticTruth(
    val trajectory: Trajectory,
    val originLatitudeRadians: Double,
    val originLongitudeRadians: Double,
    val originHeightMeters: Double = 0.0
) {
    /**
     * Latitude at the start of every step, in radians.
     */
    private val latitudes: DoubleArray

    /**
     * Longitude at the start of every step, in radians, not wrapped.
     */
    private val longitudes: DoubleArray

    init {
        val count = (trajectory.durationSeconds / STEP_SECONDS).toInt() + 1
        latitudes = DoubleArray(count)
        longitudes = DoubleArray(count)

        // the trajectory starts at its own position: the origin is where its east and north are 0
        val start = trajectory.truthAt(0.0).positionEnu
        val point = NEDPosition()
        advance(
            originLatitudeRadians, originLongitudeRadians, 0.0, 0.0, start[0], start[1],
            originHeightMeters + start[2], point
        )
        latitudes[0] = point.latitude
        longitudes[0] = point.longitude

        var previous = start
        for (i in 1 until count) {
            val current = trajectory.truthAt(i * STEP_SECONDS).positionEnu
            advance(
                latitudes[i - 1], longitudes[i - 1], previous[0], previous[1], current[0],
                current[1], originHeightMeters + (previous[2] + current[2]) / 2.0, point
            )
            latitudes[i] = point.latitude
            longitudes[i] = point.longitude
            previous = current
        }
    }

    /**
     * Gets the geodetic position at an instant.
     *
     * @param t time of the trajectory in seconds, clamped to its duration.
     * @param result receives latitude and longitude (in radians, longitude in `[-π, π]`) and
     * height above the ellipsoid, in meters.
     * @return [result].
     */
    fun geodeticAt(t: Double, result: NEDPosition): NEDPosition {
        val time = t.coerceIn(0.0, trajectory.durationSeconds)
        val i = (time / STEP_SECONDS).toInt().coerceIn(0, latitudes.size - 1)
        val from = trajectory.truthAt(i * STEP_SECONDS).positionEnu
        val to = trajectory.truthAt(time).positionEnu
        advance(
            latitudes[i], longitudes[i], from[0], from[1], to[0], to[1],
            originHeightMeters + (from[2] + to[2]) / 2.0, result
        )
        var longitude = result.longitude
        while (longitude > PI) longitude -= 2.0 * PI
        while (longitude < -PI) longitude += 2.0 * PI
        result.longitude = longitude
        result.height = originHeightMeters + to[2]
        return result
    }

    /**
     * Gets the ECEF position at an instant.
     *
     * @param t time of the trajectory in seconds, clamped to its duration.
     * @param result receives the position, in meters.
     * @return [result].
     */
    fun ecefAt(t: Double, result: ECEFPosition): ECEFPosition {
        val geodetic = geodeticAt(t, NEDPosition())
        NEDtoECEFPositionConverter.convertNEDtoECEF(geodetic, result)
        return result
    }

    /**
     * Gets the velocity at an instant along the local north, east and down axes of the position.
     *
     * @param t time of the trajectory in seconds, clamped to its duration.
     * @return new array `[north, east, down]`, in m/s.
     */
    fun velocityNedAt(t: Double): DoubleArray {
        val v = trajectory.truthAt(t.coerceIn(0.0, trajectory.durationSeconds)).velocityEnu
        return doubleArrayOf(v[1], v[0], -v[2])
    }

    /**
     * Gets the velocity at an instant along the ECEF axes: [velocityNedAt] turned with the local
     * axes of the position.
     *
     * @param t time of the trajectory in seconds, clamped to its duration.
     * @return new array `[x, y, z]`, in m/s.
     */
    fun velocityEcefAt(t: Double): DoubleArray {
        val geodetic = geodeticAt(t, NEDPosition())
        val rotation = CoordinateTransformation.ecefToNedMatrix(
            geodetic.latitude, geodetic.longitude
        )
        val ned = velocityNedAt(t)
        // the transpose of ECEF to NED takes NED to ECEF
        return DoubleArray(3) { row ->
            (0 until 3).sumOf { column -> rotation.getElementAt(column, row) * ned[column] }
        }
    }

    /**
     * Moves a position by the east and north displacement of the trajectory, with one midpoint
     * step.
     *
     * @param latitude latitude of the start, in radians.
     * @param longitude longitude of the start, in radians.
     * @param fromEast east of the trajectory at the start, in meters.
     * @param fromNorth north of the trajectory at the start, in meters.
     * @param toEast east of the trajectory at the end, in meters.
     * @param toNorth north of the trajectory at the end, in meters.
     * @param height height above the ellipsoid during the step, in meters.
     * @param result receives the latitude and longitude of the end; its height is [height].
     */
    private fun advance(
        latitude: Double,
        longitude: Double,
        fromEast: Double,
        fromNorth: Double,
        toEast: Double,
        toNorth: Double,
        height: Double,
        result: NEDPosition
    ) {
        val east = toEast - fromEast
        val north = toNorth - fromNorth
        val startRadii =
            RadiiOfCurvatureEstimator.estimateRadiiOfCurvatureAndReturnNew(latitude)
        val middle = latitude + 0.5 * north / (startRadii.rn + height)
        val radii = RadiiOfCurvatureEstimator.estimateRadiiOfCurvatureAndReturnNew(middle)
        result.latitude = latitude + north / (radii.rn + height)
        result.longitude = longitude + east / ((radii.re + height) * cos(middle))
        result.height = height
    }

    companion object {
        /** Step of the integration, in seconds. */
        const val STEP_SECONDS = 1.0
    }
}
