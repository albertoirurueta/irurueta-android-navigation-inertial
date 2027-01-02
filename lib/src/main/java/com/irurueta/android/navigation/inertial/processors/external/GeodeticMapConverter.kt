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

import com.irurueta.algebra.Matrix
import com.irurueta.geometry.Quaternion
import com.irurueta.navigation.frames.CoordinateTransformation
import com.irurueta.navigation.frames.ECEFPosition
import com.irurueta.navigation.frames.ECEFVelocity
import com.irurueta.navigation.frames.NEDPosition
import com.irurueta.navigation.frames.NEDVelocity
import com.irurueta.navigation.frames.converters.ECEFtoNEDPositionConverter
import com.irurueta.navigation.frames.converters.NEDtoECEFPositionConverter

/**
 * Converts positions, velocities and 3x3 covariances between geodetic coordinates, ECEF, the
 * true-north NED frame at the origin of a geo-referenced map and the map frame itself, without
 * allocating.
 *
 * **Frames and units.**
 * - *Geodetic*: latitude `φ` and longitude `λ` in radians (the `geodeticDegrees*` methods take
 *   degrees) and height above the WGS84 ellipsoid in meters. `NEDPosition` of
 *   `irurueta-navigation` holds these three values.
 * - *ECEF*: cartesian Earth-centred Earth-fixed coordinates `(x, y, z)`, in meters, and
 *   velocities resolved along its axes, in m/s.
 * - *Map*: `(x, y, height)` of [mapFrame], in meters, with the height above the floor and up
 *   positive (see [MapFrame] for the sense of the y axis).
 * - *True-north NED at the origin*: the cartesian frame whose origin is the map origin at floor
 *   level (geodetic height `MapGeoReference.heightMeters + MapFrame.floorHeightMeters`) and whose
 *   axes are north, east and down **at that origin**. It is not the local NED frame of the
 *   filter, whose origin and yaw are given by a [MapAlignment].
 *
 * **Equations.** The ECEF position `r₀` of the origin is obtained at construction with
 * `NEDtoECEFPositionConverter` (Groves 2.112), together with the rotation from NED to ECEF there
 * (the transpose of Groves 2.150):
 * ```
 *         | -sin φ cos λ   -sin λ   -cos φ cos λ |
 * C_n^e = | -sin φ sin λ    cos λ   -cos φ sin λ |
 *         |  cos φ           0      -sin φ       |
 * ```
 * A map position becomes `(n, e, d)` with [MapFrame.mapToLocalNed] and the alignment
 * [MapGeoReference.trueNorthAlignment] (`x = y = height = 0`, yaw `β`, the bearing of the map x
 * axis; `s = -1` when [MapFrame.yDown], `+1` otherwise):
 * ```
 * n = x cos β + s y sin β          x = n cos β + e sin β
 * e = x sin β − s y cos β          y = s (n sin β − e cos β)
 * d = −height                      height = −d
 * ```
 * and then
 * ```
 * r_e = r₀ + C_n^e (n, e, d)ᵀ      (n, e, d)ᵀ = C_n^eᵀ (r_e − r₀)
 * ```
 * Geodetic coordinates go through ECEF with `NEDtoECEFPositionConverter` and
 * `ECEFtoNEDPositionConverter` of `irurueta-navigation` (Groves 2.112, 2.113 and C.29 to C.38);
 * this class holds no geodetic formula. Velocities use the same rotations without `r₀`, and a
 * covariance `Σ` becomes `R Σ Rᵀ` with `R` the rotation applied to the vectors; the result is
 * made exactly symmetric.
 *
 * **The map is a plane.** The map frame and the NED frame are the plane tangent to the ellipsoid
 * at the origin (moved to floor level), and every NED vector and covariance of this class is
 * resolved along the axes **at the origin**, wherever the point is. The position conversions are
 * exact for that plane: `mapToGeodetic` gives the geodetic coordinates of the point of the plane,
 * not of a point at the same height above the ellipsoid. At a horizontal distance `d` from the
 * origin, with `R` the radius of the Earth (about 6371 km) and `φ` the latitude:
 * - a point on the floor of the map is about `d² / (2 R)` above the surface that has the geodetic
 *   height of the floor;
 * - north at the point (the direction that an NED frame placed there would use for a velocity,
 *   an attitude or a covariance) is turned about the vertical from north at the origin by up to
 *   about `d tan φ / R` (for a point to the east or west), and the vertical is tilted by about
 *   `d / R`.
 *
 * Values measured with this class (WGS84; `GeodeticMapConverterTest` asserts them): the height of
 * a floor point to the north of the origin (a point to the east is up to 0.7 % lower) and the
 * turn of north at a point to the east or west, for an origin at each latitude. Both are within
 * 1 % of the formulas above:
 *
 * | distance | height at 0° | height at 45° | height at 80° | north at 0° | north at 45° | north at 80° |
 * |---|---|---|---|---|---|---|
 * | 10 m | 0.0079 mm | 0.0079 mm | 0.0078 mm | 0° | 0.0000897° | 0.000508° |
 * | 100 m | 0.789 mm | 0.785 mm | 0.782 mm | 0° | 0.000897° | 0.00508° |
 * | 500 m | 1.97 cm | 1.96 cm | 1.95 cm | 0° | 0.00448° | 0.0254° |
 * | 1 km | 7.89 cm | 7.85 cm | 7.82 cm | 0° | 0.00897° | 0.0508° |
 * | 5 km | 1.97 m | 1.96 m | 1.95 m | 0° | 0.0448° | 0.254° |
 * | 10 km | 7.89 m | 7.85 m | 7.82 m | 0° | 0.0897° | 0.508° |
 *
 * so one map is meant for a building or a campus, not for a region, and the map north is not
 * defined at a pole.
 *
 * **Limits of the geodetic conversion** (from `ECEFtoNEDPositionConverter`): on the polar axis
 * the latitude is `±π/2` and the longitude is finite but arbitrary; within about 1 m of that
 * axis the horizontal error can reach about 15 cm; within about 43 km of the centre of the Earth
 * the result can be NaN.
 *
 * **Use.** Every method writes into the object given as `result` and allocates nothing, so an
 * instance can be kept and used at the rate of the samples. The map frame and a geo-reference
 * created by a caller do not change, so the values evaluated at construction stay valid; when the
 * library moves the origin of a geo-reference that it created, it evaluates them again in the same
 * instance, also without allocating. An instance has scratch values and is **not thread safe**:
 * use one per thread, or synchronise the calls.
 *
 * @property mapFrame geo-referenced map frame the conversions refer to.
 * @throws IllegalArgumentException if [mapFrame] has no geo-reference ([MapFrame.geoReference]
 * is `null`).
 */
class GeodeticMapConverter(val mapFrame: MapFrame) {

    /**
     * Alignment of the true-north NED frame at the map origin
     * ([MapGeoReference.trueNorthAlignment]). It must not be modified.
     */
    internal val trueNorthAlignment = MapAlignment()

    /**
     * `C_n^e` at the map origin as a quaternion (unit norm): the rotation from true-north NED
     * axes at the origin to ECEF axes. It must not be modified.
     */
    internal val nedToEcefRotation = Quaternion()

    /**
     * ECEF position of the map origin at floor level, in meters.
     */
    private val originEcef = ECEFPosition()

    /**
     * `C_n^e` at the map origin, in row-major order.
     */
    private val nedToEcef = DoubleArray(COMPONENTS * COMPONENTS)

    /**
     * Scratch vector for the intermediate NED or map components of a conversion.
     */
    private val point = DoubleArray(COMPONENTS)

    /**
     * Scratch ECEF position for the conversions between geodetic and map coordinates.
     */
    private val ecefScratch = ECEFPosition()

    /**
     * Scratch matrix used to evaluate `C_n^e` and for the NED covariance of the
     * conversions between map and ECEF covariances.
     */
    private val matrixScratch = Matrix(COMPONENTS, COMPONENTS)

    /**
     * Scratch copy of the covariance being rotated, in row-major order, and then of the result
     * before it is made symmetric.
     */
    private val sigma = DoubleArray(COMPONENTS * COMPONENTS)

    /**
     * Scratch product `R Σ` of a covariance rotation, in row-major order.
     */
    private val product = DoubleArray(COMPONENTS * COMPONENTS)

    init {
        refresh()
    }

    /**
     * Converts a geodetic position to ECEF, with `NEDtoECEFPositionConverter`. It does not depend
     * on the map.
     *
     * @param latitudeRadians geodetic latitude, in radians.
     * @param longitudeRadians geodetic longitude, in radians.
     * @param heightMeters height above the WGS84 ellipsoid, in meters.
     * @param result instance that receives the ECEF position, in meters.
     */
    fun geodeticToEcef(
        latitudeRadians: Double,
        longitudeRadians: Double,
        heightMeters: Double,
        result: ECEFPosition
    ) {
        NEDtoECEFPositionConverter.convertNEDtoECEF(
            latitudeRadians,
            longitudeRadians,
            heightMeters,
            result
        )
    }

    /**
     * Converts a geodetic position to ECEF, with `NEDtoECEFPositionConverter`. It does not depend
     * on the map.
     *
     * @param position geodetic position: latitude and longitude in radians, height above the
     * WGS84 ellipsoid in meters.
     * @param result instance that receives the ECEF position, in meters.
     */
    fun geodeticToEcef(position: NEDPosition, result: ECEFPosition) {
        NEDtoECEFPositionConverter.convertNEDtoECEF(position, result)
    }

    /**
     * Converts a geodetic position given in degrees to ECEF. It does not depend on the map.
     *
     * @param latitudeDegrees geodetic latitude, in degrees.
     * @param longitudeDegrees geodetic longitude, in degrees.
     * @param heightMeters height above the WGS84 ellipsoid, in meters.
     * @param result instance that receives the ECEF position, in meters.
     */
    fun geodeticDegreesToEcef(
        latitudeDegrees: Double,
        longitudeDegrees: Double,
        heightMeters: Double,
        result: ECEFPosition
    ) {
        geodeticToEcef(
            Math.toRadians(latitudeDegrees),
            Math.toRadians(longitudeDegrees),
            heightMeters,
            result
        )
    }

    /**
     * Converts an ECEF position to geodetic coordinates, with `ECEFtoNEDPositionConverter`. It
     * does not depend on the map. On the polar axis the latitude is `±π/2` and the longitude is
     * finite but arbitrary.
     *
     * @param x ECEF x coordinate, in meters.
     * @param y ECEF y coordinate, in meters.
     * @param z ECEF z coordinate, in meters.
     * @param result instance that receives latitude and longitude, in radians, and the height
     * above the WGS84 ellipsoid, in meters.
     */
    fun ecefToGeodetic(x: Double, y: Double, z: Double, result: NEDPosition) {
        ECEFtoNEDPositionConverter.convertECEFtoNED(x, y, z, result)
    }

    /**
     * Converts an ECEF position to geodetic coordinates, with `ECEFtoNEDPositionConverter`. It
     * does not depend on the map.
     *
     * @param position ECEF position, in meters.
     * @param result instance that receives latitude and longitude, in radians, and the height
     * above the WGS84 ellipsoid, in meters.
     */
    fun ecefToGeodetic(position: ECEFPosition, result: NEDPosition) {
        ECEFtoNEDPositionConverter.convertECEFtoNED(position, result)
    }

    /**
     * Converts a geodetic position to map coordinates: geodetic to ECEF, then [ecefToMap].
     *
     * @param latitudeRadians geodetic latitude, in radians.
     * @param longitudeRadians geodetic longitude, in radians.
     * @param heightMeters height above the WGS84 ellipsoid, in meters.
     * @param result array of at least 3 components that receives `[x, y, height]`, in meters,
     * with the height above the floor of the map.
     * @throws IllegalArgumentException if [result] has fewer than 3 components.
     */
    fun geodeticToMap(
        latitudeRadians: Double,
        longitudeRadians: Double,
        heightMeters: Double,
        result: DoubleArray
    ) {
        NEDtoECEFPositionConverter.convertNEDtoECEF(
            latitudeRadians,
            longitudeRadians,
            heightMeters,
            ecefScratch
        )
        ecefToMap(ecefScratch.x, ecefScratch.y, ecefScratch.z, result)
    }

    /**
     * Converts a geodetic position to map coordinates: geodetic to ECEF, then [ecefToMap].
     *
     * @param position geodetic position: latitude and longitude in radians, height above the
     * WGS84 ellipsoid in meters.
     * @param result array of at least 3 components that receives `[x, y, height]`, in meters,
     * with the height above the floor of the map.
     * @throws IllegalArgumentException if [result] has fewer than 3 components.
     */
    fun geodeticToMap(position: NEDPosition, result: DoubleArray) {
        geodeticToMap(position.latitude, position.longitude, position.height, result)
    }

    /**
     * Converts a geodetic position given in degrees to map coordinates.
     *
     * @param latitudeDegrees geodetic latitude, in degrees.
     * @param longitudeDegrees geodetic longitude, in degrees.
     * @param heightMeters height above the WGS84 ellipsoid, in meters.
     * @param result array of at least 3 components that receives `[x, y, height]`, in meters,
     * with the height above the floor of the map.
     * @throws IllegalArgumentException if [result] has fewer than 3 components.
     */
    fun geodeticDegreesToMap(
        latitudeDegrees: Double,
        longitudeDegrees: Double,
        heightMeters: Double,
        result: DoubleArray
    ) {
        geodeticToMap(
            Math.toRadians(latitudeDegrees),
            Math.toRadians(longitudeDegrees),
            heightMeters,
            result
        )
    }

    /**
     * Converts a map position to geodetic coordinates: [mapToEcef], then ECEF to geodetic. The
     * result is the position of the point of the map plane, so far from the origin its height
     * above the ellipsoid is larger than that of the floor (see the class description).
     *
     * @param x map x coordinate, in meters.
     * @param y map y coordinate, in meters.
     * @param height height above the floor of the map, in meters.
     * @param result instance that receives latitude and longitude, in radians, and the height
     * above the WGS84 ellipsoid, in meters.
     */
    fun mapToGeodetic(x: Double, y: Double, height: Double, result: NEDPosition) {
        mapToEcef(x, y, height, ecefScratch)
        ECEFtoNEDPositionConverter.convertECEFtoNED(ecefScratch, result)
    }

    /**
     * Converts an ECEF position to map coordinates: `(n, e, d)ᵀ = C_n^eᵀ (r_e − r₀)`, then
     * [MapFrame.localNedToMap] with the true-north alignment.
     *
     * @param x ECEF x coordinate, in meters.
     * @param y ECEF y coordinate, in meters.
     * @param z ECEF z coordinate, in meters.
     * @param result array of at least 3 components that receives `[x, y, height]`, in meters,
     * with the height above the floor of the map.
     * @throws IllegalArgumentException if [result] has fewer than 3 components.
     */
    fun ecefToMap(x: Double, y: Double, z: Double, result: DoubleArray) {
        val m = nedToEcef
        val dx = x - originEcef.x
        val dy = y - originEcef.y
        val dz = z - originEcef.z
        mapFrame.localNedToMap(
            m[0] * dx + m[3] * dy + m[6] * dz,
            m[1] * dx + m[4] * dy + m[7] * dz,
            m[2] * dx + m[5] * dy + m[8] * dz,
            trueNorthAlignment,
            result
        )
    }

    /**
     * Converts an ECEF position to map coordinates (see the overload with primitive values).
     *
     * @param position ECEF position, in meters.
     * @param result array of at least 3 components that receives `[x, y, height]`, in meters,
     * with the height above the floor of the map.
     * @throws IllegalArgumentException if [result] has fewer than 3 components.
     */
    fun ecefToMap(position: ECEFPosition, result: DoubleArray) {
        ecefToMap(position.x, position.y, position.z, result)
    }

    /**
     * Converts a map position to ECEF: [MapFrame.mapToLocalNed] with the true-north alignment,
     * then `r_e = r₀ + C_n^e (n, e, d)ᵀ`.
     *
     * @param x map x coordinate, in meters.
     * @param y map y coordinate, in meters.
     * @param height height above the floor of the map, in meters.
     * @param result instance that receives the ECEF position, in meters.
     */
    fun mapToEcef(x: Double, y: Double, height: Double, result: ECEFPosition) {
        val p = point
        mapFrame.mapToLocalNed(x, y, height, trueNorthAlignment, p)
        val m = nedToEcef
        val origin = originEcef
        result.setCoordinates(
            origin.x + m[0] * p[0] + m[1] * p[1] + m[2] * p[2],
            origin.y + m[3] * p[0] + m[4] * p[1] + m[5] * p[2],
            origin.z + m[6] * p[0] + m[7] * p[1] + m[8] * p[2]
        )
    }

    /**
     * Converts a map position to ECEF (see the overload with an `ECEFPosition` result).
     *
     * @param x map x coordinate, in meters.
     * @param y map y coordinate, in meters.
     * @param height height above the floor of the map, in meters.
     * @param result array of at least 3 components that receives the ECEF `[x, y, z]`, in meters.
     * @throws IllegalArgumentException if [result] has fewer than 3 components.
     */
    fun mapToEcef(x: Double, y: Double, height: Double, result: DoubleArray) {
        checkSize(result)
        val p = point
        mapFrame.mapToLocalNed(x, y, height, trueNorthAlignment, p)
        val m = nedToEcef
        val origin = originEcef
        result[0] = origin.x + m[0] * p[0] + m[1] * p[1] + m[2] * p[2]
        result[1] = origin.y + m[3] * p[0] + m[4] * p[1] + m[5] * p[2]
        result[2] = origin.z + m[6] * p[0] + m[7] * p[1] + m[8] * p[2]
    }

    /**
     * Rotates a velocity from the map frame to true-north NED axes at the origin
     * ([MapFrame.mapToLocalNedVelocity] with the true-north alignment).
     *
     * @param vx map x velocity, in m/s.
     * @param vy map y velocity, in m/s.
     * @param vh map vertical (up) velocity, in m/s.
     * @param result array of at least 3 components that receives `[vn, ve, vd]`, in m/s.
     * @throws IllegalArgumentException if [result] has fewer than 3 components.
     */
    fun mapToNedVelocity(vx: Double, vy: Double, vh: Double, result: DoubleArray) {
        mapFrame.mapToLocalNedVelocity(vx, vy, vh, trueNorthAlignment, result)
    }

    /**
     * Rotates a velocity from the map frame to true-north NED axes at the origin.
     *
     * @param vx map x velocity, in m/s.
     * @param vy map y velocity, in m/s.
     * @param vh map vertical (up) velocity, in m/s.
     * @param result instance that receives the north, east and down velocity, in m/s.
     */
    fun mapToNedVelocity(vx: Double, vy: Double, vh: Double, result: NEDVelocity) {
        val p = point
        mapFrame.mapToLocalNedVelocity(vx, vy, vh, trueNorthAlignment, p)
        result.setCoordinates(p[0], p[1], p[2])
    }

    /**
     * Rotates a velocity from true-north NED axes at the origin to the map frame
     * ([MapFrame.localNedToMapVelocity] with the true-north alignment).
     *
     * @param vn north velocity, in m/s.
     * @param ve east velocity, in m/s.
     * @param vd down velocity, in m/s.
     * @param result array of at least 3 components that receives `[vx, vy, vh]`, in m/s.
     * @throws IllegalArgumentException if [result] has fewer than 3 components.
     */
    fun nedToMapVelocity(vn: Double, ve: Double, vd: Double, result: DoubleArray) {
        mapFrame.localNedToMapVelocity(vn, ve, vd, trueNorthAlignment, result)
    }

    /**
     * Rotates a velocity from true-north NED axes at the origin to the map frame.
     *
     * @param velocity north, east and down velocity, in m/s.
     * @param result array of at least 3 components that receives `[vx, vy, vh]`, in m/s.
     * @throws IllegalArgumentException if [result] has fewer than 3 components.
     */
    fun nedToMapVelocity(velocity: NEDVelocity, result: DoubleArray) {
        nedToMapVelocity(velocity.vn, velocity.ve, velocity.vd, result)
    }

    /**
     * Rotates a velocity from the map frame to ECEF axes: map to true-north NED, then
     * `v_e = C_n^e v_n`.
     *
     * @param vx map x velocity, in m/s.
     * @param vy map y velocity, in m/s.
     * @param vh map vertical (up) velocity, in m/s.
     * @param result array of at least 3 components that receives the ECEF `[vx, vy, vz]`, in m/s.
     * @throws IllegalArgumentException if [result] has fewer than 3 components.
     */
    fun mapToEcefVelocity(vx: Double, vy: Double, vh: Double, result: DoubleArray) {
        checkSize(result)
        val p = point
        mapFrame.mapToLocalNedVector(vx, vy, vh, trueNorthAlignment, p)
        val m = nedToEcef
        result[0] = m[0] * p[0] + m[1] * p[1] + m[2] * p[2]
        result[1] = m[3] * p[0] + m[4] * p[1] + m[5] * p[2]
        result[2] = m[6] * p[0] + m[7] * p[1] + m[8] * p[2]
    }

    /**
     * Rotates a velocity from the map frame to ECEF axes.
     *
     * @param vx map x velocity, in m/s.
     * @param vy map y velocity, in m/s.
     * @param vh map vertical (up) velocity, in m/s.
     * @param result instance that receives the velocity along the ECEF axes, in m/s.
     */
    fun mapToEcefVelocity(vx: Double, vy: Double, vh: Double, result: ECEFVelocity) {
        val p = point
        mapFrame.mapToLocalNedVector(vx, vy, vh, trueNorthAlignment, p)
        val m = nedToEcef
        result.setCoordinates(
            m[0] * p[0] + m[1] * p[1] + m[2] * p[2],
            m[3] * p[0] + m[4] * p[1] + m[5] * p[2],
            m[6] * p[0] + m[7] * p[1] + m[8] * p[2]
        )
    }

    /**
     * Rotates a velocity from ECEF axes to the map frame: `v_n = C_n^eᵀ v_e`, then true-north
     * NED to map.
     *
     * @param vx velocity along the ECEF x axis, in m/s.
     * @param vy velocity along the ECEF y axis, in m/s.
     * @param vz velocity along the ECEF z axis, in m/s.
     * @param result array of at least 3 components that receives the map `[vx, vy, vh]`, in m/s.
     * @throws IllegalArgumentException if [result] has fewer than 3 components.
     */
    fun ecefToMapVelocity(vx: Double, vy: Double, vz: Double, result: DoubleArray) {
        val m = nedToEcef
        mapFrame.localNedToMapVector(
            m[0] * vx + m[3] * vy + m[6] * vz,
            m[1] * vx + m[4] * vy + m[7] * vz,
            m[2] * vx + m[5] * vy + m[8] * vz,
            trueNorthAlignment,
            result
        )
    }

    /**
     * Rotates a velocity from ECEF axes to the map frame.
     *
     * @param velocity velocity along the ECEF axes, in m/s.
     * @param result array of at least 3 components that receives the map `[vx, vy, vh]`, in m/s.
     * @throws IllegalArgumentException if [result] has fewer than 3 components.
     */
    fun ecefToMapVelocity(velocity: ECEFVelocity, result: DoubleArray) {
        ecefToMapVelocity(velocity.vx, velocity.vy, velocity.vz, result)
    }

    /**
     * Rotates a velocity from true-north NED axes at the origin to ECEF axes: `v_e = C_n^e v_n`.
     *
     * @param vn north velocity, in m/s.
     * @param ve east velocity, in m/s.
     * @param vd down velocity, in m/s.
     * @param result array of at least 3 components that receives the ECEF `[vx, vy, vz]`, in m/s.
     * @throws IllegalArgumentException if [result] has fewer than 3 components.
     */
    fun nedToEcefVelocity(vn: Double, ve: Double, vd: Double, result: DoubleArray) {
        checkSize(result)
        val m = nedToEcef
        result[0] = m[0] * vn + m[1] * ve + m[2] * vd
        result[1] = m[3] * vn + m[4] * ve + m[5] * vd
        result[2] = m[6] * vn + m[7] * ve + m[8] * vd
    }

    /**
     * Rotates a velocity from true-north NED axes at the origin to ECEF axes.
     *
     * @param velocity north, east and down velocity, in m/s.
     * @param result instance that receives the velocity along the ECEF axes, in m/s.
     */
    fun nedToEcefVelocity(velocity: NEDVelocity, result: ECEFVelocity) {
        val m = nedToEcef
        val vn = velocity.vn
        val ve = velocity.ve
        val vd = velocity.vd
        result.setCoordinates(
            m[0] * vn + m[1] * ve + m[2] * vd,
            m[3] * vn + m[4] * ve + m[5] * vd,
            m[6] * vn + m[7] * ve + m[8] * vd
        )
    }

    /**
     * Rotates a velocity from ECEF axes to true-north NED axes at the origin:
     * `v_n = C_n^eᵀ v_e`.
     *
     * @param vx velocity along the ECEF x axis, in m/s.
     * @param vy velocity along the ECEF y axis, in m/s.
     * @param vz velocity along the ECEF z axis, in m/s.
     * @param result array of at least 3 components that receives `[vn, ve, vd]`, in m/s.
     * @throws IllegalArgumentException if [result] has fewer than 3 components.
     */
    fun ecefToNedVelocity(vx: Double, vy: Double, vz: Double, result: DoubleArray) {
        checkSize(result)
        val m = nedToEcef
        result[0] = m[0] * vx + m[3] * vy + m[6] * vz
        result[1] = m[1] * vx + m[4] * vy + m[7] * vz
        result[2] = m[2] * vx + m[5] * vy + m[8] * vz
    }

    /**
     * Rotates a velocity from ECEF axes to true-north NED axes at the origin.
     *
     * @param velocity velocity along the ECEF axes, in m/s.
     * @param result instance that receives the north, east and down velocity, in m/s.
     */
    fun ecefToNedVelocity(velocity: ECEFVelocity, result: NEDVelocity) {
        val m = nedToEcef
        val vx = velocity.vx
        val vy = velocity.vy
        val vz = velocity.vz
        result.setCoordinates(
            m[0] * vx + m[3] * vy + m[6] * vz,
            m[1] * vx + m[4] * vy + m[7] * vz,
            m[2] * vx + m[5] * vy + m[8] * vz
        )
    }

    /**
     * Rotates a 3x3 covariance from the map frame to true-north NED axes at the origin
     * ([MapFrame.rotateCovarianceMapToNed] with the true-north alignment). The result is exactly
     * symmetric.
     *
     * @param covariance 3x3 covariance in `(x, y, height)`.
     * @param result 3x3 matrix that receives the covariance in `(n, e, d)`. It may be the same
     * instance as [covariance].
     * @throws IllegalArgumentException if [covariance] or [result] is not 3x3.
     */
    fun rotateCovarianceMapToNed(covariance: Matrix, result: Matrix) {
        mapFrame.rotateCovarianceMapToNed(covariance, trueNorthAlignment, result)
        symmetrise(result)
    }

    /**
     * Rotates a 3x3 covariance from true-north NED axes at the origin to the map frame
     * ([MapFrame.rotateCovarianceNedToMap] with the true-north alignment). The result is exactly
     * symmetric.
     *
     * @param covariance 3x3 covariance in `(n, e, d)`.
     * @param result 3x3 matrix that receives the covariance in `(x, y, height)`. It may be the
     * same instance as [covariance].
     * @throws IllegalArgumentException if [covariance] or [result] is not 3x3.
     */
    fun rotateCovarianceNedToMap(covariance: Matrix, result: Matrix) {
        mapFrame.rotateCovarianceNedToMap(covariance, trueNorthAlignment, result)
        symmetrise(result)
    }

    /**
     * Rotates a 3x3 covariance from the map frame to ECEF axes: map to true-north NED, then
     * `C_n^e Σ C_n^eᵀ`. The result is exactly symmetric.
     *
     * @param covariance 3x3 covariance in `(x, y, height)`.
     * @param result 3x3 matrix that receives the covariance along the ECEF axes. It may be the
     * same instance as [covariance].
     * @throws IllegalArgumentException if [covariance] or [result] is not 3x3.
     */
    fun rotateCovarianceMapToEcef(covariance: Matrix, result: Matrix) {
        checkSize(result)
        mapFrame.rotateCovarianceMapToNed(covariance, trueNorthAlignment, matrixScratch)
        rotateCovariance(matrixScratch, result, false)
    }

    /**
     * Rotates a 3x3 covariance from ECEF axes to the map frame: `C_n^eᵀ Σ C_n^e`, then true-north
     * NED to map. The result is exactly symmetric.
     *
     * @param covariance 3x3 covariance along the ECEF axes.
     * @param result 3x3 matrix that receives the covariance in `(x, y, height)`. It may be the
     * same instance as [covariance].
     * @throws IllegalArgumentException if [covariance] or [result] is not 3x3.
     */
    fun rotateCovarianceEcefToMap(covariance: Matrix, result: Matrix) {
        checkSize(result)
        rotateCovariance(covariance, matrixScratch, true)
        mapFrame.rotateCovarianceNedToMap(matrixScratch, trueNorthAlignment, result)
        symmetrise(result)
    }

    /**
     * Rotates a 3x3 covariance from true-north NED axes at the origin to ECEF axes:
     * `C_n^e Σ C_n^eᵀ`. The result is exactly symmetric.
     *
     * @param covariance 3x3 covariance in `(n, e, d)`.
     * @param result 3x3 matrix that receives the covariance along the ECEF axes. It may be the
     * same instance as [covariance].
     * @throws IllegalArgumentException if [covariance] or [result] is not 3x3.
     */
    fun rotateCovarianceNedToEcef(covariance: Matrix, result: Matrix) {
        rotateCovariance(covariance, result, false)
    }

    /**
     * Rotates a 3x3 covariance from ECEF axes to true-north NED axes at the origin:
     * `C_n^eᵀ Σ C_n^e`. The result is exactly symmetric.
     *
     * @param covariance 3x3 covariance along the ECEF axes.
     * @param result 3x3 matrix that receives the covariance in `(n, e, d)`. It may be the same
     * instance as [covariance].
     * @throws IllegalArgumentException if [covariance] or [result] is not 3x3.
     */
    fun rotateCovarianceEcefToNed(covariance: Matrix, result: Matrix) {
        rotateCovariance(covariance, result, true)
    }

    /**
     * Evaluates again, from the current values of the geo-reference of [mapFrame], everything the
     * conversions take from it: the ECEF position of the origin, the rotation from NED to ECEF
     * there and the true-north alignment. The library calls it after moving the origin of a
     * geo-reference that it created. It allocates nothing and is not thread safe.
     *
     * The rotation is `ecefToNedMatrix` of `irurueta-navigation` transposed here, because its
     * `nedToEcefMatrix` transposes with an allocation.
     *
     * @throws IllegalArgumentException if [mapFrame] has no geo-reference.
     */
    internal fun refresh() {
        val geoReference = requireNotNull(mapFrame.geoReference) {
            "mapFrame must have a geo-reference"
        }
        val latitude = geoReference.latitudeRadians
        val longitude = geoReference.longitudeRadians
        NEDtoECEFPositionConverter.convertNEDtoECEF(
            latitude,
            longitude,
            geoReference.heightMeters + mapFrame.floorHeightMeters,
            originEcef
        )
        // C_e^n, then transposed into C_n^e
        CoordinateTransformation.ecefToNedMatrix(latitude, longitude, matrixScratch)
        for (row in 0 until COMPONENTS) {
            for (column in 0 until COMPONENTS) {
                nedToEcef[row * COMPONENTS + column] = matrixScratch.getElementAt(column, row)
            }
        }
        for (row in 0 until COMPONENTS) {
            for (column in 0 until COMPONENTS) {
                matrixScratch.setElementAt(row, column, nedToEcef[row * COMPONENTS + column])
            }
        }
        nedToEcefRotation.fromMatrix(matrixScratch)
        nedToEcefRotation.normalize()
        geoReference.trueNorthAlignment(trueNorthAlignment)
    }

    /**
     * Checks that an output array can receive a 3-component vector.
     *
     * @param result array to check.
     * @throws IllegalArgumentException if [result] has fewer than 3 components.
     */
    private fun checkSize(result: DoubleArray) {
        require(result.size >= COMPONENTS) { "result must have at least 3 components" }
    }

    /**
     * Checks that a matrix can hold a 3x3 covariance.
     *
     * @param matrix matrix to check.
     * @throws IllegalArgumentException if [matrix] is not 3x3.
     */
    private fun checkSize(matrix: Matrix) {
        require(matrix.rows == COMPONENTS && matrix.columns == COMPONENTS) {
            "covariance and result must be 3x3 matrices"
        }
    }

    /**
     * Computes `R Σ Rᵀ` with `R = C_n^e`, or `R = C_n^eᵀ` when [toNed], and makes the result
     * exactly symmetric by averaging each pair of off-diagonal elements. The covariance is copied
     * before the result is written, so both may be the same matrix.
     *
     * @param covariance 3x3 covariance to rotate.
     * @param result 3x3 matrix that receives the rotated covariance.
     * @param toNed `true` to rotate from ECEF to NED axes, `false` from NED to ECEF axes.
     * @throws IllegalArgumentException if [covariance] or [result] is not 3x3.
     */
    private fun rotateCovariance(covariance: Matrix, result: Matrix, toNed: Boolean) {
        checkSize(covariance)
        checkSize(result)
        val s = sigma
        val t = product
        for (i in 0 until COMPONENTS) {
            for (j in 0 until COMPONENTS) {
                s[i * COMPONENTS + j] = covariance.getElementAt(i, j)
            }
        }
        // T = R Σ
        for (i in 0 until COMPONENTS) {
            for (j in 0 until COMPONENTS) {
                t[i * COMPONENTS + j] = rotationAt(i, 0, toNed) * s[j] +
                        rotationAt(i, 1, toNed) * s[COMPONENTS + j] +
                        rotationAt(i, 2, toNed) * s[2 * COMPONENTS + j]
            }
        }
        // T Rᵀ, stored in the copy of Σ, which is no longer needed
        for (i in 0 until COMPONENTS) {
            for (j in 0 until COMPONENTS) {
                s[i * COMPONENTS + j] = t[i * COMPONENTS] * rotationAt(j, 0, toNed) +
                        t[i * COMPONENTS + 1] * rotationAt(j, 1, toNed) +
                        t[i * COMPONENTS + 2] * rotationAt(j, 2, toNed)
            }
        }
        for (i in 0 until COMPONENTS) {
            result.setElementAt(i, i, s[i * COMPONENTS + i])
            for (j in i + 1 until COMPONENTS) {
                val value = 0.5 * (s[i * COMPONENTS + j] + s[j * COMPONENTS + i])
                result.setElementAt(i, j, value)
                result.setElementAt(j, i, value)
            }
        }
    }

    /**
     * Element of the rotation used by [rotateCovariance].
     *
     * @param row row of the element.
     * @param column column of the element.
     * @param transposed `true` for `C_n^eᵀ`, `false` for `C_n^e`.
     * @return the element of the rotation matrix.
     */
    private fun rotationAt(row: Int, column: Int, transposed: Boolean): Double =
        if (transposed) {
            nedToEcef[column * COMPONENTS + row]
        } else {
            nedToEcef[row * COMPONENTS + column]
        }

    /**
     * Makes a 3x3 matrix exactly symmetric by averaging each pair of off-diagonal elements.
     *
     * @param matrix 3x3 matrix to make symmetric.
     */
    private fun symmetrise(matrix: Matrix) {
        for (i in 0 until COMPONENTS) {
            for (j in i + 1 until COMPONENTS) {
                val value = 0.5 * (matrix.getElementAt(i, j) + matrix.getElementAt(j, i))
                matrix.setElementAt(i, j, value)
                matrix.setElementAt(j, i, value)
            }
        }
    }

    /**
     * Constants of the converter.
     */
    private companion object {
        /**
         * Number of components of a position or velocity, and size of a covariance.
         */
        const val COMPONENTS = 3
    }
}
