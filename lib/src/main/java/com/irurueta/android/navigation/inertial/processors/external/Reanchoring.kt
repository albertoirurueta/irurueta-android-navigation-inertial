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
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin

/**
 * Computes the move of the origin of a library-created map to the position of the device, and the
 * rigid transform that re-expresses the state of the filter in the new map. It changes nothing
 * but its own buffers: the processor applies the results.
 *
 * **Buffers.** It holds two [MapFrame]s created by the library, the one given at construction and
 * a spare, each with its [GeodeticMapConverter]. [compute] writes the new origin into the frame
 * that is not the current one, so the current map stays readable until the processor replaces it
 * with [newMapFrame], and the following move writes back into the other. Everything is allocated
 * at construction. Both geo-references change in place, so a holder of a frame must not expect its
 * origin to stay after two moves, nor that of the spare after one.
 *
 * **Frames.** The local NED frame of the filter is turned from true north by a twist `θ` about
 * down: with `α` the yaw of the [MapAlignment] and `α_T` that of the true-north frame at the map
 * origin, `θ = α_T − α`. With `C` the NED-to-ECEF rotation at a map origin, `M = C Rz(θ)` takes a
 * local vector to ECEF, and a local position `p` is at `r = e + M p`, where `e` is the local
 * origin in ECEF. Index 0 is the old map and 1 the new one.
 *
 * **New origin.** Latitude and longitude of the device, at the height of the old origin, so that
 * the floor level of the map does not change. The north angle of the map is kept, and the new
 * local origin is the new map origin at floor level: the device ends with no horizontal
 * displacement, up to the accuracy of the inversion of ECEF into geodetic coordinates of
 * `irurueta-navigation` (below 1e-5 m in the tests).
 *
 * **Transform** (global continuity).
 * ```
 * D  = C1ᵀ C0
 * ψ  = atan2(D10 − D01, D00 + D11)          twist of D about down (swing-twist decomposition)
 * θ1 = θ0 + ψ
 * C_r = M1ᵀ M0 = Rz(−θ1) D Rz(θ0)           a pure tilt, about a horizontal axis
 * t   = M1ᵀ (e0 − r1)                       r1: ECEF of the new map origin
 * p' = C_r p + t        v' = C_r v
 * α1 = α_T − θ1 = α0 − ψ                    new alignment (0, 0, 0, α1)
 * ```
 * A point keeps its ECEF position exactly (to the rounding of ECEF coordinates), and a vector its
 * ECEF direction. The attitude of the filter is meant to be left as it is: it is relative to the
 * level at the device, which is the level of the new frame.
 *
 * The instance is **not thread safe**.
 *
 * @param mapFrame current map, created by the library.
 * @throws IllegalArgumentException if [mapFrame] was not created by the library or has no
 * geo-reference.
 */
internal class Reanchoring(mapFrame: MapFrame) {

    /**
     * Rotation `C_r` of the last successful [compute], from the old local axes to the new ones,
     * 9 elements row-major. Identity before it.
     */
    val rotation = doubleArrayOf(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)

    /**
     * Translation `t` of the last successful [compute], in meters, in the new local axes.
     */
    val translation = DoubleArray(COMPONENTS)

    /**
     * Alignment of the new local frame in the new map, of the last successful [compute].
     */
    val newAlignment = MapAlignment()

    /**
     * Map of the new origin, written by the last successful [compute]. Before it, the map given
     * at construction.
     */
    var newMapFrame: MapFrame = mapFrame
        private set

    /**
     * Converter of the map given at construction.
     */
    private val firstConverter: GeodeticMapConverter

    /**
     * Converter of the spare map.
     */
    private val secondConverter: GeodeticMapConverter

    /**
     * Scratch geodetic position of the device.
     */
    private val geodetic = NEDPosition()

    /**
     * Scratch vector.
     */
    private val point = DoubleArray(COMPONENTS)

    init {
        require(mapFrame.isLibraryCreated) { "mapFrame must have been created by the library" }
        val geoReference = requireNotNull(mapFrame.geoReference) {
            "mapFrame must have a geo-reference"
        }
        firstConverter = GeodeticMapConverter(mapFrame)
        secondConverter = GeodeticMapConverter(
            MapFrame.libraryCreated(
                MapGeoReference(
                    geoReference.latitudeRadians,
                    geoReference.longitudeRadians,
                    geoReference.heightMeters,
                    geoReference.northAngleRad
                )
            )
        )
    }

    /**
     * Whether a map is one of the two buffers.
     *
     * @param mapFrame map to look for.
     * @return true if it is held by this instance.
     */
    fun holds(mapFrame: MapFrame): Boolean =
        mapFrame === firstConverter.mapFrame || mapFrame === secondConverter.mapFrame

    /**
     * Gets the converter of one of the two buffers, refreshed with its current origin. Does not
     * allocate.
     *
     * @param mapFrame one of the two maps held by this instance.
     * @return its converter.
     * @throws IllegalArgumentException if [mapFrame] is not held by this instance.
     */
    fun converter(mapFrame: MapFrame): GeodeticMapConverter = when {
        mapFrame === firstConverter.mapFrame -> firstConverter
        mapFrame === secondConverter.mapFrame -> secondConverter
        else -> throw IllegalArgumentException("mapFrame is not held by this instance")
    }

    /**
     * Computes the move of the origin to the position of the device (see the class description).
     * On success [newMapFrame], [rotation], [translation] and [newAlignment] hold the results;
     * the other buffer (the current map) does not change. Does not allocate.
     *
     * @param frame current map, one of the two buffers.
     * @param alignment pose of the local frame in [frame]. It is read before [newAlignment] is
     * written, so it may be that instance.
     * @param dn north displacement of the device from the local origin, in meters.
     * @param de east displacement, in meters.
     * @param dd down displacement, in meters.
     * @return `false`, with nothing changed, if the position of the device has no finite geodetic
     * coordinates or an input is not finite.
     * @throws IllegalArgumentException if [frame] is not held by this instance.
     */
    fun compute(
        frame: MapFrame,
        alignment: MapAlignment,
        dn: Double,
        de: Double,
        dd: Double
    ): Boolean {
        val from = converter(frame)
        val to = if (from === firstConverter) secondConverter else firstConverter
        val x = alignment.x
        val y = alignment.y
        val height = alignment.height
        val oldYaw = alignment.yawRad
        val oldTwist = from.trueNorthAlignment.yawRad - oldYaw

        // the device, through the old map
        frame.localNedToMap(dn, de, dd, alignment, point)
        from.mapToEcef(point[0], point[1], point[2], point)
        from.ecefToGeodetic(point[0], point[1], point[2], geodetic)
        val latitude = geodetic.latitude
        val longitude = geodetic.longitude
        if (!(latitude.isFinite() && longitude.isFinite() && oldYaw.isFinite())) {
            return false
        }
        val oldReference = requireNotNull(frame.geoReference)
        val newFrame = to.mapFrame
        requireNotNull(newFrame.geoReference)
            .update(latitude, longitude, oldReference.heightMeters)
        to.refresh()

        // ψ: twist about down of D = C1ᵀ C0, from its upper-left block
        rotateToNewNed(from, to, 1.0, 0.0, 0.0)
        val d00 = point[0]
        val d10 = point[1]
        rotateToNewNed(from, to, 0.0, 1.0, 0.0)
        val d01 = point[0]
        val d11 = point[1]
        val psi = atan2(d10 - d01, d00 + d11)
        val newTwist = oldTwist + psi

        // C_r = Rz(−θ1) C1ᵀ C0 Rz(θ0), column by column
        val c0 = cos(oldTwist)
        val s0 = sin(oldTwist)
        val c1 = cos(newTwist)
        val s1 = sin(newTwist)
        for (column in 0 until COMPONENTS) {
            val vn = when (column) {
                0 -> c0
                1 -> -s0
                else -> 0.0
            }
            val ve = when (column) {
                0 -> s0
                1 -> c0
                else -> 0.0
            }
            rotateToNewNed(from, to, vn, ve, if (column == 2) 1.0 else 0.0)
            rotation[column] = c1 * point[0] + s1 * point[1]
            rotation[COMPONENTS + column] = -s1 * point[0] + c1 * point[1]
            rotation[2 * COMPONENTS + column] = point[2]
        }

        // t = M1ᵀ (e0 − r1)
        to.mapToEcef(0.0, 0.0, 0.0, point)
        val rx = point[0]
        val ry = point[1]
        val rz = point[2]
        from.mapToEcef(x, y, height, point)
        to.ecefToNedVelocity(point[0] - rx, point[1] - ry, point[2] - rz, point)
        translation[0] = c1 * point[0] + s1 * point[1]
        translation[1] = -s1 * point[0] + c1 * point[1]
        translation[2] = point[2]

        val yaw = oldYaw - psi
        newAlignment.set(0.0, 0.0, 0.0, atan2(sin(yaw), cos(yaw)))
        newMapFrame = newFrame
        return true
    }

    /**
     * Stores in [point] the product `C1ᵀ C0 v`: a vector along the NED axes of the old map origin
     * resolved along those of the new one.
     *
     * @param from converter of the old map.
     * @param to converter of the new map.
     * @param vn north component at the old origin.
     * @param ve east component at the old origin.
     * @param vd down component at the old origin.
     */
    private fun rotateToNewNed(
        from: GeodeticMapConverter,
        to: GeodeticMapConverter,
        vn: Double,
        ve: Double,
        vd: Double
    ) {
        from.nedToEcefVelocity(vn, ve, vd, point)
        to.ecefToNedVelocity(point[0], point[1], point[2], point)
    }

    /**
     * Constants.
     */
    private companion object {
        /**
         * Number of components of a vector.
         */
        const val COMPONENTS = 3
    }
}
