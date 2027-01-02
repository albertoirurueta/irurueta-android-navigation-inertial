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
import com.irurueta.navigation.frames.NEDPosition
import com.irurueta.navigation.frames.converters.ECEFtoNEDPositionConverter

/**
 * What the processor needs to use position fixes given in global coordinates with a map: it
 * converts them into map fixes with a [GeodeticMapConverter], which it keeps for the last map
 * frame used, and builds the geo-reference of a map from a first fix.
 *
 * **Conversion** (see [toMapFix]).
 * - The position goes through the converter: geodetic or ECEF coordinates to `(x, y, height)`.
 * - A horizontal-only fix has no meaningful height, so it is placed at the height of the floor of
 *   the map (`MapGeoReference.heightMeters + MapFrame.floorHeightMeters`) before it is converted,
 *   and it becomes a 2D map fix. An ECEF one is turned into geodetic coordinates to replace its
 *   height.
 * - A covariance along NED axes is that at the map origin and is rotated with
 *   [GeodeticMapConverter.rotateCovarianceNedToMap]; one along ECEF axes with
 *   [GeodeticMapConverter.rotateCovarianceEcefToMap]. The rounding of the rotation is then removed
 *   with [CovarianceChecks.removeRotationResidue].
 *
 * **Created geo-reference** (see [createMapFrame]): the map origin is the position of the fix,
 * with height 0 when the fix is horizontal-only, and the x axis points east (the y axis north).
 *
 * Nothing is allocated by [toMapFix] once the converter of the map frame exists. It is not thread
 * safe: it belongs to the thread that processes the samples.
 */
internal class GeoReferenceSupport {

    /**
     * Converter of the last map frame used, or `null` before the first one.
     */
    private var cachedConverter: GeodeticMapConverter? = null

    /**
     * Maps of a library-created map that moves, or `null`. Their frames are reused with another
     * origin, so their converters are taken from here, which keeps them up to date, and never
     * from the cache by identity.
     */
    var reanchoring: Reanchoring? = null

    /**
     * Scratch geodetic position obtained from an ECEF fix.
     */
    private val geodetic = NEDPosition()

    /**
     * Scratch map position `(x, y, height)`, in meters.
     */
    private val point = DoubleArray(COMPONENTS)

    /**
     * Scratch copy of the NED covariance of a horizontal-only fix, without its down components.
     */
    private val horizontalCovariance = Matrix(COMPONENTS, COMPONENTS)

    /**
     * Scratch covariance in the map axes.
     */
    private val mapCovariance = Matrix(COMPONENTS, COMPONENTS)

    /**
     * Gets the converter of a map frame: that of [reanchoring] when it holds the frame. Otherwise
     * it is created, which allocates, only when the frame is not the one of the previous call.
     *
     * @param mapFrame geo-referenced map frame.
     * @return the converter of [mapFrame].
     * @throws IllegalArgumentException if [mapFrame] has no geo-reference.
     */
    fun converter(mapFrame: MapFrame): GeodeticMapConverter =
        reanchoring?.takeIf { it.holds(mapFrame) }?.converter(mapFrame)
            ?: cachedConverter?.takeIf { it.mapFrame === mapFrame }
            ?: GeodeticMapConverter(mapFrame).also { cachedConverter = it }

    /**
     * Converts a global fix into a fix of the map of a converter, with its timestamp, source
     * and profile.
     *
     * @param fix valid fix in global coordinates.
     * @param converter converter of the map.
     * @param result receives the map fix, 2D when [fix] is horizontal-only.
     */
    fun toMapFix(
        fix: GlobalPositionFixMeasurement,
        converter: GeodeticMapConverter,
        result: PositionFixMeasurement
    ) {
        val horizontalOnly = fix.horizontalOnly
        toMapPosition(fix, converter)
        val size = if (horizontalOnly) HORIZONTAL_COMPONENTS else COMPONENTS
        when (fix.covarianceAxes) {
            GlobalCovarianceAxes.NED -> {
                var source = fix.covariance
                if (horizontalOnly) {
                    // the down components are not checked and must not reach the rotation
                    horizontalCovariance.copyFrom(source)
                    removeVertical(horizontalCovariance)
                    source = horizontalCovariance
                }
                converter.rotateCovarianceNedToMap(source, mapCovariance)
            }

            GlobalCovarianceAxes.ECEF -> {
                converter.rotateCovarianceEcefToMap(fix.covariance, mapCovariance)
                if (horizontalOnly) {
                    removeVertical(mapCovariance)
                }
            }
        }
        CovarianceChecks.removeRotationResidue(mapCovariance, size)
        result.set(
            fix.timestampNs,
            fix.sourceId,
            point[0],
            point[1],
            if (horizontalOnly) Double.NaN else point[2],
            mapCovariance
        )
        result.setProfile(fix.profile)
    }

    /**
     * Builds a map frame whose geo-reference is the position of a fix: y axis not pointing down,
     * floor at the origin and x axis pointing east ([MapGeoReference.eastNorth]). The height of
     * the origin is 0 for a horizontal-only fix. It allocates.
     *
     * @param fix valid fix in global coordinates.
     * @return the map frame, or `null` when the fix has no geodetic coordinates (an ECEF position
     * near the centre of the Earth).
     */
    fun createMapFrame(fix: GlobalPositionFixMeasurement): MapFrame? {
        val latitude: Double
        val longitude: Double
        val height: Double
        when (fix.coordinateSystem) {
            GlobalCoordinateSystem.GEODETIC -> {
                latitude = fix.latitudeRadians
                longitude = fix.longitudeRadians
                height = fix.heightMeters
            }

            GlobalCoordinateSystem.ECEF -> {
                ECEFtoNEDPositionConverter.convertECEFtoNED(fix.x, fix.y, fix.z, geodetic)
                latitude = geodetic.latitude
                longitude = geodetic.longitude
                height = geodetic.height
            }
        }
        val originHeight = if (fix.horizontalOnly) 0.0 else height
        if (!(latitude.isFinite() && longitude.isFinite() && originHeight.isFinite())) {
            return null
        }
        return MapFrame.libraryCreated(
            MapGeoReference.eastNorth(latitude, longitude, originHeight)
        )
    }

    /**
     * Stores in [point] the map position of a fix, placing a horizontal-only one at the height of
     * the floor of the map.
     *
     * @param fix fix in global coordinates.
     * @param converter converter of the map.
     * @throws IllegalArgumentException if the map of [converter] has no geo-reference, which a
     * converter cannot have.
     */
    private fun toMapPosition(fix: GlobalPositionFixMeasurement, converter: GeodeticMapConverter) {
        val mapFrame = converter.mapFrame
        val geoReference = requireNotNull(mapFrame.geoReference) {
            "mapFrame must have a geo-reference"
        }
        val floorHeight = geoReference.heightMeters + mapFrame.floorHeightMeters
        when (fix.coordinateSystem) {
            GlobalCoordinateSystem.GEODETIC -> converter.geodeticToMap(
                fix.latitudeRadians,
                fix.longitudeRadians,
                if (fix.horizontalOnly) floorHeight else fix.heightMeters,
                point
            )

            GlobalCoordinateSystem.ECEF -> if (fix.horizontalOnly) {
                converter.ecefToGeodetic(fix.x, fix.y, fix.z, geodetic)
                converter.geodeticToMap(geodetic.latitude, geodetic.longitude, floorHeight, point)
            } else {
                converter.ecefToMap(fix.x, fix.y, fix.z, point)
            }
        }
    }

    /**
     * Sets to zero the third row and column of a 3x3 covariance, its vertical components.
     *
     * @param covariance 3x3 covariance, modified in place.
     */
    private fun removeVertical(covariance: Matrix) {
        for (i in 0 until COMPONENTS) {
            covariance.setElementAt(i, HORIZONTAL_COMPONENTS, 0.0)
            covariance.setElementAt(HORIZONTAL_COMPONENTS, i, 0.0)
        }
    }

    /**
     * Constants of the conversions.
     */
    private companion object {
        /**
         * Number of components of a position, and size of a covariance.
         */
        const val COMPONENTS = 3

        /**
         * Number of horizontal components, and index of the vertical one.
         */
        const val HORIZONTAL_COMPONENTS = 2
    }
}
