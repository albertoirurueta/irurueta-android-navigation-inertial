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
import com.irurueta.navigation.frames.CoordinateTransformation
import com.irurueta.navigation.frames.ECEFPosition
import com.irurueta.navigation.frames.ECEFVelocity
import com.irurueta.navigation.frames.NEDPosition
import com.irurueta.navigation.frames.NEDVelocity
import org.junit.Assert.assertEquals
import org.junit.Assert.assertSame
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Assume
import org.junit.Test
import java.lang.management.ManagementFactory
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.floor
import kotlin.math.log10
import kotlin.math.pow
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.math.tan

class GeodeticMapConverterTest {

    @Test
    fun constructor_withoutGeoReference_throws() {
        assertThrows(IllegalArgumentException::class.java) { GeodeticMapConverter(MapFrame()) }
    }

    @Test
    fun constructor_keepsTheMapFrameAndEvaluatesTheOrigin() {
        val latitude = Math.toRadians(45.0)
        val longitude = 0.3
        val bearing = Math.toRadians(30.0)
        val frame = MapFrame(
            floorHeightMeters = 7.0,
            geoReference = MapGeoReference(latitude, longitude, 120.0, bearing)
        )

        val converter = GeodeticMapConverter(frame)

        assertSame(frame, converter.mapFrame)
        assertEquals(0.0, converter.trueNorthAlignment.x, 0.0)
        assertEquals(0.0, converter.trueNorthAlignment.y, 0.0)
        assertEquals(0.0, converter.trueNorthAlignment.height, 0.0)
        assertEquals(bearing, converter.trueNorthAlignment.yawRad, 0.0)

        // C_n^e as a quaternion is the matrix of irurueta-navigation
        val expected = CoordinateTransformation.nedToEcefMatrix(latitude, longitude)
        val rotation = converter.nedToEcefRotation.asInhomogeneousMatrix()
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                assertEquals(expected.getElementAt(i, j), rotation.getElementAt(i, j), 1e-12)
            }
        }

        // the origin of the map is at floor level
        val ecef = ECEFPosition()
        val origin = ECEFPosition()
        converter.mapToEcef(0.0, 0.0, 0.0, ecef)
        converter.geodeticToEcef(latitude, longitude, 127.0, origin)
        assertEquals(origin.x, ecef.x, 0.0)
        assertEquals(origin.y, ecef.y, 0.0)
        assertEquals(origin.z, ecef.z, 0.0)
    }

    @Test
    fun geodeticToEcef_equator_matchesTheClosedForm() {
        val converter = GeodeticMapConverter(frame(45.0, 30.0, false))
        val ecef = ECEFPosition()

        converter.geodeticToEcef(0.0, 0.0, 0.0, ecef)
        assertEquals(WGS84_A, ecef.x, MILLIMETER)
        assertEquals(0.0, ecef.y, MILLIMETER)
        assertEquals(0.0, ecef.z, MILLIMETER)

        converter.geodeticToEcef(NEDPosition(0.0, 0.0, 0.0), ecef)
        assertEquals(WGS84_A, ecef.x, MILLIMETER)
        assertEquals(0.0, ecef.y, MILLIMETER)
        assertEquals(0.0, ecef.z, MILLIMETER)

        converter.geodeticDegreesToEcef(0.0, 90.0, 10.0, ecef)
        assertEquals(0.0, ecef.x, MILLIMETER)
        assertEquals(WGS84_A + 10.0, ecef.y, MILLIMETER)
        assertEquals(0.0, ecef.z, MILLIMETER)
    }

    @Test
    fun geodeticToEcef_pole_matchesTheClosedForm() {
        val converter = GeodeticMapConverter(frame(45.0, 30.0, false))
        val ecef = ECEFPosition()

        converter.geodeticToEcef(Math.PI / 2.0, 0.0, 0.0, ecef)
        assertEquals(0.0, ecef.x, MILLIMETER)
        assertEquals(0.0, ecef.y, MILLIMETER)
        assertEquals(WGS84_B, ecef.z, MILLIMETER)

        converter.geodeticDegreesToEcef(-90.0, 0.0, 0.0, ecef)
        assertEquals(0.0, ecef.x, MILLIMETER)
        assertEquals(0.0, ecef.y, MILLIMETER)
        assertEquals(-WGS84_B, ecef.z, MILLIMETER)
    }

    @Test
    fun ecefToGeodetic_pole_isFinite() {
        val converter = GeodeticMapConverter(frame(45.0, 30.0, false))
        val geodetic = NEDPosition()

        converter.ecefToGeodetic(0.0, 0.0, WGS84_B, geodetic)
        assertEquals(Math.PI / 2.0, geodetic.latitude, 1e-9)
        assertTrue(geodetic.longitude.isFinite())
        assertEquals(0.0, geodetic.height, MILLIMETER)

        converter.ecefToGeodetic(ECEFPosition(0.0, 0.0, -WGS84_B - 5.0), geodetic)
        assertEquals(-Math.PI / 2.0, geodetic.latitude, 1e-9)
        assertTrue(geodetic.longitude.isFinite())
        assertEquals(5.0, geodetic.height, MILLIMETER)
    }

    @Test
    fun ecefToGeodetic_equator_matchesTheClosedForm() {
        val converter = GeodeticMapConverter(frame(45.0, 30.0, false))
        val geodetic = NEDPosition()

        converter.ecefToGeodetic(0.0, WGS84_A + 25.0, 0.0, geodetic)

        assertEquals(0.0, geodetic.latitude, 1e-10)
        assertEquals(Math.PI / 2.0, geodetic.longitude, 1e-10)
        assertEquals(25.0, geodetic.height, MILLIMETER)
    }

    @Test
    fun geodeticToMap_100mNorthAndEastOfAnEquatorialOrigin_matchesTheClosedForm() {
        // at the equator the meridian radius of curvature is a (1 - e²) and the transverse one a
        val deltaLatitude = 100.0 / (WGS84_A * (1.0 - WGS84_E2))
        val deltaLongitude = 100.0 / WGS84_A
        // the surface drops below the tangent plane by d² / (2 radius)
        val dropNorth = 100.0 * 100.0 / (2.0 * WGS84_A * (1.0 - WGS84_E2))
        val dropEast = 100.0 * 100.0 / (2.0 * WGS84_A)
        val map = DoubleArray(3)

        // x east, y north
        val eastNorth = GeodeticMapConverter(
            MapFrame(geoReference = MapGeoReference.eastNorth(0.0, 0.0, 0.0))
        )
        eastNorth.geodeticToMap(deltaLatitude, 0.0, 0.0, map)
        assertEquals(0.0, map[0], MILLIMETER)
        assertEquals(100.0, map[1], MILLIMETER)
        assertEquals(-dropNorth, map[2], 1e-5)
        eastNorth.geodeticToMap(0.0, deltaLongitude, 0.0, map)
        assertEquals(100.0, map[0], MILLIMETER)
        assertEquals(0.0, map[1], MILLIMETER)
        assertEquals(-dropEast, map[2], 1e-5)

        // x north: y is west when right-handed and east with the image convention
        for (yDown in booleanArrayOf(false, true)) {
            val north = GeodeticMapConverter(
                MapFrame(yDown = yDown, geoReference = MapGeoReference(0.0, 0.0))
            )
            north.geodeticToMap(NEDPosition(deltaLatitude, 0.0, 0.0), map)
            assertEquals(100.0, map[0], MILLIMETER)
            assertEquals(0.0, map[1], MILLIMETER)
            north.geodeticDegreesToMap(0.0, Math.toDegrees(deltaLongitude), 0.0, map)
            assertEquals(0.0, map[0], MILLIMETER)
            assertEquals(if (yDown) 100.0 else -100.0, map[1], MILLIMETER)
        }

        // and the ECEF position of the east point, also in closed form
        val ecef = ECEFPosition()
        eastNorth.mapToEcef(100.0, 0.0, -dropEast, ecef)
        assertEquals(WGS84_A * cos(deltaLongitude), ecef.x, MILLIMETER)
        assertEquals(WGS84_A * sin(deltaLongitude), ecef.y, MILLIMETER)
        assertEquals(0.0, ecef.z, MILLIMETER)
    }

    @Test
    fun geodeticToMap_eastNorthReference_mapsTheOriginAnd10mEast() {
        val longitude = -0.4
        val height = 35.0
        val map = DoubleArray(3)
        for (latitudeDegrees in LATITUDES_DEGREES) {
            val latitude = Math.toRadians(latitudeDegrees)
            // transverse radius of curvature (Groves 2.105), written here on purpose
            val sinLatitude = sin(latitude)
            val transverseRadius = WGS84_A / sqrt(1.0 - WGS84_E2 * sinLatitude * sinLatitude)
            val deltaLongitude = 10.0 / ((transverseRadius + height) * cos(latitude))

            val references = arrayOf(
                MapGeoReference.eastNorth(latitude, longitude, height),
                MapGeoReference.eastNorth(NEDPosition(latitude, longitude, height))
            )
            for (reference in references) {
                val converter = GeodeticMapConverter(MapFrame(geoReference = reference))

                converter.geodeticToMap(latitude, longitude, height, map)
                assertEquals(0.0, map[0], MILLIMETER)
                assertEquals(0.0, map[1], MILLIMETER)
                assertEquals(0.0, map[2], MILLIMETER)

                converter.geodeticToMap(latitude, longitude + deltaLongitude, height, map)
                assertEquals(10.0, map[0], MILLIMETER)
                assertEquals(0.0, map[1], MILLIMETER)
                assertEquals(0.0, map[2], MILLIMETER)
            }
        }
    }

    @Test
    fun mapToGeodetic_andBack_within1mm() {
        val geodetic = NEDPosition()
        val map = DoubleArray(3)
        forEachFrame { frame ->
            val converter = GeodeticMapConverter(frame)
            for (point in MAP_POINTS) {
                converter.mapToGeodetic(point[0], point[1], point[2], geodetic)
                converter.geodeticToMap(geodetic, map)

                assertEquals(point[0], map[0], MILLIMETER)
                assertEquals(point[1], map[1], MILLIMETER)
                assertEquals(point[2], map[2], MILLIMETER)
            }
        }
    }

    @Test
    fun mapToEcef_andBack_within1mm() {
        val ecef = ECEFPosition()
        val ecefArray = DoubleArray(3)
        val map = DoubleArray(3)
        forEachFrame { frame ->
            val converter = GeodeticMapConverter(frame)
            for (point in MAP_POINTS) {
                converter.mapToEcef(point[0], point[1], point[2], ecef)
                converter.ecefToMap(ecef, map)

                assertEquals(point[0], map[0], MILLIMETER)
                assertEquals(point[1], map[1], MILLIMETER)
                assertEquals(point[2], map[2], MILLIMETER)

                // both representations of the result are the same values
                converter.mapToEcef(point[0], point[1], point[2], ecefArray)
                assertEquals(ecef.x, ecefArray[0], 0.0)
                assertEquals(ecef.y, ecefArray[1], 0.0)
                assertEquals(ecef.z, ecefArray[2], 0.0)
                converter.ecefToMap(ecefArray[0], ecefArray[1], ecefArray[2], ecefArray)
                assertEquals(map[0], ecefArray[0], 0.0)
                assertEquals(map[1], ecefArray[1], 0.0)
                assertEquals(map[2], ecefArray[2], 0.0)
            }
        }
    }

    @Test
    fun geodeticToMap_andBack_within1mm() {
        val geodetic = NEDPosition()
        val map = DoubleArray(3)
        forEachFrame { frame ->
            val converter = GeodeticMapConverter(frame)
            val reference = requireNotNull(frame.geoReference)
            val cosLatitude = cos(reference.latitudeRadians)
            for (offset in GEODETIC_OFFSETS) {
                // offsets in meters north, east and up, within 1 km of the origin
                val latitude = reference.latitudeRadians + offset[0] / EARTH_RADIUS
                val longitude = reference.longitudeRadians + offset[1] / (EARTH_RADIUS * cosLatitude)
                val height = reference.heightMeters + frame.floorHeightMeters + offset[2]

                converter.geodeticToMap(latitude, longitude, height, map)
                assertTrue(sqrt(map[0] * map[0] + map[1] * map[1]) < 1100.0)
                converter.mapToGeodetic(map[0], map[1], map[2], geodetic)

                assertEquals(0.0, (geodetic.latitude - latitude) * EARTH_RADIUS, MILLIMETER)
                assertEquals(
                    0.0,
                    (geodetic.longitude - longitude) * EARTH_RADIUS * cosLatitude,
                    MILLIMETER
                )
                assertEquals(height, geodetic.height, MILLIMETER)
            }
        }
    }

    @Test
    fun ecefToMap_andBack_within1mm() {
        val origin = ECEFPosition()
        val ecef = ECEFPosition()
        val map = DoubleArray(3)
        forEachFrame { frame ->
            val converter = GeodeticMapConverter(frame)
            converter.mapToEcef(0.0, 0.0, 0.0, origin)
            for (offset in GEODETIC_OFFSETS) {
                // any ECEF point within 1 km of the origin
                val x = origin.x + offset[0]
                val y = origin.y + offset[1]
                val z = origin.z + 10.0 * offset[2]

                converter.ecefToMap(x, y, z, map)
                converter.mapToEcef(map[0], map[1], map[2], ecef)

                assertEquals(x, ecef.x, MILLIMETER)
                assertEquals(y, ecef.y, MILLIMETER)
                assertEquals(z, ecef.z, MILLIMETER)
            }
        }
    }

    @Test
    fun ecefToMap_keepsDistances() {
        val origin = ECEFPosition()
        val map = DoubleArray(3)
        forEachFrame { frame ->
            val converter = GeodeticMapConverter(frame)
            converter.mapToEcef(0.0, 0.0, 0.0, origin)

            converter.ecefToMap(origin.x + 300.0, origin.y - 400.0, origin.z + 1200.0, map)

            // a rigid transformation: the distance to the origin is the same in both frames
            assertEquals(1300.0, norm(map), 1e-6)
        }
    }

    @Test
    fun mapToGeodetic_floorPointsFarFromTheOrigin_areAboveTheEllipsoidAsDocumented() {
        val geodetic = NEDPosition()
        for ((latitudeIndex, latitude) in LATITUDES_DEGREES.withIndex()) {
            // x to the north and y to the east
            val frame = frame(latitude, 0.0, true)
            val converter = GeodeticMapConverter(frame)
            val floorHeight = frame.geoReference!!.heightMeters + frame.floorHeightMeters
            for ((distanceIndex, distance) in TANGENT_PLANE_DISTANCES.withIndex()) {
                val message = "latitude $latitude, distance $distance"

                converter.mapToGeodetic(distance, 0.0, 0.0, geodetic)
                val north = geodetic.height - floorHeight
                converter.mapToGeodetic(0.0, distance, 0.0, geodetic)
                val east = geodetic.height - floorHeight

                // the values of the table of the KDoc and of external-measurements.adoc
                assertQuoted(
                    message,
                    FLOOR_HEIGHTS_ABOVE_ELLIPSOID[latitudeIndex][distanceIndex],
                    if (distanceIndex == 0) 2 else 3,
                    north
                )
                // a point to the east is at most 0.7 % lower than one to the north
                assertTrue(message, east <= north * (1.0 + 1e-3))
                assertTrue(message, east >= north * (1.0 - 7e-3))
                // d² / 2R within 1 %
                val approximate = distance * distance / (2.0 * EARTH_RADIUS)
                assertEquals(message, approximate, north, 1e-2 * approximate)
                assertEquals(message, approximate, east, 1e-2 * approximate)
            }
        }
    }

    @Test
    fun geodeticToMap_northFarFromTheOrigin_isTurnedFromMapNorthAsDocumented() {
        val geodetic = NEDPosition()
        for ((latitudeIndex, latitude) in LATITUDES_DEGREES.withIndex()) {
            // x to the north and y to the east
            val converter = GeodeticMapConverter(frame(latitude, 0.0, true))
            for ((distanceIndex, distance) in TANGENT_PLANE_DISTANCES.withIndex()) {
                val message = "latitude $latitude, distance $distance"

                // a point to the east: the meridian there leans towards the pole, to the west
                converter.mapToGeodetic(0.0, distance, 0.0, geodetic)
                val east = Math.toDegrees(northTurn(converter, geodetic))
                // a point to the north is on the meridian of the origin: no turn
                converter.mapToGeodetic(distance, 0.0, 0.0, geodetic)
                val north = Math.toDegrees(northTurn(converter, geodetic))

                // the values of the table of the KDoc and of external-measurements.adoc
                val quoted = NORTH_TURNS_DEGREES[latitudeIndex][distanceIndex]
                if (quoted == 0.0) {
                    assertEquals(message, 0.0, east, NO_TURN_TOLERANCE_DEGREES)
                } else {
                    assertTrue(message, east < 0.0)
                    assertQuoted(message, quoted, 3, -east)
                    // d tan φ / R within 1 %
                    val approximate = Math.toDegrees(
                        distance * tan(Math.toRadians(latitude)) / EARTH_RADIUS
                    )
                    assertEquals(message, approximate, -east, 1e-2 * approximate)
                }
                assertEquals(message, 0.0, north, NO_TURN_TOLERANCE_DEGREES)
            }
        }
    }

    @Test
    fun nedToEcefVelocity_equatorialOrigin_matchesTheAxes() {
        // at latitude 0 and longitude 0: north is +z, east is +y and down is -x
        val converter = GeodeticMapConverter(MapFrame(geoReference = MapGeoReference(0.0, 0.0)))
        val result = DoubleArray(3)

        converter.nedToEcefVelocity(1.0, 0.0, 0.0, result)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 1.0), result, 1e-15)
        converter.nedToEcefVelocity(0.0, 1.0, 0.0, result)
        assertArrayEquals(doubleArrayOf(0.0, 1.0, 0.0), result, 1e-15)
        converter.nedToEcefVelocity(0.0, 0.0, 1.0, result)
        assertArrayEquals(doubleArrayOf(-1.0, 0.0, 0.0), result, 1e-15)

        // map x north and y west (right-handed), height up
        converter.mapToEcefVelocity(1.0, 0.0, 0.0, result)
        assertArrayEquals(doubleArrayOf(0.0, 0.0, 1.0), result, 1e-15)
        converter.mapToEcefVelocity(0.0, 1.0, 0.0, result)
        assertArrayEquals(doubleArrayOf(0.0, -1.0, 0.0), result, 1e-15)
        converter.mapToEcefVelocity(0.0, 0.0, 1.0, result)
        assertArrayEquals(doubleArrayOf(1.0, 0.0, 0.0), result, 1e-15)
    }

    @Test
    fun mapToNedVelocity_usesTheBearingOfTheXAxis() {
        // x axis 30 degrees clockwise from north
        val result = DoubleArray(3)
        val ned = NEDVelocity()
        for (yDown in booleanArrayOf(false, true)) {
            val converter = GeodeticMapConverter(frame(45.0, 30.0, yDown))

            converter.mapToNedVelocity(2.0, 0.0, 0.5, result)
            assertEquals(2.0 * cos(Math.toRadians(30.0)), result[0], 1e-12)
            assertEquals(2.0 * sin(Math.toRadians(30.0)), result[1], 1e-12)
            assertEquals(-0.5, result[2], 0.0)

            converter.mapToNedVelocity(2.0, 0.0, 0.5, ned)
            assertEquals(result[0], ned.vn, 0.0)
            assertEquals(result[1], ned.ve, 0.0)
            assertEquals(result[2], ned.vd, 0.0)
        }
    }

    @Test
    fun velocities_roundTripThroughEveryPair_keepValueAndNorm() {
        val a = DoubleArray(3)
        val b = DoubleArray(3)
        forEachFrame { frame ->
            val converter = GeodeticMapConverter(frame)
            for (v in VELOCITIES) {
                val speed = norm(v)

                converter.mapToNedVelocity(v[0], v[1], v[2], a)
                assertEquals(speed, norm(a), VELOCITY_TOLERANCE)
                converter.nedToMapVelocity(a[0], a[1], a[2], b)
                assertArrayEquals(v, b, VELOCITY_TOLERANCE)

                converter.mapToEcefVelocity(v[0], v[1], v[2], a)
                assertEquals(speed, norm(a), VELOCITY_TOLERANCE)
                converter.ecefToMapVelocity(a[0], a[1], a[2], b)
                assertArrayEquals(v, b, VELOCITY_TOLERANCE)

                converter.nedToEcefVelocity(v[0], v[1], v[2], a)
                assertEquals(speed, norm(a), VELOCITY_TOLERANCE)
                converter.ecefToNedVelocity(a[0], a[1], a[2], b)
                assertArrayEquals(v, b, VELOCITY_TOLERANCE)

                // the other direction of each pair
                converter.nedToMapVelocity(v[0], v[1], v[2], a)
                assertEquals(speed, norm(a), VELOCITY_TOLERANCE)
                converter.mapToNedVelocity(a[0], a[1], a[2], b)
                assertArrayEquals(v, b, VELOCITY_TOLERANCE)

                converter.ecefToMapVelocity(v[0], v[1], v[2], a)
                assertEquals(speed, norm(a), VELOCITY_TOLERANCE)
                converter.mapToEcefVelocity(a[0], a[1], a[2], b)
                assertArrayEquals(v, b, VELOCITY_TOLERANCE)

                converter.ecefToNedVelocity(v[0], v[1], v[2], a)
                assertEquals(speed, norm(a), VELOCITY_TOLERANCE)
                converter.nedToEcefVelocity(a[0], a[1], a[2], b)
                assertArrayEquals(v, b, VELOCITY_TOLERANCE)
            }
        }
    }

    @Test
    fun velocities_typedOverloads_matchTheArrays() {
        val converter = GeodeticMapConverter(frame(80.0, 30.0, true))
        val v = VELOCITIES[1]
        val expected = DoubleArray(3)
        val result = DoubleArray(3)
        val ned = NEDVelocity()
        val ecef = ECEFVelocity()

        converter.nedToMapVelocity(v[0], v[1], v[2], expected)
        converter.nedToMapVelocity(NEDVelocity(v[0], v[1], v[2]), result)
        assertArrayEquals(expected, result, 0.0)

        converter.mapToEcefVelocity(v[0], v[1], v[2], expected)
        converter.mapToEcefVelocity(v[0], v[1], v[2], ecef)
        assertArrayEquals(expected, doubleArrayOf(ecef.vx, ecef.vy, ecef.vz), 0.0)

        converter.ecefToMapVelocity(v[0], v[1], v[2], expected)
        converter.ecefToMapVelocity(ECEFVelocity(v[0], v[1], v[2]), result)
        assertArrayEquals(expected, result, 0.0)

        converter.nedToEcefVelocity(v[0], v[1], v[2], expected)
        converter.nedToEcefVelocity(NEDVelocity(v[0], v[1], v[2]), ecef)
        assertArrayEquals(expected, doubleArrayOf(ecef.vx, ecef.vy, ecef.vz), 0.0)

        converter.ecefToNedVelocity(v[0], v[1], v[2], expected)
        converter.ecefToNedVelocity(ECEFVelocity(v[0], v[1], v[2]), ned)
        assertArrayEquals(expected, doubleArrayOf(ned.vn, ned.ve, ned.vd), 0.0)
    }

    @Test
    fun mapToEcefVelocity_isTheDifferenceOfTwoPositions() {
        val start = ECEFPosition()
        val end = ECEFPosition()
        val velocity = DoubleArray(3)
        forEachFrame { frame ->
            val converter = GeodeticMapConverter(frame)
            val v = VELOCITIES[0]

            // a point that moves with the velocity v for one second
            converter.mapToEcef(10.0, -20.0, 1.0, start)
            converter.mapToEcef(10.0 + v[0], -20.0 + v[1], 1.0 + v[2], end)
            converter.mapToEcefVelocity(v[0], v[1], v[2], velocity)

            assertEquals(end.x - start.x, velocity[0], 1e-8)
            assertEquals(end.y - start.y, velocity[1], 1e-8)
            assertEquals(end.z - start.z, velocity[2], 1e-8)
        }
    }

    @Test
    fun rotateCovarianceNedToEcef_matchesTheMatrixProduct() {
        forEachFrame { frame ->
            val converter = GeodeticMapConverter(frame)
            val reference = requireNotNull(frame.geoReference)
            val rotation = CoordinateTransformation.nedToEcefMatrix(
                reference.latitudeRadians,
                reference.longitudeRadians
            )
            val covariance = covariance()
            val result = Matrix(3, 3)

            converter.rotateCovarianceNedToEcef(covariance, result)
            val expected = rotation.multiplyAndReturnNew(covariance)
                .multiplyAndReturnNew(rotation.transposeAndReturnNew())
            assertMatrixEquals(expected, result)
            assertSymmetric(result)

            converter.rotateCovarianceEcefToNed(covariance, result)
            val expectedBack = rotation.transposeAndReturnNew().multiplyAndReturnNew(covariance)
                .multiplyAndReturnNew(rotation)
            assertMatrixEquals(expectedBack, result)
            assertSymmetric(result)
        }
    }

    @Test
    fun rotateCovarianceMapToNed_matchesTheVarianceAlongTheAxes() {
        // x axis east: the variance along x becomes the east variance
        val converter = GeodeticMapConverter(
            MapFrame(geoReference = MapGeoReference.eastNorth(0.5, 0.2))
        )
        val covariance = Matrix(3, 3)
        covariance.setElementAt(0, 0, 4.0)
        covariance.setElementAt(1, 1, 9.0)
        covariance.setElementAt(2, 2, 16.0)
        val result = Matrix(3, 3)

        converter.rotateCovarianceMapToNed(covariance, result)

        assertEquals(9.0, result.getElementAt(0, 0), 1e-12)
        assertEquals(4.0, result.getElementAt(1, 1), 1e-12)
        assertEquals(16.0, result.getElementAt(2, 2), 1e-12)
        assertEquals(0.0, result.getElementAt(0, 1), 1e-12)
        assertSymmetric(result)
    }

    @Test
    fun covariances_roundTripThroughEveryPair_keepValueAndSymmetry() {
        val covariance = covariance()
        val rotated = Matrix(3, 3)
        val back = Matrix(3, 3)
        forEachFrame { frame ->
            val converter = GeodeticMapConverter(frame)

            converter.rotateCovarianceMapToNed(covariance, rotated)
            assertSymmetric(rotated)
            assertEquals(trace(covariance), trace(rotated), 1e-9)
            converter.rotateCovarianceNedToMap(rotated, back)
            assertSymmetric(back)
            assertMatrixEquals(covariance, back)

            converter.rotateCovarianceMapToEcef(covariance, rotated)
            assertSymmetric(rotated)
            assertEquals(trace(covariance), trace(rotated), 1e-9)
            converter.rotateCovarianceEcefToMap(rotated, back)
            assertSymmetric(back)
            assertMatrixEquals(covariance, back)

            converter.rotateCovarianceNedToEcef(covariance, rotated)
            assertSymmetric(rotated)
            assertEquals(trace(covariance), trace(rotated), 1e-9)
            converter.rotateCovarianceEcefToNed(rotated, back)
            assertSymmetric(back)
            assertMatrixEquals(covariance, back)

            // the other direction of each pair
            converter.rotateCovarianceNedToMap(covariance, rotated)
            converter.rotateCovarianceMapToNed(rotated, back)
            assertSymmetric(back)
            assertMatrixEquals(covariance, back)

            converter.rotateCovarianceEcefToMap(covariance, rotated)
            converter.rotateCovarianceMapToEcef(rotated, back)
            assertSymmetric(back)
            assertMatrixEquals(covariance, back)

            converter.rotateCovarianceEcefToNed(covariance, rotated)
            converter.rotateCovarianceNedToEcef(rotated, back)
            assertSymmetric(back)
            assertMatrixEquals(covariance, back)
        }
    }

    @Test
    fun covariances_mapToEcef_isMapToNedThenNedToEcef() {
        val converter = GeodeticMapConverter(frame(45.0, 30.0, true))
        val covariance = covariance()
        val ned = Matrix(3, 3)
        val expected = Matrix(3, 3)
        val result = Matrix(3, 3)

        converter.rotateCovarianceMapToNed(covariance, ned)
        converter.rotateCovarianceNedToEcef(ned, expected)
        converter.rotateCovarianceMapToEcef(covariance, result)
        assertMatrixEquals(expected, result)

        converter.rotateCovarianceEcefToNed(covariance, ned)
        converter.rotateCovarianceNedToMap(ned, expected)
        converter.rotateCovarianceEcefToMap(covariance, result)
        assertMatrixEquals(expected, result)
    }

    @Test
    fun covariances_sameMatrixAsInputAndResult_matchSeparateMatrices() {
        val converter = GeodeticMapConverter(frame(45.0, 30.0, true))
        val rotations: List<(Matrix, Matrix) -> Unit> = listOf(
            converter::rotateCovarianceMapToNed,
            converter::rotateCovarianceNedToMap,
            converter::rotateCovarianceMapToEcef,
            converter::rotateCovarianceEcefToMap,
            converter::rotateCovarianceNedToEcef,
            converter::rotateCovarianceEcefToNed
        )
        for (rotation in rotations) {
            val expected = Matrix(3, 3)
            rotation(covariance(), expected)
            val inPlace = covariance()

            rotation(inPlace, inPlace)

            for (i in 0 until 3) {
                for (j in 0 until 3) {
                    assertEquals(expected.getElementAt(i, j), inPlace.getElementAt(i, j), 0.0)
                }
            }
        }
    }

    @Test
    fun covariances_notSymmetricInput_resultIsSymmetric() {
        val converter = GeodeticMapConverter(frame(45.0, 30.0, false))
        val covariance = covariance()
        covariance.setElementAt(0, 1, covariance.getElementAt(0, 1) + 1e-9)
        val result = Matrix(3, 3)

        converter.rotateCovarianceNedToEcef(covariance, result)
        assertSymmetric(result)
        converter.rotateCovarianceMapToNed(covariance, result)
        assertSymmetric(result)
        converter.rotateCovarianceEcefToMap(covariance, result)
        assertSymmetric(result)
    }

    @Test
    fun covariances_not3x3_throw() {
        val converter = GeodeticMapConverter(frame(45.0, 30.0, false))
        val good = covariance()
        val bad = Matrix(2, 2)
        val rotations: List<(Matrix, Matrix) -> Unit> = listOf(
            converter::rotateCovarianceMapToNed,
            converter::rotateCovarianceNedToMap,
            converter::rotateCovarianceMapToEcef,
            converter::rotateCovarianceEcefToMap,
            converter::rotateCovarianceNedToEcef,
            converter::rotateCovarianceEcefToNed
        )
        for (rotation in rotations) {
            assertThrows(IllegalArgumentException::class.java) { rotation(bad, Matrix(3, 3)) }
            assertThrows(IllegalArgumentException::class.java) { rotation(good, Matrix(3, 4)) }
        }
    }

    @Test
    fun arrays_shorterThan3_throw() {
        val converter = GeodeticMapConverter(frame(45.0, 30.0, false))
        val short = DoubleArray(2)
        val calls: List<() -> Unit> = listOf(
            { converter.geodeticToMap(0.7, 0.3, 0.0, short) },
            { converter.geodeticToMap(NEDPosition(0.7, 0.3, 0.0), short) },
            { converter.geodeticDegreesToMap(45.0, 17.0, 0.0, short) },
            { converter.ecefToMap(WGS84_A, 0.0, 0.0, short) },
            { converter.ecefToMap(ECEFPosition(WGS84_A, 0.0, 0.0), short) },
            { converter.mapToEcef(1.0, 2.0, 3.0, short) },
            { converter.mapToNedVelocity(1.0, 2.0, 3.0, short) },
            { converter.nedToMapVelocity(1.0, 2.0, 3.0, short) },
            { converter.nedToMapVelocity(NEDVelocity(1.0, 2.0, 3.0), short) },
            { converter.mapToEcefVelocity(1.0, 2.0, 3.0, short) },
            { converter.ecefToMapVelocity(1.0, 2.0, 3.0, short) },
            { converter.ecefToMapVelocity(ECEFVelocity(1.0, 2.0, 3.0), short) },
            { converter.nedToEcefVelocity(1.0, 2.0, 3.0, short) },
            { converter.ecefToNedVelocity(1.0, 2.0, 3.0, short) }
        )
        for (call in calls) {
            assertThrows(IllegalArgumentException::class.java) { call() }
        }
    }

    @Test
    fun refresh_afterMovingTheOrigin_givesTheResultsOfANewConverter() {
        for (latitude in LATITUDES_DEGREES) {
            for (yDown in booleanArrayOf(false, true)) {
                val frame = frame(10.0, 30.0, yDown)
                val converter = GeodeticMapConverter(frame)
                val geoReference = requireNotNull(frame.geoReference)

                geoReference.update(Math.toRadians(latitude), -1.2, 250.0)
                converter.refresh()

                val expected = GeodeticMapConverter(
                    MapFrame(
                        yDown = yDown,
                        floorHeightMeters = 7.0,
                        geoReference = MapGeoReference(
                            Math.toRadians(latitude),
                            -1.2,
                            250.0,
                            geoReference.northAngleRad
                        )
                    )
                )
                assertSameResults(expected, converter)
            }
        }
    }

    @Test
    fun refresh_allocatesNothing() {
        // the coverage agent instruments the code and allocates on its own
        Assume.assumeTrue(
            "coverage agent present",
            System.getProperty("jacoco-agent.destfile") == null &&
                    ManagementFactory.getRuntimeMXBean().inputArguments
                        .none { it.contains("jacoco") }
        )
        val frame = frame(45.0, 30.0, true)
        val converter = GeodeticMapConverter(frame)
        val geoReference = requireNotNull(frame.geoReference)
        val run = {
            for (i in 0 until 2_000) {
                geoReference.update(0.7854 + i * 1e-7, 0.3, 120.0)
                converter.refresh()
            }
        }
        repeat(5) { run() }

        assertEquals(0L, minAllocatedBytes { run() })
        assertTrue(converter.nedToEcefRotation.a.isFinite())
    }

    @Test
    fun conversions_allocateNothing() {
        // the coverage agent instruments the code and allocates on its own
        Assume.assumeTrue(
            "coverage agent present",
            System.getProperty("jacoco-agent.destfile") == null &&
                    ManagementFactory.getRuntimeMXBean().inputArguments
                        .none { it.contains("jacoco") }
        )
        val converter = GeodeticMapConverter(frame(45.0, 30.0, true))
        val array = DoubleArray(3)
        val geodetic = NEDPosition(0.7854, 0.3001, 130.0)
        val ecef = ECEFPosition()
        val nedVelocity = NEDVelocity(1.0, -2.0, 0.5)
        val ecefVelocity = ECEFVelocity(0.3, 0.2, -1.0)
        val covariance = covariance()
        val rotated = Matrix(3, 3)
        val run = {
            for (i in 0 until 2_000) {
                val offset = i * 1e-3
                converter.geodeticToEcef(0.7854, 0.3001, 130.0 + offset, ecef)
                converter.geodeticToEcef(geodetic, ecef)
                converter.geodeticDegreesToEcef(45.0, 17.2, offset, ecef)
                converter.ecefToGeodetic(ecef.x, ecef.y, ecef.z, geodetic)
                converter.ecefToGeodetic(ecef, geodetic)
                converter.geodeticToMap(0.7854, 0.3001, 130.0 + offset, array)
                converter.geodeticToMap(geodetic, array)
                converter.geodeticDegreesToMap(45.0, 17.2, offset, array)
                converter.mapToGeodetic(10.0 + offset, -3.0, 1.5, geodetic)
                converter.mapToEcef(10.0 + offset, -3.0, 1.5, ecef)
                converter.mapToEcef(10.0 + offset, -3.0, 1.5, array)
                converter.ecefToMap(ecef.x, ecef.y, ecef.z, array)
                converter.ecefToMap(ecef, array)

                converter.mapToNedVelocity(1.0, 2.0 + offset, 0.1, array)
                converter.mapToNedVelocity(1.0, 2.0 + offset, 0.1, nedVelocity)
                converter.nedToMapVelocity(1.0, 2.0 + offset, 0.1, array)
                converter.nedToMapVelocity(nedVelocity, array)
                converter.mapToEcefVelocity(1.0, 2.0 + offset, 0.1, array)
                converter.mapToEcefVelocity(1.0, 2.0 + offset, 0.1, ecefVelocity)
                converter.ecefToMapVelocity(1.0, 2.0 + offset, 0.1, array)
                converter.ecefToMapVelocity(ecefVelocity, array)
                converter.nedToEcefVelocity(1.0, 2.0 + offset, 0.1, array)
                converter.nedToEcefVelocity(nedVelocity, ecefVelocity)
                converter.ecefToNedVelocity(1.0, 2.0 + offset, 0.1, array)
                converter.ecefToNedVelocity(ecefVelocity, nedVelocity)

                converter.rotateCovarianceMapToNed(covariance, rotated)
                converter.rotateCovarianceNedToMap(covariance, rotated)
                converter.rotateCovarianceMapToEcef(covariance, rotated)
                converter.rotateCovarianceEcefToMap(covariance, rotated)
                converter.rotateCovarianceNedToEcef(covariance, rotated)
                converter.rotateCovarianceEcefToNed(rotated, rotated)
            }
        }
        // warm up, so that the measured windows run compiled code
        repeat(5) { run() }

        assertEquals(0L, minAllocatedBytes { run() })
        assertTrue(array[0].isFinite() && geodetic.latitude.isFinite())
    }

    /**
     * Asserts that two converters give exactly the same values for positions, velocities,
     * covariances and the rotation and alignment they keep.
     *
     * @param expected converter with the expected results.
     * @param actual converter under test.
     */
    private fun assertSameResults(expected: GeodeticMapConverter, actual: GeodeticMapConverter) {
        val e = expected.nedToEcefRotation
        val a = actual.nedToEcefRotation
        assertArrayEquals(
            doubleArrayOf(e.a, e.b, e.c),
            doubleArrayOf(a.a, a.b, a.c),
            0.0
        )
        assertEquals(e.d, a.d, 0.0)
        assertEquals(
            expected.trueNorthAlignment.yawRad,
            actual.trueNorthAlignment.yawRad,
            0.0
        )
        val expectedPoint = DoubleArray(3)
        val actualPoint = DoubleArray(3)
        for (point in MAP_POINTS) {
            expected.mapToEcef(point[0], point[1], point[2], expectedPoint)
            actual.mapToEcef(point[0], point[1], point[2], actualPoint)
            assertArrayEquals(expectedPoint, actualPoint, 0.0)

            val (x, y, z) = expectedPoint
            expected.ecefToMap(x, y, z, expectedPoint)
            actual.ecefToMap(x, y, z, actualPoint)
            assertArrayEquals(expectedPoint, actualPoint, 0.0)
        }
        expected.mapToEcefVelocity(1.0, -2.0, 0.5, expectedPoint)
        actual.mapToEcefVelocity(1.0, -2.0, 0.5, actualPoint)
        assertArrayEquals(expectedPoint, actualPoint, 0.0)
        val expectedCovariance = Matrix(3, 3)
        val actualCovariance = Matrix(3, 3)
        expected.rotateCovarianceMapToEcef(covariance(), expectedCovariance)
        actual.rotateCovarianceMapToEcef(covariance(), actualCovariance)
        assertMatrixEquals(expectedCovariance, actualCovariance)
    }

    /**
     * Runs a block for every combination of the latitudes, bearings of the x axis and senses of
     * the y axis of the acceptance criteria.
     *
     * @param block code to run with each map frame.
     */
    private fun forEachFrame(block: (MapFrame) -> Unit) {
        for (latitude in LATITUDES_DEGREES) {
            for (bearing in BEARINGS_DEGREES) {
                for (yDown in booleanArrayOf(false, true)) {
                    block(frame(latitude, bearing, yDown))
                }
            }
        }
    }

    /**
     * Builds a geo-referenced map frame with a floor above the height of its geo-reference.
     *
     * @param latitudeDegrees latitude of the map origin, in degrees.
     * @param bearingDegrees bearing of the map x axis, in degrees.
     * @param yDown sense of the map y axis.
     * @return the map frame.
     */
    private fun frame(latitudeDegrees: Double, bearingDegrees: Double, yDown: Boolean) = MapFrame(
        yDown = yDown,
        floorHeightMeters = 7.0,
        geoReference = MapGeoReference.fromDegrees(latitudeDegrees, 17.2, 120.0, bearingDegrees)
    )

    /**
     * Builds a symmetric positive definite covariance with correlations between every pair.
     *
     * @return a new 3x3 matrix.
     */
    private fun covariance(): Matrix {
        val values = doubleArrayOf(4.0, 1.0, 0.5, 1.0, 3.0, -0.7, 0.5, -0.7, 2.0)
        val result = Matrix(3, 3)
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                result.setElementAt(i, j, values[i * 3 + j])
            }
        }
        return result
    }

    /**
     * Euclidean norm of a vector of 3 components.
     *
     * @param v vector.
     * @return its norm.
     */
    private fun norm(v: DoubleArray): Double = sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])

    /**
     * Trace of a 3x3 matrix.
     *
     * @param matrix matrix.
     * @return the sum of its diagonal.
     */
    private fun trace(matrix: Matrix): Double =
        matrix.getElementAt(0, 0) + matrix.getElementAt(1, 1) + matrix.getElementAt(2, 2)

    /**
     * Asserts that the first 3 components of two arrays are equal within a tolerance.
     *
     * @param expected expected values.
     * @param actual actual values.
     * @param tolerance largest accepted absolute difference.
     */
    private fun assertArrayEquals(expected: DoubleArray, actual: DoubleArray, tolerance: Double) {
        for (i in 0 until 3) {
            assertEquals("component $i", expected[i], actual[i], tolerance)
        }
    }

    /**
     * Asserts that two 3x3 matrices are equal to 1e-9 relative to the largest expected element.
     *
     * @param expected expected matrix.
     * @param actual actual matrix.
     */
    private fun assertMatrixEquals(expected: Matrix, actual: Matrix) {
        var largest = 0.0
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                largest = maxOf(largest, abs(expected.getElementAt(i, j)))
            }
        }
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                assertEquals(
                    "element ($i, $j)",
                    expected.getElementAt(i, j),
                    actual.getElementAt(i, j),
                    RELATIVE_COVARIANCE_TOLERANCE * largest
                )
            }
        }
    }

    /**
     * Asserts that a 3x3 matrix is exactly symmetric.
     *
     * @param matrix matrix to check.
     */
    private fun assertSymmetric(matrix: Matrix) {
        for (i in 0 until 3) {
            for (j in i + 1 until 3) {
                assertEquals(matrix.getElementAt(i, j), matrix.getElementAt(j, i), 0.0)
            }
        }
    }

    /**
     * Angle of true north at a point, measured in the map from the map north (the x axis of a map
     * whose x axis points north at the origin and whose y axis points east), positive towards the
     * east. The direction of north is the difference of the map positions of two points of the
     * meridian of the point, at the same height and [MERIDIAN_STEP_RADIANS] of latitude at each
     * side of it.
     *
     * @param converter converter of a map with x to the north and y to the east.
     * @param position geodetic position of the point.
     * @return the angle, in radians.
     */
    private fun northTurn(converter: GeodeticMapConverter, position: NEDPosition): Double {
        val ahead = DoubleArray(3)
        val behind = DoubleArray(3)
        converter.geodeticToMap(
            position.latitude + MERIDIAN_STEP_RADIANS,
            position.longitude,
            position.height,
            ahead
        )
        converter.geodeticToMap(
            position.latitude - MERIDIAN_STEP_RADIANS,
            position.longitude,
            position.height,
            behind
        )
        return atan2(ahead[1] - behind[1], ahead[0] - behind[0])
    }

    /**
     * Asserts that a measured value is the value quoted in the documentation, within one unit of
     * the last significant digit quoted.
     *
     * @param message message of the failure.
     * @param quoted value quoted in the documentation, not zero.
     * @param significantDigits number of significant digits of the quoted value.
     * @param actual measured value.
     */
    private fun assertQuoted(
        message: String,
        quoted: Double,
        significantDigits: Int,
        actual: Double
    ) {
        val unit = 10.0.pow(floor(log10(abs(quoted))) - (significantDigits - 1))
        assertEquals(message, quoted, actual, unit)
    }

    private companion object {
        /**
         * Equatorial radius of the WGS84 ellipsoid, in meters. Written here, not read from the
         * library, so that the closed forms are independent of it.
         */
        const val WGS84_A = 6378137.0

        /**
         * Polar radius of the WGS84 ellipsoid, in meters.
         */
        const val WGS84_B = 6356752.314245

        /**
         * Square of the first eccentricity of the WGS84 ellipsoid.
         */
        const val WGS84_E2 = 6.69437999014e-3

        /**
         * Radius used to turn offsets in meters into angles and angle differences into meters.
         */
        const val EARTH_RADIUS = 6371000.0

        /**
         * One millimeter, in meters: the tolerance of the position criteria.
         */
        const val MILLIMETER = 1e-3

        /**
         * Tolerance of the velocity round trips, in m/s.
         */
        const val VELOCITY_TOLERANCE = 1e-12

        /**
         * Relative tolerance of the covariance round trips.
         */
        const val RELATIVE_COVARIANCE_TOLERANCE = 1e-9

        /**
         * Latitudes of the map origin of the acceptance criteria, in degrees.
         */
        val LATITUDES_DEGREES = doubleArrayOf(0.0, 45.0, 80.0)

        /**
         * Bearings of the map x axis of the acceptance criteria, in degrees: north, east and 30.
         */
        val BEARINGS_DEGREES = doubleArrayOf(0.0, 90.0, 30.0)

        /**
         * Horizontal distances from the map origin of the table of the tangent-plane error, in
         * meters.
         */
        val TANGENT_PLANE_DISTANCES = doubleArrayOf(10.0, 100.0, 500.0, 1000.0, 5000.0, 10000.0)

        /**
         * Height above the surface that has the geodetic height of the floor of a floor point to
         * the north of the origin, in meters, as quoted in the documentation: one row per
         * latitude of [LATITUDES_DEGREES] and one column per distance of
         * [TANGENT_PLANE_DISTANCES]. The first column has 2 significant digits and the others 3.
         */
        val FLOOR_HEIGHTS_ABOVE_ELLIPSOID = arrayOf(
            doubleArrayOf(7.9e-6, 7.89e-4, 0.0197, 0.0789, 1.97, 7.89),
            doubleArrayOf(7.9e-6, 7.85e-4, 0.0196, 0.0785, 1.96, 7.85),
            doubleArrayOf(7.8e-6, 7.82e-4, 0.0195, 0.0782, 1.95, 7.82)
        )

        /**
         * Angle between map north and true north at a point to the east of the origin, in
         * degrees and without sign, as quoted in the documentation (3 significant digits): one
         * row per latitude of [LATITUDES_DEGREES] and one column per distance of
         * [TANGENT_PLANE_DISTANCES].
         */
        val NORTH_TURNS_DEGREES = arrayOf(
            doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
            doubleArrayOf(8.97e-5, 8.97e-4, 0.00448, 0.00897, 0.0448, 0.0897),
            doubleArrayOf(5.08e-4, 0.00508, 0.0254, 0.0508, 0.254, 0.508)
        )

        /**
         * Half of the difference of latitude between the two points of a meridian that give the
         * direction of north, in radians (about 64 m at each side).
         */
        const val MERIDIAN_STEP_RADIANS = 1e-5

        /**
         * Largest angle accepted where north is not turned, in degrees.
         */
        const val NO_TURN_TOLERANCE_DEGREES = 1e-6

        /**
         * Map points `(x, y, height)` within 1 km of the origin, in meters.
         */
        val MAP_POINTS = arrayOf(
            doubleArrayOf(0.0, 0.0, 0.0),
            doubleArrayOf(0.5, 0.2, 1.0),
            doubleArrayOf(700.0, -700.0, 1.5),
            doubleArrayOf(-1000.0, 0.0, 10.0),
            doubleArrayOf(300.0, 900.0, -3.0),
            doubleArrayOf(0.0, -999.0, 25.0)
        )

        /**
         * Offsets within 1 km of the origin, in meters: north, east and up for the geodetic
         * points, and along the ECEF axes for the ECEF points.
         */
        val GEODETIC_OFFSETS = arrayOf(
            doubleArrayOf(0.0, 0.0, 0.0),
            doubleArrayOf(1.0, -2.0, 1.5),
            doubleArrayOf(600.0, 600.0, 5.0),
            doubleArrayOf(-950.0, 100.0, -2.0),
            doubleArrayOf(50.0, -990.0, 30.0)
        )

        /**
         * Velocities of a few m/s, in m/s.
         */
        val VELOCITIES = arrayOf(
            doubleArrayOf(1.2, -0.7, 0.3),
            doubleArrayOf(-3.0, 4.0, 0.0),
            doubleArrayOf(0.0, 0.0, -2.5),
            doubleArrayOf(0.01, 0.02, 5.0)
        )
    }
}
