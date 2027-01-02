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
import com.irurueta.navigation.frames.ECEFPosition
import com.irurueta.navigation.frames.NEDPosition
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotSame
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test

class GeoReferenceSupportTest {

    @Test
    fun converter_isCreatedOncePerMapFrame() {
        val support = GeoReferenceSupport()
        val frame = mapFrame()

        val converter = support.converter(frame)

        assertSame(frame, converter.mapFrame)
        assertSame(converter, support.converter(frame))
        assertNotSame(converter, support.converter(mapFrame()))
    }

    @Test
    fun converter_withoutGeoReference_throws() {
        assertThrows(IllegalArgumentException::class.java) {
            GeoReferenceSupport().converter(MapFrame())
        }
    }

    @Test
    fun toMapFix_geodeticAndEcefWithBothCovarianceAxes_givesTheMapFix() {
        val support = GeoReferenceSupport()
        val converter = support.converter(mapFrame())
        val nedCovariance = Matrix(3, 3).also {
            converter.rotateCovarianceMapToNed(MAP_COVARIANCE, it)
        }
        val ecefCovariance = Matrix(3, 3).also {
            converter.rotateCovarianceMapToEcef(MAP_COVARIANCE, it)
        }
        val geodetic = NEDPosition()
        converter.mapToGeodetic(X, Y, HEIGHT, geodetic)
        val ecef = ECEFPosition()
        converter.mapToEcef(X, Y, HEIGHT, ecef)
        val fix = GlobalPositionFixMeasurement()
        val result = PositionFixMeasurement()

        for (axes in GlobalCovarianceAxes.values()) {
            val covariance =
                if (axes == GlobalCovarianceAxes.NED) nedCovariance else ecefCovariance
            fix.setGeodetic(TIME, SOURCE, geodetic, covariance, axes)
            support.toMapFix(fix, converter, result)
            assertMapFix(result, HEIGHT, 3)

            fix.setEcef(TIME, SOURCE, ecef, covariance, axes)
            support.toMapFix(fix, converter, result)
            assertMapFix(result, HEIGHT, 3)
        }
    }

    @Test
    fun toMapFix_horizontalOnly_isA2dFixConvertedAtTheFloorHeight() {
        val support = GeoReferenceSupport()
        val converter = support.converter(mapFrame())
        val nedCovariance = Matrix(3, 3).also {
            converter.rotateCovarianceMapToNed(MAP_COVARIANCE, it)
        }
        // the down components of a horizontal-only fix are not checked and must not be used
        val garbage = Matrix(3, 3).also {
            it.copyFrom(nedCovariance)
            it.setElementAt(2, 2, Double.NaN)
            it.setElementAt(0, 2, Double.NaN)
            it.setElementAt(2, 0, Double.NaN)
        }
        val twoByTwo = Matrix(2, 2)
        for (i in 0 until 2) {
            for (j in 0 until 2) {
                twoByTwo.setElementAt(i, j, nedCovariance.getElementAt(i, j))
            }
        }
        val ecefCovariance = Matrix(3, 3).also {
            converter.rotateCovarianceMapToEcef(MAP_COVARIANCE, it)
        }
        val geodetic = NEDPosition()
        converter.mapToGeodetic(X, Y, 0.0, geodetic)
        // an ECEF position well above the floor: its height is replaced by that of the floor
        val ecef = ECEFPosition()
        converter.mapToEcef(X, Y, WRONG_HEIGHT, ecef)
        val fix = GlobalPositionFixMeasurement()
        val result = PositionFixMeasurement()

        fix.setGeodetic(TIME, SOURCE, geodetic.latitude, geodetic.longitude, garbage)
        support.toMapFix(fix, converter, result)
        assertMapFix(result, Double.NaN, 2)

        fix.setGeodetic(TIME, SOURCE, geodetic.latitude, geodetic.longitude, twoByTwo)
        support.toMapFix(fix, converter, result)
        assertMapFix(result, Double.NaN, 2)

        fix.setEcef(TIME, SOURCE, ecef, nedCovariance, GlobalCovarianceAxes.NED, true)
        support.toMapFix(fix, converter, result)
        assertMapFix(result, Double.NaN, 2)

        fix.setEcef(TIME, SOURCE, ecef, ecefCovariance, horizontalOnly = true)
        support.toMapFix(fix, converter, result)
        assertMapFix(result, Double.NaN, 2)
    }

    @Test
    fun toMapFix_keepsTheProfile() {
        val support = GeoReferenceSupport()
        val converter = support.converter(mapFrame())
        val geodetic = NEDPosition()
        converter.mapToGeodetic(X, Y, HEIGHT, geodetic)
        val fix = GlobalPositionFixMeasurement()
        fix.setGeodetic(TIME, SOURCE, geodetic, MAP_COVARIANCE)
        fix.setProfile(2)
        val result = PositionFixMeasurement()

        support.toMapFix(fix, converter, result)
        assertEquals(2, result.profile)

        fix.setGeodetic(TIME, SOURCE, geodetic, MAP_COVARIANCE)
        support.toMapFix(fix, converter, result)
        assertEquals(0, result.profile)
    }

    @Test
    fun createMapFrame_hasItsOriginAtTheFixAndTheXAxisEast() {
        val support = GeoReferenceSupport()
        val fix = GlobalPositionFixMeasurement()
        val ecef = ECEFPosition()
        support.converter(mapFrame())
            .geodeticToEcef(LATITUDE, LONGITUDE, ORIGIN_HEIGHT, ecef)

        fix.setGeodetic(TIME, SOURCE, LATITUDE, LONGITUDE, MAP_COVARIANCE, ORIGIN_HEIGHT)
        assertCreated(support.createMapFrame(fix), ORIGIN_HEIGHT)

        fix.setEcef(TIME, SOURCE, ecef, MAP_COVARIANCE)
        assertCreated(support.createMapFrame(fix), ORIGIN_HEIGHT)

        fix.setGeodetic(TIME, SOURCE, LATITUDE, LONGITUDE, MAP_COVARIANCE)
        assertCreated(support.createMapFrame(fix), 0.0)

        fix.setEcef(TIME, SOURCE, ecef, MAP_COVARIANCE, horizontalOnly = true)
        assertCreated(support.createMapFrame(fix), 0.0)
    }

    @Test
    fun createMapFrame_withoutGeodeticCoordinates_returnsNull() {
        val fix = GlobalPositionFixMeasurement()
        fix.setEcef(TIME, SOURCE, Double.NaN, 0.0, 0.0, MAP_COVARIANCE)

        assertNull(GeoReferenceSupport().createMapFrame(fix))
    }

    @Test
    fun toMapFix_doesNotAllocate() {
        val support = GeoReferenceSupport()
        val converter = support.converter(mapFrame())
        val geodeticFix = GlobalPositionFixMeasurement()
        geodeticFix.setGeodetic(TIME, SOURCE, LATITUDE, LONGITUDE, MAP_COVARIANCE, HEIGHT)
        val ecef = ECEFPosition()
        converter.mapToEcef(X, Y, HEIGHT, ecef)
        val ecefFix = GlobalPositionFixMeasurement()
        ecefFix.setEcef(TIME, SOURCE, ecef, MAP_COVARIANCE, horizontalOnly = true)
        val result = PositionFixMeasurement()

        fun run() {
            for (i in 0 until ITERATIONS) {
                support.toMapFix(geodeticFix, support.converter(converter.mapFrame), result)
                support.toMapFix(ecefFix, converter, result)
            }
        }
        run()

        assertEquals(0L, minAllocatedBytes { run() })
    }

    private fun mapFrame() = MapFrame(
        yDown = true,
        floorHeightMeters = FLOOR_HEIGHT,
        geoReference = MapGeoReference(LATITUDE, LONGITUDE, ORIGIN_HEIGHT, NORTH_ANGLE)
    )

    private fun assertMapFix(fix: PositionFixMeasurement, height: Double, size: Int) {
        assertTrue(fix.isValid())
        assertEquals(TIME, fix.timestampNs)
        assertEquals(SOURCE, fix.sourceId)
        assertEquals(X, fix.x, POSITION_TOLERANCE)
        assertEquals(Y, fix.y, POSITION_TOLERANCE)
        if (height.isNaN()) {
            assertTrue(fix.is2D)
        } else {
            assertEquals(height, fix.height, POSITION_TOLERANCE)
        }
        for (i in 0 until size) {
            for (j in 0 until size) {
                assertEquals(
                    MAP_COVARIANCE.getElementAt(i, j),
                    fix.covariance.getElementAt(i, j),
                    COVARIANCE_TOLERANCE
                )
            }
        }
    }

    private fun assertCreated(frame: MapFrame?, height: Double) {
        checkNotNull(frame)
        assertTrue(frame.isLibraryCreated)
        assertEquals(false, frame.yDown)
        assertEquals(0.0, frame.floorHeightMeters, 0.0)
        val geoReference = checkNotNull(frame.geoReference)
        assertEquals(LATITUDE, geoReference.latitudeRadians, ANGLE_TOLERANCE)
        assertEquals(LONGITUDE, geoReference.longitudeRadians, ANGLE_TOLERANCE)
        assertEquals(height, geoReference.heightMeters, POSITION_TOLERANCE)
        assertEquals(Math.PI / 2.0, geoReference.northAngleRad, 0.0)
    }

    private companion object {
        const val TIME = 1_000_000_000L

        const val SOURCE = 3

        val LATITUDE = Math.toRadians(45.0)

        val LONGITUDE = Math.toRadians(2.0)

        const val ORIGIN_HEIGHT = 500.0

        const val FLOOR_HEIGHT = 3.0

        const val NORTH_ANGLE = 0.6

        const val X = 30.0

        const val Y = -20.0

        const val HEIGHT = 1.5

        const val WRONG_HEIGHT = 40.0

        const val ITERATIONS = 500

        const val POSITION_TOLERANCE = 1e-3

        const val ANGLE_TOLERANCE = 1e-9

        const val COVARIANCE_TOLERANCE = 1e-9

        val MAP_COVARIANCE: Matrix =
            covarianceMatrix(4.0, 0.5, 0.1, 0.5, 2.0, 0.2, 0.1, 0.2, 9.0)
    }
}
