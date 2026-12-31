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
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotSame
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI

class GlobalPositionFixMeasurementTest {

    @Test
    fun defaults_areGeodeticAndInvalid() {
        val m = GlobalPositionFixMeasurement()

        assertEquals(0L, m.timestampNs)
        assertEquals(0, m.sourceId)
        assertEquals(GlobalCoordinateSystem.GEODETIC, m.coordinateSystem)
        assertEquals(GlobalCovarianceAxes.NED, m.covarianceAxes)
        assertFalse(m.horizontalOnly)
        assertTrue(m.latitudeRadians.isNaN())
        assertTrue(m.longitudeRadians.isNaN())
        assertTrue(m.heightMeters.isNaN())
        assertTrue(m.x.isNaN())
        assertTrue(m.y.isNaN())
        assertTrue(m.z.isNaN())
        assertEquals(3, m.covariance.rows)
        assertEquals(3, m.covariance.columns)
        assertFalse(m.isValid())
    }

    @Test
    fun setGeodetic_storesValuesAndCopiesCovariance() {
        val covariance = diagonal(4.0, 5.0, 6.0)
        val m = GlobalPositionFixMeasurement()

        m.setGeodetic(10L, 3, 0.7, -0.05, covariance, 120.0)

        assertEquals(10L, m.timestampNs)
        assertEquals(3, m.sourceId)
        assertEquals(GlobalCoordinateSystem.GEODETIC, m.coordinateSystem)
        assertEquals(GlobalCovarianceAxes.NED, m.covarianceAxes)
        assertFalse(m.horizontalOnly)
        assertEquals(0.7, m.latitudeRadians, 0.0)
        assertEquals(-0.05, m.longitudeRadians, 0.0)
        assertEquals(120.0, m.heightMeters, 0.0)
        assertNotSame(covariance, m.covariance)
        assertEquals(covariance, m.covariance)
        assertTrue(m.isValid())
    }

    @Test
    fun setGeodetic_withoutHeight_acceptsHorizontalCovariance() {
        val m = GlobalPositionFixMeasurement()
        m.setGeodetic(1L, 1, 0.7, 0.1, diagonal(9.0, 9.0, 9.0), 1.0)

        m.setGeodetic(2L, 1, 0.7, 0.1, diagonal(4.0, 5.0))

        assertTrue(m.horizontalOnly)
        assertTrue(m.heightMeters.isNaN())
        assertArrayEquals(
            doubleArrayOf(4.0, 0.0, 0.0, 0.0, 5.0, 0.0, 0.0, 0.0, 0.0),
            m.covariance.toArray(false),
            0.0
        )
        assertTrue(m.isValid())
    }

    @Test
    fun setGeodetic_withNedPosition_copiesItsValues() {
        val m = GlobalPositionFixMeasurement()

        m.setGeodetic(
            4L,
            2,
            NEDPosition(0.5, 1.5, 30.0),
            diagonal(1.0, 2.0, 3.0),
            GlobalCovarianceAxes.ECEF
        )

        assertEquals(0.5, m.latitudeRadians, 0.0)
        assertEquals(1.5, m.longitudeRadians, 0.0)
        assertEquals(30.0, m.heightMeters, 0.0)
        assertEquals(GlobalCovarianceAxes.ECEF, m.covarianceAxes)
        assertFalse(m.horizontalOnly)
        assertTrue(m.isValid())
    }

    @Test
    fun setEcef_storesValuesAndClearsGeodeticOnes() {
        val m = GlobalPositionFixMeasurement()
        m.setGeodetic(1L, 1, 0.7, 0.1, diagonal(1.0, 1.0, 1.0), 1.0)

        m.setEcef(5L, 7, 4.0e6, 1.0e5, 4.9e6, diagonal(1.0, 2.0, 3.0))

        assertEquals(5L, m.timestampNs)
        assertEquals(7, m.sourceId)
        assertEquals(GlobalCoordinateSystem.ECEF, m.coordinateSystem)
        assertEquals(GlobalCovarianceAxes.ECEF, m.covarianceAxes)
        assertFalse(m.horizontalOnly)
        assertEquals(4.0e6, m.x, 0.0)
        assertEquals(1.0e5, m.y, 0.0)
        assertEquals(4.9e6, m.z, 0.0)
        assertTrue(m.latitudeRadians.isNaN())
        assertTrue(m.longitudeRadians.isNaN())
        assertTrue(m.heightMeters.isNaN())
        assertTrue(m.isValid())
    }

    @Test
    fun setGeodetic_afterEcef_clearsEcefCoordinates() {
        val m = GlobalPositionFixMeasurement()
        m.setEcef(1L, 1, 1.0, 2.0, 3.0, diagonal(1.0, 1.0, 1.0))

        m.setGeodetic(2L, 1, 0.1, 0.2, diagonal(1.0, 1.0, 1.0), 3.0)

        assertTrue(m.x.isNaN())
        assertTrue(m.y.isNaN())
        assertTrue(m.z.isNaN())
        assertTrue(m.isValid())
    }

    @Test
    fun setEcef_withEcefPosition_horizontalOnlyNedCovariance() {
        val m = GlobalPositionFixMeasurement()

        m.setEcef(
            3L,
            1,
            ECEFPosition(1.0, 2.0, 3.0),
            diagonal(4.0, 5.0),
            GlobalCovarianceAxes.NED,
            horizontalOnly = true
        )

        assertEquals(1.0, m.x, 0.0)
        assertEquals(2.0, m.y, 0.0)
        assertEquals(3.0, m.z, 0.0)
        assertTrue(m.horizontalOnly)
        assertTrue(m.isValid())
    }

    @Test
    fun setters_withRejectedCovariance_throwAndKeepTheFix() {
        val m = GlobalPositionFixMeasurement()
        m.setGeodetic(1L, 1, 0.7, 0.1, diagonal(1.0, 2.0, 3.0), 4.0)

        assertThrows(IllegalArgumentException::class.java) {
            m.setGeodetic(2L, 2, 0.2, 0.3, Matrix(4, 4))
        }
        assertThrows(IllegalArgumentException::class.java) {
            m.setGeodetic(2L, 2, 0.2, 0.3, Matrix(3, 2))
        }
        // 2x2 covariance of a fix with height
        assertThrows(IllegalArgumentException::class.java) {
            m.setGeodetic(2L, 2, 0.2, 0.3, diagonal(1.0, 1.0), 5.0)
        }
        // 2x2 covariance with ECEF axes
        assertThrows(IllegalArgumentException::class.java) {
            m.setGeodetic(
                2L, 2, 0.2, 0.3, diagonal(1.0, 1.0),
                covarianceAxes = GlobalCovarianceAxes.ECEF
            )
        }
        assertThrows(IllegalArgumentException::class.java) {
            m.setEcef(2L, 2, 1.0, 2.0, 3.0, diagonal(1.0, 1.0), horizontalOnly = true)
        }
        assertThrows(IllegalArgumentException::class.java) {
            m.setEcef(2L, 2, 1.0, 2.0, 3.0, diagonal(1.0, 1.0), GlobalCovarianceAxes.NED)
        }

        assertEquals(1L, m.timestampNs)
        assertEquals(1, m.sourceId)
        assertEquals(GlobalCoordinateSystem.GEODETIC, m.coordinateSystem)
        assertEquals(0.7, m.latitudeRadians, 0.0)
        assertEquals(diagonal(1.0, 2.0, 3.0), m.covariance)
    }

    @Test
    fun profile_isResetByTheSettersAndCopied() {
        val fix = GlobalPositionFixMeasurement()
        assertEquals(0, fix.profile)
        fix.setProfile(2)
        fix.setGeodetic(1L, 1, 0.5, -0.1, diagonal(1.0, 1.0, 1.0), 10.0)
        assertEquals(0, fix.profile)

        fix.setProfile(5)
        val copy = GlobalPositionFixMeasurement()
        copy.copyFrom(fix)
        assertEquals(5, copy.profile)

        fix.setEcef(2L, 1, 1.0, 2.0, 3.0, diagonal(1.0, 1.0, 1.0))
        assertEquals(0, fix.profile)
    }

    @Test
    fun setProfile_whenNegative_throwsIllegalArgumentException() {
        val fix = GlobalPositionFixMeasurement()
        fix.setProfile(2)
        assertThrows(IllegalArgumentException::class.java) { fix.setProfile(-1) }
        assertEquals(2, fix.profile)
    }

    @Test
    fun isValid_checksGeodeticCoordinates() {
        assertTrue(geodetic(PI / 2.0, 0.0, 0.0).isValid())
        assertTrue(geodetic(-PI / 2.0, 0.0, 0.0).isValid())
        assertFalse(geodetic(PI / 2.0 + 1e-9, 0.0, 0.0).isValid())
        assertFalse(geodetic(-PI / 2.0 - 1e-9, 0.0, 0.0).isValid())
        assertFalse(geodetic(Double.NaN, 0.0, 0.0).isValid())
        assertFalse(geodetic(0.0, Double.NaN, 0.0).isValid())
        assertFalse(geodetic(0.0, Double.POSITIVE_INFINITY, 0.0).isValid())
        assertFalse(geodetic(0.0, 0.0, Double.POSITIVE_INFINITY).isValid())
    }

    @Test
    fun isValid_checksEcefCoordinates() {
        val covariance = diagonal(1.0, 1.0, 1.0)
        val m = GlobalPositionFixMeasurement()

        m.setEcef(1L, 1, Double.NaN, 0.0, 0.0, covariance)
        assertFalse(m.isValid())
        m.setEcef(1L, 1, 0.0, Double.NEGATIVE_INFINITY, 0.0, covariance)
        assertFalse(m.isValid())
        m.setEcef(1L, 1, 0.0, 0.0, Double.NaN, covariance)
        assertFalse(m.isValid())
    }

    @Test
    fun isValid_nedCovarianceNeedsPositiveDiagonalOfTheRelevantBlock() {
        val m = GlobalPositionFixMeasurement()

        m.setGeodetic(1L, 1, 0.1, 0.1, diagonal(1.0, 1.0, 0.0), 2.0)
        assertFalse(m.isValid())
        // the vertical part of a horizontal-only fix is not used
        m.setGeodetic(1L, 1, 0.1, 0.1, diagonal(1.0, 1.0, 0.0))
        assertTrue(m.isValid())
        m.setGeodetic(1L, 1, 0.1, 0.1, diagonal(1.0, 0.0))
        assertFalse(m.isValid())
        m.setGeodetic(1L, 1, 0.1, 0.1, diagonal(1.0, -1.0))
        assertFalse(m.isValid())
    }

    @Test
    fun isValid_ecefCovarianceMustBePositiveSemiDefinite() {
        val m = GlobalPositionFixMeasurement()

        m.setEcef(1L, 1, 1.0, 2.0, 3.0, diagonal(1.0, 1.0, 0.0))
        assertTrue(m.isValid())

        // correlation above one
        val notDefinite = diagonal(1.0, 1.0, 1.0)
        notDefinite.setElementAt(0, 1, 2.0)
        notDefinite.setElementAt(1, 0, 2.0)
        m.setEcef(1L, 1, 1.0, 2.0, 3.0, notDefinite)
        assertFalse(m.isValid())

        val asymmetric = diagonal(1.0, 1.0, 1.0)
        asymmetric.setElementAt(0, 1, 0.5)
        m.setEcef(1L, 1, 1.0, 2.0, 3.0, asymmetric)
        assertFalse(m.isValid())

        // the whole matrix is checked even for a horizontal-only fix
        m.setEcef(1L, 1, 1.0, 2.0, 3.0, diagonal(1.0, 1.0, -1.0), horizontalOnly = true)
        assertFalse(m.isValid())
    }

    @Test
    fun copyFrom_copiesAllValues() {
        val source = GlobalPositionFixMeasurement()
        source.setEcef(
            8L, 4, 1.0, 2.0, 3.0, diagonal(4.0, 5.0),
            GlobalCovarianceAxes.NED, horizontalOnly = true
        )
        val m = GlobalPositionFixMeasurement()
        val storage = m.covariance

        m.copyFrom(source)

        assertEquals(8L, m.timestampNs)
        assertEquals(4, m.sourceId)
        assertEquals(GlobalCoordinateSystem.ECEF, m.coordinateSystem)
        assertEquals(GlobalCovarianceAxes.NED, m.covarianceAxes)
        assertTrue(m.horizontalOnly)
        assertEquals(1.0, m.x, 0.0)
        assertEquals(2.0, m.y, 0.0)
        assertEquals(3.0, m.z, 0.0)
        assertTrue(m.latitudeRadians.isNaN())
        assertTrue(storage === m.covariance)
        assertEquals(source.covariance, m.covariance)

        source.setGeodetic(9L, 5, 0.1, 0.2, diagonal(1.0, 2.0, 3.0), 4.0)
        m.copyFrom(source)

        assertEquals(GlobalCoordinateSystem.GEODETIC, m.coordinateSystem)
        assertFalse(m.horizontalOnly)
        assertEquals(0.1, m.latitudeRadians, 0.0)
        assertEquals(0.2, m.longitudeRadians, 0.0)
        assertEquals(4.0, m.heightMeters, 0.0)
        assertTrue(m.x.isNaN())
    }

    private fun geodetic(
        latitude: Double,
        longitude: Double,
        height: Double
    ): GlobalPositionFixMeasurement {
        val m = GlobalPositionFixMeasurement()
        m.setGeodetic(1L, 1, latitude, longitude, diagonal(1.0, 1.0, 1.0), height)
        return m
    }

    private fun diagonal(vararg values: Double): Matrix {
        val m = Matrix(values.size, values.size)
        for (i in values.indices) {
            m.setElementAt(i, i, values[i])
        }
        return m
    }
}
