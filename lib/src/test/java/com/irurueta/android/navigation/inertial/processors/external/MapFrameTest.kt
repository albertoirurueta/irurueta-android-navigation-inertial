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
import com.irurueta.android.navigation.inertial.simulation.MapFrame as FixtureMapFrame
import org.junit.Assert.assertFalse
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertSame
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

class MapFrameTest {

    @Test
    fun isLibraryCreated_isOnlySetByTheLibraryFactory() {
        val geoReference = MapGeoReference.eastNorth(0.7, -0.1)
        assertFalse(MapFrame().isLibraryCreated)
        assertFalse(MapFrame(geoReference = geoReference).isLibraryCreated)

        val frame = MapFrame.libraryCreated(geoReference)

        assertTrue(frame.isLibraryCreated)
        assertFalse(frame.yDown)
        assertEquals(0.0, frame.floorHeightMeters, 0.0)
        assertSame(geoReference, frame.geoReference)
    }

    @Test
    fun constructor_defaults() {
        val frame = MapFrame()
        assertEquals(false, frame.yDown)
        assertEquals(0.0, frame.floorHeightMeters, 0.0)
        assertNull(frame.geoReference)
    }

    @Test
    fun constructor_keepsValues() {
        val geo = MapGeoReference(0.5, 0.2)
        val frame = MapFrame(true, 3.0, geo)
        assertEquals(true, frame.yDown)
        assertEquals(3.0, frame.floorHeightMeters, 0.0)
        assertSame(geo, frame.geoReference)
        assertEquals(5.5, frame.heightAboveReference(2.5), 0.0)
    }

    @Test
    fun constructor_nonFiniteFloorHeight_throws() {
        assertThrows(IllegalArgumentException::class.java) { MapFrame(floorHeightMeters = Double.NaN) }
        assertThrows(IllegalArgumentException::class.java) {
            MapFrame(floorHeightMeters = Double.POSITIVE_INFINITY)
        }
    }

    @Test
    fun identity_alignment_mapsNorthToXAndEastToMinusYWhenRightHanded() {
        val frame = MapFrame()
        val alignment = MapAlignment()
        val r = DoubleArray(3)
        frame.localNedToMap(1.0, 0.0, 0.0, alignment, r)
        assertArray(doubleArrayOf(1.0, 0.0, 0.0), r)
        frame.localNedToMap(0.0, 1.0, 0.0, alignment, r)
        assertArray(doubleArrayOf(0.0, -1.0, 0.0), r)
        frame.localNedToMap(0.0, 0.0, 1.0, alignment, r)
        assertArray(doubleArrayOf(0.0, 0.0, -1.0), r)
        // image convention: y down, east is +y
        MapFrame(yDown = true).localNedToMap(0.0, 1.0, 0.0, alignment, r)
        assertArray(doubleArrayOf(0.0, 1.0, 0.0), r)
    }

    @Test
    fun positionRoundTrip_allConventionsAndYaws() {
        for (yDown in listOf(false, true)) {
            val frame = MapFrame(yDown, 2.0)
            for (yaw in YAWS) {
                val alignment = MapAlignment().set(3.0, -4.0, 1.5, yaw)
                val ned = DoubleArray(3)
                val map = DoubleArray(3)
                val back = DoubleArray(3)
                frame.mapToLocalNed(7.0, 2.5, 3.0, alignment, ned)
                frame.localNedToMap(ned[0], ned[1], ned[2], alignment, map)
                assertArray(doubleArrayOf(7.0, 2.5, 3.0), map)
                frame.localNedToMap(1.2, -3.4, 0.7, alignment, map)
                frame.mapToLocalNed(map[0], map[1], map[2], alignment, back)
                assertArray(doubleArrayOf(1.2, -3.4, 0.7), back)
            }
        }
    }

    @Test
    fun alignmentOrigin_mapsToZeroDisplacement() {
        val frame = MapFrame(true)
        val alignment = MapAlignment().set(3.0, -4.0, 1.5, 1.0)
        val ned = DoubleArray(3)
        frame.mapToLocalNed(3.0, -4.0, 1.5, alignment, ned)
        assertArray(doubleArrayOf(0.0, 0.0, 0.0), ned)
    }

    @Test
    fun floorHeight_doesNotChangeConversions() {
        val alignment = MapAlignment().set(1.0, 2.0, 0.5, 0.3)
        val a = DoubleArray(3)
        val b = DoubleArray(3)
        MapFrame(false, 0.0).localNedToMap(1.0, 2.0, 3.0, alignment, a)
        MapFrame(false, 12.0).localNedToMap(1.0, 2.0, 3.0, alignment, b)
        assertArray(a, b)
    }

    @Test
    fun distancesArePreserved() {
        for (yDown in listOf(false, true)) {
            val frame = MapFrame(yDown)
            for (yaw in YAWS) {
                val alignment = MapAlignment().set(1.0, 2.0, 3.0, yaw)
                val p = DoubleArray(3)
                val q = DoubleArray(3)
                frame.localNedToMap(1.0, 2.0, 3.0, alignment, p)
                frame.localNedToMap(-2.0, 5.0, 0.5, alignment, q)
                val dMap = sqrt(
                    (p[0] - q[0]) * (p[0] - q[0]) + (p[1] - q[1]) * (p[1] - q[1]) +
                        (p[2] - q[2]) * (p[2] - q[2])
                )
                val dNed = sqrt(9.0 + 9.0 + 6.25)
                assertEquals(dNed, dMap, 1e-9)
            }
        }
    }

    @Test
    fun vectorsAndVelocities_roundTripAndRotationOnly() {
        for (yDown in listOf(false, true)) {
            val frame = MapFrame(yDown)
            for (yaw in YAWS) {
                val alignment = MapAlignment().set(100.0, 200.0, 50.0, yaw)
                val ned = DoubleArray(3)
                val map = DoubleArray(3)
                frame.localNedToMapVector(1.0, 2.0, 3.0, alignment, map)
                frame.mapToLocalNedVector(map[0], map[1], map[2], alignment, ned)
                assertArray(doubleArrayOf(1.0, 2.0, 3.0), ned)
                frame.localNedToMapVelocity(1.0, 2.0, 3.0, alignment, map)
                val position = DoubleArray(3)
                frame.localNedToMap(1.0, 2.0, 3.0, alignment, position)
                assertEquals(position[0] - 100.0, map[0], 1e-9)
                assertEquals(position[1] - 200.0, map[1], 1e-9)
                assertEquals(position[2] - 50.0, map[2], 1e-9)
                frame.mapToLocalNedVelocity(map[0], map[1], map[2], alignment, ned)
                assertArray(doubleArrayOf(1.0, 2.0, 3.0), ned)
            }
        }
    }

    @Test
    fun covariance_roundTripKeepsTraceAndSymmetry() {
        val values = doubleArrayOf(4.0, 0.5, 0.2, 0.5, 2.0, -0.3, 0.2, -0.3, 1.0)
        val cov = covarianceMatrix(*values)
        for (yDown in listOf(false, true)) {
            val frame = MapFrame(yDown)
            for (yaw in YAWS) {
                val alignment = MapAlignment().set(0.0, 0.0, 0.0, yaw)
                val ned = Matrix(3, 3)
                val back = Matrix(3, 3)
                frame.rotateCovarianceMapToNed(cov, alignment, ned)
                assertEquals(
                    7.0,
                    ned.getElementAt(0, 0) + ned.getElementAt(1, 1) + ned.getElementAt(2, 2),
                    1e-9
                )
                for (i in 0 until 3) {
                    for (j in 0 until 3) {
                        assertEquals(ned.getElementAt(i, j), ned.getElementAt(j, i), 1e-12)
                    }
                }
                frame.rotateCovarianceNedToMap(ned, alignment, back)
                assertArray(values, rowMajor(back))
            }
        }
    }

    @Test
    fun covariance_asMatrix_matchesTheArrayResultAndRotationMatrix() {
        val values = doubleArrayOf(4.0, 0.5, 0.2, 0.5, 2.0, -0.3, 0.2, -0.3, 1.0)
        val cov = Matrix(3, 3)
        cov.fromArray(values, false)
        for (yDown in listOf(false, true)) {
            val frame = MapFrame(yDown)
            for (yaw in YAWS) {
                val alignment = MapAlignment().set(0.0, 0.0, 0.0, yaw)
                val ned = Matrix(3, 3)
                frame.rotateCovarianceMapToNed(cov, alignment, ned)

                // R Σ Rᵀ with R built from the images of the map axes
                val rotation = Matrix(3, 3)
                val column = DoubleArray(3)
                for (j in 0 until 3) {
                    frame.mapToLocalNedVector(
                        if (j == 0) 1.0 else 0.0,
                        if (j == 1) 1.0 else 0.0,
                        if (j == 2) 1.0 else 0.0,
                        alignment,
                        column
                    )
                    for (i in 0 until 3) {
                        rotation.setElementAt(i, j, column[i])
                    }
                }
                val reference = rotation.multiplyAndReturnNew(cov)
                    .multiplyAndReturnNew(rotation.transposeAndReturnNew())
                assertArray(reference.toArray(false), ned.toArray(false))

                val back = Matrix(3, 3)
                frame.rotateCovarianceNedToMap(ned, alignment, back)
                assertArray(values, back.toArray(false))

                // in place
                frame.rotateCovarianceNedToMap(ned, alignment, ned)
                assertArray(values, ned.toArray(false))
            }
        }
    }

    @Test
    fun covariance_asMatrixOfWrongSize_throws() {
        val frame = MapFrame()
        val alignment = MapAlignment()
        assertThrows(IllegalArgumentException::class.java) {
            frame.rotateCovarianceMapToNed(Matrix(2, 2), alignment, Matrix(3, 3))
        }
        assertThrows(IllegalArgumentException::class.java) {
            frame.rotateCovarianceNedToMap(Matrix(3, 3), alignment, Matrix(3, 4))
        }
    }

    @Test
    fun covariance_matchesPropagatedSamples() {
        // covariance of a vector equals R Σ Rᵀ: check with the variance of a direction
        val cov = covarianceMatrix(4.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 2.0)
        val frame = MapFrame()
        val alignment = MapAlignment().set(0.0, 0.0, 0.0, PI / 2.0)
        val result = Matrix(3, 3)
        // yaw 90: north = +y; map x = east? x' = e sin(90) = e, y' = n; map y = n
        frame.rotateCovarianceNedToMap(cov, alignment, result)
        assertEquals(1.0, result.getElementAt(0, 0), 1e-12)
        assertEquals(4.0, result.getElementAt(1, 1), 1e-12)
        assertEquals(2.0, result.getElementAt(2, 2), 1e-12)
    }

    @Test
    fun covariance_inPlace() {
        val cov = covarianceMatrix(4.0, 0.5, 0.2, 0.5, 2.0, -0.3, 0.2, -0.3, 1.0)
        val expected = Matrix(3, 3)
        val frame = MapFrame(true)
        val alignment = MapAlignment().set(0.0, 0.0, 0.0, 0.7)
        frame.rotateCovarianceNedToMap(cov, alignment, expected)
        frame.rotateCovarianceNedToMap(cov, alignment, cov)
        assertArray(rowMajor(expected), rowMajor(cov))
    }

    @Test
    fun smallArrays_throw() {
        val frame = MapFrame()
        val alignment = MapAlignment()
        assertThrows(IllegalArgumentException::class.java) {
            frame.mapToLocalNed(0.0, 0.0, 0.0, alignment, DoubleArray(2))
        }
        assertThrows(IllegalArgumentException::class.java) {
            frame.localNedToMap(0.0, 0.0, 0.0, alignment, DoubleArray(2))
        }
    }

    @Test
    fun heading_conversionAndRoundTrip() {
        for (yDown in listOf(false, true)) {
            val frame = MapFrame(yDown)
            for (yaw in YAWS) {
                val alignment = MapAlignment().set(0.0, 0.0, 0.0, yaw)
                for (heading in YAWS) {
                    val mapHeading = frame.localNedToMapHeading(heading, alignment)
                    assertTrue(mapHeading in -PI..PI)
                    // direction of travel computed through the vector conversion
                    val v = DoubleArray(3)
                    frame.localNedToMapVector(cos(heading), sin(heading), 0.0, alignment, v)
                    assertEquals(cos(mapHeading), v[0], 1e-9)
                    assertEquals(sin(mapHeading), v[1], 1e-9)
                    val back = frame.mapToLocalNedHeading(mapHeading, alignment)
                    assertEquals(cos(heading), cos(back), 1e-9)
                    assertEquals(sin(heading), sin(back), 1e-9)
                }
            }
        }
    }

    @Test
    fun fixtureFloorPlanFrame_agrees() {
        for (yDown in listOf(false, true)) {
            for (psi in YAWS) {
                val origin = doubleArrayOf(10.0, -5.0, 30.0)
                val fixture = FixtureMapFrame(origin, psi, yDown, 3.0)
                val frame = MapFrame(yDown, 3.0)
                // ENU origin of the fixture is the map origin; local NED = ENU displacement
                // from the start; alignment yaw alpha = pi/2 - psi, start at the map origin
                // expressed through the fixture
                val startEnu = doubleArrayOf(12.0, 1.0, 31.0)
                val start = fixture.enuToMap(startEnu)
                val alignment = MapAlignment().set(start[0], start[1], start[2], PI / 2.0 - psi)
                val enu = doubleArrayOf(15.0, -2.0, 36.0)
                val expected = fixture.enuToMap(enu)
                val result = DoubleArray(3)
                frame.localNedToMap(
                    enu[1] - startEnu[1],
                    enu[0] - startEnu[0],
                    -(enu[2] - startEnu[2]),
                    alignment,
                    result
                )
                assertArray(expected, result)
                // headings: ENU heading theta = pi/2 - h (h clockwise from north)
                val h = 0.8
                assertEquals(
                    fixture.enuHeadingToMap(PI / 2.0 - h),
                    frame.localNedToMapHeading(h, alignment),
                    1e-9
                )
            }
        }
    }

    private fun assertArray(expected: DoubleArray, actual: DoubleArray) {
        assertEquals(expected.size, actual.size)
        for (i in expected.indices) {
            assertTrue(
                "index $i: expected ${expected[i]} actual ${actual[i]}",
                abs(expected[i] - actual[i]) < 1e-9
            )
        }
    }

    private companion object {
        val YAWS = doubleArrayOf(
            0.0,
            Math.toRadians(90.0),
            Math.toRadians(179.0),
            Math.toRadians(-135.0)
        )
    }
}
