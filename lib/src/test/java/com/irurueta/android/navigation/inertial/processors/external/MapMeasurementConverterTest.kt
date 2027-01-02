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
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertSame
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Assume
import org.junit.Test
import java.lang.management.ManagementFactory
import kotlin.math.sqrt

/** Tests of [MapMeasurementConverter]. */
class MapMeasurementConverterTest {

    @Test
    fun transform_positionFix_keepsGeodeticPositionAndEcefCovariance() = forEachMapPair { from, to ->
        val converter = MapMeasurementConverter().set(from, to, 0.0)
        val fix = fix(1L, 7, 850.0, -640.0, 12.0)
        fix.setProfile(3)
        val before = ecef(from, fix.x, fix.y, fix.height)
        val covarianceBefore = Matrix(3, 3)
        from.rotateCovarianceMapToEcef(fix.covariance, covarianceBefore)

        converter.transform(fix)

        assertArrayEquals(before, ecef(to, fix.x, fix.y, fix.height), TOLERANCE)
        val covarianceAfter = Matrix(3, 3)
        to.rotateCovarianceMapToEcef(fix.covariance, covarianceAfter)
        assertMatrixEquals(covarianceBefore, covarianceAfter)
        assertEquals(1L, fix.timestampNs)
        assertEquals(7, fix.sourceId)
        assertEquals(3, fix.profile)
        assertTrue(fix.isValid())
    }

    @Test
    fun transform_range_keepsGeodeticPointAndRange() = forEachMapPair { from, to ->
        val converter = MapMeasurementConverter().set(from, to, 0.0)
        val range = RangeMeasurement()
        range.set(2L, 4, 12.5, 0.8, -300.0, 420.0, 3.0, COVARIANCE)
        range.setQuality(8, 6)
        range.setProfile(1)
        val before = ecef(from, range.x, range.y, range.height)
        val covarianceBefore = Matrix(3, 3)
        from.rotateCovarianceMapToEcef(range.pointCovariance, covarianceBefore)

        converter.transform(range)

        assertArrayEquals(before, ecef(to, range.x, range.y, range.height), TOLERANCE)
        val covarianceAfter = Matrix(3, 3)
        to.rotateCovarianceMapToEcef(range.pointCovariance, covarianceAfter)
        assertMatrixEquals(covarianceBefore, covarianceAfter)
        assertEquals(12.5, range.rangeMeters, 0.0)
        assertEquals(0.8, range.rangeStandardDeviation, 0.0)
        assertEquals(8, range.numAttemptedMeasurements)
        assertEquals(6, range.numSuccessfulMeasurements)
        assertEquals(1, range.profile)
    }

    @Test
    fun transform_horizontalFix_staysHorizontalAndUsesTheGivenHeight() =
        forEachMapPair { from, to ->
            val converter = MapMeasurementConverter().set(from, to, HEIGHT)
            val covariance = covarianceMatrix(4.0, 1.0, Double.NaN, 1.0, 9.0, 0.0, 0.0, 0.0, -1.0)
            val fix = PositionFixMeasurement()
            fix.set(1L, 1, 850.0, -640.0, Double.NaN, covariance)
            val before = ecef(from, fix.x, fix.y, HEIGHT)

            converter.transform(fix)

            assertTrue(fix.is2D)
            // the new height of the point at the old height, which the horizontal fix drops
            val height = DoubleArray(3)
            to.ecefToMap(before[0], before[1], before[2], height)
            assertArrayEquals(before, ecef(to, fix.x, fix.y, height[2]), TOLERANCE)
            // the tilt of the planes changes the horizontal block by (d / R)² only
            assertEquals(4.0, fix.covariance.getElementAt(0, 0), 1e-2)
            assertEquals(9.0, fix.covariance.getElementAt(1, 1), 1e-2)
            assertEquals(
                fix.covariance.getElementAt(0, 1), fix.covariance.getElementAt(1, 0), 0.0
            )
            assertTrue(fix.covariance.getElementAt(0, 2).isNaN())
            assertEquals(-1.0, fix.covariance.getElementAt(2, 2), 0.0)
            assertTrue(fix.isValid())
        }

    @Test
    fun transform_horizontalRange_staysHorizontalAndKeepsZeroCovariance() =
        forEachMapPair { from, to ->
            val converter = MapMeasurementConverter().set(from, to, Double.NaN)
            val range = RangeMeasurement()
            range.set(2L, 4, 12.5, 0.8, -300.0, 420.0)
            val before = ecef(from, range.x, range.y, 0.0)

            converter.transform(range)

            assertTrue(range.is2D)
            val height = DoubleArray(3)
            to.ecefToMap(before[0], before[1], before[2], height)
            assertArrayEquals(before, ecef(to, range.x, range.y, height[2]), TOLERANCE)
            for (row in 0 until 3) {
                for (column in 0 until 3) {
                    assertEquals(0.0, range.pointCovariance.getElementAt(row, column), 0.0)
                }
            }
        }

    @Test
    fun transform_globalFix_isIgnoredAndUnsetMapsThrow() {
        val converter = MapMeasurementConverter()
        converter.transform(GlobalPositionFixMeasurement())

        assertThrows(IllegalStateException::class.java) {
            converter.transform(fix(1L, 1, 0.0, 0.0, 0.0))
        }
    }

    @Test
    fun transformPending_changesMapMeasurementsOnly_keepingOrder() {
        val queue = MeasurementQueue(8)
        val global = GlobalPositionFixMeasurement()
        global.setGeodetic(20L, 3, 0.7, 0.3, COVARIANCE, 100.0)
        val range = RangeMeasurement()
        range.set(30L, 2, 5.0, 0.5, 10.0, 20.0, 1.0)
        queue.submit(range)
        queue.submit(fix(10L, 1, 100.0, 50.0, 1.0))
        queue.submit(global)
        queue.submit(fix(30L, 4, -100.0, -50.0, 2.0))
        val (from, to) = mapPair(45.0, 17.2)
        val converter = MapMeasurementConverter().set(from, to, 0.0)
        val visited = mutableListOf<Int>()

        queue.transformPending { measurement ->
            visited.add(measurement.sourceId)
            converter.transform(measurement)
        }

        assertEquals(listOf(1, 2, 4), visited)
        assertEquals(4, queue.size)
        assertEquals(0L, queue.droppedCount)
        val slot = MeasurementQueue.Slot()
        assertTrue(queue.pollUpTo(Long.MAX_VALUE, slot))
        assertEquals(10L, slot.measurement.timestampNs)
        assertArrayEquals(
            ecef(from, 100.0, 50.0, 1.0),
            ecef(to, slot.positionFix.x, slot.positionFix.y, slot.positionFix.height),
            TOLERANCE
        )
        assertTrue(queue.pollUpTo(Long.MAX_VALUE, slot))
        assertSame(slot.globalFix, slot.measurement)
        assertEquals(global.latitudeRadians, slot.globalFix.latitudeRadians, 0.0)
        assertTrue(queue.pollUpTo(Long.MAX_VALUE, slot))
        assertEquals(2, slot.measurement.sourceId)
        assertArrayEquals(
            ecef(from, 10.0, 20.0, 1.0),
            ecef(to, slot.range.x, slot.range.y, slot.range.height),
            TOLERANCE
        )
        assertTrue(queue.pollUpTo(Long.MAX_VALUE, slot))
        assertEquals(4, slot.measurement.sourceId)
    }

    @Test
    fun transformPending_allocatesNothing() {
        // the coverage agent instruments the code and allocates on its own
        Assume.assumeTrue(
            "coverage agent present",
            System.getProperty("jacoco-agent.destfile") == null &&
                    ManagementFactory.getRuntimeMXBean().inputArguments
                        .none { it.contains("jacoco") }
        )
        val queue = MeasurementQueue(4)
        queue.submit(fix(1L, 1, 10.0, 5.0, 1.0))
        queue.submit(fix(2L, 2, 10.0, 5.0, Double.NaN))
        val range = RangeMeasurement()
        range.set(3L, 3, 5.0, 0.5, 10.0, 20.0, 1.0, COVARIANCE)
        queue.submit(range)
        range.set(4L, 4, 5.0, 0.5, 10.0, 20.0)
        queue.submit(range)
        val (from, to) = mapPair(45.0, 17.2)
        val converter = MapMeasurementConverter()
        val run = {
            for (i in 0 until 500) {
                queue.transformPending(converter.set(from, to, 1.0))
                queue.transformPending(converter.set(to, from, 1.0))
            }
        }
        // warm up, so that the measured windows run compiled code
        repeat(5) { run() }

        assertEquals(0L, minAllocatedBytes { run() })
    }

    /** Runs [block] on a pair of maps at several latitudes and longitudes. */
    private fun forEachMapPair(block: (GeodeticMapConverter, GeodeticMapConverter) -> Unit) {
        for (latitude in doubleArrayOf(0.0, 45.0, 80.0, -45.0)) {
            for (longitude in doubleArrayOf(17.2, 179.999, -179.999)) {
                val (from, to) = mapPair(latitude, longitude)
                block(from, to)
            }
        }
    }

    /**
     * An east-north map and another one with its origin 1100 m east and 500 m north of it.
     */
    private fun mapPair(
        latitudeDegrees: Double,
        longitudeDegrees: Double
    ): Pair<GeodeticMapConverter, GeodeticMapConverter> {
        val from = GeodeticMapConverter(
            MapFrame(
                geoReference = MapGeoReference.eastNorth(
                    Math.toRadians(latitudeDegrees), Math.toRadians(longitudeDegrees), 120.0
                )
            )
        )
        val origin = NEDPosition()
        from.mapToGeodetic(1100.0, 500.0, 0.0, origin)
        val to = GeodeticMapConverter(
            MapFrame(
                geoReference = MapGeoReference.eastNorth(origin.latitude, origin.longitude, 120.0)
            )
        )
        return from to to
    }

    /** ECEF coordinates of a point of the map of [converter]. */
    private fun ecef(converter: GeodeticMapConverter, x: Double, y: Double, height: Double): DoubleArray {
        val result = DoubleArray(3)
        converter.mapToEcef(x, y, height, result)
        return result
    }

    /** A position fix in map coordinates with [COVARIANCE]. */
    private fun fix(
        timestampNs: Long,
        sourceId: Int,
        x: Double,
        y: Double,
        height: Double
    ): PositionFixMeasurement {
        val fix = PositionFixMeasurement()
        fix.set(timestampNs, sourceId, x, y, height, COVARIANCE)
        return fix
    }

    /** Asserts that the 3x3 blocks of two matrices are equal. */
    private fun assertMatrixEquals(expected: Matrix, actual: Matrix) {
        for (row in 0 until 3) {
            for (column in 0 until 3) {
                assertEquals(
                    expected.getElementAt(row, column),
                    actual.getElementAt(row, column),
                    1e-9 * sqrt(COVARIANCE_SCALE)
                )
            }
        }
    }

    /** Constants of the tests. */
    private companion object {
        /** Covariance of the fixes in map axes, in m². */
        val COVARIANCE = covarianceMatrix(4.0, 1.0, 0.5, 1.0, 9.0, -0.3, 0.5, -0.3, 16.0)

        /** Largest variance of [COVARIANCE], in m², which scales the tolerance. */
        const val COVARIANCE_SCALE = 16.0

        /** Tolerance of positions, in meters. */
        const val TOLERANCE = 1e-6

        /** Height used for measurements without one, in meters. */
        const val HEIGHT = 35.0
    }
}
