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

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.Random
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Tests of [MapYawInitializer]: its ring buffer of points, the fit of the alignment against a known
 * truth, the reported standard deviations against Gaussian fix noise, the degenerate cases in which
 * there is no fit and the absence of allocations in [MapYawInitializer.add] and
 * [MapYawInitializer.fit].
 */
class MapYawInitializerTest {

    @Test
    fun constructor_keepsCapacityAndStartsEmpty() {
        val initializer = MapYawInitializer(5)
        assertEquals(5, initializer.capacity)
        assertEquals(0, initializer.size)
        assertEquals(0, MapYawFit().pointCount)
    }

    @Test
    fun constructor_capacityBelowMinimum_throws() {
        assertThrows(IllegalArgumentException::class.java) { MapYawInitializer(2) }
        assertEquals(3, MapYawInitializer(MapYawInitializer.MIN_POINTS).capacity)
    }

    @Test
    fun timestamps_emptyBuffer_throw() {
        val initializer = MapYawInitializer(4)
        assertThrows(IllegalStateException::class.java) { initializer.oldestTimestampNs }
        assertThrows(IllegalStateException::class.java) { initializer.newestTimestampNs }
    }

    @Test
    fun add_invalidValues_throwAndDoNotStore() {
        val initializer = MapYawInitializer(4)
        val invalid = doubleArrayOf(Double.NaN, Double.POSITIVE_INFINITY)
        for (value in invalid) {
            assertThrows(IllegalArgumentException::class.java) {
                initializer.add(0L, value, 0.0, 1.0, 0.0, 0.0)
            }
            assertThrows(IllegalArgumentException::class.java) {
                initializer.add(0L, 0.0, value, 1.0, 0.0, 0.0)
            }
            assertThrows(IllegalArgumentException::class.java) {
                initializer.add(0L, 0.0, 0.0, value, 0.0, 0.0)
            }
            assertThrows(IllegalArgumentException::class.java) {
                initializer.add(0L, 0.0, 0.0, 1.0, value, 0.0)
            }
            assertThrows(IllegalArgumentException::class.java) {
                initializer.add(0L, 0.0, 0.0, 1.0, 0.0, value)
            }
        }
        assertThrows(IllegalArgumentException::class.java) {
            initializer.add(0L, 0.0, 0.0, 0.0, 0.0, 0.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            initializer.add(0L, 0.0, 0.0, -1.0, 0.0, 0.0)
        }
        assertEquals(0, initializer.size)
    }

    @Test
    fun fit_noNoise_recoversTheAlignmentExactly() {
        for (yDown in booleanArrayOf(false, true)) {
            for (yawDegrees in YAWS_DEGREES) {
                val frame = MapFrame(yDown)
                val alignment = MapAlignment().set(3.0, -7.0, 0.0, Math.toRadians(yawDegrees))
                val initializer = MapYawInitializer(TRACK_NORTH.size)
                val map = DoubleArray(3)
                for (i in TRACK_NORTH.indices) {
                    frame.localNedToMap(TRACK_NORTH[i], TRACK_EAST[i], 0.0, alignment, map)
                    initializer.add(i * STEP_NS, map[0], map[1], WEIGHT, TRACK_NORTH[i], TRACK_EAST[i])
                }

                val fit = MapYawFit()
                assertTrue(initializer.fit(frame, fit))

                val message = "yDown=$yDown yaw=$yawDegrees"
                assertEquals(message, alignment.x, fit.x, TOLERANCE)
                assertEquals(message, alignment.y, fit.y, TOLERANCE)
                assertEquals(message, 0.0, angleDifference(fit.yawRad, alignment.yawRad), TOLERANCE)
                assertTrue(message, fit.yawRad > -PI && fit.yawRad <= PI)
                assertEquals(TRACK_NORTH.size, fit.pointCount)

                // round trip of every point through the fitted alignment
                val fitted = MapAlignment().set(fit.x, fit.y, 0.0, fit.yawRad)
                val expected = DoubleArray(3)
                val ned = DoubleArray(3)
                for (i in TRACK_NORTH.indices) {
                    frame.localNedToMap(TRACK_NORTH[i], TRACK_EAST[i], 0.0, alignment, expected)
                    frame.localNedToMap(TRACK_NORTH[i], TRACK_EAST[i], 0.0, fitted, map)
                    assertEquals(message, expected[0], map[0], TOLERANCE)
                    assertEquals(message, expected[1], map[1], TOLERANCE)
                    frame.mapToLocalNed(expected[0], expected[1], 0.0, fitted, ned)
                    assertEquals(message, TRACK_NORTH[i], ned[0], TOLERANCE)
                    assertEquals(message, TRACK_EAST[i], ned[1], TOLERANCE)
                }
            }
        }
    }

    @Test
    fun fit_reportsCentroidDistanceAndStandardDeviations() {
        val frame = MapFrame()
        val alignment = MapAlignment().set(1.0, 2.0, 0.0, 0.3)
        val initializer = MapYawInitializer(8)
        // an L: 3 m north then 4 m east, with a heavier last point
        val north = doubleArrayOf(0.0, 3.0, 3.0)
        val east = doubleArrayOf(0.0, 0.0, 4.0)
        val weights = doubleArrayOf(1.0, 1.0, 2.0)
        val map = DoubleArray(3)
        for (i in north.indices) {
            frame.localNedToMap(north[i], east[i], 0.0, alignment, map)
            initializer.add(i * STEP_NS, map[0], map[1], weights[i], north[i], east[i])
        }
        assertEquals(3, initializer.size)
        assertEquals(0L, initializer.oldestTimestampNs)
        assertEquals(2 * STEP_NS, initializer.newestTimestampNs)

        val fit = MapYawFit()
        assertTrue(initializer.fit(frame, fit))

        val centroidNorth = (0.0 + 3.0 + 2.0 * 3.0) / 4.0
        val centroidEast = (2.0 * 4.0) / 4.0
        var spread = 0.0
        for (i in north.indices) {
            val dn = north[i] - centroidNorth
            val de = east[i] - centroidEast
            spread += weights[i] * (dn * dn + de * de)
        }
        assertEquals(centroidNorth, fit.centroidNorth, TOLERANCE)
        assertEquals(centroidEast, fit.centroidEast, TOLERANCE)
        assertEquals(7.0, fit.distanceMeters, TOLERANCE)
        assertEquals(1.0 / sqrt(spread), fit.yawStandardDeviation, TOLERANCE)
        assertEquals(0.5, fit.translationStandardDeviation, TOLERANCE)
        assertEquals(3, fit.pointCount)
    }

    @Test
    fun fit_gaussianFixNoise_yawAndCentroidErrorsMatchTheReportedStandardDeviations() {
        for (yDown in booleanArrayOf(false, true)) {
            val frame = MapFrame(yDown)
            val alignment = MapAlignment().set(-4.0, 9.0, 0.0, Math.toRadians(-135.0))
            val initializer = MapYawInitializer(TRACK_NORTH.size)
            val fit = MapYawFit()
            val map = DoubleArray(3)
            val centroid = DoubleArray(3)
            val trueCentroid = DoubleArray(3)
            val weight = 1.0 / (NOISE_SIGMA * NOISE_SIGMA)

            var sumYaw = 0.0
            var sumYawSquared = 0.0
            var sumCentroidSquared = 0.0
            var reportedYawSigma = 0.0
            var reportedTranslationSigma = 0.0
            // java.util.Random gives correlated first values for consecutive seeds (a mean yaw error
            // of 10 standard deviations with the seeds 0, 1, 2, ...), so the seeds are drawn from
            // a master generator
            val seeds = Random(MASTER_SEED)
            repeat(SEEDS) {
                val random = Random(seeds.nextLong())
                initializer.clear()
                for (i in TRACK_NORTH.indices) {
                    frame.localNedToMap(TRACK_NORTH[i], TRACK_EAST[i], 0.0, alignment, map)
                    initializer.add(
                        i * STEP_NS,
                        map[0] + NOISE_SIGMA * random.nextGaussian(),
                        map[1] + NOISE_SIGMA * random.nextGaussian(),
                        weight,
                        TRACK_NORTH[i],
                        TRACK_EAST[i]
                    )
                }
                assertTrue(initializer.fit(frame, fit))

                val yawError = angleDifference(fit.yawRad, alignment.yawRad)
                sumYaw += yawError
                sumYawSquared += yawError * yawError

                val fitted = MapAlignment().set(fit.x, fit.y, 0.0, fit.yawRad)
                frame.localNedToMap(fit.centroidNorth, fit.centroidEast, 0.0, fitted, centroid)
                frame.localNedToMap(fit.centroidNorth, fit.centroidEast, 0.0, alignment, trueCentroid)
                val dx = centroid[0] - trueCentroid[0]
                val dy = centroid[1] - trueCentroid[1]
                sumCentroidSquared += dx * dx + dy * dy

                // the inertial track is the same for every seed, so the reported values are too
                reportedYawSigma = fit.yawStandardDeviation
                reportedTranslationSigma = fit.translationStandardDeviation
            }

            val meanYaw = sumYaw / SEEDS
            val yawSigma = sqrt(sumYawSquared / SEEDS - meanYaw * meanYaw)
            val centroidSigma = sqrt(sumCentroidSquared / (2 * SEEDS))
            println(
                "MapYawInitializer yDown=$yDown: yaw sd ${Math.toDegrees(yawSigma)} deg, " +
                    "reported ${Math.toDegrees(reportedYawSigma)} deg, mean error " +
                    "${Math.toDegrees(meanYaw)} deg; centroid sd $centroidSigma m per axis, " +
                    "reported $reportedTranslationSigma m"
            )

            assertEquals(1.0, yawSigma / reportedYawSigma, RELATIVE_TOLERANCE)
            assertEquals(1.0, centroidSigma / reportedTranslationSigma, RELATIVE_TOLERANCE)
            // no bias: the mean of SEEDS errors has a standard deviation of sigma / sqrt(SEEDS)
            assertTrue(abs(meanYaw) < 4.0 * reportedYawSigma / sqrt(SEEDS.toDouble()))
        }
    }

    @Test
    fun fit_fewerThanThreePoints_returnsFalseAndKeepsTheResult() {
        val frame = MapFrame()
        val initializer = MapYawInitializer(4)
        val fit = MapYawFit()
        fit.yawRad = 1.5
        fit.pointCount = 7

        assertFalse(initializer.fit(frame, fit))
        initializer.add(0L, 0.0, 0.0, 1.0, 0.0, 0.0)
        assertFalse(initializer.fit(frame, fit))
        initializer.add(STEP_NS, 5.0, 0.0, 1.0, 5.0, 0.0)
        assertFalse(initializer.fit(frame, fit))
        assertEquals(1.5, fit.yawRad, 0.0)
        assertEquals(7, fit.pointCount)

        initializer.add(2 * STEP_NS, 5.0, -5.0, 1.0, 5.0, 5.0)
        assertTrue(initializer.fit(frame, fit))
        assertEquals(3, fit.pointCount)
    }

    @Test
    fun fit_coincidentInertialPoints_returnsFalse() {
        val initializer = MapYawInitializer(4)
        for (i in 0 until 4) {
            // the fixes differ, the device did not move
            initializer.add(i * STEP_NS, i.toDouble(), 2.0 * i, 1.0, 1.0, -2.0)
        }
        assertFalse(initializer.fit(MapFrame(), MapYawFit()))
        assertFalse(initializer.fit(MapFrame(true), MapYawFit()))
    }

    @Test
    fun fit_coincidentFixes_returnsFalse() {
        val initializer = MapYawInitializer(4)
        for (i in 0 until 4) {
            // the device moved, the fixes did not
            initializer.add(i * STEP_NS, 3.0, 4.0, 1.0, i.toDouble(), 2.0 * i)
        }
        assertFalse(initializer.fit(MapFrame(), MapYawFit()))
    }

    @Test
    fun add_fullBuffer_overwritesTheOldest() {
        val capacity = 4
        val frame = MapFrame()
        val alignment = MapAlignment().set(2.0, 1.0, 0.0, 0.7)
        val initializer = MapYawInitializer(capacity)
        // two points that do not follow the alignment, far away, to be overwritten
        initializer.add(-2 * STEP_NS, 500.0, -300.0, 1.0, 100.0, 100.0)
        initializer.add(-STEP_NS, -400.0, 250.0, 1.0, -100.0, 50.0)
        val north = doubleArrayOf(0.0, 2.0, 2.0, 5.0)
        val east = doubleArrayOf(0.0, 0.0, 3.0, 7.0)
        val map = DoubleArray(3)
        for (i in north.indices) {
            frame.localNedToMap(north[i], east[i], 0.0, alignment, map)
            initializer.add(i * STEP_NS, map[0], map[1], 1.0, north[i], east[i])
        }

        assertEquals(capacity, initializer.size)
        assertEquals(0L, initializer.oldestTimestampNs)
        assertEquals(3 * STEP_NS, initializer.newestTimestampNs)

        val fit = MapYawFit()
        assertTrue(initializer.fit(frame, fit))
        assertEquals(capacity, fit.pointCount)
        assertEquals(alignment.x, fit.x, TOLERANCE)
        assertEquals(alignment.y, fit.y, TOLERANCE)
        assertEquals(alignment.yawRad, fit.yawRad, TOLERANCE)
        // chords of the 4 remaining points, oldest to newest: 2 + 3 + 5
        assertEquals(10.0, fit.distanceMeters, TOLERANCE)
    }

    @Test
    fun clear_emptiesTheBuffer() {
        val initializer = MapYawInitializer(3)
        for (i in 0 until 5) {
            initializer.add(i * STEP_NS, i.toDouble(), 0.0, 1.0, i.toDouble(), 0.0)
        }
        assertEquals(3, initializer.size)

        initializer.clear()

        assertEquals(0, initializer.size)
        assertFalse(initializer.fit(MapFrame(), MapYawFit()))
        initializer.add(9 * STEP_NS, 0.0, 0.0, 1.0, 0.0, 0.0)
        assertEquals(1, initializer.size)
        assertEquals(9 * STEP_NS, initializer.oldestTimestampNs)
        assertEquals(9 * STEP_NS, initializer.newestTimestampNs)
    }

    @Test
    fun addAndFit_doNotAllocate() {
        val frame = MapFrame(true)
        val initializer = MapYawInitializer(TRACK_NORTH.size)
        val fit = MapYawFit()
        var fitted = true
        val run = {
            // twice the capacity, so that the ring wraps
            for (repetition in 0 until 2) {
                for (i in TRACK_NORTH.indices) {
                    initializer.add(
                        i * STEP_NS,
                        TRACK_EAST[i],
                        TRACK_NORTH[i],
                        WEIGHT,
                        TRACK_NORTH[i],
                        TRACK_EAST[i]
                    )
                    if (initializer.size >= MapYawInitializer.MIN_POINTS) {
                        fitted = initializer.fit(frame, fit) && fitted
                    }
                }
            }
        }
        val nothing = {}

        run()
        run()
        nothing()

        val reference = minAllocatedBytes { nothing() }
        assertEquals(reference, minAllocatedBytes { run() })
        assertTrue(fitted)
    }

    /**
     * Difference of two angles wrapped to (-π, π].
     */
    private fun angleDifference(a: Double, b: Double): Double {
        val difference = a - b
        return kotlin.math.atan2(sin(difference), cos(difference))
    }

    private companion object {
        /** Yaws of the exact recovery test, in degrees. */
        val YAWS_DEGREES = doubleArrayOf(0.0, 90.0, 179.0, -135.0)

        /** North coordinates of a walk with two left turns, in meters. */
        val TRACK_NORTH = doubleArrayOf(0.0, 4.0, 8.0, 12.0, 16.0, 16.0, 16.0, 16.0, 12.0, 8.0)

        /** East coordinates of the same walk, in meters. */
        val TRACK_EAST = doubleArrayOf(0.0, 0.0, 0.0, 0.0, 0.0, -4.0, -8.0, -12.0, -12.0, -12.0)

        /** Time between two points, in nanoseconds. */
        const val STEP_NS = 3_000_000_000L

        /** Weight of the noise-free fixes. */
        const val WEIGHT = 0.25

        /** Standard deviation of the fix noise per axis, in meters. */
        const val NOISE_SIGMA = 1.0

        /** Number of noise realisations. */
        const val SEEDS = 500

        /** Seed of the generator of the seeds of the noise realisations. */
        const val MASTER_SEED = 58L

        /** Relative tolerance of an empirical standard deviation against the reported one. */
        const val RELATIVE_TOLERANCE = 0.15

        /** Absolute tolerance of the noise-free checks. */
        const val TOLERANCE = 1e-9
    }
}
