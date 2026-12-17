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

package com.irurueta.android.navigation.inertial

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.Random
import kotlin.math.sqrt

class WifiPositionSolverTest {

    private val aps = listOf(
        FusedAccessPoint("a", 0.0, 0.0, 2.5),
        FusedAccessPoint("b", 20.0, 0.0, 2.5, 0.0),
        FusedAccessPoint("c", 20.0, 10.0, 2.5),
        FusedAccessPoint("d", 0.0, 10.0, 2.5)
    ).associateBy { it.id }

    private fun dist(ap: FusedAccessPoint, x: Double, y: Double, z: Double): Double {
        val dx = x - ap.x
        val dy = y - ap.y
        val dz = z - ap.z
        return sqrt(dx * dx + dy * dy + dz * dz)
    }

    private fun ranges(x: Double, y: Double, z: Double, std: Double, noise: Random?) =
        aps.values.map {
            WifiRange(it.id, dist(it, x, y, z) + (noise?.nextGaussian() ?: 0.0) * std, std)
        }

    @Test
    fun solve2d_exactRanges_recoverPosition() {
        val solver = WifiPositionSolver()
        solver.planarHeight = 1.0

        assertTrue(solver.solve(ranges(7.0, 3.0, 1.0, 0.1, null), aps))

        assertEquals(7.0, solver.x, 1e-6)
        assertEquals(3.0, solver.y, 1e-6)
        assertEquals(1.0, solver.z, 0.0)
        assertEquals(4, solver.usedCount)
        assertTrue(solver.iterations in 1..50)
        assertEquals(2, solver.dimension)
    }

    @Test
    fun solve2d_minimumThreeRanges() {
        val solver = WifiPositionSolver()
        val all = ranges(12.0, 6.0, 0.0, 0.1, null)

        assertTrue(solver.solve(all.take(3), aps))
        assertEquals(12.0, solver.x, 1e-5)
        assertFalse(solver.solve(all.take(2), aps))
    }

    @Test
    fun solve3d_exactRanges_recoverPosition() {
        val withHeights = mapOf(
            "a" to FusedAccessPoint("a", 0.0, 0.0, 0.0),
            "b" to FusedAccessPoint("b", 20.0, 0.0, 3.0),
            "c" to FusedAccessPoint("c", 20.0, 10.0, 0.0),
            "d" to FusedAccessPoint("d", 0.0, 10.0, 3.0)
        )
        val r = withHeights.values.map { WifiRange(it.id, dist(it, 8.0, 4.0, 1.5), 0.1) }
        val solver = WifiPositionSolver(true)

        assertTrue(solver.solve(r, withHeights))

        assertEquals(8.0, solver.x, 1e-5)
        assertEquals(4.0, solver.y, 1e-5)
        assertEquals(1.5, solver.z, 1e-5)
        assertEquals(3, solver.dimension)
        assertFalse(solver.solve(r.take(3), withHeights))
        // coplanar access points have a mirror solution
        assertFalse(solver.solve(ranges(8.0, 4.0, 1.5, 0.1, null), aps))
    }

    @Test
    fun solve_noisyRanges_areConsistentWithCovariance() {
        val solver = WifiPositionSolver()
        val random = Random(1234)
        val trials = 400
        var nees = 0.0
        for (t in 0 until trials) {
            assertTrue(solver.solve(ranges(7.0, 3.0, 0.0, 0.3, random), aps))
            val ex = solver.x - 7.0
            val ey = solver.y - 3.0
            val c00 = solver.covariance(0, 0)
            val c01 = solver.covariance(0, 1)
            val c11 = solver.covariance(1, 1)
            assertEquals(c01, solver.covariance(1, 0), 1e-12)
            val det = c00 * c11 - c01 * c01
            nees += (c11 * ex * ex - 2.0 * c01 * ex * ey + c00 * ey * ey) / det
        }
        // mean NEES of a 2D Gaussian error is 2; 400 trials give a standard error of 0.1
        assertEquals(2.0, nees / trials, 0.4)
    }

    @Test
    fun solve_accessPointSigma_inflatesCovariance() {
        val solver = WifiPositionSolver()
        val noSigma = aps.mapValues { FusedAccessPoint(it.key, it.value.x, it.value.y, it.value.z) }
        val withSigma =
            aps.mapValues { FusedAccessPoint(it.key, it.value.x, it.value.y, it.value.z, 1.0) }
        val r = ranges(7.0, 3.0, 0.0, 0.3, null)

        assertTrue(solver.solve(r, noSigma))
        val base = solver.covariance(0, 0)
        assertTrue(solver.solve(r, withSigma))

        assertTrue(solver.covariance(0, 0) > base)
    }

    @Test
    fun solve_collinearAccessPoints_areRejected() {
        val line = mapOf(
            "a" to FusedAccessPoint("a", 0.0, 0.0, 0.0),
            "b" to FusedAccessPoint("b", 10.0, 0.0, 0.0),
            "c" to FusedAccessPoint("c", 20.0, 0.0, 0.0)
        )
        val r = line.values.map { WifiRange(it.id, dist(it, 5.0, 5.0, 0.0), 0.1) }

        assertFalse(WifiPositionSolver().solve(r, line))
    }

    @Test
    fun solve_invalidRangesAreSkipped() {
        val solver = WifiPositionSolver()
        val r = ranges(7.0, 3.0, 0.0, 0.1, null) + listOf(
            WifiRange("unknown", 5.0, 0.1),
            WifiRange("a", Double.NaN, 0.1),
            WifiRange("a", -1.0, 0.1),
            WifiRange("a", 5.0, 0.0)
        )

        assertTrue(solver.solve(r, aps))

        assertEquals(4, solver.usedCount)
        assertEquals(7.0, solver.x, 1e-5)
    }

    @Test
    fun solve_withoutRanges_isRejected() {
        assertFalse(WifiPositionSolver().solve(emptyList(), aps))
    }

    @Test
    fun solve_notConverging_isRejected() {
        val solver = WifiPositionSolver()
        solver.maxIterations = 1
        solver.convergenceThreshold = 1e-12

        assertFalse(solver.solve(ranges(7.0, 3.0, 0.0, 0.1, null), aps))
    }

    @Test
    fun solve_rangesInconsistentWithEachOther_stillReturnsLeastSquares() {
        val solver = WifiPositionSolver()
        val r = ranges(7.0, 3.0, 0.0, 0.1, null).toMutableList()
        r[0] = WifiRange("a", 30.0, 0.1)

        assertTrue(solver.solve(r, aps))
        assertTrue(solver.x.isFinite() && solver.y.isFinite())
    }

    @Test
    fun solve_positionOnAccessPoint_works() {
        val solver = WifiPositionSolver()
        solver.planarHeight = 2.5
        val r = ranges(0.0, 0.0, 2.5, 0.1, null)

        assertTrue(solver.solve(r, aps))
        assertEquals(0.0, solver.x, 1e-5)
        assertEquals(0.0, solver.y, 1e-5)
    }

    @Test
    fun settings_areValidated() {
        val solver = WifiPositionSolver()

        assertThrows(IllegalArgumentException::class.java) { solver.maxIterations = 0 }
        assertThrows(IllegalArgumentException::class.java) { solver.convergenceThreshold = 0.0 }
        assertThrows(IllegalArgumentException::class.java) { solver.minimumGeometryMeasure = -1.0 }
        solver.minimumGeometryMeasure = 0.0
        assertEquals(0.0, solver.minimumGeometryMeasure, 0.0)
        assertThrows(IllegalArgumentException::class.java) { solver.covariance(2, 0) }
        assertThrows(IllegalArgumentException::class.java) { solver.covariance(0, -1) }
    }
}
