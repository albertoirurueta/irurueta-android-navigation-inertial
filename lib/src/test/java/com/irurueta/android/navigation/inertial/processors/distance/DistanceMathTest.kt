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

package com.irurueta.android.navigation.inertial.processors.distance

import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

class DistanceMathTest {

    @Test
    fun norm_computesRequestedComponents() {
        val v = doubleArrayOf(3.0, 4.0, 12.0)

        assertEquals(13.0, DistanceMath.norm(v), 1e-12)
        assertEquals(5.0, DistanceMath.norm(v, 2), 1e-12)
        assertThrows(IllegalArgumentException::class.java) { DistanceMath.norm(DoubleArray(2)) }
    }

    @Test
    fun distanceAndVariance_isotropic_varianceIsSigmaSquared() {
        val result = DoubleArray(2)
        val cov = diag(0.04, 0.04, 0.04)

        DistanceMath.distanceAndVariance(doubleArrayOf(1.0, 2.0, 2.0), cov, false, result)

        assertEquals(3.0, result[0], 1e-12)
        assertEquals(0.04, result[1], 1e-12)
    }

    @Test
    fun distanceAndVariance_anisotropic_alongAndAcross() {
        val result = DoubleArray(2)
        val cov = diag(0.01, 0.09, 0.25)

        DistanceMath.distanceAndVariance(doubleArrayOf(10.0, 0.0, 0.0), cov, false, result)
        assertEquals(0.01, result[1], 1e-12)

        DistanceMath.distanceAndVariance(doubleArrayOf(0.0, 0.0, -2.0), cov, false, result)
        assertEquals(2.0, result[0], 1e-12)
        assertEquals(0.25, result[1], 1e-12)

        DistanceMath.distanceAndVariance(doubleArrayOf(3.0, 4.0, 0.0), cov, false, result)
        assertEquals(5.0, result[0], 1e-12)
        assertEquals(0.36 * 0.01 + 0.64 * 0.09, result[1], 1e-12)
    }

    @Test
    fun distanceAndVariance_rotationInvariant() {
        val cov = doubleArrayOf(0.04, 0.01, 0.0, 0.01, 0.09, 0.02, 0.0, 0.02, 0.16)
        val delta = doubleArrayOf(1.0, -2.0, 0.5)
        val reference = DoubleArray(2)
        DistanceMath.distanceAndVariance(delta, cov, false, reference)

        val angle = 0.7
        val c = cos(angle)
        val s = sin(angle)
        // rotation about z: R = [[c,-s,0],[s,c,0],[0,0,1]]
        val r = doubleArrayOf(c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0)
        val rotatedDelta = DoubleArray(3)
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                rotatedDelta[i] += r[i * 3 + j] * delta[j]
            }
        }
        val rotatedCov = DoubleArray(9)
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                for (k in 0 until 3) {
                    for (l in 0 until 3) {
                        rotatedCov[i * 3 + j] += r[i * 3 + k] * cov[k * 3 + l] * r[j * 3 + l]
                    }
                }
            }
        }
        val result = DoubleArray(2)
        DistanceMath.distanceAndVariance(rotatedDelta, rotatedCov, false, result)

        assertEquals(reference[0], result[0], 1e-12)
        assertEquals(reference[1], result[1], 1e-12)
    }

    @Test
    fun distanceAndVariance_horizontalIgnoresDown() {
        val result = DoubleArray(2)
        val cov = diag(0.01, 0.04, 1.0)

        DistanceMath.distanceAndVariance(doubleArrayOf(3.0, 0.0, 4.0), cov, true, result)
        assertEquals(3.0, result[0], 1e-12)
        assertEquals(0.01, result[1], 1e-12)

        DistanceMath.distanceAndVariance(doubleArrayOf(3.0, 0.0, 4.0), cov, false, result)
        assertEquals(5.0, result[0], 1e-12)
        assertEquals(0.36 * 0.01 + 0.64 * 1.0, result[1], 1e-12)
    }

    @Test
    fun distanceAndVariance_zeroDistance_usesIsotropicBound() {
        val result = DoubleArray(2)
        val cov = diag(0.03, 0.06, 0.09)

        DistanceMath.distanceAndVariance(DoubleArray(3), cov, false, result)
        assertEquals(0.0, result[0], 0.0)
        assertEquals(0.06, result[1], 1e-12)

        DistanceMath.distanceAndVariance(DoubleArray(3), cov, true, result)
        assertEquals(0.045, result[1], 1e-12)
    }

    @Test
    fun distanceAndVariance_shortArrays_throw() {
        assertThrows(IllegalArgumentException::class.java) {
            DistanceMath.distanceAndVariance(DoubleArray(2), DoubleArray(9), false, DoubleArray(2))
        }
        assertThrows(IllegalArgumentException::class.java) {
            DistanceMath.distanceAndVariance(DoubleArray(3), DoubleArray(8), false, DoubleArray(2))
        }
        assertThrows(IllegalArgumentException::class.java) {
            DistanceMath.distanceAndVariance(DoubleArray(3), DoubleArray(9), false, DoubleArray(1))
        }
    }

    @Test
    fun resolved_comparesDistanceWithFactorTimesSigma() {
        assertTrue(DistanceMath.resolved(1.0, 0.01, 3.0))
        assertFalse(DistanceMath.resolved(0.3, 0.01, 3.0))
        assertFalse(DistanceMath.resolved(0.1, 0.01, 3.0))
        assertFalse(DistanceMath.resolved(1.0, Double.NaN, 3.0))
        assertTrue(DistanceMath.resolved(1.0, 0.0, 3.0))
    }

    @Test
    fun biasCorrected_removesTrace() {
        val cov = diag(0.04, 0.04, 0.01)

        assertEquals(sqrt(4.0 - 0.09), DistanceMath.biasCorrected(2.0, cov), 1e-12)
        assertEquals(sqrt(4.0 - 0.08), DistanceMath.biasCorrected(2.0, cov, true), 1e-12)
        assertEquals(0.0, DistanceMath.biasCorrected(0.1, cov), 0.0)
        assertThrows(IllegalArgumentException::class.java) {
            DistanceMath.biasCorrected(1.0, DoubleArray(3))
        }
    }

    @Test
    fun displacementCovariance_combinesBlocks() {
        val p = diag(1.0, 2.0, 3.0)
        val sigma = diag(0.5, 0.5, 0.5)
        val c = doubleArrayOf(0.1, 0.2, 0.0, 0.0, 0.1, 0.0, 0.3, 0.0, 0.1)
        val result = DoubleArray(9)

        DistanceMath.displacementCovariance(p, c, sigma, result)

        assertEquals(1.5 - 0.2, result[0], 1e-12)
        assertEquals(2.5 - 0.2, result[4], 1e-12)
        assertEquals(3.5 - 0.2, result[8], 1e-12)
        assertEquals(-0.2, result[1], 1e-12)
        assertEquals(-0.2, result[3], 1e-12)
        assertEquals(-0.3, result[2], 1e-12)
        assertEquals(-0.3, result[6], 1e-12)
        assertEquals(0.0, result[5], 1e-12)
        assertEquals(0.0, result[7], 1e-12)
        assertThrows(IllegalArgumentException::class.java) {
            DistanceMath.displacementCovariance(p, c, sigma, DoubleArray(8))
        }
    }

    @Test
    fun displacementCovariance_fullyCorrelatedStartCancels() {
        val p = diag(1.0, 1.0, 1.0)
        val result = DoubleArray(9)

        DistanceMath.displacementCovariance(p, p, p, result)

        assertTrue(result.all { it == 0.0 })
    }

    private fun diag(a: Double, b: Double, c: Double): DoubleArray {
        return doubleArrayOf(a, 0.0, 0.0, 0.0, b, 0.0, 0.0, 0.0, c)
    }
}
