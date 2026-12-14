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

package com.irurueta.android.navigation.inertial.processors.uncertainty

import com.irurueta.algebra.Matrix
import com.irurueta.geometry.InhomogeneousPoint2D
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.Random
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

class PositionCovarianceTest {

    @Test
    fun constructor_hasExpectedDefaults() {
        val covariance = PositionCovariance()

        assertEquals(PositionFrame.LOCAL_NED, covariance.frame)
        assertEquals(9, covariance.covariance.size)
        assertTrue(covariance.covariance.all { it == 0.0 })
    }

    @Test
    fun set_copiesCovarianceAndFrame() {
        val source = DoubleArray(9) { it.toDouble() }
        val covariance = PositionCovariance()
        val result = PositionCovariance()

        covariance.set(source, PositionFrame.ECEF)
        source[0] = 100.0
        covariance.copyTo(result)

        assertEquals(0.0, covariance.covariance[0], 0.0)
        assertEquals(PositionFrame.ECEF, covariance.frame)
        assertEquals(8.0, result.covariance[8], 0.0)
        assertEquals(PositionFrame.ECEF, result.frame)
        assertThrows(IllegalArgumentException::class.java) {
            covariance.set(DoubleArray(8), PositionFrame.POSE)
        }
    }

    @Test
    fun set_fromMatrix_copiesCovarianceAndChecksSize() {
        val source = Matrix(3, 3)
        source.fromArray(DoubleArray(9) { it.toDouble() }, false)
        val covariance = PositionCovariance()

        covariance.set(source, PositionFrame.ECEF)

        assertArrayEquals(DoubleArray(9) { it.toDouble() }, covariance.covariance, 0.0)
        assertEquals(PositionFrame.ECEF, covariance.frame)
        assertThrows(IllegalArgumentException::class.java) {
            covariance.set(Matrix(3, 2), PositionFrame.ECEF)
        }
    }

    @Test
    fun standardDeviationsAndMargins_ofDiagonalCovariance() {
        val covariance = diagonal(4.0, 9.0, 16.0)
        val sigmas = DoubleArray(3)
        val margins = DoubleArray(3)

        covariance.getStandardDeviations(sigmas)
        covariance.getMargins(1.96, margins)

        assertEquals(2.0, sigmas[0], 1e-12)
        assertEquals(3.0, sigmas[1], 1e-12)
        assertEquals(4.0, sigmas[2], 1e-12)
        assertEquals(1.96 * 2.0, margins[0], 1e-12)
        assertEquals(1.96 * 4.0, margins[2], 1e-12)
    }

    @Test
    fun margins_clampTinyNegativeDiagonalAndCheckSize() {
        val covariance = diagonal(-1e-30, 1.0, 1.0)
        val margins = DoubleArray(3)

        covariance.getMargins(2.0, margins)

        assertEquals(0.0, margins[0], 0.0)
        assertThrows(IllegalArgumentException::class.java) {
            covariance.getMargins(2.0, DoubleArray(2))
        }
        assertThrows(IllegalArgumentException::class.java) {
            covariance.getStandardDeviations(DoubleArray(2))
        }
    }

    @Test
    fun getCovariance_copiesToMatrixAndChecksSize() {
        val covariance = PositionCovariance()
        covariance.set(DoubleArray(9) { it.toDouble() }, PositionFrame.POSE)
        val matrix = Matrix(3, 3)

        covariance.getCovariance(matrix)

        assertEquals(5.0, matrix.getElementAt(1, 2), 0.0)
        assertEquals(6.0, matrix.getElementAt(2, 0), 0.0)
        assertThrows(IllegalArgumentException::class.java) {
            covariance.getCovariance(Matrix(2, 3))
        }
    }

    @Test
    fun toAccuracy3D_semiAxesEqualFactorTimesSquareRootOfEigenvalues() {
        val k = ConfidenceFactor.joint(0.95, 3)
        // rotated covariance: eigenvalues 1, 4 and 25 (m²)
        val covariance = rotatedAboutZ(doubleArrayOf(1.0, 4.0, 25.0), 0.7)

        val accuracy = covariance.toAccuracy3D(k)

        assertEquals(k, accuracy.standardDeviationFactor, 0.0)
        assertEquals(k * 1.0, accuracy.smallestAccuracyMeters, 1e-9)
        assertEquals(k * 5.0, accuracy.largestAccuracyMeters, 1e-9)
        val semiAxes = accuracy.toEllipsoid().semiAxesLengths.sortedArray()
        assertEquals(k * 1.0, semiAxes[0], 1e-9)
        assertEquals(k * 2.0, semiAxes[1], 1e-9)
        assertEquals(k * 5.0, semiAxes[2], 1e-9)
    }

    @Test
    fun toAccuracy3D_doesNotAliasInternalStorage() {
        val covariance = diagonal(1.0, 1.0, 1.0)
        val accuracy = covariance.toAccuracy3D(2.0)

        covariance.covariance[0] = 100.0

        assertEquals(1.0, accuracy.covarianceMatrix.getElementAt(0, 0), 0.0)
    }

    @Test
    fun toAccuracy3D_geodeticFrame_throws() {
        val covariance = diagonal(1.0, 1.0, 1.0)
        covariance.frame = PositionFrame.GEODETIC

        assertThrows(IllegalStateException::class.java) { covariance.toAccuracy3D(2.0) }
    }

    @Test
    fun toAccuracy3D_singularCovariance_hasZeroSmallestAccuracy() {
        val covariance = diagonal(1.0, 4.0, 0.0)

        val accuracy = covariance.toAccuracy3D(2.0)

        assertEquals(0.0, accuracy.smallestAccuracyMeters, 0.0)
        assertEquals(4.0, accuracy.largestAccuracyMeters, 1e-12)
    }

    @Test
    fun toHorizontalAccuracy2D_usesNorthEastBlockAndIgnoresDown() {
        val k = ConfidenceFactor.joint(0.95, 2)
        val covariance = PositionCovariance()
        // north-east block with eigenvalues 1 and 9 rotated by 30 degrees, large down variance
        val c = cos(Math.toRadians(30.0))
        val s = sin(Math.toRadians(30.0))
        val nn = c * c * 9.0 + s * s * 1.0
        val ee = s * s * 9.0 + c * c * 1.0
        val ne = c * s * (9.0 - 1.0)
        covariance.set(
            doubleArrayOf(nn, ne, 0.5, ne, ee, 0.25, 0.5, 0.25, 1e4),
            PositionFrame.LOCAL_NED
        )

        val accuracy = covariance.toHorizontalAccuracy2D(k)

        assertEquals(k, accuracy.standardDeviationFactor, 0.0)
        val ellipse = accuracy.toEllipse()
        assertEquals(k * 3.0, ellipse.semiMajorAxis, 1e-9)
        assertEquals(k * 1.0, ellipse.semiMinorAxis, 1e-9)
        assertEquals(2, accuracy.covarianceMatrix.rows)
    }

    @Test
    fun toHorizontalAccuracy2D_posFrameAccepted_otherFramesThrow() {
        val covariance = diagonal(1.0, 2.0, 3.0)
        covariance.frame = PositionFrame.POSE
        covariance.toHorizontalAccuracy2D(2.0)

        covariance.frame = PositionFrame.ECEF
        assertThrows(IllegalStateException::class.java) { covariance.toHorizontalAccuracy2D(2.0) }
        covariance.frame = PositionFrame.GEODETIC
        assertThrows(IllegalStateException::class.java) { covariance.toHorizontalAccuracy2D(2.0) }
    }

    @Test
    fun mapFrame_isAcceptedByEllipsoidAndEllipseAccuracyAndByMargins() {
        val covariance = diagonal(4.0, 9.0, 1.0)
        covariance.frame = PositionFrame.MAP

        covariance.toAccuracy3D(2.0)
        covariance.toHorizontalAccuracy2D(2.0)
        val margins = DoubleArray(3)
        covariance.getMargins(2.0, margins)

        assertEquals(PositionFrame.MAP, covariance.frame)
        assertEquals(4.0, margins[0], 1e-12)
        assertEquals(6.0, margins[1], 1e-12)
        assertEquals(2.0, margins[2], 1e-12)
    }

    @Test
    fun jointFactor_ellipseCoverageIsNinetyFivePercent() {
        val k = ConfidenceFactor.joint(0.95, 2)
        val covariance = PositionCovariance()
        covariance.set(
            doubleArrayOf(4.0, 1.5, 0.0, 1.5, 1.0, 0.0, 0.0, 0.0, 1.0),
            PositionFrame.LOCAL_NED
        )
        val ellipse = covariance.toHorizontalAccuracy2D(k).toEllipse()
        val random = Random(42)
        val l = cholesky(covariance.covariance)
        var inside = 0

        for (n in 0 until SAMPLES) {
            val g = DoubleArray(3) { random.nextGaussian() }
            val x = l[0] * g[0]
            val y = l[3] * g[0] + l[4] * g[1]
            if (ellipse.isInside(InhomogeneousPoint2D(x, y))) {
                inside++
            }
        }

        assertCoverage(inside.toDouble() / SAMPLES)
    }

    @Test
    fun jointFactor_ellipsoidCoverageIsNinetyFivePercent() {
        val k = ConfidenceFactor.joint(0.95, 3)
        val covariance = rotatedAboutZ(doubleArrayOf(1.0, 4.0, 25.0), 0.7)
        val ellipsoid = covariance.toAccuracy3D(k).toEllipsoid()
        val semiAxes = ellipsoid.semiAxesLengths
        val rotation = ellipsoid.rotation.asInhomogeneousMatrix()
        val random = Random(43)
        val l = cholesky(covariance.covariance)
        var inside = 0

        for (n in 0 until SAMPLES) {
            val g = DoubleArray(3) { random.nextGaussian() }
            val x = DoubleArray(3)
            for (i in 0 until 3) {
                for (j in 0..i) {
                    x[i] += l[i * 3 + j] * g[j]
                }
            }
            // coordinates in the ellipsoid frame: Rᵀ x
            var sum = 0.0
            for (i in 0 until 3) {
                var p = 0.0
                for (j in 0 until 3) {
                    p += rotation.getElementAt(j, i) * x[j]
                }
                sum += (p / semiAxes[i]) * (p / semiAxes[i])
            }
            if (sum <= 1.0) {
                inside++
            }
        }

        assertCoverage(inside.toDouble() / SAMPLES)
    }

    private fun assertCoverage(coverage: Double) {
        // standard error of a proportion of 0.95 with 100,000 samples is about 0.0007
        assertTrue("coverage $coverage", abs(coverage - 0.95) < 0.003)
    }

    private fun diagonal(a: Double, b: Double, c: Double): PositionCovariance {
        val covariance = PositionCovariance()
        covariance.set(doubleArrayOf(a, 0.0, 0.0, 0.0, b, 0.0, 0.0, 0.0, c), PositionFrame.LOCAL_NED)
        return covariance
    }

    private fun rotatedAboutZ(eigenvalues: DoubleArray, angle: Double): PositionCovariance {
        val c = cos(angle)
        val s = sin(angle)
        val r = doubleArrayOf(c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0)
        val result = DoubleArray(9)
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                for (k in 0 until 3) {
                    result[i * 3 + j] += r[i * 3 + k] * eigenvalues[k] * r[j * 3 + k]
                }
            }
        }
        val covariance = PositionCovariance()
        covariance.set(result, PositionFrame.LOCAL_NED)
        return covariance
    }

    private fun cholesky(a: DoubleArray): DoubleArray {
        val l = DoubleArray(9)
        for (i in 0 until 3) {
            for (j in 0..i) {
                var sum = a[i * 3 + j]
                for (k in 0 until j) {
                    sum -= l[i * 3 + k] * l[j * 3 + k]
                }
                l[i * 3 + j] = if (i == j) sqrt(sum) else sum / l[j * 3 + j]
            }
        }
        return l
    }

    private companion object {
        const val SAMPLES = 100_000
    }
}
