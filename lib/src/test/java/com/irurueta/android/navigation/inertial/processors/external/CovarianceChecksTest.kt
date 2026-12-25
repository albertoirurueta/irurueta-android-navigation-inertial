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
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.concurrent.CountDownLatch
import java.util.concurrent.atomic.AtomicInteger
import kotlin.math.PI
import kotlin.math.atan2

/**
 * Tests of [CovarianceChecks.isValid].
 */
class CovarianceChecksTest {

    @Test
    fun isValid_matrixThatIsNot3x3_false() {
        assertFalse(isValid(Matrix.identity(2, 2), 2))
        assertFalse(isValid(Matrix.identity(3, 2), 2))
        assertFalse(isValid(Matrix.identity(2, 3), 2))
        assertFalse(isValid(Matrix.identity(4, 4), 3))
    }

    @Test
    fun isValid_zeroVariance_dependsOnStrictlyPositive() {
        val cov = diagonal(1.0, 0.0, 1.0)

        assertTrue(isValid(cov, 2, strictlyPositive = false))
        assertTrue(isValid(cov, 3, strictlyPositive = false))
        assertFalse(isValid(cov, 2, strictlyPositive = true))
        assertFalse(isValid(cov, 3, strictlyPositive = true))
        assertTrue(isValid(diagonal(0.0, 0.0, 0.0), 3, strictlyPositive = false))
    }

    @Test
    fun isValid_negativeVariance_false() {
        assertFalse(isValid(diagonal(1.0, -1.0, 1.0), 2, strictlyPositive = false))
        assertFalse(isValid(diagonal(1.0, -1.0, 1.0), 2, strictlyPositive = true))
    }

    @Test
    fun isValid_leadingBlockOf2_ignoresThirdRowAndColumn() {
        val cov = covarianceMatrix(
            1.0, 0.0, Double.NaN,
            0.0, 1.0, 5.0,
            7.0, Double.POSITIVE_INFINITY, -1.0
        )

        assertTrue(isValid(cov, 2, strictlyPositive = true))
        assertFalse(isValid(cov, 3, strictlyPositive = true))
        assertFalse(isValid(cov, 3, strictlyPositive = false))
    }

    @Test
    fun isValid_singularWithPositiveDiagonal_true() {
        val cov = covarianceMatrix(
            4.0, 2.0, 2.0,
            2.0, 1.0, 1.0,
            2.0, 1.0, 1.0
        )

        assertTrue(isValid(cov, 2, strictlyPositive = true))
        assertTrue(isValid(cov, 3, strictlyPositive = true))
    }

    @Test
    fun isValid_nonFiniteElement_false() {
        for (value in doubleArrayOf(
            Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY
        )) {
            for (index in 0 until CovarianceChecks.ROWS * CovarianceChecks.ROWS) {
                val cov = Matrix.identity(3, 3)
                cov.setElementAtIndex(index, value)

                assertFalse(isValid(cov, 3, strictlyPositive = false))
                assertFalse(isValid(cov, 3, strictlyPositive = true))
            }
        }
    }

    @Test
    fun isValid_indefiniteWithNonNegativeMinors_false() {
        val c = 0.9
        val cov = covarianceMatrix(1.0, c, -c, c, 1.0, c, -c, c, 1.0)

        assertTrue(isValid(cov, 2))
        assertFalse(isValid(cov, 3))
    }

    @Test
    fun isValid_asymmetrySmallAgainstLargestVarianceOnly_false() {
        // the difference, 1e-5, was below 1e-9 times the largest variance (1e6), which was
        // accepted before; the pair allows 1e-9 * sqrt(1e6 * 1) = 1e-6
        val cov = covarianceMatrix(1e6, 1e-5, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)

        assertFalse(isValid(cov, 2))
        assertFalse(isValid(cov, 3))

        cov.setElementAt(0, 1, 1e-7)
        assertTrue(isValid(cov, 3))
    }

    @Test
    fun isValid_smallCorrelationWithZeroVariance_false() {
        // accepted before, as the minor -1e-20 was within the tolerance
        val cov = covarianceMatrix(1.0, 1e-10, 0.0, 1e-10, 0.0, 0.0, 0.0, 0.0, 1.0)

        assertFalse(isValid(cov, 2, strictlyPositive = false))
        assertFalse(isValid(cov, 3, strictlyPositive = false))
    }

    @Test
    fun isValid_indefiniteHiddenByOneLargeVariance_false() {
        // accepted before: the tolerances were relative to 1e6, so neither the minor -3 nor the
        // determinant -3e6 were below them
        val cov = covarianceMatrix(1e6, 0.0, 0.0, 0.0, 1.0, 2.0, 0.0, 2.0, 1.0)

        assertFalse(isValid(cov, 3))
        assertFalse(isValid(cov, 3, strictlyPositive = false))
    }

    @Test
    fun isValid_indefiniteBeyondTheRangeOfProducts_false() {
        // accepted before: the products of the minors overflowed to NaN or underflowed to zero
        for (scale in doubleArrayOf(1e200, 1e-200)) {
            val cov = covarianceMatrix(
                scale, 2.0 * scale, 0.0,
                2.0 * scale, scale, 0.0,
                0.0, 0.0, scale
            )

            assertFalse(isValid(cov, 2))
            assertFalse(isValid(cov, 3))
        }
    }

    @Test
    fun isValid_sameMatrixFromSeveralThreads_isAlwaysRight() {
        // the check is a read of the matrix: each thread uses its own temporary storage
        val valid = covarianceMatrix(4.0, 2.0, 1.0, 2.0, 3.0, 0.5, 1.0, 0.5, 2.0)
        val c = 0.9
        val invalid = covarianceMatrix(1.0, c, -c, c, 1.0, c, -c, c, 1.0)
        val wrong = AtomicInteger()
        val start = CountDownLatch(1)
        val threads = List(THREADS) {
            Thread {
                start.await()
                for (i in 0 until CALLS_PER_THREAD) {
                    if (!isValid(valid, 3) || isValid(invalid, 3)) {
                        wrong.incrementAndGet()
                    }
                }
            }
        }
        threads.forEach { it.start() }
        start.countDown()
        threads.forEach { it.join() }

        assertEquals(0, wrong.get())
    }

    @Test
    fun isValid_doesNotModifyTheMatrix() {
        val values = doubleArrayOf(4.0, 2.0, 1.0, 2.0, 3.0, 0.5, 1.0, 0.5, 2.0)
        val cov = covarianceMatrix(*values)

        assertTrue(isValid(cov, 3))

        assertArrayEquals(values, rowMajor(cov), 0.0)
    }

    @Test
    fun isValid_covariancesRotatedToNed_staysTrue() {
        val covariances = listOf(
            // anisotropic
            diagonal(1e4, 1e-2, 1.0),
            diagonal(1e8, 1e-8, 1.0),
            // strongly correlated, between horizontal axes and with the height
            covarianceMatrix(4.0, 3.999999996, 0.0, 3.999999996, 4.0, 0.0, 0.0, 0.0, 1.0),
            covarianceMatrix(9.0, 0.0, 5.999, 0.0, 1.0, 0.0, 5.999, 0.0, 4.0),
            // singular along directions that no yaw of the sweep aligns with an axis
            outer(3.0, 1.0, 2.0),
            outer(-1.0, 5.0, 1.0)
        )
        val rotated = Matrix(3, 3)
        val yaws = DoubleArray(721) { -PI + it * PI / 360.0 }
        for (yDown in booleanArrayOf(false, true)) {
            val frame = MapFrame(yDown)
            for (covariance in covariances) {
                for (yaw in yaws) {
                    frame.rotateCovarianceMapToNed(covariance, alignment(yaw), rotated)

                    assertTrue("yaw $yaw", isValid(rotated, 2, strictlyPositive = false))
                    assertTrue("yaw $yaw", isValid(rotated, 3, strictlyPositive = false))
                }
            }
        }
    }

    @Test
    fun removeRotationResidue_singularCovarianceRotatedOntoAnAxis_becomesValid() {
        // full correlation at 45 degrees: rotated by that yaw one variance should be zero but is
        // about 1e-32 and its covariances about 1e-16, which the check rejects
        val cov = covarianceMatrix(1.0, 1.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        assertTrue(isValid(cov, 2, strictlyPositive = true))
        val rotated = Matrix(3, 3)
        for (yDown in booleanArrayOf(false, true)) {
            for (quarter in 0 until 4) {
                val yaw = atan2(1.0, 1.0) + quarter * PI / 2.0
                MapFrame(yDown).rotateCovarianceMapToNed(cov, alignment(yaw), rotated)
                if (quarter == 0 && !yDown) {
                    assertFalse(isValid(rotated, 2, strictlyPositive = false))
                }

                CovarianceChecks.removeRotationResidue(rotated, 2)

                assertTrue("yaw $yaw", isValid(rotated, 2, strictlyPositive = false))
                assertTrue("yaw $yaw", isValid(rotated, 3, strictlyPositive = false))
                // the whole variance is on one horizontal axis and the other one is exactly zero
                val north = rotated.getElementAt(0, 0)
                val east = rotated.getElementAt(1, 1)
                assertEquals(2.0, north + east, 1e-12)
                assertEquals(0.0, minOf(north, east), 0.0)
                assertEquals(0.0, rotated.getElementAt(0, 1), 0.0)
                assertEquals(0.0, rotated.getElementAt(1, 0), 0.0)
                assertEquals(1.0, rotated.getElementAt(2, 2), 0.0)
            }
        }
    }

    @Test
    fun removeRotationResidue_makesThePairsEqual() {
        val cov = covarianceMatrix(4.0, 2.0, 1.0, 2.0 + 1e-12, 3.0, 0.5, 1.0, 0.5 - 1e-12, 2.0)

        CovarianceChecks.removeRotationResidue(cov, 3)

        assertEquals(cov.getElementAt(0, 1), cov.getElementAt(1, 0), 0.0)
        assertEquals(2.0 + 0.5e-12, cov.getElementAt(0, 1), 1e-15)
        assertEquals(cov.getElementAt(1, 2), cov.getElementAt(2, 1), 0.0)
        assertEquals(0.5 - 0.5e-12, cov.getElementAt(1, 2), 1e-15)
        assertArrayEquals(doubleArrayOf(4.0, 3.0, 2.0), diagonalOf(cov), 0.0)
    }

    @Test
    fun removeRotationResidue_smallButMeaningfulVariance_isKept() {
        // a variance 1e-10 times the largest one is far above the residue of a rotation
        val values = doubleArrayOf(1.0, 5e-6, 0.0, 5e-6, 1e-10, 0.0, 0.0, 0.0, 1.0)
        val cov = covarianceMatrix(*values)

        CovarianceChecks.removeRotationResidue(cov, 3)

        assertArrayEquals(values, rowMajor(cov), 0.0)
        assertTrue(isValid(cov, 3))
    }

    @Test
    fun removeRotationResidue_blockOf2_leavesTheThirdRowAndColumn() {
        val cov = covarianceMatrix(2.0, 1e-16, 7.0, -1e-16, 1e-32, 5.0, 3.0, 9.0, -1.0)

        CovarianceChecks.removeRotationResidue(cov, 2)

        assertArrayEquals(
            doubleArrayOf(2.0, 0.0, 7.0, 0.0, 0.0, 5.0, 3.0, 9.0, -1.0), rowMajor(cov), 0.0
        )
    }

    @Test
    fun removeRotationResidue_doesNotRepairAnInvalidCovariance() {
        // a negative variance beyond the residue, and a correlation above one
        val negative = covarianceMatrix(2.0, 0.0, 0.0, 0.0, -1e-9, 0.0, 0.0, 0.0, 1.0)
        val correlated = covarianceMatrix(1.0, 2.0, 0.0, 2.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        for (cov in listOf(negative, correlated)) {
            val before = rowMajor(cov)

            CovarianceChecks.removeRotationResidue(cov, 3)

            assertArrayEquals(before, rowMajor(cov), 0.0)
            assertFalse(isValid(cov, 3, strictlyPositive = false))
        }
    }

    @Test
    fun removeRotationResidue_withoutAFinitePositiveVariance_doesNothing() {
        val matrices = listOf(
            diagonal(0.0, 0.0, 0.0),
            diagonal(-1.0, -2.0, -3.0),
            covarianceMatrix(Double.NaN, 1.0, 0.0, 2.0, Double.NaN, 0.0, 0.0, 0.0, Double.NaN),
            covarianceMatrix(Double.POSITIVE_INFINITY, 1.0, 0.0, 2.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        )
        for (cov in matrices) {
            val before = rowMajor(cov)

            CovarianceChecks.removeRotationResidue(cov, 3)

            assertArrayEquals(before, rowMajor(cov), 0.0)
        }
    }

    @Test
    fun removeRotationResidue_covariancesRotatedToNed_keepsThemValidAndAlmostEqual() {
        val covariances = listOf(
            diagonal(1e4, 1e-2, 1.0),
            covarianceMatrix(4.0, 3.999999996, 0.0, 3.999999996, 4.0, 0.0, 0.0, 0.0, 1.0),
            outer(3.0, 1.0, 2.0)
        )
        val rotated = Matrix(3, 3)
        val cleaned = Matrix(3, 3)
        val yaws = DoubleArray(721) { -PI + it * PI / 360.0 }
        for (covariance in covariances) {
            for (yaw in yaws) {
                MapFrame().rotateCovarianceMapToNed(covariance, alignment(yaw), rotated)
                cleaned.copyFrom(rotated)

                CovarianceChecks.removeRotationResidue(cleaned, 3)

                assertTrue("yaw $yaw", isValid(cleaned, 3, strictlyPositive = false))
                assertArrayEquals(rowMajor(rotated), rowMajor(cleaned), 1e-11)
            }
        }
    }

    /** Calls the check, by default with a strictly positive diagonal. */
    private fun isValid(m: Matrix, n: Int, strictlyPositive: Boolean = true): Boolean =
        CovarianceChecks.isValid(m, n, strictlyPositive)

    /** Diagonal of a 3x3 matrix. */
    private fun diagonalOf(m: Matrix): DoubleArray =
        doubleArrayOf(m.getElementAt(0, 0), m.getElementAt(1, 1), m.getElementAt(2, 2))

    /** 3x3 diagonal matrix. */
    private fun diagonal(a: Double, b: Double, c: Double): Matrix =
        covarianceMatrix(a, 0.0, 0.0, 0.0, b, 0.0, 0.0, 0.0, c)

    /** Rank-1 matrix `u uᵀ` of `u = (x, y, z)`. */
    private fun outer(x: Double, y: Double, z: Double): Matrix =
        covarianceMatrix(x * x, x * y, x * z, y * x, y * y, y * z, z * x, z * y, z * z)

    /** Alignment at the origin of the map with the given yaw. */
    private fun alignment(yaw: Double): MapAlignment = MapAlignment().set(0.0, 0.0, 0.0, yaw)

    private companion object {
        /** Threads of the concurrency test. */
        const val THREADS = 8

        /** Checks made by each thread of the concurrency test. */
        const val CALLS_PER_THREAD = 20_000
    }
}
