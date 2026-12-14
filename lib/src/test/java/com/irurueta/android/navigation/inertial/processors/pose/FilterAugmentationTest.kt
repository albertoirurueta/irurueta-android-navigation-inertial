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

package com.irurueta.android.navigation.inertial.processors.pose

import com.irurueta.algebra.Matrix
import com.irurueta.algebra.Utils
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import java.util.Random
import kotlin.math.abs

/**
 * Basic checks of [FilterAugmentation]: configuration, slots, validity and agreement with the
 * brute-force [AugmentedFilterReference] on a short sequence.
 */
class FilterAugmentationTest {

    @Test
    fun configure_layoutsColumns() {
        val augmentation = FilterAugmentation()
        augmentation.configure(startEnd = true, rolling = true, path = true)

        assertEquals(10, augmentation.columnCount)
        assertEquals(0, augmentation.getColumn(FilterAugmentation.START))
        assertEquals(3, augmentation.getColumn(FilterAugmentation.END))
        assertEquals(6, augmentation.getColumn(FilterAugmentation.ROLLING))
        assertEquals(9, augmentation.getColumn(FilterAugmentation.PATH))
        assertTrue(augmentation.valid)
        assertFalse(augmentation.isActive(FilterAugmentation.START))

        augmentation.configure(startEnd = false, rolling = false, path = true)
        assertEquals(1, augmentation.columnCount)
        assertEquals(-1, augmentation.getColumn(FilterAugmentation.START))
        assertEquals(0, augmentation.getColumn(FilterAugmentation.PATH))
    }

    @Test
    fun cloneCurrentPosition_whenSlotNotConfigured_returnsFalse() {
        val augmentation = FilterAugmentation()
        augmentation.configure(startEnd = false, rolling = false, path = true)

        assertFalse(augmentation.cloneCurrentPosition(FilterAugmentation.START, matrixOf(randomP(1))))
        assertFalse(augmentation.isActive(FilterAugmentation.START))
    }

    @Test
    fun cloneCurrentPosition_copiesPositionBlockAndCrossCovariance() {
        val augmentation = FilterAugmentation()
        augmentation.configure(startEnd = true, rolling = false, path = false)
        val p = randomP(2)

        assertTrue(augmentation.cloneCurrentPosition(FilterAugmentation.START, matrixOf(p)))

        val c = DoubleArray(STATE_SIZE * 6)
        val sigma = DoubleArray(36)
        augmentation.copyCrossCovarianceTo(c)
        augmentation.copyCovarianceTo(sigma)
        for (i in 0 until STATE_SIZE) {
            for (j in 0 until 3) {
                assertEquals(p[i * STATE_SIZE + 6 + j], c[i * 6 + j], 0.0)
                assertEquals(0.0, c[i * 6 + 3 + j], 0.0)
            }
        }
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                assertEquals(p[(6 + i) * STATE_SIZE + 6 + j], sigma[i * 6 + j], 0.0)
            }
        }
    }

    @Test
    fun cloneCurrentPosition_seedsEstimates() {
        val augmentation = FilterAugmentation()
        augmentation.configure(startEnd = true, rolling = false, path = false)

        augmentation.cloneCurrentPosition(
            FilterAugmentation.END,
            matrixOf(randomP(3)),
            doubleArrayOf(1.0, 2.0, 3.0)
        )

        assertArrayEquals(doubleArrayOf(1.0, 2.0, 3.0), augmentation.estimates.copyOfRange(3, 6), 0.0)
    }

    @Test
    fun release_clearsSlot() {
        val augmentation = FilterAugmentation()
        augmentation.configure(startEnd = true, rolling = false, path = true)
        val p = randomP(4)
        augmentation.cloneCurrentPosition(FilterAugmentation.START, matrixOf(p))
        augmentation.cloneCurrentPosition(FilterAugmentation.PATH, matrixOf(p))
        assertEquals(0.0, augmentation.getPathVariance(), 0.0)

        augmentation.release(FilterAugmentation.START)
        augmentation.release(FilterAugmentation.PATH)

        assertFalse(augmentation.isActive(FilterAugmentation.START))
        assertTrue(augmentation.getPathVariance().isNaN())
        val sigma = DoubleArray(49)
        augmentation.copyCovarianceTo(sigma)
        assertTrue(sigma.all { it == 0.0 })
        // releasing a slot that is not configured is a no-op
        augmentation.configure(startEnd = false, rolling = false, path = true)
        augmentation.release(FilterAugmentation.START)
    }

    @Test
    fun invalidate_clearsAndInvalidatesUntilNextClone() {
        val augmentation = FilterAugmentation()
        augmentation.configure(startEnd = true, rolling = false, path = false)
        val p = randomP(5)
        augmentation.cloneCurrentPosition(FilterAugmentation.START, matrixOf(p))
        val result = Matrix(3, 3)
        assertTrue(augmentation.getDisplacementCovariance(matrixOf(p), result))

        augmentation.invalidate()

        assertFalse(augmentation.valid)
        assertFalse(augmentation.isActive(FilterAugmentation.START))
        assertFalse(augmentation.getDisplacementCovariance(matrixOf(p), result))

        augmentation.cloneCurrentPosition(FilterAugmentation.START, matrixOf(p))
        assertTrue(augmentation.valid)
    }

    @Test
    fun getDisplacementCovariance_whenStartNotActive_returnsFalse() {
        val augmentation = FilterAugmentation()
        augmentation.configure(startEnd = true, rolling = false, path = false)

        assertFalse(augmentation.getDisplacementCovariance(matrixOf(randomP(6)), Matrix(3, 3)))
    }

    @Test
    fun getDisplacementCovariance_rightAfterStartClone_isZero() {
        val augmentation = FilterAugmentation()
        augmentation.configure(startEnd = true, rolling = false, path = false)
        val p = randomP(7)
        augmentation.cloneCurrentPosition(FilterAugmentation.START, matrixOf(p))

        val result = Matrix(3, 3)
        assertTrue(augmentation.getDisplacementCovariance(matrixOf(p), result))

        // P_pp + Σ_SS − 2 P_pp = 0
        assertArrayEquals(DoubleArray(9), result.toArray(), 1e-12)
    }

    @Test
    fun setPathStep_whenWrongSize_throws() {
        val augmentation = FilterAugmentation()
        assertThrows(IllegalArgumentException::class.java) {
            augmentation.setPathStep(DoubleArray(3))
        }
    }

    @Test
    fun propagate_whenNoActiveColumn_doesNothing() {
        val augmentation = FilterAugmentation()
        augmentation.configure(startEnd = true, rolling = true, path = true)

        augmentation.propagate(identity(), matrixOf(randomP(8)), DoubleArray(STATE_SIZE))

        val sigma = DoubleArray(100)
        augmentation.copyCovarianceTo(sigma)
        assertTrue(sigma.all { it == 0.0 })
    }

    @Test
    fun update_whenNoActiveColumn_zeroesCorrections() {
        val augmentation = FilterAugmentation()
        augmentation.configure(startEnd = true, rolling = false, path = false)
        val corrections = DoubleArray(6) { 1.0 }

        augmentation.update(
            6, matrixOf(randomP(9)), DoubleArray(45), identity3(), 1.0,
            doubleArrayOf(1.0, 1.0, 1.0), corrections
        )

        assertTrue(corrections.all { it == 0.0 })
    }

    @Test
    fun sequence_withAllSlots_matchesReference() {
        val random = Random(42)
        val p0 = randomP(10)
        val augmentation = FilterAugmentation()
        augmentation.configure(startEnd = true, rolling = true, path = true)
        val reference = AugmentedFilterReference(10)
        reference.setCovariance(p0)
        val corrections = DoubleArray(10)

        fun p15(): DoubleArray = topLeft(reference.getCovariance(), 25)
        fun estimate(): DoubleArray = reference.getEstimates().copyOfRange(6, 9)

        augmentation.cloneCurrentPosition(FilterAugmentation.START, matrixOf(p15()), estimate())
        reference.clone(0)
        augmentation.cloneCurrentPosition(FilterAugmentation.PATH, matrixOf(p15()))
        // the path state starts at exactly zero: reference rows stay zero (clone not applied)

        val g = DoubleArray(STATE_SIZE)
        for (step in 0 until 12) {
            val phi = randomPhi(random)
            val halfQ = DoubleArray(STATE_SIZE) { 1e-4 * (1.0 + random.nextDouble()) }
            val gRows = Array(10) { DoubleArray(STATE_SIZE) }
            for (k in 3 until 6) {
                g[k] = 0.1 * random.nextGaussian()
            }
            augmentation.setPathStep(g)
            gRows[9] = g.copyOf()
            augmentation.propagate(phi, matrixOf(p15()), halfQ)
            reference.predict(phi, halfQ, gRows)

            if (step % 3 == 2) {
                val offset = if (step % 2 == 0) 6 else 3
                val noiseSd = 0.05
                val p = p15()
                val gain = gain(p, offset, noiseSd)
                val innovation = DoubleArray(3) { random.nextGaussian() * 0.01 }
                val expected = reference.update(offset, innovation, noiseSd)
                augmentation.update(
                    offset, matrixOf(p), gain, sInverse(p, offset, noiseSd), noiseSd * noiseSd,
                    innovation, corrections
                )
                for (c in 0 until 10) {
                    assertEquals(expected[STATE_SIZE + c], corrections[c], 1e-9)
                }
            }
            if (step == 5) {
                augmentation.cloneCurrentPosition(FilterAugmentation.ROLLING, matrixOf(p15()), estimate())
                reference.clone(6)
            }
            if (step == 8) {
                augmentation.cloneCurrentPosition(FilterAugmentation.END, matrixOf(p15()), estimate())
                reference.clone(3)
            }
        }

        val fullReference = reference.getCovariance()
        val c = DoubleArray(STATE_SIZE * 10)
        val sigma = DoubleArray(100)
        augmentation.copyCrossCovarianceTo(c)
        augmentation.copyCovarianceTo(sigma)
        for (i in 0 until STATE_SIZE) {
            for (j in 0 until 10) {
                assertClose(fullReference[i * 25 + STATE_SIZE + j], c[i * 10 + j])
            }
        }
        for (i in 0 until 10) {
            for (j in 0 until 10) {
                assertClose(fullReference[(STATE_SIZE + i) * 25 + STATE_SIZE + j], sigma[i * 10 + j])
            }
        }
        val expectedDisplacement = reference.getDisplacementCovariance(STATE_SIZE + 3, STATE_SIZE)
        val displacement = Matrix(3, 3)
        assertTrue(augmentation.getDisplacementCovariance(matrixOf(p15()), displacement))
        for (i in 0 until 9) {
            assertClose(expectedDisplacement[i], displacement.getElementAt(i / 3, i % 3))
        }
        assertClose(reference.getAugmentedVariance(9), augmentation.getPathVariance())
        val estimates = reference.getEstimates()
        for (i in 0 until 10) {
            assertClose(estimates[STATE_SIZE + i], augmentation.estimates[i])
        }
    }

    @Test
    fun sequence_withEachSubsetOfColumns_matchesReference() {
        for (seed in 1..3) {
            for (mask in 0 until 8) {
                val harness = Harness(
                    seed,
                    startEnd = mask and 1 != 0,
                    rolling = mask and 2 != 0,
                    path = mask and 4 != 0,
                    zeroHeading = true
                )
                harness.runSchedule()
            }
        }
    }

    @Test
    fun sequence_whenHeadingGainIsNotZeroed_matchesReference() {
        for (seed in 4..6) {
            for (mask in 1 until 8) {
                val harness = Harness(
                    seed,
                    startEnd = mask and 1 != 0,
                    rolling = mask and 2 != 0,
                    path = mask and 4 != 0,
                    zeroHeading = false
                )
                harness.runSchedule()
            }
        }
    }

    @Test
    fun sequence_whenHeadingGainIsZeroed_andNotZeroed_differ() {
        val zeroed = Harness(7, startEnd = true, rolling = true, path = true, zeroHeading = true)
        val free = Harness(7, startEnd = true, rolling = true, path = true, zeroHeading = false)
        zeroed.runSchedule()
        free.runSchedule()

        val a = DoubleArray(STATE_SIZE * 10)
        val b = DoubleArray(STATE_SIZE * 10)
        zeroed.augmentation.copyCrossCovarianceTo(a)
        free.augmentation.copyCrossCovarianceTo(b)
        assertTrue(a.indices.any { abs(a[it] - b[it]) > 1e-6 })
    }

    @Test
    fun sequence_withSlotReleaseAndReClone_matchesReferenceAndClearsReleasedColumns() {
        val harness = Harness(8, startEnd = true, rolling = true, path = true, zeroHeading = true)
        harness.mark(FilterAugmentation.START)
        harness.mark(FilterAugmentation.END)
        harness.mark(FilterAugmentation.ROLLING)
        harness.mark(FilterAugmentation.PATH)
        harness.steps(6)

        harness.release(FilterAugmentation.END)
        harness.release(FilterAugmentation.ROLLING)
        harness.steps(5)
        val c = DoubleArray(STATE_SIZE * 10)
        harness.augmentation.copyCrossCovarianceTo(c)
        for (i in 0 until STATE_SIZE) {
            for (j in 3 until 9) {
                assertEquals(0.0, c[i * 10 + j], 0.0)
            }
        }
        assertFalse(harness.augmentation.isActive(FilterAugmentation.END))

        harness.mark(FilterAugmentation.END)
        harness.mark(FilterAugmentation.ROLLING)
        harness.steps(6)
        // re-cloning an active slot moves it
        harness.mark(FilterAugmentation.START)
        harness.steps(4)
    }

    @Test
    fun sequence_afterInvalidate_resumesWithNewCovarianceAndMatchesReference() {
        val harness = Harness(9, startEnd = true, rolling = true, path = true, zeroHeading = true)
        harness.mark(FilterAugmentation.START)
        harness.mark(FilterAugmentation.PATH)
        harness.steps(8)

        // the filter was reset: P is rebuilt and the cross covariances are lost
        harness.resetCovariance(19)
        assertFalse(harness.augmentation.valid)
        assertFalse(harness.augmentation.isActive(FilterAugmentation.START))
        assertFalse(harness.augmentation.getDisplacementCovariance(matrixOf(harness.p15()), Matrix(3, 3)))
        assertTrue(harness.augmentation.getPathVariance().isNaN())
        harness.steps(3)

        harness.mark(FilterAugmentation.START)
        assertTrue(harness.augmentation.valid)
        harness.mark(FilterAugmentation.PATH)
        harness.steps(8)
        harness.mark(FilterAugmentation.END)
        harness.steps(8)
    }

    @Test
    fun applyPathChord_whenSlotsNotActive_returnsFalse() {
        val augmentation = FilterAugmentation()
        augmentation.configure(startEnd = false, rolling = true, path = true)
        val p = randomP(11)

        assertFalse(augmentation.applyPathChord(matrixOf(p), doubleArrayOf(1.0, 0.0, 0.0)))
        augmentation.cloneCurrentPosition(FilterAugmentation.PATH, matrixOf(p))
        assertFalse(augmentation.applyPathChord(matrixOf(p), doubleArrayOf(1.0, 0.0, 0.0)))
        assertThrows(IllegalArgumentException::class.java) {
            augmentation.applyPathChord(matrixOf(p), DoubleArray(2))
        }
    }

    @Test
    fun applyPathChord_matchesTheDenseJointCovarianceTransform() {
        val random = Random(5)
        val augmentation = FilterAugmentation()
        augmentation.configure(startEnd = true, rolling = true, path = true)
        val p = randomP(12)
        augmentation.cloneCurrentPosition(FilterAugmentation.START, matrixOf(p))
        augmentation.cloneCurrentPosition(FilterAugmentation.ROLLING, matrixOf(p))
        augmentation.cloneCurrentPosition(FilterAugmentation.PATH, matrixOf(p))
        val g = DoubleArray(STATE_SIZE)
        for (i in 3 until 6) {
            g[i] = random.nextDouble()
        }
        augmentation.setPathStep(g)
        val halfQ = DoubleArray(STATE_SIZE) { 1e-4 }
        repeat(3) { augmentation.propagate(randomPhi(random), matrixOf(p), halfQ) }

        val m = augmentation.columnCount
        val size = STATE_SIZE + m
        val c = DoubleArray(STATE_SIZE * m)
        val sigma = DoubleArray(m * m)
        augmentation.copyCrossCovarianceTo(c)
        augmentation.copyCovarianceTo(sigma)
        val dense = Array(size) { DoubleArray(size) }
        for (i in 0 until STATE_SIZE) {
            for (j in 0 until STATE_SIZE) {
                dense[i][j] = p[i * STATE_SIZE + j]
            }
            for (j in 0 until m) {
                dense[i][STATE_SIZE + j] = c[i * m + j]
                dense[STATE_SIZE + j][i] = c[i * m + j]
            }
        }
        for (i in 0 until m) {
            for (j in 0 until m) {
                dense[STATE_SIZE + i][STATE_SIZE + j] = sigma[i * m + j]
            }
        }

        val u = doubleArrayOf(0.6, -0.8, 0.0)
        val s = STATE_SIZE + augmentation.getColumn(FilterAugmentation.PATH)
        val r = STATE_SIZE + augmentation.getColumn(FilterAugmentation.ROLLING)
        // M = I + e_s ℓᵀ
        val transform = Array(size) { i -> DoubleArray(size) { j -> if (i == j) 1.0 else 0.0 } }
        for (k in 0 until 3) {
            transform[s][6 + k] += u[k]
            transform[s][r + k] -= u[k]
        }
        val temporary = Array(size) { DoubleArray(size) }
        val expected = Array(size) { DoubleArray(size) }
        for (i in 0 until size) {
            for (j in 0 until size) {
                for (k in 0 until size) {
                    temporary[i][j] += transform[i][k] * dense[k][j]
                }
            }
        }
        for (i in 0 until size) {
            for (j in 0 until size) {
                for (k in 0 until size) {
                    expected[i][j] += temporary[i][k] * transform[j][k]
                }
            }
        }

        assertTrue(augmentation.applyPathChord(matrixOf(p), u))

        augmentation.copyCrossCovarianceTo(c)
        augmentation.copyCovarianceTo(sigma)
        for (i in 0 until STATE_SIZE) {
            for (j in 0 until m) {
                assertClose(expected[i][STATE_SIZE + j], c[i * m + j])
            }
        }
        for (i in 0 until m) {
            for (j in 0 until m) {
                assertClose(expected[STATE_SIZE + i][STATE_SIZE + j], sigma[i * m + j])
            }
        }
    }

    @Test
    fun updateWithFullNoise_whenNoActiveColumn_zeroesCorrections() {
        val augmentation = FilterAugmentation()
        augmentation.configure(startEnd = true, rolling = false, path = false)
        val corrections = DoubleArray(6) { 1.0 }

        augmentation.update(
            6, 3, matrixOf(randomP(9)), DoubleArray(45), identity3(), identity3(),
            doubleArrayOf(1.0, 1.0, 1.0), corrections
        )

        assertTrue(corrections.all { it == 0.0 })
        val sigma = DoubleArray(36)
        augmentation.copyCovarianceTo(sigma)
        assertTrue(sigma.all { it == 0.0 })
    }

    @Test
    fun updateWithFullNoise_whenIsotropicAndThreeComponents_equalsScalarVariant() {
        val scalar = FullNoiseHarness(21)
        val full = FullNoiseHarness(21)
        val p = scalar.p15()
        val noiseSd = 0.05
        val r = noiseSd * noiseSd
        val gain = gain(p, 6, noiseSd)
        val inverse = sInverse(p, 6, noiseSd)
        val innovation = doubleArrayOf(0.02, -0.01, 0.015)
        val scalarCorrections = DoubleArray(10)
        val fullCorrections = DoubleArray(10)

        scalar.augmentation.update(
            6, matrixOf(p), gain, inverse, r, innovation, scalarCorrections
        )
        full.augmentation.update(
            6, 3, matrixOf(p), gain, inverse, doubleArrayOf(r, 0.0, 0.0, 0.0, r, 0.0, 0.0, 0.0, r),
            innovation, fullCorrections
        )

        assertTrue(scalarCorrections.any { abs(it) > 1e-6 })
        assertArrayEquals(scalarCorrections, fullCorrections, 1e-14)
        assertArrayEquals(scalar.augmentation.estimates, full.augmentation.estimates, 1e-14)
        val expectedCross = DoubleArray(STATE_SIZE * 10)
        val actualCross = DoubleArray(STATE_SIZE * 10)
        scalar.augmentation.copyCrossCovarianceTo(expectedCross)
        full.augmentation.copyCrossCovarianceTo(actualCross)
        assertArrayEquals(expectedCross, actualCross, 1e-13)
        val expectedSigma = DoubleArray(100)
        val actualSigma = DoubleArray(100)
        scalar.augmentation.copyCovarianceTo(expectedSigma)
        full.augmentation.copyCovarianceTo(actualSigma)
        assertArrayEquals(expectedSigma, actualSigma, 1e-13)
    }

    @Test
    fun updateWithFullNoise_matchesTheDenseJosephFormOfTheJointCovariance() {
        // 2 and 3 components, correlated noise, heading row of the gain zeroed or not
        for (size in 2..3) {
            for (zeroHeading in listOf(true, false)) {
                FullNoiseHarness(30 + size).assertUpdateMatchesDenseJosephForm(size, zeroHeading)
            }
        }
    }

    /** Converts a row-major array into a square matrix. */
    private fun matrixOf(values: DoubleArray): Matrix {
        val result = Matrix(STATE_SIZE, STATE_SIZE)
        result.fromArray(values, false)
        return result
    }

    private fun assertClose(expected: Double, actual: Double) {
        val tolerance = 1e-9 * maxOf(1.0, abs(expected))
        assertEquals(expected, actual, tolerance)
    }

    private fun topLeft(full: DoubleArray, size: Int): DoubleArray {
        val result = DoubleArray(STATE_SIZE * STATE_SIZE)
        for (i in 0 until STATE_SIZE) {
            for (j in 0 until STATE_SIZE) {
                result[i * STATE_SIZE + j] = full[i * size + j]
            }
        }
        return result
    }

    private fun randomP(seed: Int): DoubleArray {
        val random = Random(seed.toLong())
        val b = DoubleArray(STATE_SIZE * STATE_SIZE) { random.nextGaussian() * 0.1 }
        val p = DoubleArray(STATE_SIZE * STATE_SIZE)
        for (i in 0 until STATE_SIZE) {
            for (j in 0 until STATE_SIZE) {
                var sum = if (i == j) 0.5 else 0.0
                for (k in 0 until STATE_SIZE) {
                    sum += b[i * STATE_SIZE + k] * b[j * STATE_SIZE + k]
                }
                p[i * STATE_SIZE + j] = sum
            }
        }
        return p
    }

    private fun randomPhi(random: Random, scale: Double = 0.05): DoubleArray {
        val phi = identity()
        for (i in phi.indices) {
            phi[i] += scale * random.nextGaussian()
        }
        return phi
    }

    private fun identity(): DoubleArray {
        val result = DoubleArray(STATE_SIZE * STATE_SIZE)
        for (i in 0 until STATE_SIZE) {
            result[i * STATE_SIZE + i] = 1.0
        }
        return result
    }

    private fun identity3() = doubleArrayOf(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)

    private fun sInverse(p: DoubleArray, offset: Int, noiseSd: Double): DoubleArray {
        val s = DoubleArray(9) { p[(offset + it / 3) * STATE_SIZE + offset + it % 3] }
        for (i in 0 until 3) {
            s[i * 3 + i] += noiseSd * noiseSd
        }
        val c00 = s[4] * s[8] - s[5] * s[7]
        val c01 = s[5] * s[6] - s[3] * s[8]
        val c02 = s[3] * s[7] - s[4] * s[6]
        val det = s[0] * c00 + s[1] * c01 + s[2] * c02
        return doubleArrayOf(
            c00 / det, (s[2] * s[7] - s[1] * s[8]) / det, (s[1] * s[5] - s[2] * s[4]) / det,
            c01 / det, (s[0] * s[8] - s[2] * s[6]) / det, (s[2] * s[3] - s[0] * s[5]) / det,
            c02 / det, (s[1] * s[6] - s[0] * s[7]) / det, (s[0] * s[4] - s[1] * s[3]) / det
        )
    }

    private fun gain(
        p: DoubleArray,
        offset: Int,
        noiseSd: Double,
        zeroHeading: Boolean = true
    ): DoubleArray {
        val sInv = sInverse(p, offset, noiseSd)
        val k = DoubleArray(STATE_SIZE * 3)
        for (i in 0 until STATE_SIZE) {
            for (m in 0 until 3) {
                var sum = 0.0
                for (c in 0 until 3) {
                    sum += p[i * STATE_SIZE + offset + c] * sInv[c * 3 + m]
                }
                k[i * 3 + m] = -sum
            }
        }
        if (zeroHeading) {
            for (m in 0 until 3) {
                k[PoseErrorStateKalmanFilter.HEADING_INDEX * 3 + m] = 0.0
            }
        }
        return k
    }

    /**
     * Drives a [FilterAugmentation] and the brute-force [AugmentedFilterReference] (always with
     * the four slots, 10 augmented states) through the same random operations and compares them.
     */
    private inner class Harness(
        seed: Int,
        startEnd: Boolean,
        rolling: Boolean,
        path: Boolean,
        private val zeroHeading: Boolean
    ) {
        val augmentation = FilterAugmentation()

        private val random = Random(seed.toLong() * 7919L)
        private val reference = AugmentedFilterReference(10)
        private val corrections = DoubleArray(10)
        private val g = DoubleArray(STATE_SIZE)
        private var stepCount = 0

        init {
            augmentation.configure(startEnd, rolling, path)
            reference.setCovariance(randomP(seed))
        }

        fun p15(): DoubleArray = topLeft(reference.getCovariance(), 25)

        fun mark(slot: Int) {
            val position = reference.getEstimates().copyOfRange(6, 9)
            if (!augmentation.cloneCurrentPosition(slot, matrixOf(p15()), position)) {
                return
            }
            if (slot == FilterAugmentation.PATH) {
                // exactly zero, without covariance
                reference.release(REFERENCE_INDEX[slot], 1)
            } else {
                reference.clone(REFERENCE_INDEX[slot])
            }
            compare()
        }

        fun release(slot: Int) {
            augmentation.release(slot)
            if (augmentation.getColumn(slot) >= 0) {
                reference.release(REFERENCE_INDEX[slot], if (slot == FilterAugmentation.PATH) 1 else 3)
            }
            compare()
        }

        fun resetCovariance(seed: Int) {
            augmentation.invalidate()
            reference.setCovariance(randomP(seed))
            compare()
        }

        fun steps(count: Int) {
            repeat(count) { step() }
        }

        /** Runs a fixed schedule of marks, releases, re-clones and updates over 30 steps. */
        fun runSchedule() {
            for (i in 0 until 30) {
                when (i) {
                    2 -> {
                        mark(FilterAugmentation.PATH)
                        mark(FilterAugmentation.START)
                    }
                    5 -> mark(FilterAugmentation.ROLLING)
                    8 -> mark(FilterAugmentation.END)
                    10 -> release(FilterAugmentation.START)
                    12 -> mark(FilterAugmentation.START)
                    13 -> mark(FilterAugmentation.ROLLING)
                    16 -> release(FilterAugmentation.END)
                    17 -> release(FilterAugmentation.ROLLING)
                    20 -> {
                        mark(FilterAugmentation.END)
                        mark(FilterAugmentation.ROLLING)
                    }
                    24 -> release(FilterAugmentation.PATH)
                    26 -> mark(FilterAugmentation.PATH)
                }
                step()
            }
        }

        private fun step() {
            val phi = randomPhi(random, 0.02)
            val halfQ = DoubleArray(STATE_SIZE) { 1e-4 * (1.0 + random.nextDouble()) }
            val gRows = Array(10) { DoubleArray(STATE_SIZE) }
            if (augmentation.isActive(FilterAugmentation.PATH)) {
                for (k in 0 until STATE_SIZE) {
                    g[k] = 0.05 * random.nextGaussian()
                }
                augmentation.setPathStep(g)
                gRows[REFERENCE_INDEX[FilterAugmentation.PATH]] = g.copyOf()
            }
            augmentation.propagate(phi, matrixOf(p15()), halfQ)
            reference.predict(phi, halfQ, gRows)

            if (stepCount % 2 == 1) {
                update(if (stepCount % 4 == 1) 6 else 3)
            }
            stepCount++
            compare()
        }

        private fun update(offset: Int) {
            val noiseSd = 0.05
            val p = p15()
            val gain = gain(p, offset, noiseSd, zeroHeading)
            val innovation = DoubleArray(3) { random.nextGaussian() * 0.01 }
            val expected = reference.update(offset, innovation, noiseSd, zeroHeading)
            augmentation.update(
                offset, matrixOf(p), gain, sInverse(p, offset, noiseSd), noiseSd * noiseSd,
                innovation, corrections
            )
            for (slot in 0 until 4) {
                val column = augmentation.getColumn(slot)
                if (column >= 0) {
                    for (j in 0 until sizeOf(slot)) {
                        assertClose(
                            expected[STATE_SIZE + REFERENCE_INDEX[slot] + j],
                            corrections[column + j]
                        )
                    }
                }
            }
        }

        private fun sizeOf(slot: Int) = if (slot == FilterAugmentation.PATH) 1 else 3

        private fun compare() {
            val full = reference.getCovariance()
            val m = augmentation.columnCount
            val c = DoubleArray(STATE_SIZE * m)
            val sigma = DoubleArray(m * m)
            augmentation.copyCrossCovarianceTo(c)
            augmentation.copyCovarianceTo(sigma)
            val estimates = reference.getEstimates()
            for (slot in 0 until 4) {
                val column = augmentation.getColumn(slot)
                if (column < 0) {
                    continue
                }
                for (j in 0 until sizeOf(slot)) {
                    for (i in 0 until STATE_SIZE) {
                        assertClose(
                            full[i * 25 + STATE_SIZE + REFERENCE_INDEX[slot] + j],
                            c[i * m + column + j]
                        )
                    }
                    if (augmentation.isActive(slot)) {
                        assertClose(
                            estimates[STATE_SIZE + REFERENCE_INDEX[slot] + j],
                            augmentation.estimates[column + j]
                        )
                    }
                    for (other in 0 until 4) {
                        val otherColumn = augmentation.getColumn(other)
                        if (otherColumn < 0) {
                            continue
                        }
                        for (k in 0 until sizeOf(other)) {
                            assertClose(
                                full[(STATE_SIZE + REFERENCE_INDEX[slot] + j) * 25 +
                                        STATE_SIZE + REFERENCE_INDEX[other] + k],
                                sigma[(column + j) * m + otherColumn + k]
                            )
                        }
                    }
                }
            }

            val displacement = Matrix(3, 3)
            val available = augmentation.getDisplacementCovariance(matrixOf(p15()), displacement)
            assertEquals(
                augmentation.valid && augmentation.isActive(FilterAugmentation.START), available
            )
            if (available) {
                val end = if (augmentation.isActive(FilterAugmentation.END)) STATE_SIZE + 3 else 6
                val expected = reference.getDisplacementCovariance(end, STATE_SIZE)
                for (i in 0 until 9) {
                    assertClose(expected[i], displacement.getElementAt(i / 3, i % 3))
                }
            }
            if (augmentation.valid && augmentation.isActive(FilterAugmentation.PATH)) {
                assertClose(reference.getAugmentedVariance(9), augmentation.getPathVariance())
            }
        }
    }

    /**
     * A [FilterAugmentation] with every slot configured, the start, rolling and path columns
     * active and a few propagations behind, next to the brute-force [AugmentedFilterReference]
     * that holds the same joint covariance (25 × 25), to check the update with a full noise
     * covariance.
     */
    private inner class FullNoiseHarness(seed: Int) {
        val augmentation = FilterAugmentation()

        private val random = Random(seed.toLong() * 104729L)
        private val reference = AugmentedFilterReference(10)

        init {
            augmentation.configure(startEnd = true, rolling = true, path = true)
            reference.setCovariance(randomP(seed))
            augmentation.cloneCurrentPosition(
                FilterAugmentation.START, matrixOf(p15()), doubleArrayOf(0.1, -0.2, 0.3)
            )
            reference.clone(REFERENCE_INDEX[FilterAugmentation.START])
            // the path state starts at exactly zero: the reference rows stay zero
            augmentation.cloneCurrentPosition(FilterAugmentation.PATH, matrixOf(p15()))
            val g = DoubleArray(STATE_SIZE)
            for (step in 0 until 6) {
                val phi = randomPhi(random, 0.02)
                val halfQ = DoubleArray(STATE_SIZE) { 1e-4 * (1.0 + random.nextDouble()) }
                val gRows = Array(10) { DoubleArray(STATE_SIZE) }
                for (k in 0 until STATE_SIZE) {
                    g[k] = 0.05 * random.nextGaussian()
                }
                augmentation.setPathStep(g)
                gRows[REFERENCE_INDEX[FilterAugmentation.PATH]] = g.copyOf()
                augmentation.propagate(phi, matrixOf(p15()), halfQ)
                reference.predict(phi, halfQ, gRows)
                if (step == 2) {
                    augmentation.cloneCurrentPosition(FilterAugmentation.ROLLING, matrixOf(p15()))
                    reference.clone(REFERENCE_INDEX[FilterAugmentation.ROLLING])
                }
            }
        }

        fun p15(): DoubleArray = topLeft(reference.getCovariance(), JOINT_SIZE)

        /**
         * Updates the augmentation with a correlated noise covariance and compares `C'`, `Σ'`,
         * the corrections and the estimates with `J' = (I − K H) J (I − K H)ᵀ + K R Kᵀ` computed
         * on the joint covariance `J` with matrix algebra, `K = J Hᵀ S⁻¹`.
         */
        fun assertUpdateMatchesDenseJosephForm(size: Int, zeroHeading: Boolean) {
            val offset = PoseErrorStateKalmanFilter.POSITION_INDEX
            val noise = doubleArrayOf(
                0.04, 0.012, -0.006,
                0.012, 0.09, 0.015,
                -0.006, 0.015, 0.0225
            )
            val innovation = DoubleArray(3) { 0.05 * random.nextGaussian() }

            val joint = Matrix(JOINT_SIZE, JOINT_SIZE)
            // symmetric: the order of the array does not matter
            joint.fromArray(reference.getCovariance())
            val h = Matrix(size, JOINT_SIZE)
            val r = Matrix(size, size)
            val dz = Matrix(size, 1)
            for (i in 0 until size) {
                h.setElementAt(i, offset + i, -1.0)
                dz.setElementAt(i, 0, innovation[i])
                for (j in 0 until size) {
                    r.setElementAt(i, j, noise[i * 3 + j])
                }
            }
            val ht = h.transposeAndReturnNew()
            val sInverse = Utils.inverse(
                h.multiplyAndReturnNew(joint).multiplyAndReturnNew(ht).addAndReturnNew(r)
            )
            val k = joint.multiplyAndReturnNew(ht).multiplyAndReturnNew(sInverse)
            if (zeroHeading) {
                for (j in 0 until size) {
                    k.setElementAt(PoseErrorStateKalmanFilter.HEADING_INDEX, j, 0.0)
                }
            }
            val a = Matrix.identity(JOINT_SIZE, JOINT_SIZE)
                .subtractAndReturnNew(k.multiplyAndReturnNew(h))
            val expected = a.multiplyAndReturnNew(joint)
                .multiplyAndReturnNew(a.transposeAndReturnNew())
                .addAndReturnNew(
                    k.multiplyAndReturnNew(r).multiplyAndReturnNew(k.transposeAndReturnNew())
                )
            val expectedCorrections = k.multiplyAndReturnNew(dz)

            // what the filter hands over: its 15 gain rows and S⁻¹ in the 3 × 3 layouts
            val gainX = DoubleArray(STATE_SIZE * 3)
            val inverse = DoubleArray(9)
            for (j in 0 until size) {
                for (i in 0 until STATE_SIZE) {
                    gainX[i * 3 + j] = k.getElementAt(i, j)
                }
                for (i in 0 until size) {
                    inverse[i * 3 + j] = sInverse.getElementAt(i, j)
                }
            }
            val corrections = DoubleArray(10)
            val estimatesBefore = augmentation.estimates.copyOf()

            augmentation.update(
                offset, size, matrixOf(p15()), gainX, inverse, noise, innovation, corrections
            )

            val cross = DoubleArray(STATE_SIZE * 10)
            val sigma = DoubleArray(100)
            augmentation.copyCrossCovarianceTo(cross)
            augmentation.copyCovarianceTo(sigma)
            var largestCorrection = 0.0
            for (column in 0 until 10) {
                assertClose(expectedCorrections.getElementAt(STATE_SIZE + column, 0), corrections[column])
                assertClose(
                    estimatesBefore[column] + corrections[column], augmentation.estimates[column]
                )
                largestCorrection = maxOf(largestCorrection, abs(corrections[column]))
                for (i in 0 until STATE_SIZE) {
                    assertClose(expected.getElementAt(i, STATE_SIZE + column), cross[i * 10 + column])
                }
                for (other in 0 until 10) {
                    assertClose(
                        expected.getElementAt(STATE_SIZE + column, STATE_SIZE + other),
                        sigma[column * 10 + other]
                    )
                }
            }
            assertTrue(largestCorrection > 1e-6)
        }
    }

    private companion object {
        const val STATE_SIZE = PoseErrorStateKalmanFilter.STATE_SIZE

        /** Size of the joint covariance of the reference: 15 states and 10 augmented states. */
        const val JOINT_SIZE = 25

        /** First augmented index of each slot in the reference (always 10 augmented states). */
        val REFERENCE_INDEX = intArrayOf(0, 3, 6, 9)
    }
}
