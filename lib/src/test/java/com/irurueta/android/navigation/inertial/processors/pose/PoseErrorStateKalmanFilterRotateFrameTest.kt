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
import com.irurueta.android.navigation.inertial.processors.external.minAllocatedBytes
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertThrows
import org.junit.Assume.assumeTrue
import org.junit.Test
import java.lang.management.ManagementFactory
import kotlin.math.cos
import kotlin.math.sin

/**
 * Tests of [PoseErrorStateKalmanFilter.rotateFrame], with the augmented states and the range
 * offsets, against an explicit `T P Tᵀ` of the joint covariance computed with irurueta [Matrix].
 */
class PoseErrorStateKalmanFilterRotateFrameTest {

    @Test
    fun rotateFrame_matchesExplicitTransformOfTheJointCovariance() {
        val filter = createFilter()
        val augmentation = filter.augmentation!!
        val offsets = filter.rangeOffsets!!
        val before = joint(filter)
        val estimatesBefore = augmentation.estimates.copyOf()
        val offsetSigmaBefore = offsetSigma(offsets)

        filter.rotateFrame(ROTATION)

        val t = transformMatrix(before.rows)
        val expected = t.multiplyAndReturnNew(before).multiplyAndReturnNew(t.transposeAndReturnNew())
        val after = joint(filter)
        for (i in 0 until before.rows) {
            for (j in 0 until before.columns) {
                assertEquals("$i $j", expected.getElementAt(i, j), after.getElementAt(i, j), TOLERANCE)
                // symmetric to the last bit
                assertEquals(after.getElementAt(i, j), after.getElementAt(j, i), 0.0)
            }
        }
        for (slot in FilterAugmentation.START..FilterAugmentation.ROLLING) {
            val column = augmentation.getColumn(slot)
            for (i in 0 until 3) {
                var value = 0.0
                for (k in 0 until 3) {
                    value += ROTATION[i * 3 + k] * estimatesBefore[column + k]
                }
                assertEquals(value, augmentation.estimates[column + i], TOLERANCE)
            }
        }
        val path = augmentation.getColumn(FilterAugmentation.PATH)
        assertEquals(estimatesBefore[path], augmentation.estimates[path], 0.0)
        assertArrayEquals(offsetSigmaBefore, offsetSigma(offsets), 0.0)
    }

    @Test
    fun rotateFrame_keepsDistancesBetweenClonesAndTheirVariance() {
        val filter = createFilter()
        val augmentation = filter.augmentation!!
        val start = augmentation.getColumn(FilterAugmentation.START)
        val end = augmentation.getColumn(FilterAugmentation.END)
        val before = displacement(augmentation, start, end)
        val covarianceBefore = Matrix(3, 3)
        filter.getDisplacementCovariance(covarianceBefore)
        val pathVarianceBefore = filter.getAugmentedVariance()

        filter.rotateFrame(ROTATION)

        val after = displacement(augmentation, start, end)
        val covarianceAfter = Matrix(3, 3)
        filter.getDisplacementCovariance(covarianceAfter)
        assertEquals(norm(before), norm(after), TOLERANCE)
        // variance of the distance, uᵀ Σ u, and trace of the covariance are invariant
        assertEquals(
            quadratic(covarianceBefore, before),
            quadratic(covarianceAfter, after),
            TOLERANCE
        )
        assertEquals(trace(covarianceBefore), trace(covarianceAfter), TOLERANCE)
        assertEquals(pathVarianceBefore, filter.getAugmentedVariance(), TOLERANCE)
    }

    @Test
    fun rotateFrame_thenPropagationMatchesThePropagationInTheOldFrame() {
        // the path row g is expressed in the local frame too: propagating after the rotation, with
        // the attitude in the new frame, must give the rotated result of propagating before it
        val rotatedLater = createFilter()
        val rotatedFirst = createFilter()
        val bodyToNav = doubleArrayOf(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        val force = doubleArrayOf(0.4, -0.3, -9.8)

        rotatedLater.predict(0.02, bodyToNav, force)
        rotatedLater.rotateFrame(ROTATION)
        rotatedFirst.rotateFrame(ROTATION)
        rotatedFirst.predict(0.02, ROTATION.copyOf(), force)

        val expected = joint(rotatedLater)
        val actual = joint(rotatedFirst)
        assertArrayEquals(expected.buffer, actual.buffer, TOLERANCE)
    }

    @Test
    fun rotateFrame_withoutAugmentationNorOffsets_rotatesOnlyTheFrameBlocks() {
        val filter = createFilter(extras = false)
        val before = covariance(filter)

        filter.rotateFrame(ROTATION)

        val p = Matrix(STATE_SIZE, STATE_SIZE).apply { System.arraycopy(before, 0, buffer, 0, before.size) }
        val t = transformMatrix(STATE_SIZE)
        val expected = t.multiplyAndReturnNew(p).multiplyAndReturnNew(t.transposeAndReturnNew())
        val after = covariance(filter)
        assertArrayEquals(expected.buffer, after, TOLERANCE)
        for (i in 9 until STATE_SIZE) {
            for (j in 9 until STATE_SIZE) {
                assertEquals(before[i * STATE_SIZE + j], after[i * STATE_SIZE + j], 0.0)
            }
        }
    }

    @Test
    fun rotateFrame_whenRotationIsNotValid_throwsAndModifiesNothing() {
        val filter = createFilter()
        val before = joint(filter)

        assertThrows(IllegalArgumentException::class.java) { filter.rotateFrame(DoubleArray(8)) }
        assertThrows(IllegalArgumentException::class.java) {
            filter.rotateFrame(ROTATION.copyOf().also { it[8] = Double.NaN })
        }
        assertThrows(IllegalArgumentException::class.java) {
            filter.augmentation!!.transform(DoubleArray(8))
        }
        assertThrows(IllegalArgumentException::class.java) {
            filter.rangeOffsets!!.transform(DoubleArray(8))
        }

        assertArrayEquals(before.buffer, joint(filter).buffer, 0.0)
    }

    @Test
    fun rotateFrame_doesNotAllocate() {
        // the coverage agent instruments the code and allocates on its own
        assumeTrue(
            ManagementFactory.getRuntimeMXBean().inputArguments.none {
                it.startsWith("-javaagent") && it.contains("jacoco")
            }
        )
        val filter = createFilter()
        filter.rotateFrame(ROTATION)

        assertEquals(0L, minAllocatedBytes { filter.rotateFrame(ROTATION) })
    }

    /** A filter with a correlated covariance, with clones, path and offsets if [extras]. */
    private fun createFilter(extras: Boolean = true): PoseErrorStateKalmanFilter {
        val filter = PoseErrorStateKalmanFilter()
        if (extras) {
            filter.augmentation = FilterAugmentation().apply {
                configure(startEnd = true, rolling = true, path = true)
            }
            filter.rangeOffsets = RangeOffsetStates(3, RangeOffsetModel.RANDOM_CONSTANT, 1.0, 0.0, 100.0)
        }
        val bodyToNav = doubleArrayOf(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        val step = DoubleArray(STATE_SIZE)
        step[3] = 0.01
        step[4] = 0.02
        step[5] = -0.005
        fun advance(count: Int) {
            for (i in 0 until count) {
                filter.predict(0.02, bodyToNav, doubleArrayOf(0.5 * sin(0.3 * i), 0.4, -9.8))
            }
        }
        advance(20)
        filter.markClone(FilterAugmentation.START, if (extras) doubleArrayOf(0.1, -0.2, 0.3) else null)
        filter.markClone(FilterAugmentation.PATH)
        filter.markClone(FilterAugmentation.ROLLING)
        filter.augmentation?.setPathStep(step)
        advance(40)
        if (extras) {
            filter.updateRange(0.5, doubleArrayOf(0.6, 0.8, 0.0), 1.0, false, 1)
            filter.updateRange(-0.3, doubleArrayOf(0.0, 0.6, -0.8), 1.0, false, 2)
            advance(10)
        }
        filter.markClone(FilterAugmentation.END, if (extras) doubleArrayOf(1.0, 0.5, -0.2) else null)
        advance(10)
        return filter
    }

    /** Copy of the error covariance of [filter], row-major. */
    private fun covariance(filter: PoseErrorStateKalmanFilter): DoubleArray {
        val result = DoubleArray(STATE_SIZE * STATE_SIZE)
        filter.getCovariance(result)
        return result
    }

    /** Joint covariance of the 15 states, the augmented states and the offsets. */
    private fun joint(filter: PoseErrorStateKalmanFilter): Matrix {
        val augmentation = filter.augmentation!!
        val offsets = filter.rangeOffsets!!
        val m = augmentation.columnCount
        val n = offsets.maxSlots
        val cross = DoubleArray(STATE_SIZE * m)
        val sigma = DoubleArray(m * m)
        augmentation.copyCrossCovarianceTo(cross)
        augmentation.copyCovarianceTo(sigma)
        val p = covariance(filter)
        val result = Matrix(STATE_SIZE + m + n, STATE_SIZE + m + n)
        for (i in 0 until STATE_SIZE) {
            for (j in 0 until STATE_SIZE) {
                result.setElementAt(i, j, p[i * STATE_SIZE + j])
            }
            for (c in 0 until m) {
                result.setElementAt(i, STATE_SIZE + c, cross[i * m + c])
                result.setElementAt(STATE_SIZE + c, i, cross[i * m + c])
            }
            for (s in 0 until n) {
                result.setElementAt(i, STATE_SIZE + m + s, offsets.getCross(i, s))
                result.setElementAt(STATE_SIZE + m + s, i, offsets.getCross(i, s))
            }
        }
        for (a in 0 until m) {
            for (b in 0 until m) {
                result.setElementAt(STATE_SIZE + a, STATE_SIZE + b, sigma[a * m + b])
            }
        }
        for (a in 0 until n) {
            for (b in 0 until n) {
                result.setElementAt(STATE_SIZE + m + a, STATE_SIZE + m + b, offsets.getSigma(a, b))
            }
        }
        return result
    }

    /** `diag(C, C, C, I, I, C, C, C, 1, I)`, truncated to [size]. */
    private fun transformMatrix(size: Int): Matrix {
        val t = Matrix.identity(size, size)
        val blocks = intArrayOf(0, 3, 6, STATE_SIZE, STATE_SIZE + 3, STATE_SIZE + 6)
        for (block in blocks) {
            if (block + 3 > size) {
                continue
            }
            for (i in 0 until 3) {
                for (j in 0 until 3) {
                    t.setElementAt(block + i, block + j, ROTATION[i * 3 + j])
                }
            }
        }
        return t
    }

    /** Copy of the covariance of the offset states, row-major. */
    private fun offsetSigma(offsets: RangeOffsetStates): DoubleArray =
        DoubleArray(offsets.maxSlots * offsets.maxSlots) {
            offsets.getSigma(it / offsets.maxSlots, it % offsets.maxSlots)
        }

    /** Estimated clone at [end] minus the one at [start]. */
    private fun displacement(augmentation: FilterAugmentation, start: Int, end: Int) =
        DoubleArray(3) { augmentation.estimates[end + it] - augmentation.estimates[start + it] }

    /** Euclidean norm of a 3-vector. */
    private fun norm(v: DoubleArray) = kotlin.math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])

    /** `vT M v` for the top-left 3x3 block of [m]. */
    private fun quadratic(m: Matrix, v: DoubleArray): Double {
        var sum = 0.0
        for (i in 0 until 3) {
            for (j in 0 until 3) {
                sum += v[i] * m.getElementAt(i, j) * v[j]
            }
        }
        return sum
    }

    /** Trace of the top-left 3x3 block of [m]. */
    private fun trace(m: Matrix) = m.getElementAt(0, 0) + m.getElementAt(1, 1) + m.getElementAt(2, 2)

    /** Constants of the tests. */
    private companion object {
        /** Number of error states of the filter. */
        const val STATE_SIZE = PoseErrorStateKalmanFilter.STATE_SIZE

        /** Tolerance of covariance elements. */
        const val TOLERANCE = 1e-10

        /** A rotation about all three axes, larger than a re-anchoring to expose mistakes. */
        val ROTATION: DoubleArray = rotation(0.3, -0.5, 0.8)

        /** `Rz(yaw) Ry(pitch) Rx(roll)`, row-major. */
        fun rotation(roll: Double, pitch: Double, yaw: Double): DoubleArray {
            val cr = cos(roll)
            val sr = sin(roll)
            val cp = cos(pitch)
            val sp = sin(pitch)
            val cy = cos(yaw)
            val sy = sin(yaw)
            return doubleArrayOf(
                cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
                sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
                -sp, cp * sr, cp * cr
            )
        }
    }
}
