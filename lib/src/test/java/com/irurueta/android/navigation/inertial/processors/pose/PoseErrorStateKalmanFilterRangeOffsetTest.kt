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
import com.irurueta.android.navigation.inertial.processors.external.RangeOffsetEstimate
import com.irurueta.android.navigation.inertial.processors.external.minAllocatedBytes
import com.irurueta.geometry.Quaternion
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Tests of the range offset states carried by [PoseErrorStateKalmanFilter]: joint covariance
 * against a dense Joseph reference, convergence of a constant offset and equivalence with the
 * plain range update.
 */
class PoseErrorStateKalmanFilterRangeOffsetTest {

    @Test
    fun jointCovariance_throughPredictAndUpdates_matchesDenseReference() {
        for (model in arrayOf(RangeOffsetModel.RANDOM_CONSTANT, RangeOffsetModel.GAUSS_MARKOV)) {
            val filter = createFilter()
            val states = RangeOffsetStates(2, model, 1.0, 1.0e-3, 5.0)
            filter.rangeOffsets = states
            assertTrue(states.setPrior(ID_A, 1.5, 1.0))
            assertTrue(states.setPrior(ID_B, -0.7, 0.5))
            states.acquire(ID_A)
            states.acquire(ID_B)
            val force = doubleArrayOf(3.0, -2.0, -9.8)
            val attitude = Quaternion()
            val noise = Matrix(3, 3)
            for (i in 0 until 3) {
                noise.setElementAt(i, i, 0.05)
            }

            for (step in 0 until 12) {
                // propagation: C <- f Phi C, Sigma <- f^2 Sigma + q
                val crossBefore = crossOf(states)
                val sigmaBefore = sigmaOf(states)
                filter.predict(0.01, attitude, force)
                val phi = DoubleArray(225)
                filter.getTransition(phi)
                val decay = if (model == RangeOffsetModel.GAUSS_MARKOV) kotlin.math.exp(-0.01 / 5.0) else 1.0
                val noiseQ = if (model == RangeOffsetModel.GAUSS_MARKOV) {
                    1.0e-3 * 5.0 * (1.0 - decay * decay) * 0.5
                } else {
                    1.0e-3 * 0.01
                }
                val crossAfter = crossOf(states)
                for (i in 0 until 15) {
                    for (s in 0 until 2) {
                        var expected = 0.0
                        for (j in 0 until 15) {
                            expected += phi[i * 15 + j] * crossBefore[j][s]
                        }
                        assertEquals(decay * expected, crossAfter[i][s], 1e-12)
                    }
                }
                val sigmaAfter = sigmaOf(states)
                for (a in 0 until 2) {
                    for (b in 0 until 2) {
                        val expected = decay * decay * sigmaBefore[a][b] + if (a == b) noiseQ else 0.0
                        assertEquals(expected, sigmaAfter[a][b], 1e-12)
                    }
                }

                // range with offset, both sources, with and without heading gain
                val unit = doubleArrayOf(0.6, -0.48, 0.64)
                val id = if (step % 2 == 0) ID_A else ID_B
                val applyHeading = step % 3 != 0
                val slot = states.findSlot(id)
                val h = Array(1) { DoubleArray(17) }
                for (c in 0 until 3) {
                    h[0][6 + c] = -unit[c]
                }
                h[0][15 + slot] = 1.0
                val r = arrayOf(doubleArrayOf(0.04))
                val delta = 0.3 - states.offsetOf(id)
                checkAgainstDense(filter, states, h, r, !applyHeading) {
                    filter.updateRange(0.3, unit, 0.04, applyHeading, id)
                }
                val estimate = RangeOffsetEstimate()
                states.getEstimate(id, estimate)
                assertTrue(estimate.numUpdates > 0)
                assertTrue(abs(delta) < 10.0)

                if (step % 4 == 1) {
                    val hp = Array(3) { DoubleArray(17) }
                    val rp = Array(3) { DoubleArray(3) }
                    for (c in 0 until 3) {
                        hp[c][6 + c] = -1.0
                        rp[c][c] = 0.05
                    }
                    checkAgainstDense(filter, states, hp, rp, false) {
                        filter.updatePosition(doubleArrayOf(0.1, -0.2, 0.05), 3, noise, true)
                    }
                }
                if (step % 4 == 2) {
                    val hv = Array(3) { DoubleArray(17) }
                    val rv = Array(3) { DoubleArray(3) }
                    for (c in 0 until 3) {
                        hv[c][3 + c] = -1.0
                        rv[c][c] = 0.01 * 0.01
                    }
                    checkAgainstDense(filter, states, hv, rv, true) {
                        filter.updateZeroVelocity(doubleArrayOf(0.02, -0.01, 0.03), 0.01)
                    }
                }
            }
        }
    }

    @Test
    fun offsetEstimate_whenPositionIsKnown_convergesToTheConstantOffset() {
        val filter = PoseErrorStateKalmanFilter(
            S_RG, S_RA, S_BAD, S_BGD, 0.001, 0.001, 0.01, 0.001, 0.001
        )
        val states = RangeOffsetStates(
            4, RangeOffsetModel.RANDOM_CONSTANT, 2.0, 1.0e-6, 600.0
        )
        filter.rangeOffsets = states
        val force = doubleArrayOf(0.0, 0.0, -9.8)
        val attitude = Quaternion()
        val trueOffset = 1.5
        val ap = doubleArrayOf(30.0, 20.0, 0.0)
        val position = doubleArrayOf(0.0, 0.0, 0.0)

        for (step in 0 until 600) {
            filter.predict(0.02, attitude, force)
            val range = sqrt(
                (position[0] - ap[0]) * (position[0] - ap[0]) +
                        (position[1] - ap[1]) * (position[1] - ap[1])
            ) + trueOffset
            val unit = doubleArrayOf(-ap[0], -ap[1], 0.0)
            val norm = sqrt(unit[0] * unit[0] + unit[1] * unit[1])
            unit[0] /= norm
            unit[1] /= norm
            val predicted = sqrt(ap[0] * ap[0] + ap[1] * ap[1])
            // the nominal position stays at the origin: only the offset explains the innovation
            filter.updateRange(range - predicted, unit, 0.01, false, ID_A)
        }

        val estimate = RangeOffsetEstimate()
        assertTrue(states.getEstimate(ID_A, estimate))
        assertEquals(trueOffset, estimate.offsetMeters, 0.3)
        assertTrue(estimate.offsetStandardDeviation < 2.0)
        assertEquals(600, estimate.numUpdates)
        assertTrue(estimate.active)
    }

    @Test
    fun rotateHorizontalErrors_turnsTheCrossCovarianceOfTheOffsets() {
        val filter = createFilter()
        val states = RangeOffsetStates(2, RangeOffsetModel.RANDOM_CONSTANT, 1.0, 0.0, 600.0)
        filter.rangeOffsets = states
        val force = doubleArrayOf(3.0, -2.0, -9.8)
        repeat(20) { filter.predict(0.01, Quaternion(), force) }
        filter.updateRange(0.2, doubleArrayOf(0.6, -0.48, 0.64), 0.04, true, ID_A)
        filter.updateRange(-0.1, doubleArrayOf(-0.6, 0.64, 0.48), 0.04, true, ID_B)
        repeat(20) { filter.predict(0.01, Quaternion(), force) }
        val before = crossOf(states)
        val sigmaBefore = sigmaOf(states)
        val angle = -0.6
        val s = sin(angle)
        val c = cos(angle)

        filter.rotateHorizontalErrors(angle, angle, angle)

        val after = crossOf(states)
        var largest = 0.0
        for (slot in 0 until 2) {
            for (row in 0 until 15) {
                val pair = row % 3
                val expected = when {
                    row >= 9 || pair == 2 -> before[row][slot]
                    pair == 0 -> c * before[row][slot] - s * before[row + 1][slot]
                    else -> s * before[row - 1][slot] + c * before[row][slot]
                }
                assertEquals(expected, after[row][slot], 1e-15)
                largest = maxOf(largest, abs(before[row][slot]))
            }
        }
        // the offsets are correlated with the states: the test is not vacuous
        assertTrue(largest > 1e-6)
        // the offsets are scalars: their own covariance does not change
        val sigmaAfter = sigmaOf(states)
        for (a in 0 until 2) {
            assertArrayEquals(sigmaBefore[a], sigmaAfter[a], 0.0)
        }
    }

    @Test
    fun updateRange_whenOffsetIsKnownTightly_equalsThePlainUpdate() {
        val plain = createFilter()
        val withOffset = createFilter()
        val states = RangeOffsetStates(2, RangeOffsetModel.RANDOM_CONSTANT, 1.0, 0.0, 600.0)
        withOffset.rangeOffsets = states
        assertTrue(states.setPrior(ID_A, 0.0, 1.0e-9))
        val unit = doubleArrayOf(0.6, -0.48, 0.64)

        val expected = plain.updateRange(0.2, unit, 0.04, true).copyOf()
        val actual = withOffset.updateRange(0.2, unit, 0.04, true, ID_A).copyOf()

        assertArrayEquals(expected, actual, 1e-9)
        assertArrayEquals(covariance(plain), covariance(withOffset), 1e-9)
        assertEquals(
            plain.rangeInnovationStatistic(0.2, unit, 0.04),
            withOffset.rangeInnovationStatistic(0.2, unit, 0.04, ID_A),
            1e-6
        )
    }

    @Test
    fun updateRange_withoutSourceOrOffsetStates_isThePlainUpdate() {
        val plain = createFilter()
        val noSource = createFilter()
        noSource.rangeOffsets = RangeOffsetStates(2, RangeOffsetModel.GAUSS_MARKOV, 1.0, 0.0, 10.0)
        val noStates = createFilter()
        val unit = doubleArrayOf(0.0, 0.6, 0.8)

        val expected = plain.updateRange(0.1, unit, 0.02, true).copyOf()

        assertArrayEquals(
            expected,
            noSource.updateRange(0.1, unit, 0.02, true, RangeOffsetStates.NO_SOURCE),
            0.0
        )
        assertArrayEquals(expected, noStates.updateRange(0.1, unit, 0.02, true, ID_A), 0.0)
        assertEquals(0, noSource.rangeOffsets!!.occupiedCount)
    }

    @Test
    fun rangeInnovationStatistic_withOffsetStates_doesNotAssignSlotsAndUsesOffsetVariance() {
        val filter = createFilter()
        val states = RangeOffsetStates(2, RangeOffsetModel.RANDOM_CONSTANT, 3.0, 0.0, 10.0)
        filter.rangeOffsets = states
        val unit = doubleArrayOf(1.0, 0.0, 0.0)

        val plain = filter.rangeInnovationStatistic(0.5, unit, 0.04)
        val withOffset = filter.rangeInnovationStatistic(0.5, unit, 0.04, ID_A)

        assertEquals(0, states.occupiedCount)
        assertTrue(withOffset < plain)
    }

    @Test
    fun updateRange_withMoreSourcesThanSlots_recyclesTheLeastRecentlyUsed() {
        val filter = createFilter()
        val states = RangeOffsetStates(2, RangeOffsetModel.RANDOM_CONSTANT, 1.0, 0.0, 10.0)
        filter.rangeOffsets = states
        val unit = doubleArrayOf(1.0, 0.0, 0.0)

        filter.updateRange(0.1, unit, 0.04, false, ID_A)
        filter.updateRange(0.1, unit, 0.04, false, ID_B)
        filter.updateRange(0.1, unit, 0.04, false, ID_A)
        filter.updateRange(0.1, unit, 0.04, false, ID_C)

        assertTrue(states.findSlot(ID_A) >= 0)
        assertTrue(states.findSlot(ID_C) >= 0)
        assertEquals(-1, states.findSlot(ID_B))
        assertEquals(2, states.occupiedCount)
    }

    @Test
    fun reset_emptiesTheOffsetStatesButKeepsPriors() {
        val filter = createFilter()
        val states = RangeOffsetStates(2, RangeOffsetModel.RANDOM_CONSTANT, 1.0, 0.0, 10.0)
        filter.rangeOffsets = states
        states.setPrior(ID_A, 2.0, 0.5)
        filter.updateRange(0.1, doubleArrayOf(1.0, 0.0, 0.0), 0.04, false, ID_A)

        filter.reset()

        assertEquals(0, states.occupiedCount)
        assertEquals(2.0, states.offsetOf(ID_A), 0.0)
    }

    @Test
    fun reinitialisePosition_clearsTheCrossCovarianceOfTheOffsets() {
        val filter = createFilter()
        val states = RangeOffsetStates(2, RangeOffsetModel.RANDOM_CONSTANT, 1.0, 0.0, 10.0)
        filter.rangeOffsets = states
        filter.updateRange(0.1, doubleArrayOf(1.0, 0.0, 0.0), 0.04, false, ID_A)
        val slot = states.findSlot(ID_A)
        assertTrue(abs(states.getCross(6, slot)) > 0.0)
        val noise = Matrix(3, 3)
        for (i in 0 until 3) {
            noise.setElementAt(i, i, 1.0)
        }

        filter.reinitialisePosition(noise, 3)

        for (row in 6 until 9) {
            assertEquals(0.0, states.getCross(row, slot), 0.0)
        }
    }

    @Test
    fun updateRangeWithOffsets_keepsCovarianceSymmetric() {
        val filter = createFilter()
        val states = RangeOffsetStates(2, RangeOffsetModel.GAUSS_MARKOV, 1.0, 1.0e-4, 20.0)
        filter.rangeOffsets = states
        val force = doubleArrayOf(3.0, -2.0, -9.8)
        val attitude = Quaternion()

        for (step in 0 until 40) {
            filter.predict(0.01, attitude, force)
            filter.updateRange(0.02, doubleArrayOf(0.6, 0.0, 0.8), 0.01, step % 2 == 0, step % 3)
        }

        val p = covariance(filter)
        for (i in 0 until 15) {
            for (j in i + 1 until 15) {
                assertEquals(p[i * 15 + j], p[j * 15 + i], 0.0)
            }
        }
        assertEquals(states.getSigma(0, 1), states.getSigma(1, 0), 0.0)
    }

    @Test
    fun updateRangeWithOffsets_whenCalled_doesNotAllocate() {
        val filter = createFilter()
        val states = RangeOffsetStates(3, RangeOffsetModel.GAUSS_MARKOV, 1.0, 1.0e-4, 20.0)
        filter.rangeOffsets = states
        val force = doubleArrayOf(3.0, -2.0, -9.8)
        val identity = doubleArrayOf(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
        val unit = doubleArrayOf(0.6, 0.0, 0.8)
        val zero = doubleArrayOf(0.0, 0.0, 0.0)
        // fills the slots and warms up
        for (id in 0 until 5) {
            filter.updateRange(0.02, unit, 0.01, true, id)
        }
        var sink = 0.0

        val reference = minAllocatedBytes { sink += 1.0 }
        val allocated = minAllocatedBytes {
            filter.predict(0.01, identity, force)
            sink += filter.rangeInnovationStatistic(0.05, unit, 0.01, 3)
            sink += filter.updateRange(0.01, unit, 0.01, true, 3)[6]
            sink += filter.updateRange(0.01, unit, 0.01, false, 99)[7]
            sink += filter.updateZeroVelocity(zero, 0.01)[3]
        }

        assertEquals(reference, allocated)
        assertTrue(sink.isFinite())
        assertFalse(states.findSlot(99) < 0)
    }

    private fun createFilter() = PoseErrorStateKalmanFilter(
        S_RG, S_RA, S_BAD, S_BGD,
        SD_ATTITUDE, SD_VELOCITY, SD_POSITION, SD_ACCELEROMETER_BIAS, SD_GYROSCOPE_BIAS
    )

    private fun covariance(filter: PoseErrorStateKalmanFilter): DoubleArray {
        val result = DoubleArray(15 * 15)
        filter.getCovariance(result)
        return result
    }

    private fun crossOf(states: RangeOffsetStates): Array<DoubleArray> =
        Array(15) { i -> DoubleArray(2) { s -> states.getCross(i, s) } }

    private fun sigmaOf(states: RangeOffsetStates): Array<DoubleArray> =
        Array(2) { a -> DoubleArray(2) { b -> states.getSigma(a, b) } }

    /**
     * Applies [update] to the filter and compares the resulting joint covariance (`P`, `C`, `Σ`)
     * with the dense Joseph form of the whole `(15 + 2)`-state system, with the gain of the
     * filter (heading row zeroed when [zeroHeading]) and the offset gain `P_a Hᵀ S⁻¹`.
     */
    private fun checkAgainstDense(
        filter: PoseErrorStateKalmanFilter,
        states: RangeOffsetStates,
        h: Array<DoubleArray>,
        r: Array<DoubleArray>,
        zeroHeading: Boolean,
        update: () -> Unit
    ) {
        val n = 17
        val pa = Array(n) { DoubleArray(n) }
        val p = covariance(filter)
        for (i in 0 until 15) {
            for (j in 0 until 15) {
                pa[i][j] = p[i * 15 + j]
            }
            for (s in 0 until 2) {
                pa[i][15 + s] = states.getCross(i, s)
                pa[15 + s][i] = states.getCross(i, s)
            }
        }
        for (a in 0 until 2) {
            for (b in 0 until 2) {
                pa[15 + a][15 + b] = states.getSigma(a, b)
            }
        }
        val m = h.size
        // S = H Pa H' + R, K = Pa H' S^-1
        val pht = Array(n) { i -> DoubleArray(m) { k -> (0 until n).sumOf { j -> pa[i][j] * h[k][j] } } }
        val s = Array(m) { a -> DoubleArray(m) { b -> (0 until n).sumOf { i -> h[a][i] * pht[i][b] } + r[a][b] } }
        val sInverse = invert(s)
        val k = Array(n) { i -> DoubleArray(m) { b -> (0 until m).sumOf { c -> pht[i][c] * sInverse[c][b] } } }
        if (zeroHeading) {
            for (b in 0 until m) {
                k[2][b] = 0.0
            }
        }
        // M = I - K H
        val mm = Array(n) { i ->
            DoubleArray(n) { j ->
                (if (i == j) 1.0 else 0.0) - (0 until m).sumOf { c -> k[i][c] * h[c][j] }
            }
        }
        val mp = Array(n) { i -> DoubleArray(n) { j -> (0 until n).sumOf { c -> mm[i][c] * pa[c][j] } } }
        val expected = Array(n) { i ->
            DoubleArray(n) { j ->
                (0 until n).sumOf { c -> mp[i][c] * mm[j][c] } +
                        (0 until m).sumOf { a -> (0 until m).sumOf { b -> k[i][a] * r[a][b] * k[j][b] } }
            }
        }

        update()

        val after = covariance(filter)
        for (i in 0 until 15) {
            for (j in 0 until 15) {
                assertEquals("P[$i][$j]", expected[i][j], after[i * 15 + j], 1e-9)
            }
            for (sl in 0 until 2) {
                assertEquals("C[$i][$sl]", expected[i][15 + sl], states.getCross(i, sl), 1e-9)
            }
        }
        for (a in 0 until 2) {
            for (b in 0 until 2) {
                assertEquals("Sigma[$a][$b]", expected[15 + a][15 + b], states.getSigma(a, b), 1e-9)
            }
        }
    }

    private fun invert(a: Array<DoubleArray>): Array<DoubleArray> {
        val m = a.size
        val work = Array(m) { i -> DoubleArray(2 * m) { j -> if (j < m) a[i][j] else if (j - m == i) 1.0 else 0.0 } }
        for (col in 0 until m) {
            var pivot = col
            for (row in col + 1 until m) {
                if (abs(work[row][col]) > abs(work[pivot][col])) {
                    pivot = row
                }
            }
            val swap = work[col]
            work[col] = work[pivot]
            work[pivot] = swap
            val diagonal = work[col][col]
            for (j in 0 until 2 * m) {
                work[col][j] /= diagonal
            }
            for (row in 0 until m) {
                if (row != col) {
                    val factor = work[row][col]
                    for (j in 0 until 2 * m) {
                        work[row][j] -= factor * work[col][j]
                    }
                }
            }
        }
        return Array(m) { i -> DoubleArray(m) { j -> work[i][m + j] } }
    }

    private companion object {
        const val ID_A = 10
        const val ID_B = 20
        const val ID_C = 30
        const val S_RG = 4.0e-8
        const val S_RA = 9.0e-6
        const val S_BAD = 2.5e-7
        const val S_BGD = 1.6e-9
        const val SD_ATTITUDE = 0.02
        const val SD_VELOCITY = 0.05
        const val SD_POSITION = 0.1
        const val SD_ACCELEROMETER_BIAS = 0.2
        const val SD_GYROSCOPE_BIAS = 0.03
    }
}
