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
import com.irurueta.geometry.Quaternion
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotEquals
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.sqrt

/**
 * Tests of the scalar vertical updates of [PoseErrorStateKalmanFilter]: `updateVerticalPosition`,
 * `updateVerticalVelocity` and `verticalPositionInnovationStatistic`.
 */
class PoseErrorStateKalmanFilterVerticalTest {

    @Test
    fun reinitialiseVertical_replacesTheVerticalBlockAndKeepsTheRest() {
        val filter = createCoupledFilter()
        val before = covariance(filter)

        filter.reinitialiseVertical(0.5, 2.0, 0.3)

        for (i in 0 until 15) {
            for (j in 0 until 15) {
                val expected = when {
                    i == DOWN_VELOCITY && j == DOWN_VELOCITY -> 0.5
                    i == DOWN_POSITION && j == DOWN_POSITION -> 2.0
                    (i == DOWN_VELOCITY && j == DOWN_POSITION) ||
                            (i == DOWN_POSITION && j == DOWN_VELOCITY) -> 0.3
                    i == DOWN_VELOCITY || i == DOWN_POSITION ||
                            j == DOWN_VELOCITY || j == DOWN_POSITION -> 0.0
                    else -> before[i * 15 + j]
                }
                assertEquals(expected, filter.getCovarianceAt(i, j), 0.0)
            }
        }
        assertSymmetric(filter)
        assertPositiveSemiDefinite(filter)
    }

    @Test
    fun reinitialiseVertical_whenTheBlockIsNotACovariance_throwsAndKeepsTheState() {
        val filter = createCoupledFilter()
        val before = covariance(filter)

        for ((vv, pp, vp) in listOf(
            Triple(-1.0, 1.0, 0.0), Triple(1.0, Double.NaN, 0.0),
            Triple(1.0, 1.0, 1.1), Triple(1.0, 1.0, Double.NaN)
        )) {
            assertThrows(IllegalArgumentException::class.java) {
                filter.reinitialiseVertical(vv, pp, vp)
            }
        }

        assertArrayEquals(before, covariance(filter), 0.0)
    }

    @Test
    fun updateVerticalPosition_whenHorizontalNoiseIsHuge_equalsTheDownRowsOfPositionUpdate() {
        val vertical = createCoupledFilter()
        val position = createCoupledFilter()
        val variance = 0.04
        val noise = Matrix(3, 3)
        noise.setElementAt(0, 0, 1.0e12)
        noise.setElementAt(1, 1, 1.0e12)
        noise.setElementAt(2, 2, variance)

        val innovation = -0.13
        val expected = position.updatePosition(
            doubleArrayOf(0.0, 0.0, innovation), 3, noise, false
        ).copyOf()
        val actual = vertical.updateVerticalPosition(innovation, variance).copyOf()

        // the gain is restricted to the down velocity and the down position, which are corrected
        // as by the full position update; the other states are consider states
        assertEquals(expected[DOWN_VELOCITY], actual[DOWN_VELOCITY], 1e-8)
        assertEquals(expected[DOWN_POSITION], actual[DOWN_POSITION], 1e-8)
        for (i in 0 until 15) {
            if (i != DOWN_VELOCITY && i != DOWN_POSITION) {
                assertEquals(0.0, actual[i], 0.0)
            }
        }
        assertEquals(
            position.getCovarianceAt(DOWN_POSITION, DOWN_POSITION),
            vertical.getCovarianceAt(DOWN_POSITION, DOWN_POSITION),
            1e-8
        )
        assertEquals(
            position.getCovarianceAt(DOWN_VELOCITY, DOWN_POSITION),
            vertical.getCovarianceAt(DOWN_VELOCITY, DOWN_POSITION),
            1e-8
        )
    }

    @Test
    fun updateVerticalPosition_whenZeroUpdateEquivalent_equalsUpdateZeroPositionDisplacementOnDownRow() {
        // with a single noise sd the horizontal rows of the zero update also observe the position;
        // on a filter whose horizontal position is uncorrelated with the down one the down row
        // of both updates is the same
        val vertical = createFilter()
        val zero = createFilter()
        val sd = 0.2

        val expected = zero.updateZeroPositionDisplacement(
            doubleArrayOf(0.0, 0.0, 0.3), doubleArrayOf(0.0, 0.0, 0.0), sd
        ).copyOf()
        val actual = vertical.updateVerticalPosition(-0.3, sd * sd).copyOf()

        assertEquals(expected[8], actual[8], 1e-12)
        assertEquals(zero.getCovarianceAt(8, 8), vertical.getCovarianceAt(8, 8), 1e-12)
    }

    @Test
    fun updateVerticalPosition_whenCompared_matchesIndependentJosephForm() {
        val filter = createCoupledFilter()
        val p = covariance(filter)
        val variance = 0.09
        val innovation = 0.21

        val corrections = filter.updateVerticalPosition(innovation, variance).copyOf()

        assertScalarUpdate(p, DOWN_POSITION, innovation, variance, corrections, covariance(filter))
    }

    @Test
    fun updateVerticalPosition_whenEstimateBelowReference_returnsPositiveErrorEstimate() {
        // error = estimate − truth: the reference is above (smaller down) than the estimate, so the
        // estimate has a positive down error that the caller subtracts
        val filter = createFilter()
        val sd = SD_POSITION
        val variance = 0.01
        val innovation = -0.5 // d_ref − d̂ < 0

        val corrections = filter.updateVerticalPosition(innovation, variance)

        val expected = sd * sd / (sd * sd + variance) * -innovation
        assertEquals(expected, corrections[DOWN_POSITION], 1e-12)
        assertTrue(corrections[DOWN_POSITION] > 0.0)
        assertEquals(
            sd * sd * variance / (sd * sd + variance), filter.getCovarianceAt(8, 8), 1e-12
        )
    }

    @Test
    fun updateVerticalPosition_whenCovarianceIsDiagonal_onlyTheDownPositionChanges() {
        val filter = createFilter()
        val before = covariance(filter)

        val corrections = filter.updateVerticalPosition(0.1, 0.04)
        val after = covariance(filter)

        for (i in 0 until 15) {
            if (i != DOWN_POSITION) {
                assertEquals(0.0, corrections[i], 0.0)
            }
            for (j in 0 until 15) {
                if (i != DOWN_POSITION || j != DOWN_POSITION) {
                    assertEquals(before[i * 15 + j], after[i * 15 + j], 1e-15)
                }
            }
        }
        assertTrue(after[DOWN_POSITION * 15 + DOWN_POSITION] < before[DOWN_POSITION * 15 + DOWN_POSITION])
    }

    @Test
    fun updateVerticalPosition_whenCovarianceIsCoupled_changesHorizontalStatesOnlyThroughCorrelations() {
        val filter = createCoupledFilter()
        val before = covariance(filter)

        val corrections = filter.updateVerticalPosition(0.1, 0.04)

        // the horizontal and the velocity states are correlated with the down position
        assertTrue(before[5 * 15 + 8] != 0.0)
        val p = before
        val s = p[8 * 15 + 8] + 0.04
        for (i in 0 until 15) {
            val expected =
                if (i == DOWN_VELOCITY || i == DOWN_POSITION) -p[i * 15 + 8] / s * 0.1 else 0.0
            assertEquals(expected, corrections[i], 1e-12)
        }
    }

    @Test
    fun updateVerticalPosition_whenCovarianceIsCoupled_leavesTheConsiderStatesCovarianceUntouched() {
        val filter = createCoupledFilter()
        val before = covariance(filter)

        filter.updateVerticalPosition(0.1, 0.04)
        val after = covariance(filter)

        // rows and columns other than the down velocity and the down position keep their values
        for (i in 0 until 15) {
            for (j in 0 until 15) {
                if (i != DOWN_VELOCITY && i != DOWN_POSITION &&
                    j != DOWN_VELOCITY && j != DOWN_POSITION
                ) {
                    assertEquals(before[i * 15 + j], after[i * 15 + j], 1e-15)
                }
            }
        }
        assertTrue(after[DOWN_POSITION * 15 + DOWN_POSITION] < before[DOWN_POSITION * 15 + DOWN_POSITION])
    }

    @Test
    fun updateVerticalPosition_whenTiltIsCorrelatedWithTheDownPosition_doesNotCorrectTiltOrBiases() {
        val filter = createCoupledFilter()
        val p = covariance(filter)
        // the correlations exist, so the full gain would have corrected these states
        var correlated = 0
        for (i in 0 until 15) {
            if (i != DOWN_VELOCITY && i != DOWN_POSITION && p[i * 15 + DOWN_POSITION] != 0.0) {
                correlated++
            }
        }
        assertTrue(correlated > 0)

        val corrections = filter.updateVerticalPosition(0.3, 0.01)

        for (i in 0 until 15) {
            if (i != DOWN_VELOCITY && i != DOWN_POSITION) {
                assertEquals(0.0, corrections[i], 0.0)
            }
        }
    }

    @Test
    fun updateVerticalPosition_whenCalled_zeroesTheHeadingGain() {
        val filter = createCoupledFilter()
        val headingVariance = filter.getCovarianceAt(HEADING, HEADING)

        val corrections = filter.updateVerticalPosition(0.3, 0.01)

        assertEquals(0.0, corrections[HEADING], 0.0)
        assertEquals(headingVariance, filter.getCovarianceAt(HEADING, HEADING), 1e-15)
    }

    @Test
    fun updateVerticalPosition_whenRepeated_keepsCovarianceSymmetricAndPositiveSemiDefinite() {
        val filter = createCoupledFilter()

        for (step in 0 until 50) {
            filter.predict(0.01, Quaternion(), doubleArrayOf(1.0, -0.5, -9.8))
            filter.updateVerticalPosition(0.02 * (step % 5 - 2), 0.01)
            filter.updateVerticalVelocity(0.01 * (step % 3 - 1), 0.0025)
            assertSymmetric(filter)
        }

        assertPositiveSemiDefinite(filter)
    }

    @Test
    fun updateVerticalVelocity_whenCompared_matchesIndependentJosephForm() {
        val filter = createCoupledFilter()
        val p = covariance(filter)
        val variance = 0.0025
        val innovation = -0.07

        val corrections = filter.updateVerticalVelocity(innovation, variance).copyOf()

        assertScalarUpdate(p, DOWN_VELOCITY, innovation, variance, corrections, covariance(filter))
        assertEquals(0.0, corrections[HEADING], 0.0)
    }

    @Test
    fun updateVerticalVelocity_whenEstimateIsMoving_returnsPositiveErrorEstimate() {
        val filter = createFilter()
        val sd = SD_VELOCITY
        val variance = 0.0004

        // zero reference: δz = 0 − v̂_d with v̂_d = 0.2 m/s
        val corrections = filter.updateVerticalVelocity(-0.2, variance)

        assertEquals(sd * sd / (sd * sd + variance) * 0.2, corrections[DOWN_VELOCITY], 1e-12)
        assertTrue(corrections[DOWN_VELOCITY] > 0.0)
        assertEquals(
            sd * sd * variance / (sd * sd + variance), filter.getCovarianceAt(5, 5), 1e-12
        )
    }

    @Test
    fun verticalPositionInnovationStatistic_whenCalled_returnsNisAndKeepsTheState() {
        val filter = createCoupledFilter()
        val before = covariance(filter)
        val s = before[8 * 15 + 8] + 0.04

        val statistic = filter.verticalPositionInnovationStatistic(0.3, 0.04)

        assertEquals(0.09 / s, statistic, 1e-12)
        assertArrayEquals(before, covariance(filter), 0.0)
    }

    @Test
    fun verticalPositionInnovationStatistic_whenInvalidArguments_throws() {
        val filter = createFilter()

        assertThrows(IllegalArgumentException::class.java) {
            filter.verticalPositionInnovationStatistic(Double.NaN, 0.01)
        }
        assertThrows(IllegalArgumentException::class.java) {
            filter.verticalPositionInnovationStatistic(Double.POSITIVE_INFINITY, 0.01)
        }
        assertThrows(IllegalArgumentException::class.java) {
            filter.verticalPositionInnovationStatistic(0.1, 0.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            filter.verticalPositionInnovationStatistic(0.1, -1.0)
        }
        assertThrows(IllegalArgumentException::class.java) {
            filter.verticalPositionInnovationStatistic(0.1, Double.NaN)
        }
        assertThrows(IllegalArgumentException::class.java) {
            filter.verticalPositionInnovationStatistic(0.1, Double.POSITIVE_INFINITY)
        }
    }

    @Test
    fun verticalUpdates_whenInvalidArguments_throwAndLeaveTheStateUntouched() {
        val filter = createCoupledFilter()
        val before = covariance(filter)
        val invalidVariances = doubleArrayOf(
            0.0, -0.01, Double.NaN, Double.POSITIVE_INFINITY
        )

        for (variance in invalidVariances) {
            assertThrows(IllegalArgumentException::class.java) {
                filter.updateVerticalPosition(0.1, variance)
            }
            assertThrows(IllegalArgumentException::class.java) {
                filter.updateVerticalVelocity(0.1, variance)
            }
        }
        for (innovation in doubleArrayOf(Double.NaN, Double.NEGATIVE_INFINITY)) {
            assertThrows(IllegalArgumentException::class.java) {
                filter.updateVerticalPosition(innovation, 0.01)
            }
            assertThrows(IllegalArgumentException::class.java) {
                filter.updateVerticalVelocity(innovation, 0.01)
            }
        }

        assertArrayEquals(before, covariance(filter), 0.0)
    }

    @Test
    fun verticalUpdates_whenCalled_doNotAllocate() {
        val filter = createCoupledFilter()
        val augmented = createAugmentedFilter()
        var sink = 0.0

        val reference = minAllocatedBytes { sink += 1.0 }
        val allocated = minAllocatedBytes {
            sink += filter.verticalPositionInnovationStatistic(0.05, 0.01)
            sink += filter.updateVerticalPosition(0.01, 0.01)[8]
            sink += filter.updateVerticalVelocity(-0.01, 0.01)[5]
            sink += augmented.updateVerticalPosition(0.01, 0.01)[8]
            sink += augmented.updateVerticalVelocity(0.01, 0.01)[5]
        }

        assertEquals(reference, allocated)
        assertTrue(sink.isFinite())
    }

    @Test
    fun updateVerticalPosition_whenAugmented_equalsTheRangeUpdateAlongTheDownAxisOnTheAugmentedStates() {
        // a range with the unit vector along down is H = (0 0 -e_d ...): the same measurement; the
        // augmented states use their own optimal gain, independent of the restricted filter gain
        val vertical = createAugmentedFilter()
        val range = createAugmentedFilter()
        val variance = 0.04
        val unit = doubleArrayOf(0.0, 0.0, 1.0)

        val expected = range.updateRange(0.12, unit, variance, false).copyOf()
        val actual = vertical.updateVerticalPosition(0.12, variance).copyOf()

        assertEquals(expected[DOWN_VELOCITY], actual[DOWN_VELOCITY], 1e-12)
        assertEquals(expected[DOWN_POSITION], actual[DOWN_POSITION], 1e-12)
        assertArrayEquals(range.augmentedCorrections, vertical.augmentedCorrections, 1e-12)
        assertTrue(vertical.augmentedCorrections.any { it != 0.0 })
        assertEquals(range.getAugmentedVariance(), vertical.getAugmentedVariance(), 1e-12)
    }

    @Test
    fun updateVerticalPosition_whenAugmented_keepsFilterStatesAsWithoutAugmentation() {
        val augmented = createAugmentedFilter()
        val plain = createCoupledPlainFilter()

        val a = augmented.updateVerticalPosition(0.12, 0.04).copyOf()
        val b = plain.updateVerticalPosition(0.12, 0.04).copyOf()

        assertArrayEquals(b, a, 1e-12)
        assertArrayEquals(covariance(plain), covariance(augmented), 1e-12)
    }

    @Test
    fun updateVerticalPosition_whenRangeOffsetsAreEstimated_updatesThemWithTheirOwnGain() {
        val vertical = createOffsetFilter()
        val block = createOffsetFilter()
        val variance = 0.04
        val noise = Matrix(3, 3)
        noise.setElementAt(0, 0, 1.0e12)
        noise.setElementAt(1, 1, 1.0e12)
        noise.setElementAt(2, 2, variance)

        vertical.updateVerticalPosition(0.12, variance)
        block.updatePosition(doubleArrayOf(0.0, 0.0, 0.12), 3, noise, false)

        assertEquals(
            block.getCovarianceAt(DOWN_POSITION, DOWN_POSITION),
            vertical.getCovarianceAt(DOWN_POSITION, DOWN_POSITION),
            1e-8
        )
        assertEquals(
            block.rangeOffsetOf(7), vertical.rangeOffsetOf(7), 1e-8
        )
        assertNotEquals(0.0, vertical.rangeOffsetOf(7), 0.0)
    }

    @Test
    fun verticalUpdates_whenAugmentedAndRepeated_keepTheJointCovarianceSymmetric() {
        val filter = createAugmentedFilter()

        for (step in 0 until 50) {
            filter.predict(0.01, Quaternion(), doubleArrayOf(1.0, -0.5, -9.8))
            filter.updateVerticalPosition(0.02 * (step % 5 - 2), 0.01)
            filter.updateVerticalVelocity(0.01 * (step % 3 - 1), 0.0025)
            assertSymmetric(filter)
        }

        assertPositiveSemiDefinite(filter)
        assertTrue(filter.getAugmentedVariance().isFinite())
    }

    private fun createFilter() = PoseErrorStateKalmanFilter(
        S_RG, S_RA, S_BAD, S_BGD,
        SD_ATTITUDE, SD_VELOCITY, SD_POSITION, SD_ACCELEROMETER_BIAS, SD_GYROSCOPE_BIAS
    )

    private fun createCoupledPlainFilter(): PoseErrorStateKalmanFilter {
        val filter = createFilter()
        val force = doubleArrayOf(3.0, -2.0, -9.8)
        val attitude = Quaternion()
        repeat(200) { filter.predict(0.005, attitude, force) }
        return filter
    }

    /**
     * Filter propagated for 1 s under a specific force, which correlates the down position with
     * the other states.
     */
    private fun createCoupledFilter(): PoseErrorStateKalmanFilter {
        val filter = createFilter()
        val force = doubleArrayOf(3.0, -2.0, -9.8)
        val attitude = Quaternion()
        repeat(200) { filter.predict(0.005, attitude, force) }
        return filter
    }

    private fun createAugmentedFilter(): PoseErrorStateKalmanFilter {
        val filter = createFilter()
        val augmentation = FilterAugmentation()
        augmentation.configure(startEnd = true, rolling = false, path = true)
        filter.augmentation = augmentation
        val force = doubleArrayOf(3.0, -2.0, -9.8)
        val attitude = Quaternion()
        repeat(100) { filter.predict(0.005, attitude, force) }
        assertTrue(filter.markClone(FilterAugmentation.START))
        assertTrue(filter.markClone(FilterAugmentation.PATH))
        repeat(100) { filter.predict(0.005, attitude, force) }
        return filter
    }

    /** Coupled filter with an estimated offset for the access point 7, correlated with the state. */
    private fun createOffsetFilter(): PoseErrorStateKalmanFilter {
        val filter = createFilter()
        val offsets = RangeOffsetStates(
            2, RangeOffsetModel.RANDOM_CONSTANT, 1.0, 0.0, 300.0
        )
        filter.rangeOffsets = offsets
        val force = doubleArrayOf(3.0, -2.0, -9.8)
        val attitude = Quaternion()
        repeat(100) { filter.predict(0.005, attitude, force) }
        // a range makes the offset correlated with the position
        filter.updateRange(0.2, doubleArrayOf(0.0, 0.0, 1.0), 0.01, false, 7)
        repeat(100) { filter.predict(0.005, attitude, force) }
        return filter
    }

    /**
     * Checks a scalar update `H = −e_index` against the Joseph form computed with plain arrays.
     */
    private fun assertScalarUpdate(
        p: DoubleArray,
        index: Int,
        innovation: Double,
        variance: Double,
        corrections: DoubleArray,
        actualCovariance: DoubleArray
    ) {
        val s = p[index * 15 + index] + variance
        // gain restricted to the down velocity and the down position
        val k = DoubleArray(15) {
            if (it == DOWN_VELOCITY || it == DOWN_POSITION) -p[it * 15 + index] / s else 0.0
        }
        for (i in 0 until 15) {
            assertEquals(k[i] * innovation, corrections[i], 1e-12)
        }
        // A = I − K H = I + K e_index^T
        val a = Array(15) { i -> DoubleArray(15) { j -> (if (i == j) 1.0 else 0.0) + (if (j == index) k[i] else 0.0) } }
        for (i in 0 until 15) {
            for (j in 0 until 15) {
                var sum = variance * k[i] * k[j]
                for (m in 0 until 15) {
                    for (n in 0 until 15) {
                        sum += a[i][m] * p[m * 15 + n] * a[j][n]
                    }
                }
                assertEquals(sum, actualCovariance[i * 15 + j], 1e-12)
            }
        }
    }

    private fun covariance(filter: PoseErrorStateKalmanFilter): DoubleArray {
        val result = DoubleArray(15 * 15)
        filter.getCovariance(result)
        return result
    }

    private fun assertSymmetric(filter: PoseErrorStateKalmanFilter) {
        val p = covariance(filter)
        for (i in 0 until 15) {
            for (j in i + 1 until 15) {
                assertEquals(p[i * 15 + j], p[j * 15 + i], 0.0)
            }
        }
    }

    private fun assertPositiveSemiDefinite(filter: PoseErrorStateKalmanFilter) {
        val p = covariance(filter)
        val scale = DoubleArray(15)
        for (i in 0 until 15) {
            assertTrue("variance $i is negative", p[i * 15 + i] >= 0.0)
            scale[i] = if (p[i * 15 + i] > 0.0) 1.0 / sqrt(p[i * 15 + i]) else 1.0
        }
        val random = java.util.Random(1)
        repeat(2000) {
            val x = DoubleArray(15) { random.nextGaussian() }
            var sum = 0.0
            for (i in 0 until 15) {
                for (j in 0 until 15) {
                    sum += x[i] * p[i * 15 + j] * scale[i] * scale[j] * x[j]
                }
            }
            assertTrue("quadratic form $sum", sum >= -1e-9)
        }
    }

    private companion object {
        const val HEADING = 2
        const val DOWN_VELOCITY = 5
        const val DOWN_POSITION = 8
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
